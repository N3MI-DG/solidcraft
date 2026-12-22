//! A pole (a sphere's, a cone's apex) is no longer an edge (decision 57), so the edges sharing its
//! face's name are numbered without it: a ball's seam is `F1:side`, where builds on scx that
//! counted its two poles called it `F1:side~2`. Nothing new is saved. A design saved by such a
//! build (its kernel stamp names scx) has its references rewritten to the names its edges have now
//! as it opens; one saved on solidcore never counted poles and is left as it is. The last release
//! warns about the newer format number and opens the design, its names as this build saved them.
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

pub fn step(v: &mut Value) -> crate::Result<()> {
    // Only a numbered edge name can have counted a pole.
    fn contains(v: &Value) -> bool {
        match v {
            Value::String(s) => s.as_bytes().windows(2).any(|w| matches!(w, [b'~', d] if d.is_ascii_digit())),
            Value::Array(a) => a.iter().any(contains),
            Value::Object(o) => o.values().any(contains),
            _ => false,
        }
    }
    /// `s` with each edge name `map` holds replaced, where it stands alone, inside the name of
    /// what was made on the edge (`F5:blend(…)`, or the older `F5:blend:…`) or before an `@`.
    fn renamed(s: &str, map: &BTreeMap<String, String>) -> String {
        let (mut out, mut rest, mut starts) = (String::with_capacity(s.len()), s, true);
        while let Some(c) = rest.chars().next() {
            let found = map.iter().filter(|_| starts).find_map(|(old, new)| {
                let after = rest.strip_prefix(old.as_str())?;
                (after.is_empty() || after.starts_with([')', '@'])).then_some((new, after))
            });
            if let Some((new, after)) = found {
                out.push_str(new);
                (rest, starts) = (after, false);
            } else {
                out.push(c);
                (rest, starts) = (rest.strip_prefix(c).unwrap_or_default(), matches!(c, '(' | ':'));
            }
        }
        out
    }
    fn rewrite(v: &mut Value, map: &BTreeMap<String, String>) {
        match v {
            Value::String(s) if s.contains('~') => *s = renamed(s, map),
            Value::Array(a) => a.iter_mut().for_each(|v| rewrite(v, map)),
            Value::Object(o) => o.values_mut().for_each(|v| rewrite(v, map)),
            _ => {}
        }
    }
    /// What the names in `state` were to what they are; a name two bodies would take to different
    /// names, or that another body's edge has unchanged, is left out (the reference asks again
    /// rather than guess).
    fn renames(state: &crate::ModelState) -> BTreeMap<String, String> {
        let (mut map, mut torn): (BTreeMap<String, String>, BTreeSet<String>) = Default::default();
        let bodies: Vec<_> = state.bodies.iter().map(|b| (b, crate::naming::pole_renames(b))).collect();
        for (old, new) in bodies.iter().flat_map(|(_, pairs)| pairs) {
            if map.get(old).is_some_and(|have| have != new) {
                torn.insert(old.clone());
            } else {
                map.insert(old.clone(), new.clone());
            }
        }
        if map.is_empty() {
            return map;
        }
        for (body, pairs) in &bodies {
            let moved: BTreeSet<&String> = pairs.iter().map(|(_, new)| new).collect();
            torn.extend(crate::naming::edge_names(body).into_iter().filter(|n| map.contains_key(n) && !moved.contains(n)));
        }
        map.retain(|old, _| !torn.contains(old));
        map
    }
    let on_scx = v.pointer("/kernel/route").and_then(Value::as_object).is_some_and(|r| r.values().any(|k| k == "scx"));
    let holding: Vec<usize> = match v.get("features").and_then(Value::as_array) {
        Some(a) if on_scx => a.iter().enumerate().filter(|(_, f)| contains(f)).map(|(i, _)| i).collect(),
        _ => return Ok(()),
    };
    let assembly = v.get("assembly").is_some_and(contains);
    if holding.is_empty() && !assembly {
        return Ok(());
    }
    // Deserialize directly: calling the public reader here would reenter upgrades.
    let read = |v: &Value| serde_json::from_value::<crate::Document>(v.clone()).ok();
    let Some(mut doc) = read(v) else { return Ok(()) };
    let marker = doc.marker;
    let mut model = crate::Model::new();
    // In history order, each feature after the ones before it are rewritten and built: a feature
    // whose reference was not found yet would leave the bodies after it out. A feature built once
    // is taken from the model's cache, and all of them go on to the design's own evaluation.
    for index in holding {
        doc.marker = Some(marker.map_or(index, |m| m.min(index)));
        model.evaluate(&doc);
        let Some(id) = doc.features.get(index).map(|f| f.id) else { continue };
        let map = renames(&model.state_before(id));
        if map.is_empty() {
            continue;
        }
        if let Some(slot) = v.get_mut("features").and_then(Value::as_array_mut).and_then(|a| a.get_mut(index)) {
            rewrite(slot, &map);
        }
        let Some(next) = read(v) else { return Ok(()) };
        doc = next;
    }
    // A joint holds its edge by the name it has at the end of the history.
    if assembly {
        doc.marker = marker;
        model.evaluate(&doc);
        let map = renames(&model.state());
        if let Some(slot) = v.get_mut("assembly") {
            rewrite(slot, &map);
        }
    }
    crate::UpgradeEvaluation::hand_on(model);
    Ok(())
}
