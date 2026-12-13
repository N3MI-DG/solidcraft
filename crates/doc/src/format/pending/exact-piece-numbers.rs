//! Number tied face pieces by their exact area centroids and same-named edges by the midpoints of
//! their end vertices (decisions 27 and 28); nothing new is saved. An older design's references
//! that hold a piece's or an edge's former number are rewritten to its number now as it opens.
//! The last release warns about the newer format number and opens the design, its numbers as
//! this build saved them.
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet, HashSet};

pub fn step(v: &mut Value) -> crate::Result<()> {
    // Only a name with a number can have been renumbered: `#2` of a face piece, `~2` of an edge.
    fn numbered(s: &str) -> bool {
        let b = s.as_bytes();
        b.windows(2).any(|w| (w[0] == b'#' || w[0] == b'~') && w[1].is_ascii_digit())
    }
    fn contains(v: &Value) -> bool {
        match v {
            Value::String(s) => numbered(s),
            Value::Array(a) => a.iter().any(contains),
            Value::Object(o) => o.values().any(contains),
            _ => false,
        }
    }
    if !v.get("features").is_some_and(contains) {
        return Ok(());
    }
    // Deserialize directly: calling the public reader here would reenter upgrades.
    let Ok(mut doc) = serde_json::from_value::<crate::Document>(v.clone()) else {
        return Ok(());
    };
    // The last feature that holds a numbered name: only the states before it are read, so the
    // features from it on are left to the design's own evaluation (the history marker stops
    // there), which takes every feature built here whose inputs the rewrite left as they were
    // ([`crate::UpgradeEvaluation`]): opening the design builds each of those once.
    let last = v.get("features").and_then(Value::as_array).and_then(|a| a.iter().rposition(contains)).unwrap_or(0);
    doc.marker = Some(doc.marker.map_or(last, |m| m.min(last)));
    let mut model = crate::Model::new();
    model.evaluate(&doc);
    fn rewrite(v: &mut Value, map: &BTreeMap<String, String>) {
        match v {
            Value::String(s) => {
                let (base, suffix) = s.split_once('@').map_or((s.as_str(), String::new()), |(b, rest)| (b, format!("@{rest}")));
                if let Some(new) = map.get(base) {
                    *s = format!("{new}{suffix}");
                }
            }
            Value::Array(a) => a.iter_mut().for_each(|v| rewrite(v, map)),
            Value::Object(o) => o.values_mut().for_each(|v| rewrite(v, map)),
            _ => {}
        }
    }
    // Former names over the whole history, each body's worked out once however many features see
    // it unchanged, its pieces named after their operands' former names at every depth.
    let former = crate::naming::Former::default();
    let mut seen: BTreeMap<usize, Vec<(String, String)>> = BTreeMap::new();
    for (index, feature) in doc.features.iter().enumerate() {
        let before = model.state_before(feature.id);
        let holds = v.get("features").and_then(Value::as_array).and_then(|a| a.get(index)).is_some_and(contains);
        if !holds {
            // Named in history order, so a body's operands are named before it, never deep in
            // a recursion back through the history.
            if index < last {
                for body in &before.bodies {
                    let _ = former.faces(body);
                }
            }
            continue;
        }
        // Each former name to the name its entity has now; a former name two bodies would take to
        // different names is left as it is (the reference asks again rather than guess).
        let mut map: BTreeMap<String, String> = BTreeMap::new();
        let mut torn: HashSet<String> = HashSet::new();
        for body in &before.bodies {
            let renames = seen.entry(crate::naming::names_identity(body)).or_insert_with(|| former.renames(body));
            for (old, new) in renames.iter() {
                match map.get(old) {
                    Some(have) if have != new => {
                        torn.insert(old.clone());
                    }
                    _ => {
                        map.insert(old.clone(), new.clone());
                    }
                }
            }
        }
        for old in &torn {
            map.remove(old);
        }
        // A name both before and now another entity's (two pieces trading numbers) maps both ways;
        // one that still names an entity no rename took stays.
        let taken: BTreeSet<&String> = map.values().collect();
        let kept: BTreeSet<String> = before
            .bodies
            .iter()
            .flat_map(|b| crate::naming::names(b).faces.as_ref().clone().into_iter().chain(crate::naming::edge_names(b)))
            .filter(|n| !map.contains_key(n) && !taken.contains(n))
            .collect();
        map.retain(|old, _| !kept.contains(old));
        if map.is_empty() {
            continue;
        }
        if let Some(slot) = v.get_mut("features").and_then(Value::as_array_mut).and_then(|a| a.get_mut(index)) {
            rewrite(slot, &map);
        }
    }
    crate::UpgradeEvaluation::hand_on(model);
    Ok(())
}
