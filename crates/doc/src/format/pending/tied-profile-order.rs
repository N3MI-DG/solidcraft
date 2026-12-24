//! A sketch lists profiles whose areas are the same within its tolerance (the lobes two crossed
//! ellipses cut, mirror images of each other) in the order their loops are found, not by the
//! rounding in their areas (PF5292); nothing new is saved. Before, that rounding decided their
//! order, and #29898 (areas summed about a loop's first point, not the origin) changed it, so an
//! older design's pick of such a lobe by its place in the list took another lobe. A design saved
//! before #29898 has its picks by place (`indices`) rewritten as it opens, from the order the
//! profiles had when areas were summed about the origin to their order now.
//!
//! Which designs that is: format 88 and older. #29898 merged after 0.61.0 folded format 88 and
//! before 0.62.0 folded format 89, so every release from 0.62.0 on (formats 89 to 94), the
//! nightlies from 2026-12-12 and every later build saved picks in the new order, and the step
//! leaves them alone. A design saved by a main build between the two folds says format 89 with
//! changes pending and may come from either side of #29898; it is taken as saved after it, as
//! most such builds were. The last release warns about the newer format number and opens the
//! design, its picks as this build saved them.
use crate::design_text::DesignText;
use serde_json::Value;
use solidcraft_geom::Seg2Geom;
use std::collections::BTreeMap;

/// The last design format written before #29898 changed the order of tied profiles.
const LAST_FORMAT_BEFORE_29898: u32 = 88;

/// Every pick by place says it is one.
pub const TEXT_WORDS: &[&str] = &["indices"];

/// Runs once per design, as every pending step does (`format_pending` records it), and a design
/// this build saves says a format past 88, so it never runs on picks already in the new order.
pub fn text_step(text: &str, _applied: Option<&[String]>) -> crate::Result<Option<String>> {
    let Some(mut design) = DesignText::read(text) else { return Ok(None) };
    let version = match design.field("format").as_ref().and_then(Value::as_str) {
        Some(format) => crate::format::version_of(format),
        None => Some(1),
    };
    if !version.is_some_and(|n| n <= LAST_FORMAT_BEFORE_29898) {
        return Ok(None);
    }
    fn holds_indices(v: &Value) -> bool {
        match v {
            Value::Object(o) => o.get("type").and_then(Value::as_str) == Some("indices") || o.values().any(holds_indices),
            Value::Array(a) => a.iter().any(holds_indices),
            _ => false,
        }
    }
    let mut any = false;
    for part in design.features.iter().filter(|part| part.contains("indices") || part.contains("\\u")) {
        any |= holds_indices(&DesignText::value(part)?);
    }
    if !any {
        return Ok(None);
    }
    // Deserialize directly: calling the public reader here would reenter upgrades.
    let Ok(mut doc) = crate::format::typed(text) else {
        return Ok(None);
    };
    // For each sketch a pick by place names, the profile now at each former place, when any moved.
    let mut moved: BTreeMap<u64, Option<Vec<usize>>> = BTreeMap::new();
    for feature in &doc.features {
        for (sketch, sel) in feature.kind.profile_sels() {
            if !by_place(sel) || moved.contains_key(&sketch) {
                continue;
            }
            let drawn = doc.features.iter().find(|f| f.id == sketch).and_then(|f| match &f.kind {
                crate::FeatureKind::Sketch { sketch, .. } => Some(sketch),
                _ => None,
            });
            moved.insert(sketch, drawn.and_then(former_order));
        }
    }
    if moved.values().all(Option::is_none) {
        return Ok(None);
    }
    for (index, feature) in doc.features.iter_mut().enumerate() {
        let mut changed = false;
        for (sketch, sel) in feature.kind.profile_sels_mut() {
            if let Some(Some(now)) = moved.get(&sketch) {
                changed |= renumber(sel, now);
            }
        }
        if changed {
            let now = serde_json::to_value(&*feature).map_err(|e| crate::DocError::Invalid(format!("design file: {e}")))?;
            design.edit(index, |saved| *saved = now)?;
        }
    }
    if design.changed { design.text("").map(Some) } else { Ok(None) }
}

/// Whether a selection picks profiles by their place in the list, alone or in a mixed pick.
fn by_place(sel: &crate::ProfileSel) -> bool {
    match sel {
        crate::ProfileSel::Indices { indices } => !indices.is_empty(),
        crate::ProfileSel::Mixed { picks } => picks.iter().any(by_place),
        _ => false,
    }
}

/// Each place in `sel` rewritten to the place now of the profile that was there (`now[former]`);
/// a place past the list stays, for the design's checks to refuse. Whether any changed.
fn renumber(sel: &mut crate::ProfileSel, now: &[usize]) -> bool {
    match sel {
        crate::ProfileSel::Indices { indices } => {
            let mut changed = false;
            for i in indices {
                if let Some(&n) = now.get(*i).filter(|&&n| n != *i) {
                    *i = n;
                    changed = true;
                }
            }
            changed
        }
        crate::ProfileSel::Mixed { picks } => picks.iter_mut().fold(false, |changed, pick| renumber(pick, now) | changed),
        _ => false,
    }
}

/// For each place in the order a sketch listed its profiles before #29898, the place of that
/// profile now, or `None` when none moved. That order was by the first outer curve in sketch
/// order, then by area largest first, with areas summed about the origin (`area_term`) and equal
/// ones in loop order. Profiles whose areas tie now are in loop order, and the others in the same
/// order as then, so a stable sort of today's list by that key gives it back.
fn former_order(sk: &solidcraft_sketch::Sketch) -> Option<Vec<usize>> {
    let profiles = solidcraft_sketch::find_profiles(sk);
    let index: BTreeMap<&str, usize> = sk.curves.iter().enumerate().map(|(i, c)| (c.id.as_str(), i)).collect();
    let first = |p: &solidcraft_sketch::Profile| p.outer_curves.iter().filter_map(|id| index.get(id.as_str()).copied()).min().unwrap_or(usize::MAX);
    let about_origin = |segs: &[solidcraft_values::Seg2]| segs.iter().map(Seg2Geom::area_term).sum::<f64>().abs();
    let area =
        |p: &solidcraft_sketch::Profile| about_origin(&p.region.outer.segs) - p.region.holes.iter().map(|h| about_origin(&h.segs)).sum::<f64>();
    let keys: Vec<(usize, f64)> = profiles.iter().map(|p| (first(p), area(p))).collect();
    let mut then: Vec<usize> = (0..profiles.len()).collect();
    then.sort_by(|&a, &b| match (keys.get(a), keys.get(b)) {
        (Some(ka), Some(kb)) => ka.0.cmp(&kb.0).then(kb.1.total_cmp(&ka.1)),
        _ => std::cmp::Ordering::Equal,
    });
    then.iter().enumerate().any(|(place, &now)| place != now).then_some(then)
}
