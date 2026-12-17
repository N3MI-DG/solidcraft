//! A sketch lists profiles whose areas are the same within its tolerance (the lobes two crossed
//! ellipses cut, mirror images of each other) in the order their loops are found, not by the
//! rounding in their areas (PF5292); nothing new is saved. Before, that rounding decided their
//! order, and #29898 (areas summed about a loop's first point, not the origin) changed it, so an
//! older design's pick of such a lobe by its place in the list took another lobe. An older
//! design's picks by place (`indices`) are rewritten as it opens, from the order the profiles had
//! when areas were summed about the origin to their order now. A design saved after #29898 and
//! before this change has the same format number as one saved before #29898, so it is read as
//! saved before #29898: a pick by place of such a lobe from those builds is taken as that order's.
//! The last release warns about the newer format number and opens the design, its picks as this
//! build saved them.
use serde_json::Value;
use solidcraft_geom::Seg2Geom;
use std::collections::BTreeMap;

pub fn step(v: &mut Value) -> crate::Result<()> {
    fn holds_indices(v: &Value) -> bool {
        match v {
            Value::Object(o) => o.get("type").and_then(Value::as_str) == Some("indices") || o.values().any(holds_indices),
            Value::Array(a) => a.iter().any(holds_indices),
            _ => false,
        }
    }
    if !v.get("features").is_some_and(holds_indices) {
        return Ok(());
    }
    // Deserialize directly: calling the public reader here would reenter upgrades.
    let Ok(mut doc) = serde_json::from_value::<crate::Document>(v.clone()) else {
        return Ok(());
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
        return Ok(());
    }
    let Some(features) = v.get_mut("features").and_then(Value::as_array_mut) else {
        return Ok(());
    };
    for (feature, saved) in doc.features.iter_mut().zip(features.iter_mut()) {
        let mut changed = false;
        for (sketch, sel) in feature.kind.profile_sels_mut() {
            if let Some(Some(now)) = moved.get(&sketch) {
                changed |= renumber(sel, now);
            }
        }
        if changed {
            *saved = serde_json::to_value(&*feature).map_err(|e| crate::DocError::Invalid(format!("design file: {e}")))?;
        }
    }
    Ok(())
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
