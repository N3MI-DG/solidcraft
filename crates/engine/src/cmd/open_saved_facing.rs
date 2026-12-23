//! Which way sheets face, when an open compares its rebuild with the model another build saved
//! ([`super::open_saved_model`], decision 121). A sheet's facing is not its shape, but an Offset,
//! a Thicken or a Ruled surface made of it goes to the side it faces, so a sheet that turned over
//! is a difference of its own. A solid's faces always face out.
//!
//! A Midsurface has where to keep the facing: the order of each saved face pair. In a design saved
//! before that order was the rule, a pair whose sheet faces the other way in the saved model is
//! swapped here, once, when the design is opened. A design saved since says its facing itself and
//! is never changed, nor is any design while it is edited.

use std::collections::{BTreeMap, BTreeSet};

use solidcraft_doc::{FeatureKind, ModelBody, SavedModel, midsurface};

use crate::Session;

/// How the faces of the rebuilt sheet body differ in facing from `saved`, a body of the same shape,
/// in plain words; `None` when none does, or for a solid.
pub(super) fn difference(saved: &ModelBody, rebuilt: &ModelBody) -> Option<String> {
    let turned = solidcraft_kernel::faces_turned_over(&saved.body, &rebuilt.body).len();
    let all = saved.body.face_count();
    match turned {
        0 => None,
        n if n == all => Some("it has the same shape, but faces the other way".into()),
        1 => Some(format!("it has the same shape, but 1 of its {all} faces is turned the other way")),
        n => Some(format!("it has the same shape, but {n} of its {all} faces are turned the other way")),
    }
}

/// The pairs of each Midsurface, by feature, whose sheets face the other way in the rebuild, and
/// how many faces do in all.
type Turned = (BTreeMap<u64, BTreeSet<usize>>, usize);

/// In the design `s` just opened and rebuilt, swap each Midsurface pair whose sheet faces the other
/// way in the model `saved` with it, and rebuild. A swap that does not turn its sheet (a round
/// wall's follows its material) is taken back, and all of them when they brought nothing. Only for
/// a design saved before the pairs' order said the facing. Returns what the open says: one line for
/// each feature changed.
pub(super) fn keep_midsurface_facing(s: &mut Session, saved: &SavedModel) -> Vec<String> {
    if !s.doc.midsurface_facing_unsaid {
        return Vec::new();
    }
    let features: Vec<u64> = s.doc.features.iter().filter(|f| matches!(f.kind, FeatureKind::SurfaceMidsurface { .. })).map(|f| f.id).collect();
    if features.is_empty() {
        return Vec::new();
    }
    let (Ok(after), Ok(last)) = (saved.states_after(&features), saved.final_state()) else { return Vec::new() };
    let turned = |s: &Session| -> Turned {
        let mut all: Turned = Default::default();
        for &id in &features {
            // As the feature left its sheets, where the file kept that; else as the design ends.
            let (was, now) = match (after.get(&id), s.model.result(id)) {
                (Some(was), Some(result)) => (was, result.state.clone()),
                _ => (&last, s.model.state()),
            };
            let (pairs, faces) = midsurface::pairs_turned_over(&s.doc, &s.model, id, was, &now);
            all.1 += faces;
            if !pairs.is_empty() {
                all.0.insert(id, pairs);
            }
        }
        all
    };
    let (mut swapped, at_first) = turned(s);
    if swapped.is_empty() {
        return Vec::new();
    }
    let opened = s.doc.clone();
    swap(s, &swapped);
    let (still, mut left) = turned(s);
    let mut in_vain = BTreeMap::new();
    for (id, pairs) in &mut swapped {
        let Some(still) = still.get(id) else { continue };
        let back: BTreeSet<usize> = pairs.intersection(still).copied().collect();
        pairs.retain(|k| !back.contains(k));
        if !back.is_empty() {
            in_vain.insert(*id, back);
        }
    }
    if !in_vain.is_empty() {
        swap(s, &in_vain);
        left = turned(s).1;
    }
    swapped.retain(|_, pairs| !pairs.is_empty());
    if swapped.is_empty() || left >= at_first {
        s.set_doc((*opened).clone());
        s.refresh();
        return Vec::new();
    }
    swapped
        .iter()
        .map(|(id, pairs)| {
            let feature = s.doc.feature(*id).map_or_else(|| format!("F{id}"), |f| f.name.clone());
            let (sheets, them) = if pairs.len() == 1 { ("1 sheet".to_string(), "its face pair") } else { (format!("{} sheets", pairs.len()), "their face pairs") };
            format!(
                "{feature}: {sheets} would face the other way as this version of SolidCraft rebuilds the design. To keep the side saved, the order of {them} was changed in the feature; Undo changes it back"
            )
        })
        .collect()
}

/// Swap `pairs` of each Midsurface in `s`'s design and evaluate it.
fn swap(s: &mut Session, pairs: &BTreeMap<u64, BTreeSet<usize>>) {
    let mut doc = (*s.doc).clone();
    for (id, pairs) in pairs {
        if let Some(feature) = doc.feature_mut(*id) {
            midsurface::swap_pairs(feature, pairs);
        }
    }
    s.set_doc(doc);
    s.refresh();
}
