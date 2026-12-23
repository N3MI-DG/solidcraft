//! Which way sheets face, when an open compares its rebuild with the model another build saved
//! ([`super::open_saved_model`], decision 121). A sheet's facing is not its shape, but an Offset,
//! a Thicken or a Ruled surface made of it goes to the side it faces, so a sheet that turned over
//! is a difference of its own. A solid's faces always face out.
//!
//! A Midsurface has where to keep the facing: the order of each saved face pair. In a design saved
//! before that order was the rule, a pair whose sheet faces the other way in the saved model is
//! swapped here, once, when the design is opened. A design saved since says its facing itself and
//! is never changed, nor is any design while it is edited.
//!
//! Where a later feature used the sheets up, the saved model may show none of their faces: then
//! which way they faced is not known, and the open says so when a later feature depends on it
//! ([`not_compared`]).

use std::collections::{BTreeMap, BTreeSet};

use solidcraft_doc::{Document, ExtendMode, FeatureKind, Model, ModelBody, MorphMapMode, RuledMode, SavedModel, midsurface};

use crate::Session;

/// How the faces of the rebuilt sheet body differ in facing from `saved`, a body of the same shape,
/// in plain words; `None` when none does, or for a solid. The whole of the facing check: whatever
/// finds two bodies the same shape asks this before it takes one for the other, as a comparison of
/// shapes says nothing of the side a sheet faces. The two may cut that shape into faces otherwise.
pub(super) fn facing_difference(saved: &ModelBody, rebuilt: &ModelBody) -> Option<String> {
    let turned = solidcraft_kernel::faces_turned_over(&saved.body, &rebuilt.body).len();
    let all = saved.body.face_count();
    match turned {
        // A saved face that is several now is looked at in one place only: asked from their side too.
        0 => {
            let (new, of) = (solidcraft_kernel::faces_turned_over(&rebuilt.body, &saved.body).len(), rebuilt.body.face_count());
            (new > 0).then(|| format!("it has the same shape, but {new} of its {of} rebuilt faces are turned the other way"))
        }
        n if n == all => Some("it has the same shape, but faces the other way".into()),
        1 => Some(format!("it has the same shape, but 1 of its {all} faces is turned the other way")),
        n => Some(format!("it has the same shape, but {n} of its {all} faces are turned the other way")),
    }
}

/// How many sheets of the rebuilt body face the other way than those of `saved` in the same places.
/// As in [`facing_difference`], a saved face that is several now is asked from their side too.
pub(super) fn turned_sheets(saved: &ModelBody, rebuilt: &ModelBody) -> usize {
    match solidcraft_kernel::faces_turned_over(&saved.body, &rebuilt.body).len() {
        0 => solidcraft_kernel::faces_turned_over(&rebuilt.body, &saved.body).len(),
        n => n,
    }
}

/// What the open adds of a body whose shape came out differently (`why` says how) when sheets of it
/// turned over too, in plain words. `None` when none did, for a solid, and where `why` is the
/// facing already ([`facing_difference`]).
pub(super) fn turned_too(saved: &ModelBody, rebuilt: &ModelBody, why: &str) -> Option<String> {
    let turned = turned_sheets(saved, rebuilt);
    if turned == 0 || facing_difference(saved, rebuilt).as_deref() == Some(why) {
        return None;
    }
    let id = if turned == 1 { "document.saved_body_sheet_turned" } else { "document.saved_body_sheets_turned" };
    Some(solidcraft_ui_text::format_with_shared_english(id, &[("count", &turned.to_string())]))
}

/// What Use Rebuilt Body says of the body `name` when sheets of the rebuilt one face the other way
/// than those of the saved one it replaces: the open that said so may be long past.
pub(super) fn turned_by_use(name: &str, saved: &ModelBody, rebuilt: &ModelBody) -> Option<String> {
    let turned = turned_sheets(saved, rebuilt);
    let id = match turned {
        0 => return None,
        1 => "document.rebuilt_body_sheet_turned",
        _ => "document.rebuilt_body_sheets_turned",
    };
    Some(solidcraft_ui_text::format_with_shared_english(id, &[("name", name), ("count", &turned.to_string())]))
}

/// Why a rebuilt sheet body of the same shape as `saved` is not taken as the same when none of its
/// faces is known to be turned over: the facing of some could not be compared, from either side.
/// That is no match. `None` when every face was compared, or for a solid.
pub(super) fn facing_unavailable(saved: &ModelBody, rebuilt: &ModelBody) -> Option<String> {
    let of = |a: &ModelBody, b: &ModelBody| solidcraft_kernel::sheet_facings(&a.body, &b.body).unavailable.len();
    let n = of(saved, rebuilt);
    (n > 0 && of(rebuilt, saved) > 0)
        .then(|| format!("it has the same shape, but which way {n} of its {} faces face could not be compared", saved.body.face_count()))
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

/// Whether what a feature makes of a sheet depends on the side the sheet faces: the side it goes
/// to, or which of two faces takes which size. A sketch or plane on a sheet's face is not here: it
/// loses a face that turned over, and says so.
fn depends_on_facing(kind: &FeatureKind) -> bool {
    match kind {
        FeatureKind::Thicken { symmetric, .. } => !symmetric,
        // At no distance the faces are copied where they are.
        FeatureKind::SurfaceOffset { distance, .. } => distance.trim() != "0",
        FeatureKind::SurfaceExtend { mode, angle, .. } => *mode == ExtendMode::Law && angle.is_some(),
        FeatureKind::SurfaceRuled { mode, direction, .. } => match mode {
            RuledMode::Normal => true,
            RuledMode::Angle => direction.is_none(),
            RuledMode::Tangent | RuledMode::Direction => false,
        },
        FeatureKind::SurfaceChamfer { distance2, angle, .. } | FeatureKind::Chamfer { distance2, angle, .. } => {
            distance2.is_some() || angle.is_some()
        }
        FeatureKind::SurfaceMorph { map_mode, .. } => *map_mode == MorphMapMode::NormalToNormal,
        _ => false,
    }
}

/// Whether a feature may sew sheets to each other, so that the stitch settles which way they face.
fn sews(kind: &FeatureKind) -> bool {
    match kind {
        FeatureKind::Stitch { .. } | FeatureKind::Patch { .. } | FeatureKind::SurfaceFillet { .. } | FeatureKind::SurfaceChamfer { .. } => true,
        FeatureKind::SurfaceMidsurface { stitch, .. } | FeatureKind::SurfaceTrim { stitch, .. } | FeatureKind::SurfaceBlend { stitch, .. } => *stitch,
        _ => false,
    }
}

/// The sheet bodies feature `id` made or changed, as it left them. A body keeps the feature that
/// first made it (a Stitch's result is its first sheet's), so they are told from those before it.
fn sheets_made(model: &Model, id: u64) -> Vec<ModelBody> {
    let Some(result) = model.result(id) else { return Vec::new() };
    let before = model.state_before(id);
    let changed = |b: &ModelBody| before.body(&b.name).is_none_or(|was| was.body.solid_id() != b.body.solid_id());
    result.state.bodies.iter().filter(|b| b.is_surface() && changed(b)).cloned().collect()
}

/// Those of them with an edge where three or more faces meet.
fn joined_sheets(model: &Model, id: u64) -> Vec<ModelBody> {
    let joins = |b: &ModelBody| (0..b.body.edge_count()).any(|e| b.body.topology().edge_faces(e).len() > 2);
    sheets_made(model, id).into_iter().filter(joins).collect()
}

/// The first feature after `id` that depends on which way the sheets `names` face, whether it reads
/// them or what a feature between made of them.
fn first_dependent(doc: &Document, model: &Model, id: u64, names: Vec<String>) -> Option<u64> {
    let mut bodies: BTreeSet<String> = names.into_iter().collect();
    let mut makers = BTreeSet::from([id]);
    let evaluated = doc.features.iter().take(doc.marker.unwrap_or(usize::MAX));
    for f in evaluated.skip_while(|f| f.id != id).skip(1).filter(|f| !f.suppressed) {
        let mut reads = f.kind.input_bodies().iter().any(|b| bodies.contains(b)) || f.kind.referenced_features().iter().any(|m| makers.contains(m));
        // An offset of picked faces may name no body: the one its first pick lies on.
        if let FeatureKind::SurfaceOffset { body: None, faces, .. } = &f.kind
            && let Some(pick) = faces.first()
        {
            let before = model.state_before(f.id);
            reads |= before.bodies.iter().any(|b| bodies.contains(&b.name) && matches!(b.body.face_at_point(pick.0), Ok(Some(_))));
        }
        if !reads {
            continue;
        }
        if depends_on_facing(&f.kind) {
            return Some(f.id);
        }
        let made = sheets_made(model, f.id);
        if !made.is_empty() {
            makers.insert(f.id);
            bodies.extend(made.into_iter().map(|b| b.name));
        }
    }
    None
}

/// Each feature of an older design ([`Document::midsurface_facing_unsaid`]) that joins three or
/// more sheets on one edge, with the first later feature that depends on which way they face.
fn joined_and_used<'a>(doc: &'a Document, model: &'a Model) -> impl Iterator<Item = (u64, u64)> + 'a {
    let older = doc.midsurface_facing_unsaid;
    let evaluated = doc.features.iter().take(if older { doc.marker.unwrap_or(usize::MAX) } else { 0 });
    evaluated.filter(|f| !f.suppressed && sews(&f.kind)).filter_map(|f| {
        let names: Vec<String> = joined_sheets(model, f.id).into_iter().map(|b| b.name).collect();
        if names.is_empty() {
            return None;
        }
        Some((f.id, first_dependent(doc, model, f.id, names)?))
    })
}

/// Whether an open of the design may have to say that its sheets' facing is not known
/// ([`not_compared`]): its rebuild is then not kept in its place, or the next open would not.
pub(super) fn may_be_told(doc: &Document, model: &Model) -> bool {
    joined_and_used(doc, model).next().is_some()
}

/// What an open says of the sheets it could not compare with the model `saved` with an older design,
/// `model` being its rebuild: each feature that joins three or more sheets on one edge, when a later
/// feature depends on the side they face and the saved model shows neither those sheets as that
/// feature left them nor, at the end, every one of them where it lies now. One it shows there is
/// compared as every other body is ([`facing_difference`]).
pub(super) fn not_compared(doc: &Document, model: &Model, saved: &SavedModel) -> Vec<String> {
    let used: Vec<(u64, u64)> = joined_and_used(doc, model).collect();
    if used.is_empty() {
        return Vec::new();
    }
    let ids: Vec<u64> = used.iter().map(|(id, _)| *id).collect();
    let (Ok(after), Ok(last)) = (saved.states_after(&ids), saved.final_state()) else { return Vec::new() };
    let name = |id: u64| doc.feature(id).map_or_else(|| format!("F{id}"), |f| f.name.clone());
    let mut said = Vec::new();
    for (id, dependent) in used {
        let sheets = joined_sheets(model, id);
        let shown = |among: Vec<&solidcraft_kernel::Body>| sheets.iter().all(|b| solidcraft_kernel::every_face_shown(&b.body, &among));
        if shown(last.bodies.iter().filter(|b| b.is_surface()).map(|b| &b.body).collect()) {
            continue;
        }
        let own = |b: &&ModelBody| b.is_surface() && sheets.iter().any(|now| now.name == b.name);
        let was: Vec<&solidcraft_kernel::Body> = after.get(&id).into_iter().flat_map(|s| &s.bodies).filter(own).map(|b| &b.body).collect();
        let may = if shown(was.clone()) {
            if sheets.iter().all(|now| was.iter().all(|was| solidcraft_kernel::faces_turned_over(was, &now.body).is_empty())) {
                continue;
            }
            "face"
        } else {
            "may face"
        };
        said.push(format!(
            "{}: its sheets {may} another way than when the design was saved, by an older version of SolidCraft, and {} goes by the side they face. Check that it, and every offset or thicken after it, is on the side you want",
            name(id),
            name(dependent)
        ));
    }
    said
}
