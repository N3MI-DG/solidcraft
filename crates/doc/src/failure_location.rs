//! Where a feature failed (decision 86, #34569): the kernel's place of the failure
//! ([`kernel::failure::location`]) kept with the feature's result, the places the evaluation
//! itself knows (a pick a blend failed on, a saved pick whose reference is lost), and the result's
//! place in the world, after its part's placement.

use std::sync::Arc;

use crate::kernel;
use kernel::FailureLocation;
use kernel::failure::location::{Placed, Site};
use solidcraft_values::Vec3;

use crate::{DocError, Document, FeatureResult, ModelState};

/// Where `error`, a feature's failure, is: the place the error value carries
/// ([`DocError::location`]), never read from its words. The edge and face it names are given the
/// name of their body where `before` (the model the feature started from) holds it.
pub(crate) fn of_error(error: &DocError, before: &ModelState) -> Option<Arc<FailureLocation>> {
    let mut location = error.location().filter(|l| !l.is_empty())?;
    name_bodies(&mut location, &[before]);
    Some(Arc::new(location))
}

/// Gives the edge and face `location` names the name of their body, where one of `states`
/// (looked in in order) holds that very body (the solid they were sampled from): by identity,
/// never by place.
fn name_bodies(location: &mut FailureLocation, states: &[&ModelState]) {
    for entity in [&mut location.edge, &mut location.face].into_iter().flatten() {
        if entity.body.is_none()
            && let Some(solid) = entity.solid
        {
            entity.body = states.iter().find_map(|st| st.bodies.iter().find(|b| b.body.solid_id() == solid)).map(|b| b.name.clone());
        }
    }
}

/// Where the feature's warning is: every place said with it on this thread
/// ([`kernel::warning_at`]), taken: the first, with the others as its
/// [`FailureLocation::more`] (in the order said), and every unused corner pick the places name
/// (decision 93), in list order, each once. The edges and faces they name are given the name of
/// their body, where `after` (the model the feature made) or else `before` (the one it started
/// from) holds that very body.
pub(crate) fn of_warning(before: &ModelState, after: &ModelState) -> Option<Arc<FailureLocation>> {
    let places = kernel::take_warning_places();
    let mut unused: Vec<usize> = places.iter().flat_map(|p| p.unused_corner_picks.iter().copied()).collect();
    unused.sort_unstable();
    unused.dedup();
    let mut places = places.into_iter().map(|mut p| {
        name_bodies(&mut p, &[after, before]);
        p
    });
    let first = places.next()?;
    let more = places.map(|p| FailureLocation { unused_corner_picks: Vec::new(), more: Vec::new(), ..p }).collect();
    Some(Arc::new(FailureLocation { unused_corner_picks: unused, more, ..first }))
}

/// The place of a pick a failure names: `point` (else the pick `at`), and the edge of `body`
/// nearest `at`, where one passes within the body's pick tolerance (a twentieth of its size).
pub(crate) fn pick_site(at: Vec3, point: Option<Vec3>, body: Option<&kernel::Body>) -> Site {
    let edge = body.and_then(|b| b.nearest_edge(at, pick_tolerance(b)).ok().flatten().filter(|(_, d)| *d <= pick_tolerance(b)).map(|(i, _)| i));
    Site { point: point.or(Some(at)), edge, body: edge.and(body).cloned(), ..Site::default() }
}

/// `e` with the place of the pick it failed on: the picked edge before any the kernel named
/// (on the same body), and the kernel's point before the pick's.
pub(crate) fn with_pick(e: kernel::KernelError, pick: Placed) -> kernel::KernelError {
    let (e, at) = e.into_parts();
    let at = match at {
        Some(at) if pick.at.edge.is_some() => Placed {
            at: FailureLocation { edge: pick.at.edge.clone(), ..at.at }.or(pick.at),
            body: pick.body.or(at.body),
            cause: at.cause.or(pick.cause),
        },
        Some(at) => at.or(pick),
        None => pick,
    };
    e.at(at)
}

/// How far a pick may be from what it picked on `body`: as the blends find their edges.
fn pick_tolerance(body: &kernel::Body) -> f64 {
    body.size() * 0.05 + 1e-3
}

/// [`DocError::reselect`] of the reference `name` picked at `at` (on `body`, where it is known):
/// the saved pick point, and the edge of `body` there where one is, are kept as its place.
pub(crate) fn reselect_at(name: &str, at: Vec3, body: Option<&kernel::Body>) -> DocError {
    DocError::reselect(name).at(pick_site(at, None, body))
}

/// Where the result `r` failed, or where its warning is, in the world: its location
/// ([`FeatureResult::location`]), each of its places moved by the placement of the body it names
/// in `st` (the model's own state), else of the feature's component. `None` when it names no
/// place, or the feature is not in `doc`.
pub fn in_world(doc: &Document, st: &ModelState, r: &FeatureResult) -> Option<FailureLocation> {
    let location = r.location.as_deref()?;
    let feature = doc.feature(r.id)?;
    let placed = |place: &FailureLocation| -> Option<FailureLocation> {
        let body = place.edge.iter().chain(&place.face).find_map(|e| e.body.as_deref()).and_then(|n| st.body(n));
        let frame = match body {
            Some(b) => doc.body_frame_at(b, &[]).ok()?,
            None => doc.component_transform(feature.component),
        };
        Some(FailureLocation { more: Vec::new(), ..place.clone() }.mapped(|[x, y, z]| {
            let p = crate::apply_point(&frame, Vec3::new(x, y, z));
            [p.x, p.y, p.z]
        }))
    };
    let first = placed(location)?;
    // A place whose body has no frame now is left out; the others are shown.
    let more = location.more.iter().filter_map(placed).collect();
    Some(FailureLocation { more, ..first })
}

/// The face a place of the result `r` names ([`FailureLocation::face`], one of
/// [`FailureLocation::places`]), as it is shown in `shown` (the model's own state): the body's
/// name and the face's index there, for the view to tint. The same body, when `shown` holds the
/// very body the face was sampled from; else the face of the body of the same name in `shown`
/// that has the same name (exact, by history: [`crate::naming::face_name_exact`]) as the face on
/// the body it was sampled from, in the state before or after the feature (a warning on the
/// body the feature changed, or one a later feature changed). `None` when neither holds (the
/// face is gone, or its name was worked out from geometry): the view then draws its outline
/// alone, never a face guessed by place.
///
/// A place with no body identity (read back from a saved model, or a failure the kernel named
/// a body for) is taken as named, as a failure's always was.
pub fn face_shown(model: &crate::Model, shown: &ModelState, r: &FeatureResult, place: &FailureLocation) -> Option<(String, usize)> {
    let face = place.face.as_ref()?;
    let (name, index) = (face.body.as_deref()?, face.index?);
    let body = shown.body(name)?;
    let Some(solid) = face.solid else { return (index < body.body.face_count()).then(|| (name.to_owned(), index)) };
    if body.body.solid_id() == solid {
        return Some((name.to_owned(), index));
    }
    let k = model.results.iter().position(|x| x.id == r.id)?;
    let after = &model.results[k].state;
    let before = k.checked_sub(1).map(|j| &model.results[j].state);
    let source = std::iter::once(after).chain(before).find_map(|st| st.bodies.iter().find(|b| b.body.solid_id() == solid))?;
    if !crate::naming::face_name_exact(source, index) {
        return None;
    }
    let wanted = crate::naming::face_names(source).get(index)?.clone();
    let names = crate::naming::face_names(body);
    let mut same = names.iter().enumerate().filter(|(_, n)| **n == wanted).map(|(i, _)| i);
    let j = same.next().filter(|_| same.next().is_none())?;
    crate::naming::face_name_exact(body, j).then(|| (name.to_owned(), j))
}

#[cfg(test)]
#[path = "failure_location_tests.rs"]
mod tests;
