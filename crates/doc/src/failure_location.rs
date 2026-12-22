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
    for entity in [&mut location.edge, &mut location.face].into_iter().flatten() {
        if entity.body.is_none()
            && let Some(solid) = entity.solid
        {
            entity.body = before.bodies.iter().find(|b| b.body.solid_id() == solid).map(|b| b.name.clone());
        }
    }
    Some(Arc::new(location))
}

/// Where the feature's warning is: the first place said with it on this thread
/// ([`kernel::warning_at`]), taken, with every unused corner pick the places name (decision 93),
/// in list order, each once.
pub(crate) fn of_warning() -> Option<Arc<FailureLocation>> {
    let places = kernel::take_warning_places();
    let mut unused: Vec<usize> = places.iter().flat_map(|p| p.unused_corner_picks.iter().copied()).collect();
    unused.sort_unstable();
    unused.dedup();
    let first = places.into_iter().next()?;
    Some(Arc::new(FailureLocation { unused_corner_picks: unused, ..first }))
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
        Some(at) if pick.at.edge.is_some() => {
            Placed { at: FailureLocation { edge: pick.at.edge.clone(), ..at.at }.or(pick.at), body: pick.body.or(at.body) }
        }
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
/// ([`FeatureResult::location`]) moved by the placement of the body
/// it names in `st` (the model's own state), else of the feature's component. `None` when it
/// names no place, or the feature is not in `doc`.
pub fn in_world(doc: &Document, st: &ModelState, r: &FeatureResult) -> Option<FailureLocation> {
    let location = r.location.as_deref().cloned()?;
    let feature = doc.feature(r.id)?;
    let body = location.edge.iter().chain(&location.face).find_map(|e| e.body.as_deref()).and_then(|n| st.body(n));
    let frame = match body {
        Some(b) => doc.body_frame_at(b, &[]).ok()?,
        None => doc.component_transform(feature.component),
    };
    Some(location.mapped(|[x, y, z]| {
        let p = crate::apply_point(&frame, Vec3::new(x, y, z));
        [p.x, p.y, p.z]
    }))
}

#[cfg(test)]
#[path = "failure_location_tests.rs"]
mod tests;
