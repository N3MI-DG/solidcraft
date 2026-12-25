//! A dome on a planar face of a body (#19532): the face raised along its outward normal into a
//! cap, by `scx_local::dome`; its refusals become the kernel's own error.

use scx_num::units::Length;

use crate::body::Body;
use crate::scx::{made, with_cx};
use crate::{DomeShape, KernelError, Result};

/// The dome of `height` on face `face` of `b` (a face index of the body): `shape` is the cap's
/// way and meridian, and `reverse` turns that way round (inward is refused until scx builds it).
///
/// # Errors
/// [`KernelError::Dome`] for a face or height the dome cannot take; [`KernelError::Failed`] when
/// the kernel cannot take the body or the result does not close.
pub fn dome(b: &Body, face: usize, height: f64, shape: DomeShape, reverse: bool) -> Result<Body> {
    b.require_brep("dome")?;
    let id = b.face_id(face)?;
    let how = match (shape, reverse) {
        (DomeShape::Outward(p), true) => DomeShape::Inward(p),
        (DomeShape::Inward(p), true) => DomeShape::Outward(p),
        (shape, false) => shape,
    };
    let done = with_cx(|cx| {
        scx_local::dome(b.scx()?, id, Length::from_mm(height), how, cx).map_err(|e| match e {
            scx_local::LocalError::Refused(scx_local::LocalRefusal::Dome(refusal)) => KernelError::Dome(refusal),
            e => KernelError::Failed(format!("dome: {e}")),
        })
    })?;
    crate::scx::warned::say_all("dome", Some(b), &done.report.warnings);
    let domed = Body::held(made(done.body, &done.changes, &[b.scx_held()?])?);
    // Every face kept keeps its construction source; the dome, reshaped, is no longer what
    // its face's source describes (a plane), so it has none.
    let sources = domed.history().map(|h| {
        let carried = crate::history::BodyHistory::face_sources(h, &[b]);
        let kept = h.faces.iter().map(|f| f.change == crate::history::Change::Kept);
        std::sync::Arc::new(carried.into_iter().zip(kept).map(|(s, k)| s.filter(|_| k)).collect())
    });
    Ok(domed.with_face_sources(sources))
}
