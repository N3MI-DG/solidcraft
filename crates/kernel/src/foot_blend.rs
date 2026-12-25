//! The foot blend as a body ([`foot_blend_body`]): a blend along one edge set by its two legs,
//! not a rolling ball, built as a solid of its own beside the body (`scx_weld::bead`). The body
//! is only read.

use scx_num::error::ErrorKind;
use scx_num::units::Length;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::scx::gaps::{Gap, unported};
use crate::{KernelError, Result, guard};

const WHAT: &str = "foot blend";

fn kernel_error(e: &scx_weld::BeadError) -> KernelError {
    match e.kind() {
        ErrorKind::Refused => KernelError::Invalid(format!("{WHAT}: {e}")),
        ErrorKind::Unsupported => KernelError::from(unported(Gap::ScxRefuses, format!("{WHAT}: {e}"))),
        ErrorKind::Cancelled => crate::watch::cancelled_error(WHAT),
        ErrorKind::Defect => KernelError::Internal(format!("{WHAT}: {e}")),
        _ => KernelError::Failed(format!("{WHAT}: {e}")),
    }
}

/// The foot blend along the edge of `body` nearest `edge`, as a closed solid of its own: on each
/// of the edge's two faces a foot at that face's leg from the edge (`legs`, the first on the
/// face of the edge's first fin), measured straight from it in the plane square to the edge;
/// between the feet the chord or, for a sagitta that is not zero, the arc that far off it at its
/// middle (positive: rising out of the corner); square ends. `body` is not changed.
///
/// # Errors
/// [`KernelError::Invalid`] for a mesh body, a pick that takes no edge, a leg that is not a
/// positive number, a sagitta that is no number, an edge not between two faces meeting in an
/// inside corner, or legs that do not build there; [`KernelError::Failed`] for a body scx cannot
/// take.
pub fn foot_blend_body(body: &Body, edge: Vec3, legs: [f64; 2], sagitta: f64) -> Result<Body> {
    if body.is_mesh() {
        return Err(KernelError::Invalid(format!("{WHAT}: a mesh body has no edges to blend")));
    }
    if !legs.iter().all(|l| l.is_finite() && *l > 0.0) || !sagitta.is_finite() {
        return Err(KernelError::Invalid(format!("{WHAT}: a leg that is not a positive number or a sagitta that is no number")));
    }
    let (picked, _) = crate::scx::ops::blend::picked_edges(body, &[edge])?;
    let [e] = picked.as_slice() else {
        return Err(KernelError::Invalid(format!("{WHAT}: the pick takes no edge")));
    };
    let id = body.edge_id(*e)?;
    let brep = body.scx()?;
    let joint = scx_weld::Joint { edge: id, legs: scx_weld::Legs::Distances(legs.map(Length::from_mm)), along: None, across: None };
    let crown = if sagitta > 0.0 {
        scx_weld::Crown::Convex(Length::from_mm(sagitta))
    } else if sagitta < 0.0 {
        scx_weld::Crown::Concave(Length::from_mm(-sagitta))
    } else {
        scx_weld::Crown::Flat
    };
    let run = scx_weld::BeadRun::whole();
    let made = guard(WHAT, || crate::scx::with_cx(|cx| scx_weld::bead(brep, joint, crown, &run, cx)).map_err(|e| kernel_error(&e)))?;
    crate::scx::warned::say_all("fillet", None, &made.done.report.warnings);
    Ok(Body::of_scx(crate::scx::ScxBody::hold(made.done.body)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wall on a plate as one body.
    fn ell() -> Body {
        let plate = crate::box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 10.0, 2.0)).unwrap();
        let wall = crate::box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 10.0, 12.0)).unwrap();
        crate::boolean(&plate, &wall, crate::BoolOp::Union).unwrap().unwrap()
    }

    /// Along the inside corner, 3 mm legs and no sagitta make the prism under the chord: half of
    /// 3 × 3 over the 10 mm corner, 45 mm³; the body is unchanged; a leg of zero is refused.
    #[test]
    fn a_chord_foot_blend_in_a_corner_is_the_prism_under_its_chord() {
        let body = ell();
        let before = crate::measure(&body).unwrap().volume;
        let bead = foot_blend_body(&body, Vec3::new(2.0, 5.0, 2.0), [3.0, 3.0], 0.0).unwrap();
        let v = crate::measure(&bead).unwrap().volume;
        assert!((v - 45.0).abs() < 1e-6, "{v}");
        assert_eq!(crate::measure(&body).unwrap().volume, before);
        assert!(matches!(foot_blend_body(&body, Vec3::new(2.0, 5.0, 2.0), [0.0, 3.0], 0.0), Err(KernelError::Invalid(_))));
    }
}
