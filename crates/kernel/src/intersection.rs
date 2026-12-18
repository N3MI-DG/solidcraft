//! Where two bodies meet, each whole or some faces of it: the edges of scx's intersection of the
//! two (`scx_boolean::intersect`, a wire body of the sections where their faces cross). An edge
//! that lies on an operand's edge is not new and is left out; with faces given, only the edges
//! that lie on those faces are kept.

use std::collections::BTreeSet;

use scx_brep::{Entity, FaceId, Origin};
use solidcraft_geom::Vec3Geom;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::{KernelError, Result};

/// One edge where two bodies meet.
#[derive(Clone, Debug, PartialEq)]
pub struct MeetingEdge {
    /// The edge's curve, exactly as scx made it.
    pub curve: scx_curve::Curve,
    /// Its interval on `curve`.
    pub interval: [f64; 2],
    /// Its points at the chord tolerance asked for, from its start to its end.
    pub points: Vec<Vec3>,
}

/// Most points one edge is sampled into.
const MAX_POINTS: usize = 1 << 14;

/// The faces `faces` (indices in `body`'s face order) by scx id, or `None` for every face.
fn face_ids(body: &Body, faces: Option<&[usize]>) -> Result<Option<BTreeSet<FaceId>>> {
    let Some(faces) = faces else { return Ok(None) };
    if faces.is_empty() {
        return Err(KernelError::Invalid("no face given".into()));
    }
    let mut out = BTreeSet::new();
    for &f in faces {
        out.insert(body.face_id(f).map_err(|_| KernelError::Invalid(format!("the body has no face {f}")))?);
    }
    Ok(Some(out))
}

/// The points of `curve` over `[t0, t1]`, each chord within `chord` of the curve at its middle.
fn sampled(curve: &scx_curve::Curve, [t0, t1]: [f64; 2], chord: f64) -> Vec<Vec3> {
    let at = |t: f64| {
        let p = curve.point(t);
        Vec3::new(p.x, p.y, p.z)
    };
    let mut out = vec![at(t0)];
    // Spans still to split, last first.
    let first = 8;
    let mut stack: Vec<(f64, f64)> =
        (0..first).rev().map(|k| (t0 + (t1 - t0) * k as f64 / first as f64, t0 + (t1 - t0) * (k + 1) as f64 / first as f64)).collect();
    while let Some((a, b)) = stack.pop() {
        let (pa, pb) = (at(a), at(b));
        let m = 0.5 * (a + b);
        let pm = at(m);
        let off = (pm - (pa + pb) * 0.5).len();
        if off > chord && out.len() + stack.len() < MAX_POINTS && b - a > (t1 - t0).abs() * 1e-9 {
            stack.push((m, b));
            stack.push((a, m));
        } else {
            out.push(pb);
        }
    }
    out
}

/// Where `a` (or its faces `a_face`) meets `b` (or its faces `b_face`): every edge scx's
/// intersection of the two makes, its points at `chord` mm. Empty where they do not meet.
pub fn meeting_edges(a: &Body, a_face: Option<&[usize]>, b: &Body, b_face: Option<&[usize]>, chord: f64) -> Result<Vec<MeetingEdge>> {
    a.require_brep("an intersection curve")?;
    b.require_brep("an intersection curve")?;
    if !(chord.is_finite() && chord > 0.0) {
        return Err(KernelError::Invalid("the chord tolerance must be a positive number".into()));
    }
    let (fa, fb) = (face_ids(a, a_face)?, face_ids(b, b_face)?);
    let (sa, sb) = (a.scx()?, b.scx()?);
    let done = crate::scx::with_cx(|cx| {
        let (sa, sb) =
            crate::scx::squeezed_operands(sa, sb, cx).map_err(|e| KernelError::Failed(format!("intersection: squeezing the operands: {e}")))?;
        scx_boolean::intersect(&sa, &sb, cx).map_err(|e| crate::scx::ops::boolean::boolean_error("intersection", &e))
    })?;
    let on = |set: &Option<BTreeSet<FaceId>>, operand: usize, origins: &[Origin]| -> bool {
        let Some(set) = set else { return true };
        origins.iter().any(|o| match *o {
            Origin::Operand(op, Entity::Face(f)) => op.index() == operand && set.contains(&f),
            Origin::Face(f) => operand == 0 && set.contains(&f),
            _ => false,
        })
    };
    let mut out = Vec::new();
    for e in done.body.edges() {
        let origins: Vec<Origin> = done.changes.edges.origins(e.id()).map(|o| o.iter().copied().collect()).unwrap_or_default();
        // An operand's own edge lying on the other body is not where they meet anew.
        if origins.iter().any(|o| matches!(o, Origin::Edge(_) | Origin::Operand(_, Entity::Edge(_)))) {
            continue;
        }
        if !on(&fa, 0, &origins) || !on(&fb, 1, &origins) {
            continue;
        }
        let scx_brep::EdgeShape::Curve { curve, interval } = e.shape() else { continue };
        let iv = [interval.min(), interval.max()];
        let points = sampled(curve, iv, chord);
        out.push(MeetingEdge { curve: curve.clone(), interval: iv, points });
    }
    Ok(out)
}
