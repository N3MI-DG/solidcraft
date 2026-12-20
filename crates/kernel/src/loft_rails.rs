//! Loft section curves (#201): sketch curves and path segments as exact NURBS curves
//! ([`path_seg_nurbs`], [`loft_curve`]), as scx's lofts take them. scx follows guide rails and
//! pairs the sections itself.

use solidcraft_geom::bspline::CurveN;
use solidcraft_geom::prelude::*;
use solidcraft_values::Vec3;

use crate::{KernelError, Result};

/// An scx line (over [`crate::freeform::INTERVAL`]) or NURBS curve as a homogeneous NURBS curve.
pub(crate) fn nurbs(c: &scx_curve::Curve) -> Result<CurveN<4>> {
    Ok(match c {
        scx_curve::Curve::Line(l) => {
            let (a, d) = (l.origin(), l.direction());
            let b = a + d;
            CurveN { degree: 1, knots: vec![0.0, 0.0, 1.0, 1.0], ctrl: vec![[a.x, a.y, a.z, 1.0], [b.x, b.y, b.z, 1.0]] }
        }
        scx_curve::Curve::Nurbs(n) => scx_nurbs_n(n),
        _ => return Err(KernelError::Invalid("a loft section curve that is not a line or a spline".into())),
    })
}

/// An scx NURBS curve as a homogeneous NURBS curve (the same degree, knots and curve).
pub(crate) fn scx_nurbs_n(n: &scx_nurbs::NurbsCurve<3>) -> CurveN<4> {
    let ctrl = match n.weights() {
        None => n.points().iter().map(|p| [p[0], p[1], p[2], 1.0]).collect(),
        Some(w) => n.points().iter().zip(w).map(|(p, w)| [p[0] * w, p[1] * w, p[2] * w, *w]).collect(),
    };
    CurveN { degree: n.degree(), knots: n.knots().to_vec(), ctrl }
}

/// A 3D path segment as an exact homogeneous NURBS curve on `[0, 1]`.
pub(crate) fn path_seg_nurbs(s: &crate::PathSeg) -> Result<CurveN<4>> {
    match *s {
        crate::PathSeg::Line { a, b } => {
            if !(a.is_finite() && b.is_finite() && a.dist(b) > 0.0) {
                return Err(KernelError::Invalid("a loft section line has no length or is not finite".into()));
            }
            Ok(CurveN { degree: 1, knots: vec![0.0, 0.0, 1.0, 1.0], ctrl: vec![[a.x, a.y, a.z, 1.0], [b.x, b.y, b.z, 1.0]] })
        }
        crate::PathSeg::Arc { a, center, axis, angle } => normalized(&arc_nurbs(a, center, axis, angle)?),
        crate::PathSeg::Curve { plane, seg } => nurbs(&crate::freeform::segment(&plane, &seg)?.0),
        crate::PathSeg::Helix { .. } => Err(crate::route::unported(
            crate::scx::gaps::Gap::Helper,
            "a helix as a loft section curve: a helix has no exact NURBS form, and scx has no exact helix curve (its helix maker fits a B-spline)",
        )),
        crate::PathSeg::Bezier(b) => {
            let degree = b.degree();
            let knots = std::iter::repeat_n(0.0, degree + 1).chain(std::iter::repeat_n(1.0, degree + 1)).collect();
            let ctrl: Vec<[f64; 4]> = b.ctrl().iter().map(|h| [h.x, h.y, h.z, h.w]).collect();
            if ctrl.len() != degree + 1 || ctrl.iter().any(|h| !h.iter().all(|v| v.is_finite()) || !(h[3] > 0.0)) {
                return Err(KernelError::Invalid("a loft section Bézier is not valid".into()));
            }
            Ok(CurveN { degree, knots, ctrl })
        }
    }
}

/// The arc from `a` turning `angle` (radians, right-handed about `axis`) about the axis through
/// `center`, as scx's exact circle's NURBS form.
fn arc_nurbs(a: Vec3, center: Vec3, axis: Vec3, angle: f64) -> Result<CurveN<4>> {
    use crate::loft_shape::{xp, xv};
    let bad = |m: &dyn std::fmt::Display| KernelError::Invalid(format!("a loft section arc: {m}"));
    let (axis, angle) = if angle < 0.0 { (axis * -1.0, -angle) } else { (axis, angle) };
    let k = axis.normalized().ok_or_else(|| bad(&"its axis has no direction"))?;
    let foot = center + k * (a - center).dot(k);
    let radius = (a - foot).len();
    if !(radius > 0.0 && radius.is_finite() && angle > 0.0 && angle.is_finite()) {
        return Err(bad(&"no radius or no turn"));
    }
    let frame = scx_num::frame::Frame::new(xp(foot), xv(k), xv(a - foot)).ok_or_else(|| bad(&"no frame"))?;
    let circle = scx_curve::Circle::new(frame, scx_num::units::Length::from_mm(radius), scx_num::frame::Sense::Forward).map_err(|e| bad(&e))?;
    let over = scx_num::extent1d::Extent1d::new(0.0, angle.min(std::f64::consts::TAU)).ok_or_else(|| bad(&"no turn"))?;
    let form = scx_curve::Curve::Circle(circle).nurbs_form(over).map_err(|e| bad(&e))?;
    Ok(scx_nurbs_n(&form.curve))
}

/// `c` on t in [0, 1] (its knots mapped affinely; the curve is unchanged).
fn normalized(c: &CurveN<4>) -> Result<CurveN<4>> {
    let (p, n) = (c.degree, c.ctrl.len());
    let bad = || KernelError::Invalid("a loft section curve".into());
    let (Some(&t0), Some(&t1)) = (c.knots.get(p), c.knots.get(n)) else { return Err(bad()) };
    if n <= p || c.knots.len() != n + p + 1 || !(t1 > t0) || !t0.is_finite() || !t1.is_finite() {
        return Err(bad());
    }
    let knots = c.knots.iter().map(|u| ((u - t0) / (t1 - t0)).clamp(0.0, 1.0)).collect();
    Ok(CurveN { degree: p, knots, ctrl: c.ctrl.clone() })
}

/// A section curve as scx's loft takes it (the same degree, knots and curve).
pub(crate) fn loft_curve(c: &CurveN<4>) -> Result<scx_nurbs::NurbsCurve<3>> {
    let bad = |e: &dyn std::fmt::Display| KernelError::Invalid(format!("a loft section curve: {e}"));
    let knots = scx_nurbs::KnotVector::new(c.degree, c.knots.clone()).map_err(|e| bad(&e))?;
    let rational = c.ctrl.iter().any(|h| h[3] != 1.0);
    let points = c.ctrl.iter().map(|h| [h[0] / h[3], h[1] / h[3], h[2] / h[3]]).collect();
    let weights = rational.then(|| c.ctrl.iter().map(|h| h[3]).collect());
    scx_nurbs::NurbsCurve::new(knots, points, weights).map_err(|e| bad(&e))
}
