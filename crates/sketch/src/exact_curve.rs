//! The exact curve of a 3D sketch wire's piece ([`crate::WireCurve`]) as a design saves it: the
//! plain form a saved design has always held (`kind`-tagged, millimetres, unbounded curves), and
//! its conversions to and from scx's curves, which have no serde.

use std::sync::Arc;

use scx_curve::Curve;
use scx_num::frame::{Frame, Sense};
use scx_num::units::Length;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use scx_nurbs::{KnotVector, NurbsCurve};
use serde::{Deserialize, Serialize};

/// A right-handed orthonormal frame; z = `x_axis` × `y_axis`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExactFrame {
    pub origin: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
}

/// An unbounded curve in space, each with its parameter `t`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ExactCurve {
    /// `start + t * (end - start)`.
    Line { start: [f64; 3], end: [f64; 3] },
    /// `origin + radius * (cos t * x + sin t * y)`.
    Circle { frame: ExactFrame, radius: f64 },
    /// `origin + radii[0] cos t * x + radii[1] sin t * y`.
    Ellipse { frame: ExactFrame, radii: [f64; 2] },
    /// Straight segments; segment i spans t in [i, i + 1].
    Polyline { points: Vec<[f64; 3]> },
    /// A B-spline on its full knot vector.
    Spline { knots: Vec<f64>, points: Vec<[f64; 3]> },
    /// A NURBS curve: homogeneous `[x*w, y*w, z*w, w]` coefficients.
    RationalSpline { knots: Vec<f64>, homogeneous: Vec<[f64; 4]> },
    /// The intersection of two surfaces traced from `leader`, as older designs saved it. Its
    /// surfaces are kept as saved, unread: scx has no procedural intersection curve, so this
    /// piece has no scx form ([`ExactCurve::to_scx`] gives `None`).
    SurfaceIntersection { surfaces: [Box<serde_json::Value>; 2], leader: Box<ExactCurve>, tolerance: f64 },
}

fn p3(p: [f64; 3]) -> Point3 {
    Point3::new(p[0], p[1], p[2])
}

fn v3(p: [f64; 3]) -> XVec3 {
    XVec3::new(p[0], p[1], p[2])
}

fn arr(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn varr(v: XVec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// The scx frame of `f` and whether it is valid (finite, axes not parallel).
fn scx_frame(f: &ExactFrame) -> Option<Frame> {
    let (x, y) = (v3(f.x_axis), v3(f.y_axis));
    Frame::new(p3(f.origin), x.cross(y), x)
}

/// `f` with its y axis turned over when `sense` runs it backwards: the frame in which the
/// curve runs forward at the same parameter.
fn plain_frame(f: &Frame, sense: Sense) -> ExactFrame {
    let y = f.y().as_vec();
    let y = if sense == Sense::Reversed { y * -1.0 } else { y };
    ExactFrame { origin: arr(f.origin()), x_axis: varr(f.x().as_vec()), y_axis: varr(y) }
}

impl ExactCurve {
    /// The plain form of scx's `curve`, at the same parameter. `None` for a kind this form has
    /// no place for (a parabola or hyperbola) and for a NURBS curve whose weights are not
    /// positive.
    #[must_use]
    pub fn of_scx(curve: &Curve) -> Option<ExactCurve> {
        Some(match curve {
            Curve::Line(l) => ExactCurve::Line { start: arr(l.origin()), end: arr(l.origin() + l.direction()) },
            Curve::Circle(c) => ExactCurve::Circle { frame: plain_frame(c.frame(), c.sense()), radius: c.radius().mm() },
            Curve::Ellipse(e) => ExactCurve::Ellipse { frame: plain_frame(e.frame(), e.sense()), radii: [e.semi_x().mm(), e.semi_y().mm()] },
            Curve::Nurbs(n) => {
                let knots = n.knots().to_vec();
                match (n.weights(), n.weighted_points()) {
                    (Some(w), Some(h)) => {
                        ExactCurve::RationalSpline { knots, homogeneous: h.iter().zip(w).map(|(p, w)| [p[0], p[1], p[2], *w]).collect() }
                    }
                    _ => ExactCurve::Spline { knots, points: n.points().to_vec() },
                }
            }
            _ => return None,
        })
    }

    /// scx's curve of this one, at the same parameter. `None` for an intersection curve (no scx
    /// form) and for numbers that make no curve (a frame with parallel axes, a radius not above
    /// zero, knots that do not fit the points).
    #[must_use]
    pub fn to_scx(&self) -> Option<Curve> {
        let nurbs = |knots: &[f64], points: Vec<[f64; 3]>, weights: Option<Vec<f64>>| -> Option<Curve> {
            let degree = knots.len().checked_sub(points.len() + 1)?;
            let knots = KnotVector::new(degree, knots.to_vec()).ok()?;
            NurbsCurve::new(knots, points, weights).ok().map(|c| Curve::Nurbs(Arc::new(c)))
        };
        match self {
            ExactCurve::Line { start, end } => scx_curve::Line::through(p3(*start), p3(*end)).ok().map(Curve::Line),
            ExactCurve::Circle { frame, radius } => {
                scx_curve::Circle::new(scx_frame(frame)?, Length::from_mm(*radius), Sense::Forward).ok().map(Curve::Circle)
            }
            ExactCurve::Ellipse { frame, radii } => {
                scx_curve::Ellipse::new(scx_frame(frame)?, Length::from_mm(radii[0]), Length::from_mm(radii[1]), Sense::Forward)
                    .ok()
                    .map(Curve::Ellipse)
            }
            ExactCurve::Polyline { points } => {
                // Degree one on the knots 0, 0, 1, …, n - 1, n - 1: segment i spans [i, i + 1].
                let n = points.len().checked_sub(1)?;
                let mut knots = vec![0.0];
                knots.extend((0..=n).map(|i| i as f64));
                knots.push(n as f64);
                nurbs(&knots, points.clone(), None)
            }
            ExactCurve::Spline { knots, points } => nurbs(knots, points.clone(), None),
            ExactCurve::RationalSpline { knots, homogeneous } => {
                let degree = knots.len().checked_sub(homogeneous.len() + 1)?;
                let kv = KnotVector::new(degree, knots.clone()).ok()?;
                let weighted = homogeneous.iter().map(|h| [h[0], h[1], h[2]]).collect();
                let weights = homogeneous.iter().map(|h| h[3]).collect();
                NurbsCurve::from_homogeneous(kv, weighted, weights).ok().map(|c| Curve::Nurbs(Arc::new(c)))
            }
            ExactCurve::SurfaceIntersection { .. } => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pieces as designs saved them, each kind: they read, and write back to the same JSON.
    #[test]
    #[allow(clippy::approx_constant)] // a saved file's numbers, as written: cos 45° to 8 places
    fn saved_pieces_read_and_write_unchanged() {
        let saved = serde_json::json!([
            {"curve": {"kind": "line", "start": [0.0, 0.0, 0.0], "end": [10.0, 0.0, 0.0]}, "interval": [0.0, 1.0]},
            {"curve": {"kind": "circle", "frame": {"origin": [1.0, 2.0, 3.0], "x_axis": [1.0, 0.0, 0.0], "y_axis": [0.0, 1.0, 0.0]}, "radius": 5.0}, "interval": [0.0, 1.5]},
            {"curve": {"kind": "ellipse", "frame": {"origin": [0.0, 0.0, 0.0], "x_axis": [0.0, 1.0, 0.0], "y_axis": [0.0, 0.0, 1.0]}, "radii": [4.0, 2.0]}, "interval": [0.0, 3.0]},
            {"curve": {"kind": "polyline", "points": [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]]}, "interval": [0.0, 2.0]},
            {"curve": {"kind": "spline", "knots": [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], "points": [[0.0, 0.0, 0.0], [1.0, 2.0, 0.0], [3.0, 2.0, 0.0], [4.0, 0.0, 0.0]]}, "interval": [0.0, 1.0]},
            {"curve": {"kind": "rational_spline", "knots": [0.0, 0.0, 0.0, 1.0, 1.0, 1.0], "homogeneous": [[1.0, 0.0, 0.0, 1.0], [0.70710678, 0.70710678, 0.0, 0.70710678], [0.0, 1.0, 0.0, 1.0]]}, "interval": [0.0, 1.0]},
            {"curve": {"kind": "surface_intersection", "surfaces": [
                {"kind": "plane", "origin": [0.0, 0.0, 0.0], "u_axis": [1.0, 0.0, 0.0], "v_axis": [0.0, 1.0, 0.0]},
                {"kind": "cylinder", "frame": {"origin": [0.0, 0.0, 0.0], "x_axis": [1.0, 0.0, 0.0], "y_axis": [0.0, 0.0, 1.0]}, "radius": 2.0}
            ], "leader": {"kind": "polyline", "points": [[2.0, 0.0, 0.0], [-2.0, 0.0, 0.0]]}, "tolerance": 1e-6}, "interval": [0.0, 1.0]}
        ]);
        let pieces: Vec<crate::WireCurve> = serde_json::from_value(saved.clone()).unwrap();
        assert_eq!(serde_json::to_value(&pieces).unwrap(), saved);
        // Every kind but the intersection has an scx form.
        assert_eq!(pieces.iter().filter(|p| p.curve.to_scx().is_some()).count(), 6);
    }

    /// A field the form does not have is refused, as it was.
    #[test]
    fn an_unknown_field_is_refused() {
        let bad = serde_json::json!({"kind": "line", "start": [0.0, 0.0, 0.0], "end": [1.0, 0.0, 0.0], "extra": 1});
        assert!(serde_json::from_value::<ExactCurve>(bad).is_err());
    }

    /// Each kind goes to scx and back at the same parameter.
    #[test]
    fn scx_round_trip_keeps_the_points() {
        let frame = ExactFrame { origin: [1.0, 2.0, 3.0], x_axis: [0.0, 1.0, 0.0], y_axis: [0.0, 0.0, 1.0] };
        let curves = [
            ExactCurve::Line { start: [0.0, 0.0, 0.0], end: [3.0, 4.0, 0.0] },
            ExactCurve::Circle { frame: frame.clone(), radius: 2.0 },
            ExactCurve::Ellipse { frame, radii: [3.0, 1.0] },
            ExactCurve::Spline { knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], points: vec![[0.0, 0.0, 0.0], [1.0, 1.0, 0.0], [2.0, 0.0, 1.0]] },
        ];
        for c in curves {
            let scx = c.to_scx().unwrap();
            let back = ExactCurve::of_scx(&scx).unwrap();
            let again = back.to_scx().unwrap();
            for t in [0.0, 0.25, 0.5, 1.0] {
                let (a, b) = (scx.point(t), again.point(t));
                assert!((a - b).length() < 1e-12, "{c:?} at {t}");
            }
        }
        // The line's parameter is 0 at its start and 1 at its end.
        let line = ExactCurve::Line { start: [0.0, 0.0, 0.0], end: [3.0, 4.0, 0.0] }.to_scx().unwrap();
        assert!((line.point(1.0) - Point3::new(3.0, 4.0, 0.0)).length() < 1e-12);
        // A circle's parameter is the angle from x towards y.
        let circle = ExactCurve::Circle { frame: ExactFrame { origin: [0.0; 3], x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] }, radius: 2.0 }
            .to_scx()
            .unwrap();
        assert!((circle.point(std::f64::consts::FRAC_PI_2) - Point3::new(0.0, 2.0, 0.0)).length() < 1e-12);
    }

    /// A polyline is the degree-one spline with segment i on [i, i + 1].
    #[test]
    fn a_polyline_keeps_its_parameter() {
        let c = ExactCurve::Polyline { points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 2.0, 0.0]] }.to_scx().unwrap();
        assert!((c.point(1.5) - Point3::new(1.0, 1.0, 0.0)).length() < 1e-12);
    }
}
