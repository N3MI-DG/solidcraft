//! The axes of a body's round features that a view sees from the side, for its automatic centre
//! lines (#27227). A round feature is the body's cylinder and cone faces on one axis line (a stepped
//! shaft, a counterbored hole, a chamfered pin) that together go more than half a turn round it, so
//! a fillet's quarter round, a bend or a slot's end has none. Read from the body's exact surfaces
//! and its edges' own curves ([`RoundBody`], which the caller answers from the kernel), so no mesh
//! decides it. The caller names the rims and draws.

use solidcraft_math::det::DetMath;
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

use solidcraft_math::prelude::*;
use solidcraft_values::Vec3;

/// The most faces a body may have to be scanned (hole stacks' bound).
pub const MAX_FACES: usize = 20_000;
/// The most cylinder and cone faces a body may have: grouping them costs faces x axes.
pub const MAX_ROUND_FACES: usize = 4096;
/// The most curve points read from one body.
const MAX_POINTS: usize = 1_000_000;
/// A view sees an axis from the side when the cosine between them is at most this (the drawing
/// dimensions' "edge-on").
pub const EDGE_ON: f64 = 1e-6;
/// Two axes are parallel past this cosine (the dimensions' "same way").
const SAME_WAY: f64 = 1.0 - 1e-9;
/// How far past half a turn the faces must go: a slot's end is exactly half a turn.
const OVER_HALF: f64 = 1e-6;

/// One round feature's axis.
#[derive(Clone, Debug, PartialEq)]
pub struct RoundAxis {
    /// The axis from the faces' lowest reach along it to their highest, in the body's frame.
    pub ends: [Vec3; 2],
    /// The body's faces on the axis, ascending.
    pub faces: Vec<usize>,
    /// Their edges that are circles round the axis, ascending: the rims a side view sees edge-on.
    pub rims: Vec<usize>,
}

/// A body the scan refuses, in its words.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("automatic centre lines: {0}")]
pub struct Refused(pub &'static str);

/// What the scan reads of one edge's curve.
#[derive(Clone, Debug, PartialEq)]
pub enum RimCurve {
    /// A circle (`circle`) or an ellipse at `centre` with the semi-axis vectors `semi` (the
    /// curve is `centre + semi[0] cos t + semi[1] sin t`), and points on the edge strictly inside
    /// its arc, so the angle it covers round an axis is known.
    Conic { centre: Vec3, semi: [Vec3; 2], circle: bool, inside: Vec<Vec3> },
    /// A curve held within the hull of `points` (a spline's control points), its points within
    /// `pad` of that hull.
    Hull { points: Vec<Vec3>, pad: f64 },
    /// A straight edge: its ends are its vertices.
    Line,
}

/// One edge as the scan reads it: its vertices' points and its curve.
#[derive(Clone, Debug, PartialEq)]
pub struct RoundEdge {
    pub ends: Vec<Vec3>,
    pub curve: RimCurve,
}

/// The body the scan reads, by face and edge index (the kernel's order, which is the display
/// mesh's).
pub trait RoundBody {
    /// How many faces the body has.
    fn face_count(&self) -> usize;
    /// The body's tolerance (mm); a value that is not positive and finite reads as none.
    fn tolerance(&self) -> f64;
    /// A cylinder or cone face's axis: a point on it and its direction. `None` for a face of
    /// another kind, or one whose surface is not finite.
    fn round_axis(&self, face: usize) -> Option<(Vec3, Vec3)>;
    /// The edges the face's loops use, each with how many times they use it (a seam twice).
    fn edge_uses(&self, face: usize) -> Vec<(usize, usize)>;
    /// An edge, `None` past the body's edges.
    fn edge(&self, edge: usize) -> Option<RoundEdge>;
}

/// The round features of `body` whose axes a view looking along `view_normal` sees from the
/// side, in the order of their first faces. A face whose surface or curves are not finite is left
/// out; the bounds above are refused.
///
/// The ends are exact where the faces end on circles square to the axis or on straight sides, and
/// a bound (the control points' hull) where they end on a spline.
pub fn side_on_axes(body: &impl RoundBody, view_normal: Vec3) -> Result<Vec<RoundAxis>, Refused> {
    if body.face_count() > MAX_FACES {
        return Err(Refused("a body of more than 20000 faces"));
    }
    let normal = view_normal.normalized().filter(|n| n.is_finite()).ok_or(Refused("the view's direction is zero or not finite"))?;
    let tolerance = body.tolerance();
    let tol = if tolerance.is_finite() && tolerance > 0.0 { tolerance.clamp(1e-9, 1e-3) * 10.0 } else { 1e-5 };
    let mut rounds = 0;
    // Each axis line: a point on it, its unit direction, and its faces in face order.
    let mut groups: Vec<(Vec3, Vec3, Vec<usize>)> = Vec::new();
    for face in 0..body.face_count() {
        let Some((point, axis)) = body.round_axis(face).and_then(|(p, a)| axis_of(p, a)) else { continue };
        rounds += 1;
        if rounds > MAX_ROUND_FACES {
            return Err(Refused("a body of more than 4096 cylinder and cone faces"));
        }
        match groups.iter_mut().find(|(p, a, _)| a.dot(axis).abs() > SAME_WAY && off_line(point, *p, *a) <= tol) {
            Some((_, _, faces)) => faces.push(face),
            None => groups.push((point, axis, vec![face])),
        }
    }
    let mut budget = MAX_POINTS;
    let mut out = Vec::new();
    for (point, axis, faces) in groups {
        if axis.dot(normal).abs() <= EDGE_ON
            && let Some(found) = reach(body, point, axis, faces, tol, &mut budget)?
        {
            out.push(found);
        }
    }
    Ok(out)
}

/// An axis: its point and its direction made unit, when both are finite.
fn axis_of(point: Vec3, direction: Vec3) -> Option<(Vec3, Vec3)> {
    let axis = direction.normalized()?;
    (point.is_finite() && axis.is_finite()).then_some((point, axis))
}

/// How far `p` lies from the line through `q` along the unit `axis`.
fn off_line(p: Vec3, q: Vec3, axis: Vec3) -> f64 {
    let d = p - q;
    (d - axis * d.dot(axis)).len()
}

/// The round feature `faces` make on the axis through `point` along `axis`: none when together
/// they go no more than half a turn round it, or reach no length along it.
fn reach(body: &impl RoundBody, point: Vec3, axis: Vec3, faces: Vec<usize>, tol: f64, budget: &mut usize) -> Result<Option<RoundAxis>, Refused> {
    let Some(x) = axis.any_perp().normalized() else { return Ok(None) };
    let y = axis.cross(x);
    let mut seen = Seen { point, axis, x, y, tol, span: (f64::INFINITY, f64::NEG_INFINITY), angles: Vec::new(), budget };
    let mut whole = false;
    let mut rims = Vec::new();
    for &face in &faces {
        let uses = body.edge_uses(face);
        // A seam, used twice by the face's loops, closes it round the axis.
        whole |= uses.iter().any(|(_, n)| *n >= 2);
        let uses: BTreeMap<usize, usize> = uses.into_iter().collect();
        for &e in uses.keys() {
            let Some(edge) = body.edge(e) else { continue };
            for p in edge.ends.iter().filter(|p| p.is_finite()) {
                seen.at(*p, true)?;
            }
            match &edge.curve {
                RimCurve::Conic { centre, semi, circle, inside } => {
                    seen.conic(*centre, *semi);
                    if *circle
                        && axis_of(*centre, semi[0].cross(semi[1])).is_some_and(|(_, n)| n.dot(axis).abs() > SAME_WAY)
                        && off_line(*centre, point, axis) <= tol
                    {
                        rims.push(e);
                    }
                    for p in inside.iter().filter(|p| p.is_finite()) {
                        seen.at(*p, false)?;
                    }
                }
                RimCurve::Hull { points, pad } => {
                    for p in points.iter().filter(|p| p.is_finite()) {
                        seen.at(*p, true)?;
                    }
                    if pad.is_finite() && *pad >= 0.0 {
                        seen.span = (seen.span.0 - pad, seen.span.1 + pad);
                    }
                }
                RimCurve::Line => {}
            }
        }
    }
    if !whole && !past_half_turn(&mut seen.angles) {
        return Ok(None);
    }
    let (low, high) = seen.span;
    if !(low.is_finite() && high.is_finite() && high - low > tol) {
        return Ok(None);
    }
    rims.sort_unstable();
    rims.dedup();
    Ok(Some(RoundAxis { ends: [point + axis * low, point + axis * high], faces, rims }))
}

/// What the boundary of one axis's faces shows: how far along the axis it reaches, and the angles
/// round it of its points off the axis.
struct Seen<'a> {
    point: Vec3,
    axis: Vec3,
    x: Vec3,
    y: Vec3,
    tol: f64,
    span: (f64, f64),
    angles: Vec<f64>,
    budget: &'a mut usize,
}

impl Seen<'_> {
    /// A boundary point: its angle, if off the axis, and its reach along it when `along`.
    fn at(&mut self, p: Vec3, along: bool) -> Result<(), Refused> {
        *self.budget = self.budget.checked_sub(1).ok_or(Refused("a body with more curve points than a scan reads"))?;
        let d = p - self.point;
        let t = d.dot(self.axis);
        if along {
            self.span = (self.span.0.min(t), self.span.1.max(t));
        }
        if (d - self.axis * t).len() > self.tol {
            self.angles.push(d.dot(self.y).det_atan2(d.dot(self.x)));
        }
        Ok(())
    }

    /// A circle or ellipse at `centre` with the semi-axis vectors `semi`: its reach along the axis
    /// is its centre's plus or minus `|(semi[0]·axis, semi[1]·axis)|`, exactly, whatever part of
    /// it the edge is.
    fn conic(&mut self, centre: Vec3, semi: [Vec3; 2]) {
        let mid = (centre - self.point).dot(self.axis);
        let half = semi[0].dot(self.axis).det_hypot(semi[1].dot(self.axis));
        if mid.is_finite() && half.is_finite() {
            self.span = (self.span.0.min(mid - half), self.span.1.max(mid + half));
        }
    }
}

/// Whether boundary points at `angles` (radians round an axis) go more than half a turn round it:
/// the turn less the widest gap between neighbours. Points inside every arc are among them, so a
/// part of a turn is never read as more than it is, and more than half a turn always reads as more.
fn past_half_turn(angles: &mut [f64]) -> bool {
    angles.sort_by(f64::total_cmp);
    let (Some(first), Some(last)) = (angles.first(), angles.last()) else { return false };
    let wrap = first + TAU - last;
    let widest = angles.windows(2).filter_map(|w| if let [a, b] = w { Some(b - a) } else { None }).fold(wrap, f64::max);
    TAU - widest > PI + OVER_HALF
}

#[cfg(test)]
#[path = "round_axes_tests.rs"]
mod tests;
