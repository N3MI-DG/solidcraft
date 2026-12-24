//! Exact read adapters over scx bodies: an edge's curve and a face's surface and trims, as scx
//! holds them.
use crate::{Body, KernelError, Result};

mod trim_orientation;
use std::sync::Arc;

use scx_brep::{Brep, EdgeShape, FaceId, UseGeom};
use scx_curve::Curve;
use scx_num::budget::Budget;
use scx_num::extent1d::Extent1d;
use scx_num::frame::Sense;
use scx_num::vector2d::Point2;
use scx_nurbs::{Approach, NurbsCurve};
use solidcraft_geom::prelude::*;
use solidcraft_values::Vec3;

/// The work one exact read may do (scx's budget units).
const WORK: u64 = 1 << 28;

fn v3(p: scx_num::vector3d::Vec3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// An exact edge and its oriented original parameter interval.
#[derive(Clone, Debug)]
pub struct CurveGeometry {
    /// The edge's curve. Use at() for positions and derivatives.
    pub curve: Curve,
    pub range: [f64; 2],
    /// The curve's NURBS form over the edge's interval, for control hulls and sampling.
    form: Arc<NurbsCurve<3>>,
    controls: Vec<[f64; 4]>,
    /// `range` on the form's parameter.
    shape_range: [f64; 2],
    breaks: Vec<f64>,
}
impl CurveGeometry {
    pub fn control_points(&self) -> Option<&[[f64; 4]]> {
        Some(self.controls.as_slice())
    }
    pub fn is_linear(&self) -> bool {
        let [a, b] = self.range;
        Extent1d::new(a.min(b), a.max(b)).is_some_and(|iv| self.curve.line_within(iv, 1e-12 * (1.0 + iv.max().abs())).is_some())
    }
    pub fn parameter_breaks(&self) -> &[f64] {
        &self.breaks
    }
    /// Position and derivative with respect to normalized interval 0..1.
    pub fn at(&self, fraction: f64) -> Option<(Vec3, Vec3)> {
        let [a, b] = self.range;
        let t = a + fraction * (b - a);
        let j = self.curve.jet::<1>(t, if b >= a { Approach::Above } else { Approach::Below });
        let (p, d) = (Vec3::new(j.point.x, j.point.y, j.point.z), v3(*j.d.first()?) * (b - a));
        (p.is_finite() && d.is_finite()).then_some((p, d))
    }

    /// A bounded polygon of this exact edge, with certified chord deviation
    /// (`scx_forms::curves::chord_samples`).
    pub fn path_samples(&self, tolerance: f64, limit: usize) -> Result<Vec<Vec3>> {
        scx_forms::curves::chord_samples(&self.form, self.shape_range, tolerance, limit)
            .map(|points| points.into_iter().map(|p| Vec3::new(p.x, p.y, p.z)).collect())
            .ok_or_else(|| invalid("could not bound pipe path sampling within the tolerance and work budget"))
    }

    /// Construct the exact tensor between two translated copies of this spline edge
    /// (`scx_forms::curves::swept_controls`, then `scx_make::nurbs_sheet`).
    pub fn planar_wall_strip(&self, offsets: [Vec3; 2], work: &mut usize) -> Result<Body> {
        let [a, b] = self.shape_range;
        let mut budget = Budget::new(u64::try_from(*work).unwrap_or(u64::MAX));
        let offsets = offsets.map(|v| scx_num::vector3d::Vec3::new(v.x, v.y, v.z));
        let surface = scx_forms::curves::swept_controls(&self.form, [a.min(b), a.max(b)], offsets, &mut budget).map_err(invalid);
        *work = usize::try_from(budget.remaining()).unwrap_or(usize::MAX);
        let surface = surface?;
        let made = crate::scx::with_cx(|cx| scx_make::nurbs_sheet(surface, None, cx)).map_err(invalid)?;
        Ok(Body::of_scx(crate::scx::ScxBody::hold(made.body)))
    }
}
/// A face's exact surface, trim loops (outer first) and shell sense.
#[derive(Clone, Debug)]
pub struct FaceGeometry {
    pub surface: scx_surface::Surface,
    pub loops: Vec<Vec<CurveGeometry>>,
    pub outer: usize,
    pub outward: bool,
    body: Arc<Brep>,
    face: FaceId,
}
impl FaceGeometry {
    pub fn parameters(&self, point: Vec3, near: Option<[f64; 2]>, tolerance: f64) -> Result<[f64; 2]> {
        if !point.is_finite()
            || near.is_some_and(|q| q.iter().any(|x| !x.is_finite()))
            || !tolerance.is_finite()
            || !(1e-9..=1.0).contains(&tolerance)
        {
            return Err(invalid("surface parameters require finite points and a tolerance in 1e-9..1 mm"));
        }
        let stop = crate::scx::call_stop();
        let mut budget = Budget::new(WORK);
        let p = crate::scx::point([point.x, point.y, point.z]);
        scx_bodyq::chart_parameters(&self.body, self.face, p, near.map(|[u, v]| Point2::new(u, v)), tolerance, &mut budget, &stop)
            .map_err(invalid)?
            .map(|uv| [uv.x, uv.y])
            .ok_or_else(|| invalid("point cannot be resolved within the exact face surface tolerance"))
    }
}
/// A fitted patch, asked how far points lie from it (a Form's fit, #37130).
#[derive(Clone, Debug)]
pub struct PatchDistance(scx_surface::Surface);
impl PatchDistance {
    /// `None` for a surface scx does not take.
    #[must_use]
    pub fn of(patch: &solidcraft_geom::bspline::NurbsSurface) -> Option<PatchDistance> {
        Some(PatchDistance(scx_surface::Surface::Nurbs(Arc::new(patch.to_scx()?))))
    }
    /// How far `p` lies from the patch, `None` where that is more than `accept`. The foot found
    /// from the parameters `near` alone ([`scx_surface::Surface::foot_near`]) is a point of the
    /// patch, so within `accept` it answers (its distance is never less than the patch's); it may
    /// be a farther foot than the nearest, so past `accept` the certified nearest point
    /// ([`scx_surface::Surface::invert`]) decides.
    #[must_use]
    pub fn within(&self, p: Vec3, near: [f64; 2], accept: f64) -> Option<f64> {
        if !p.is_finite() || near.iter().any(|x| !x.is_finite()) {
            return None;
        }
        let stop = crate::scx::call_stop();
        let mut budget = Budget::new(WORK);
        let q = crate::scx::point([p.x, p.y, p.z]);
        let near = Point2::new(near[0], near[1]);
        let to = |foot: Point2| Some((self.0.point(foot) - q).length()).filter(|d| *d <= accept);
        if let Some(distance) = self.0.foot_near(q, near, &mut budget, &stop).ok().and_then(to) {
            return Some(distance);
        }
        to(self.0.invert(q, Some(near), None, &mut budget, &stop).ok()?.foot().at)
    }
}
/// Report which guide points come within tolerance of the actual trimmed
/// material of this body (`scx_bodyq::closest_to_point` over every face).
pub fn trimmed_guides(body: &Body, points: &[Vec3], tolerance: f64) -> Result<Vec<bool>> {
    if points.is_empty() {
        return Ok(Vec::new());
    }
    let held = body.scx_held()?;
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    points
        .iter()
        .map(|p| {
            let near = scx_bodyq::closest_to_point(held.brep(), &held.ids().faces, &[], crate::scx::point([p.x, p.y, p.z]), &mut budget, &stop)
                .map_err(invalid)?;
            Ok(near.is_some_and(|n| n.distance.mm().is_finite() && n.distance.mm() <= tolerance))
        })
        .collect()
}

#[derive(Clone, Debug)]
pub struct BoundaryEdge {
    pub edge: usize,
    pub neighbor: Option<usize>,
}
fn invalid(why: impl std::fmt::Display) -> KernelError {
    KernelError::Invalid(why.to_string())
}
/// Face `face` of `body`, refused past the trim budget.
fn selected(body: &Body, face: usize) -> Result<(&crate::scx::ScxBody, scx_brep::Face<'_>)> {
    body.require_brep("read exact face geometry")?;
    let held = body.scx_held()?;
    let id = held.ids().faces.get(face).copied().ok_or_else(|| invalid("face index is outside the body"))?;
    let f = held.brep().face(id).ok_or_else(|| invalid("face index is outside the body"))?;
    if f.loops().len() == 0 || f.loops().len() > 64 || f.uses().count() > 1024 {
        return Err(KernelError::TooLarge("face trim geometry budget exceeded".into()));
    }
    Ok((held, f))
}
/// Whether a loop's use is a boundary curve of the face. A pole's is not: its side of the surface
/// is one point, held as a collapsed edge with a pcurve and no curve.
fn bounds(side: &scx_brep::Use<'_>) -> bool {
    matches!(side.geom(), UseGeom::Pcurve { .. }) && !matches!(side.edge().shape(), EdgeShape::Collapsed)
}
/// The edges round each of face `face`'s loops, poles left out ([`bounds`]).
pub fn face_boundaries(body: &Body, face: usize) -> Result<Vec<Vec<BoundaryEdge>>> {
    let (held, source) = selected(body, face)?;
    if body.face_count() > 100_000 || body.edge_count() > 100_000 {
        return Err(KernelError::TooLarge("boundary adjacency budget exceeded".into()));
    }
    let ids = held.ids();
    Ok(source
        .loops()
        .map(|wire| {
            wire.uses()
                .filter(bounds)
                .filter_map(|u| {
                    let edge = u.edge();
                    let index = ids.edge_index(edge.id())?;
                    let neighbors: std::collections::BTreeSet<_> =
                        edge.fins().filter_map(|f| ids.face_index(f.face)).filter(|&i| i != face).collect();
                    let neighbor = if neighbors.len() == 1 { neighbors.first().copied() } else { None };
                    Some(BoundaryEdge { edge: index, neighbor })
                })
                .collect()
        })
        .collect())
}
/// The breaks of `curve`'s parameter over `[a, b]`: a NURBS curve's knots, a conic's quarter
/// turns, else the ends.
fn original_parameter_breaks(curve: &Curve, [a, b]: [f64; 2]) -> Vec<f64> {
    match curve {
        Curve::Nurbs(n) => n.knots().to_vec(),
        Curve::Circle(_) | Curve::Ellipse(_) => {
            let n = ((b - a) / std::f64::consts::FRAC_PI_2).ceil().clamp(1.0, 4096.0) as usize;
            (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).collect()
        }
        _ => vec![a, b],
    }
}
fn curve_geometry(curve: &Curve, interval: Extent1d, forward: bool) -> Result<CurveGeometry> {
    let (a, b) = (interval.min(), interval.max());
    if !a.is_finite() || !b.is_finite() || b <= a {
        return Err(invalid("edge has no finite parameter interval"));
    }
    let form = curve.nurbs_form(interval).map_err(|e| invalid(format!("edge has no exact rational shape representation: {e}")))?;
    let (sa, sb) = (form.map.to_form(a), form.map.to_form(b));
    let controls = scx_nurbs_surface::parameter_line::homogeneous_points(&form.curve);
    Ok(CurveGeometry {
        curve: curve.clone(),
        range: if forward { [a, b] } else { [b, a] },
        form: form.curve,
        controls,
        shape_range: if forward { [sa, sb] } else { [sb, sa] },
        breaks: original_parameter_breaks(curve, [a, b]),
    })
}
/// The curve and interval of an edge with a curve.
fn edge_curve(edge: scx_brep::Edge<'_>) -> Result<(&Curve, Extent1d)> {
    match edge.shape() {
        EdgeShape::Curve { curve, interval } => Ok((curve, *interval)),
        _ => Err(invalid("a collapsed edge has no curve")),
    }
}
pub fn face_geometry(body: &Body, face: usize) -> Result<FaceGeometry> {
    let (held, source) = selected(body, face)?;
    let loops = source
        .loops()
        .map(|wire| {
            wire.uses()
                .filter(bounds)
                .map(|u| {
                    let (curve, interval) = edge_curve(u.edge())?;
                    curve_geometry(curve, interval, u.sense() == Sense::Forward)
                })
                .collect::<Result<Vec<_>>>()
        })
        .collect::<Result<Vec<_>>>()?;
    let outer = trim_orientation::positive_loop(source)?;
    let outward = outward(held.brep(), source)?;
    Ok(FaceGeometry { surface: source.surface().clone(), loops, outer, outward, body: held.shared().clone(), face: source.id() })
}
/// Whether the face's natural normal points out of its material (`scx_bodyq::outward_normal`
/// against the surface's normal at the middle of its extent).
fn outward(brep: &Brep, face: scx_brep::Face<'_>) -> Result<bool> {
    let uv = face.uv_extent().ok_or_else(|| invalid("face has no parameter extent"))?.mid();
    let out = match scx_bodyq::outward_normal(brep, face.id(), uv) {
        // A sheet's face has air on both sides: its only orientation is its front, the side its
        // surface's natural normal points into.
        Err(scx_bodyq::BodyqError::Refused(scx_bodyq::BodyqRefusal::NoMaterialSide { .. })) => return Ok(true),
        out => out.map_err(invalid)?.ok_or_else(|| invalid("missing face shell orientation"))?,
    };
    let natural = face.surface().normal(uv, [Approach::Above; 2]).ok_or_else(|| invalid("missing face shell orientation"))?;
    Ok(natural.as_vec().dot(out) > 0.0)
}
pub fn face_parameter_span(body: &Body, face: usize) -> Result<[[f64; 2]; 2]> {
    let (_, source) = selected(body, face)?;
    let extent = source.uv_extent().ok_or_else(|| invalid("face has no bounded parameter span"))?;
    let (lo, hi) = (extent.min(), extent.max());
    let out = [[lo.x, hi.x], [lo.y, hi.y]];
    if out.iter().any(|r: &[f64; 2]| !r[0].is_finite() || !r[1].is_finite() || r[1] - r[0] <= 1e-12 || r[1] - r[0] > 1e8) {
        return Err(invalid("face has no finite nondegenerate parameter span"));
    }
    Ok(out)
}

/// Check a raw tensor chart's complete trim against its parameter rectangle
/// (`scx_bodyq::rectangular_trim`).
pub fn has_rectangular_trim(body: &Body, face: usize, span: [[f64; 2]; 2]) -> Result<bool> {
    let (held, source) = selected(body, face)?;
    let [[u0, u1], [v0, v1]] = span;
    let Some(extent) = scx_num::extent2d::Extent2d::from_bounds(u0, v0, u1, v1) else { return Ok(false) };
    Ok(matches!(source.surface(), scx_surface::Surface::Nurbs(_)) && scx_bodyq::rectangular_trim(held.brep(), source.id(), extent))
}

/// A plane certified for the complete curves of these edges (`scx_curve::plane_of::plane_of`,
/// within the body's resolution). Unproved wires return no planar support.
pub fn edge_wire_plane(body: &Body, edges: &[usize]) -> Result<Option<solidcraft_values::Plane>> {
    body.require_brep("read exact wire support plane")?;
    if edges.is_empty() || edges.len() > 256 {
        return Err(KernelError::TooLarge("read 1..256 edges for a wire support plane".into()));
    }
    let held = body.scx_held()?;
    let mut pieces = Vec::with_capacity(edges.len());
    for &i in edges {
        let id = held.ids().edges.get(i).copied().ok_or_else(|| invalid("missing wire support edge"))?;
        let edge = held.brep().edge(id).ok_or_else(|| invalid("missing wire support edge"))?;
        let Ok(piece) = edge_curve(edge) else { return Ok(None) };
        pieces.push(piece);
    }
    let pieces: Vec<(&Curve, Extent1d)> = pieces.iter().map(|(c, iv)| (*c, *iv)).collect();
    let plane = scx_curve::plane_of::plane_of(&pieces, held.brep().resolution().zone().mm()).map_err(invalid)?;
    Ok(plane.and_then(|p| {
        let n = p.normal.as_vec();
        solidcraft_values::Plane::from_normal(Vec3::new(p.origin.x, p.origin.y, p.origin.z), Vec3::new(n.x, n.y, n.z))
    }))
}
pub fn edge_geometry(body: &Body, edges: &[usize]) -> Result<Vec<CurveGeometry>> {
    body.require_brep("read edge geometry")?;
    if edges.is_empty() || edges.len() > 4096 {
        return Err(KernelError::TooLarge("read 1..4096 edges".into()));
    }
    let held = body.scx_held()?;
    edges
        .iter()
        .map(|&i| {
            let id = held.ids().edges.get(i).copied().ok_or_else(|| invalid("edge index is outside the body"))?;
            let edge = held.brep().edge(id).ok_or_else(|| invalid("edge index is outside the body"))?;
            let (curve, interval) = edge_curve(edge)?;
            curve_geometry(curve, interval, true)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_math::det::DetMath as _;

    #[test]
    fn a_point_on_the_support_outside_the_trim_is_not_covered() {
        let region = solidcraft_values::Region2 {
            outer: solidcraft_values::Loop2 {
                segs: [[0.0, 0.0], [3.0, 0.0], [3.0, 2.0], [0.0, 2.0]]
                    .into_iter()
                    .zip([[3.0, 0.0], [3.0, 2.0], [0.0, 2.0], [0.0, 0.0]])
                    .map(|([ax, ay], [bx, by])| solidcraft_values::Seg2::Line {
                        a: solidcraft_values::Vec2::new(ax, ay),
                        b: solidcraft_values::Vec2::new(bx, by),
                    })
                    .collect(),
            },
            holes: Vec::new(),
        };
        let plane = solidcraft_values::Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Y };
        let body = crate::patch_region(&plane, &region).unwrap();
        let outside = Vec3::new(4.0, 1.0, 0.0);
        assert!(face_geometry(&body, 0).unwrap().parameters(outside, None, 1e-6).is_ok());
        assert_eq!(trimmed_guides(&body, &[outside, Vec3::new(1.0, 1.0, 0.0)], 1e-6).unwrap(), vec![false, true]);
    }

    #[test]
    fn a_circle_breaks_at_quarter_turns() {
        let body = crate::cylinder(Vec3::ZERO, Vec3::Z, 5.0, 10.0).unwrap();
        let curves = edge_geometry(&body, &(0..body.edge_count()).collect::<Vec<_>>()).unwrap();
        let circle = curves.iter().find(|c| matches!(c.curve, Curve::Circle(_))).unwrap();
        assert!(circle.parameter_breaks().len() >= 5);
        let (p, _) = circle.at(0.0).unwrap();
        assert!((p.x.det_hypot(p.y) - 5.0).abs() < 1e-9);
    }
}
