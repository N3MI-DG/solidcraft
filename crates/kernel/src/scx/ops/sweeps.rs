//! scx's side of SolidCraft's sweeps of numbered profile pieces ([`crate::sweeps`]): sketch and
//! path segments as scx curves, the held kernel's extrude, revolve, sweep, loft and screw sweep as
//! kernel results, and spheres and tori straight from `scx_make`.

use solidcraft_math::det::DetMath as _;
use std::collections::HashMap;
use std::sync::Arc;

use scx_brep::FaceId;
use scx_num::frame::{Frame, Sense};
use scx_num::units::Length;
use scx_num::vector2d::Point2;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use scx_planar::Segment;
use solidcraft_geom::prelude::*;
use solidcraft_kernel_api::history::{Change, EdgeOrigin, FaceOrigin as Origin, FaceProv};
use solidcraft_kernel_api::{BackendError, HeldBody, HeldHistory, SweepOptions};
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use crate::body::Body;
use crate::scx::gaps::{Gap, unported};
use crate::scx::ops::{profile as xprofile, sweep as xsweep};
use crate::scx::{ScxBody, ScxKernel, with_cx};
use crate::sweeps::Piece;
use crate::{KernelError, Result};

/// The adapter's answer as a kernel result; `None` (the adapter does not take it) is unported.
fn adapter(made: Option<std::result::Result<Arc<dyn HeldBody>, BackendError>>, what: &str) -> Result<Arc<dyn HeldBody>> {
    match made {
        Some(r) => r.map_err(KernelError::from),
        None => Err(KernelError::from(unported(Gap::Sweeps, format!("{what}: the scx adapter does not take it")))),
    }
}

/// An scx constructor's refusal, named for the gap list.
fn refused(what: &str, e: impl std::fmt::Display) -> KernelError {
    KernelError::from(unported(Gap::ScxRefuses, format!("{what}: {e}")))
}

/// The history of a body made from no operands: each face's roles, in the body's face order.
/// A face no role names is refused: the body is not the operation's.
fn made_history(body: &scx_brep::Brep, roles: &HashMap<FaceId, Vec<Origin>>) -> Result<HeldHistory> {
    let mut faces = Vec::new();
    for (i, f) in body.faces().enumerate() {
        let mut origins = roles.get(&f.id()).cloned().unwrap_or_default();
        if origins.is_empty() {
            return Err(KernelError::Failed(format!("scx: face {i} has no role in scx's record of the faces")));
        }
        origins.sort_unstable();
        origins.dedup();
        faces.push((i as u64, FaceProv { origins, change: Change::Generated }));
    }
    let edges = (0..crate::scx::edges_of(body).count()).map(|j| (j as u64, Vec::<EdgeOrigin>::new())).collect();
    Ok(HeldHistory { operands: 0, faces, edges })
}

fn point(v: Vec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

fn vector(v: Vec3) -> XVec3 {
    XVec3::new(v.x, v.y, v.z)
}

/// `plane`'s frame: its origin, z its normal, x its x, so sketch coordinates are the frame's.
fn frame_of(plane: &Plane) -> Result<Frame> {
    Frame::new(point(plane.origin), vector(plane.x.cross(plane.y)), vector(plane.x))
        .ok_or_else(|| KernelError::Invalid("the profile's plane is degenerate".into()))
}

/// A sketch segment as scx's, in its plane's frame ([`frame_of`]): the frame's coordinates are the
/// sketch's.
pub(crate) fn segment(s: &Seg2) -> Result<Segment> {
    let p = |q: Vec2| Point2::new(q.x, q.y);
    let sense = |ccw: bool| if ccw { Sense::Forward } else { Sense::Reversed };
    Ok(match *s {
        Seg2::Line { a, b } => Segment::line(p(a), p(b)),
        Seg2::Arc { center, radius, start, sweep } => {
            let tau = std::f64::consts::TAU;
            if !(radius.is_finite() && radius > 0.0 && sweep.is_finite() && sweep != 0.0 && sweep.abs() <= tau + 1e-9) {
                return Err(KernelError::Invalid("a profile arc of no radius or sweep".into()));
            }
            let at = |a: f64| Vec2::new(center.x + radius * a.det_cos(), center.y + radius * a.det_sin());
            if (sweep.abs() - tau).abs() <= 1e-9 {
                let seam = (p(at(start)) - p(center)).normalized().ok_or_else(|| KernelError::Invalid("a profile circle with no seam".into()))?;
                Segment::circle_from(p(center), radius, seam, sense(sweep > 0.0))
            } else {
                Segment::arc(p(center), p(at(start)), p(at(start + sweep)), sense(sweep > 0.0))
            }
        }
        Seg2::Cubic { p0, p1, p2, p3 } => Segment::cubic(p(p0), p(p1), p(p2), p(p3)),
        Seg2::Conic { a, apex, b, w } => {
            Segment::conic(p(a), p(apex), p(b), w).ok_or_else(|| KernelError::Invalid(format!("a profile conic of weight {w} scx does not read")))?
        }
        Seg2::Bezier { n, p: pts } => crate::scx::ops::bezier(n, &pts, p).map_err(KernelError::from)?,
    })
}

/// `pieces` on `plane` as scx's checked region.
fn scx_region(pieces: &[Piece], res: scx_num::units::Resolution) -> Result<scx_planar::Region> {
    let mut loops = crate::sweeps::loops_of(pieces)?.into_iter().map(|l| l.segs.iter().map(segment).collect::<Result<Vec<_>>>());
    let outer = loops.next().ok_or_else(|| KernelError::Invalid("the profile has no loop".into()))??;
    let holes = loops.collect::<Result<Vec<_>>>()?;
    scx_planar::Region::new(outer, holes, res).map_err(|e| refused("scx_planar::Region::new", e))
}

/// The segment as a curve in space on `plane`, on its interval.
pub(crate) fn curve(plane: &Plane, s: &Seg2) -> Result<(scx_curve::Curve, [f64; 2])> {
    crate::point_path::sketch_record_curve(plane, s).ok_or_else(|| KernelError::Invalid("a profile segment that is not finite".into()))
}

/// A path segment as a curve in space, exactly, on its interval.
pub(crate) fn path_curve(s: &crate::PathSeg) -> Result<(scx_curve::Curve, [f64; 2])> {
    let bad = |what: &str| KernelError::Invalid(format!("a path {what}"));
    Ok(match *s {
        crate::PathSeg::Line { a, b } => {
            (scx_curve::Curve::Line(scx_curve::Line::through(point(a), point(b)).map_err(|e| bad(&format!("line: {e}")))?), [0.0, 1.0])
        }
        crate::PathSeg::Arc { a, center, axis, angle } => {
            let k = axis.normalized().ok_or_else(|| bad("arc's axis"))?;
            let (k, turn) = if angle < 0.0 { (k * -1.0, -angle) } else { (k, angle) };
            let r = a - center;
            let frame = Frame::new(point(center), vector(k), vector(r)).ok_or_else(|| bad("arc's radius"))?;
            let circle = scx_curve::Circle::new(frame, Length::from_mm(r.len()), Sense::Forward).map_err(|e| bad(&format!("arc: {e}")))?;
            (scx_curve::Curve::Circle(circle), [0.0, turn])
        }
        crate::PathSeg::Curve { plane, seg } => curve(&plane, &seg)?,
        crate::PathSeg::Helix { .. } => {
            return Err(crate::route::unported(
                crate::scx::gaps::Gap::Helper,
                "a helix path segment as a curve: scx has no exact helix curve (its helix maker fits a B-spline)",
            ));
        }
        crate::PathSeg::Bezier(b) => {
            let degree = b.degree();
            let ctrl = b.ctrl();
            let knots = std::iter::repeat_n(0.0, degree + 1).chain(std::iter::repeat_n(1.0, degree + 1)).collect();
            let knots = scx_nurbs::KnotVector::new(degree, knots).map_err(|e| bad(&format!("span: {e}")))?;
            let points = ctrl.iter().map(|q| [q.x / q.w, q.y / q.w, q.z / q.w]).collect();
            let weights = ctrl.iter().map(|q| q.w).collect();
            let c = scx_nurbs::NurbsCurve::new(knots, points, Some(weights)).map_err(|e| bad(&format!("span: {e}")))?;
            (scx_curve::Curve::Nurbs(Arc::new(c)), [0.0, 1.0])
        }
    })
}

/// A body every face of which comes from segment 0 of the profile a revolved primitive turns.
fn revolved_primitive(what: &str, body: scx_brep::Brep) -> Result<Body> {
    let roles: HashMap<FaceId, Vec<Origin>> = body.faces().map(|f| (f.id(), vec![Origin::Profile { segment: 0 }])).collect();
    let history = made_history(&body, &roles)?;
    crate::sweeps::made_from_nothing(what, Body::of_scx(ScxBody::hold_with(body, Some(history))))
}

/// A frame at `center` with z along the world's Z.
fn upright(center: Vec3) -> Result<Frame> {
    Frame::new(point(center), XVec3::new(0.0, 0.0, 1.0), XVec3::new(1.0, 0.0, 0.0))
        .ok_or_else(|| KernelError::Invalid("a centre that is not finite".into()))
}

/// The sphere about `center`, each face swept from the arc (segment 0) of the half disc a sphere
/// revolves.
pub(crate) fn sphere(center: Vec3, radius: f64) -> Result<Body> {
    let frame = upright(center)?;
    let made = with_cx(|cx| scx_make::sphere(&frame, Length::from_mm(radius), cx)).map_err(|e| refused("scx_make::sphere", e))?;
    revolved_primitive("a sphere", made.body)
}

/// The torus about the Z axis through `center`, each face swept from the circle (segment 0) a
/// torus revolves.
pub(crate) fn torus(center: Vec3, major: f64, minor: f64) -> Result<Body> {
    let frame = upright(center)?;
    let made =
        with_cx(|cx| scx_make::torus(&frame, Length::from_mm(major), Length::from_mm(minor), cx)).map_err(|e| refused("scx_make::torus", e))?;
    revolved_primitive("a torus", made.body)
}

/// `region` on `plane` extruded by the held kernel from `from` to `to` along its normal.
pub(crate) fn extrude(
    plane: &Plane,
    region: &Region2,
    from: f64,
    to: f64,
    sides: solidcraft_kernel_api::ExtrudeSides<'_>,
) -> Result<Arc<dyn HeldBody>> {
    let made = xprofile::extrude(&ScxKernel, plane, std::slice::from_ref(region), from, to, sides)
        .map(|r| r.and_then(|mut v| v.pop().ok_or_else(|| BackendError::Failed("scx: the extrusion made no body".into()))));
    adapter(made, "an extrusion")
}

/// `region` on `plane` extruded by the held kernel with its walls leaning as `taper` says.
pub(crate) fn extrude_tapered(plane: &Plane, region: &Region2, taper: &solidcraft_kernel_api::Taper) -> Result<Arc<dyn HeldBody>> {
    adapter(xprofile::extrude_tapered(&ScxKernel, plane, region, taper), "a tapered extrusion")
}

/// `region` on `plane` turned `angle` about `axis` by the held kernel, which takes the angle as
/// drawn.
pub(crate) fn revolve(
    plane: &Plane,
    region: &Region2,
    axis: solidcraft_kernel_api::Axis2,
    angle: f64,
    sides: solidcraft_kernel_api::RevolveSides,
) -> Result<Arc<dyn HeldBody>> {
    let made = xprofile::revolve(&ScxKernel, plane, std::slice::from_ref(region), axis, angle, false, sides)
        .map(|r| r.and_then(|mut v| v.pop().ok_or_else(|| BackendError::Failed("scx: the revolution made no body".into()))));
    adapter(made, "a revolution")
}

/// `region` on `plane` swept by the held kernel along `path` under `options`, each run of
/// segments `joins` joins one wall (`joins[l][i]`: segment `i` of loop `l` goes on the curve of
/// the one before it; empty for a wall a segment).
pub(crate) fn sweep(
    plane: &Plane,
    region: &Region2,
    joins: &[Vec<bool>],
    path: &[solidcraft_kernel_api::PathSpan],
    options: &SweepOptions,
) -> Result<Arc<dyn HeldBody>> {
    xsweep::sweep_joined(plane, region, joins, path, options).map_err(KernelError::from)
}

/// A loft by the held kernel from `section` on `plane` to `apex`, along `rails` where given.
pub(crate) fn loft_to_point(
    plane: &Plane,
    section: &Loop2,
    apex: Vec3,
    rails: &[Vec<Vec3>],
    fit: crate::RailFit,
    what: &str,
) -> Result<Arc<dyn HeldBody>> {
    adapter(xsweep::loft_to_point(&ScxKernel, plane, section, apex, rails, fit), what)
}

/// [`loft_to_point`] with a tangent tip: a dome.
pub(crate) fn loft_to_point_tangent(plane: &Plane, section: &Loop2, apex: Vec3) -> Result<Arc<dyn HeldBody>> {
    adapter(xsweep::loft_to_point_tangent(&ScxKernel, plane, section, apex), "a dome loft")
}

/// `region` on `plane` carried along `helix` by the held kernel.
pub(crate) fn screw(plane: &Plane, region: &Region2, helix: &solidcraft_kernel_api::Helix<'_>) -> Result<Arc<dyn HeldBody>> {
    adapter(xsweep::sweep_helix(&ScxKernel, plane, region, helix), "a screw sweep")
}

/// Whether the section's pieces lie in one half-plane through the axis: scx's screw's own test
/// (`scx_make::screw_holds_axis`).
pub(crate) fn screw_holds_axis(plane: &Plane, pieces: &[Piece], origin: Vec3, axis: Vec3) -> Result<bool> {
    let frame = frame_of(plane)?;
    with_cx(|cx| {
        let region = scx_region(pieces, cx.doc.resolution())?;
        scx_make::screw_holds_axis(&region, &frame, scx_make::ScrewAxis { origin: point(origin), direction: vector(axis) }).map_err(|e| match e {
            // A section across the axis is the user's to change, not a gap: refused as such.
            scx_make::MakeError::Refused(scx_make::Refusal::Screw(scx_make::ScrewFault::Axis { .. })) => {
                KernelError::Invalid(format!("the profile crosses the axis: {e}"))
            }
            e => refused("scx_make::screw_holds_axis", e),
        })
    })
}
