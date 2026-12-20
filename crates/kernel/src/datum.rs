//! Datum constructions for the construct commands: the planes, axes and points a model is laid
//! out on, computed by scx's datum constructions (`scx_algo::geom::datum`, `scx_surface::datum`,
//! `scx_curve::datum`). This module moves SolidCraft's types to scx and back; it computes nothing
//! itself. A refusal stays typed as [`KernelError::Datum`].

use scx_algo::geom::datum as od;
use scx_curve::Curve;
use scx_curve::datum as cd;
use scx_num::extent1d::Extent1d;
use scx_num::frame::Frame;
use scx_num::units::{Length, Resolution};
use scx_num::vector3d::{Point3, UnitVec3, Vec3 as XVec3};
use scx_surface::datum as sd;
use solidcraft_geom::prelude::*;
use solidcraft_values::{Plane, Vec3};

pub use scx_algo::geom::datum::DatumError as DatumRefusal;

use crate::point_path::sketch_record_curve;
use crate::{Body, FaceSurface, KernelError, PathSeg, Result};

type Pair = (Vec3, Vec3);

fn point(v: Vec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

fn vector(v: Vec3) -> XVec3 {
    XVec3::new(v.x, v.y, v.z)
}

fn unit(v: Vec3) -> Result<UnitVec3> {
    od::unit_or_no_direction(vector(v)).map_err(|e| err("a direction", e))
}

fn of_point(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

fn of_vector(v: XVec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

/// The tolerances the constructions decide with: scx's default resolution over its default model
/// size.
fn tol() -> od::Tolerances {
    od::Tolerances::of_model(Resolution::DEFAULT, Length::from_mm(scx_num::tol::MODEL_SIZE_ESTIMATE))
}

fn line((origin, direction): Pair) -> Result<od::Line> {
    od::Line::new(point(origin), vector(direction)).map_err(|e| err("a line", e))
}

fn line_out(l: od::Line) -> Pair {
    (of_point(l.origin), of_vector(*l.direction))
}

fn frame(p: &Plane) -> Result<Frame> {
    od::plane_new(point(p.origin), vector(p.normal()), vector(p.x)).map_err(|e| err("a plane", e))
}

fn of_frame(f: Frame) -> Plane {
    Plane { origin: of_point(f.origin()), x: of_vector(*f.x()), y: of_vector(*f.y()) }
}

fn analytic(s: FaceSurface) -> Result<sd::Analytic> {
    Ok(match s {
        FaceSurface::Plane { normal, point: p } => sd::Analytic::Plane { point: point(p), normal: unit(normal.vec())? },
        FaceSurface::Cylinder { origin, axis, radius } => sd::Analytic::Cylinder { origin: point(origin), axis: unit(axis.vec())?, radius },
        FaceSurface::Cone { apex, axis, half_angle } => sd::Analytic::Cone { apex: point(apex), axis: unit(axis.vec())?, half_angle },
        FaceSurface::Sphere { center, radius } => sd::Analytic::Sphere { centre: point(center), radius },
        FaceSurface::Torus { center, axis, major, minor } => sd::Analytic::Torus { centre: point(center), axis: unit(axis.vec())?, major, minor },
    })
}

/// A refusal stays typed.
fn err(what: &str, e: DatumRefusal) -> KernelError {
    match e {
        DatumRefusal::NotFinite => KernelError::Invalid(format!("{what}: a number is not finite")),
        r => KernelError::Datum(r),
    }
}

/// Edge `edge`'s curve and interval: a mesh body has no exact edges.
fn exact_edge(b: &Body, edge: usize) -> Result<(Curve, Extent1d)> {
    if b.is_mesh() {
        return Err(KernelError::Invalid("a mesh body has no exact edges".into()));
    }
    let id = b.edge_id(edge)?;
    let e = b.scx()?.edge(id).ok_or_else(|| KernelError::Invalid(format!("no edge {edge}")))?;
    match e.shape() {
        scx_brep::EdgeShape::Curve { curve, interval } => Ok((curve.clone(), *interval)),
        scx_brep::EdgeShape::Collapsed => Err(KernelError::Invalid(format!("edge {edge} has no curve"))),
    }
}

fn interval([a, b]: [f64; 2]) -> Result<Extent1d> {
    Extent1d::new(a, b)
        .filter(|_| a.is_finite() && b.is_finite() && a < b)
        .ok_or_else(|| KernelError::Invalid("a curve's interval is not finite and increasing".into()))
}

/// The line of two planes, as (origin, unit direction).
pub fn planes_meet(a: &Plane, b: &Plane) -> Result<Pair> {
    od::planes_meet(&frame(a)?, &frame(b)?, &tol()).map(line_out).map_err(|e| err("planes_meet", e))
}

/// The point three planes share.
pub fn three_planes(a: &Plane, b: &Plane, c: &Plane) -> Result<Vec3> {
    od::three_planes(&frame(a)?, &frame(b)?, &frame(c)?, &tol()).map(of_point).map_err(|e| err("three_planes", e))
}

/// The point where a line meets a plane.
pub fn line_meets_plane(l: Pair, p: &Plane) -> Result<Vec3> {
    od::line_meets_plane(&line(l)?, &frame(p)?, &tol()).map(of_point).map_err(|e| err("line_meets_plane", e))
}

/// The midpoint of the closest points of two lines (the gap is not kept here).
pub fn lines_closest(a: Pair, b: Pair) -> Result<Vec3> {
    od::lines_closest(&line(a)?, &line(b)?, &tol()).map(|(mid, _gap)| of_point(mid)).map_err(|e| err("lines_closest", e))
}

/// The line through two points, along `b - a`.
pub fn line_through_points(a: Vec3, b: Vec3) -> Result<Pair> {
    od::line_through_points(point(a), point(b), &tol()).map(line_out).map_err(|e| err("line_through_points", e))
}

/// The centroid of two or more points.
pub fn centroid(points: &[Vec3]) -> Result<Vec3> {
    let pts: Vec<Point3> = points.iter().map(|p| point(*p)).collect();
    od::centroid(&pts).map(of_point).map_err(|e| err("centroid", e))
}

/// The plane both lines lie in (origin on `a`, x along `a`).
pub fn plane_through_lines(a: Pair, b: Pair) -> Result<Plane> {
    od::plane_through_lines(&line(a)?, &line(b)?, &tol()).map(of_frame).map_err(|e| err("plane_through_lines", e))
}

/// The plane through three points: origin `a`, x along `b - a`.
pub fn plane_through_points(a: Vec3, b: Vec3, c: Vec3) -> Result<Plane> {
    od::plane_through_points(point(a), point(b), point(c), &tol()).map(of_frame).map_err(|e| err("plane_through_points", e))
}

/// The plane through a line and a point off it.
pub fn plane_through_line_and_point(l: Pair, p: Vec3) -> Result<Plane> {
    od::plane_through_line_and_point(&line(l)?, point(p), &tol()).map(of_frame).map_err(|e| err("plane_through_line_and_point", e))
}

/// The plane halfway between two planes.
pub fn midplane(a: &Plane, b: &Plane) -> Result<Plane> {
    od::midplane(&frame(a)?, &frame(b)?, &tol()).map(of_frame).map_err(|e| err("midplane", e))
}

/// The plane through a line, square to a plane.
pub fn plane_perpendicular_through_line(p: &Plane, l: Pair) -> Result<Plane> {
    od::plane_perpendicular_through_line(&frame(p)?, &line(l)?, &tol()).map(of_frame).map_err(|e| err("plane_perpendicular_through_line", e))
}

/// The plane `base` moved along its normal to hold `p`, its frame kept.
pub fn plane_through_point(base: &Plane, p: Vec3) -> Result<Plane> {
    od::plane_through_point(&frame(base)?, point(p)).map(of_frame).map_err(|e| err("plane_through_point", e))
}

/// A plane turned `angle` radians about an axis (right-hand rule).
pub fn plane_at_angle(p: &Plane, axis: Pair, angle: f64) -> Result<Plane> {
    od::plane_at_angle(&frame(p)?, &line(axis)?, angle).map(of_frame).map_err(|e| err("plane_at_angle", e))
}

/// The plane that lies along a path at `origin`, where the path runs along `tangent`: it holds
/// the tangent (its x axis), stands square to the plane the path turns in and faces out of the
/// path's turn, or the side of the one of `walls` (outward face normals at `origin`) nearest its
/// normal (`scx_algo::geom::datum::plane_along_path`). `direction_at(s)` is the path's direction
/// `s` (0 to 1) of the way along it (`scx_algo::geom::datum::path_directions` reads it).
pub fn plane_along_path(origin: Vec3, tangent: Vec3, walls: &[Vec3], direction_at: impl FnMut(f64) -> Option<Vec3>) -> Result<Plane> {
    let mut direction_at = direction_at;
    let directions = od::path_directions(|s| direction_at(s).map(vector));
    let walls: Vec<XVec3> = walls.iter().map(|w| vector(*w)).collect();
    od::plane_along_path(point(origin), vector(tangent), &walls, &directions, &tol()).map(of_frame).map_err(|e| err("plane_along_path", e))
}

/// The point of a face's analytic surface nearest `p`, and its unit normal there.
pub fn surface_foot_and_normal(s: FaceSurface, p: Vec3) -> Result<Pair> {
    sd::foot_and_normal(&analytic(s)?, point(p), &tol())
        .map(|(foot, normal)| (of_point(foot), of_vector(*normal)))
        .map_err(|e| err("surface_foot_and_normal", e))
}

/// The point where an analytic surface turns towards `towards`, `angle` about its axis.
pub fn facing_point(s: FaceSurface, at: Vec3, towards: Vec3, angle: f64) -> Result<Vec3> {
    sd::facing_point(&analytic(s)?, point(at), vector(towards), angle, &tol()).map(of_point).map_err(|e| err("facing_point", e))
}

/// The axis of a cylinder, cone or torus.
pub fn surface_axis(s: FaceSurface) -> Result<Pair> {
    sd::axis_of(&analytic(s)?).map(line_out).map_err(|e| err("surface_axis", e))
}

/// The centre of a sphere or torus.
pub fn surface_centre(s: FaceSurface) -> Result<Vec3> {
    sd::centre_of(&analytic(s)?).map(of_point).map_err(|e| err("surface_centre", e))
}

/// The line an edge's curve is, as (origin, unit direction).
pub fn edge_line(b: &Body, edge: usize) -> Result<Pair> {
    let (c, over) = exact_edge(b, edge)?;
    cd::line_of(&c, over, &tol()).map(line_out).map_err(|e| err("edge_line", e))
}

/// The circle an edge's curve is, as (centre, unit axis, radius).
pub fn edge_circle(b: &Body, edge: usize) -> Result<(Vec3, Vec3, f64)> {
    let (c, _) = exact_edge(b, edge)?;
    curve_circle(&c)
}

/// The circle a curve is, as (centre, unit axis, radius).
pub fn curve_circle(c: &Curve) -> Result<(Vec3, Vec3, f64)> {
    cd::circle_of(c).map(|c| (of_point(c.centre), of_vector(*c.axis), c.radius)).map_err(|e| err("curve_circle", e))
}

/// The point a fraction of the way along a chain of curves, and its unit tangent there.
pub fn point_along_curves(curves: &[(Curve, [f64; 2])], fraction: f64) -> Result<Pair> {
    let pieces = curves.iter().map(|(c, t)| Ok((c, interval(*t)?))).collect::<Result<Vec<_>>>()?;
    cd::point_at_fraction_of_chain(&pieces, fraction, &tol())
        .map(|a| (of_point(a.point), of_vector(*a.tangent)))
        .map_err(|e| err("point_along_curves", e))
}

/// The point a fraction of the way along edge `edge` from its start, and its unit tangent.
pub fn point_along_edge(b: &Body, edge: usize, fraction: f64) -> Result<Pair> {
    let (c, over) = exact_edge(b, edge)?;
    cd::point_at_fraction(&c, over, fraction, &tol()).map(|a| (of_point(a.point), of_vector(*a.tangent))).map_err(|e| err("point_along_edge", e))
}

/// The curves of path segments, each with its interval, in order.
pub fn record_curves(segs: &[PathSeg]) -> Result<Vec<(Curve, [f64; 2])>> {
    segs.iter().map(record_curve).collect()
}

/// Why a helix segment has no curve of its own here.
const NOEXACT: &str = "scx holds a helix as a path span (scx_paths::PathSeg::Helix, PF5848) and as a sweep frame piece, but has no exact helix curve: its helix maker fits a B-spline (scx_curve::helix)";

fn record_curve(seg: &PathSeg) -> Result<(Curve, [f64; 2])> {
    match seg {
        PathSeg::Line { a, b } => {
            let l = scx_curve::Line::through(point(*a), point(*b)).map_err(|e| KernelError::Invalid(format!("a line segment: {e}")))?;
            Ok((Curve::Line(l), [0.0, 1.0]))
        }
        PathSeg::Bezier(z) => {
            let n = z.ctrl().len().checked_sub(1).ok_or_else(|| KernelError::Invalid("a Bezier span has no control points".into()))?;
            let knots = std::iter::repeat_n(0.0, n + 1).chain(std::iter::repeat_n(1.0, n + 1)).collect();
            let knots = scx_nurbs::KnotVector::new(n, knots).map_err(|e| KernelError::Invalid(format!("a Bezier span: {e:?}")))?;
            let weighted = z.ctrl().iter().map(|h| [h.x, h.y, h.z]).collect();
            let weights = z.ctrl().iter().map(|h| h.w).collect();
            let c = scx_nurbs::NurbsCurve::from_homogeneous(knots, weighted, weights)
                .map_err(|e| KernelError::Invalid(format!("a Bezier span: {e:?}")))?;
            Ok((Curve::Nurbs(std::sync::Arc::new(c)), [0.0, 1.0]))
        }
        PathSeg::Curve { plane, seg } => {
            sketch_record_curve(plane, seg).ok_or_else(|| KernelError::Invalid("a sketch segment has numbers that are not finite".into()))
        }
        PathSeg::Arc { .. } => Err(KernelError::Invalid("an arc segment: give the arc to arc_curve, which takes its radius".into())),
        PathSeg::Helix { .. } => Err(crate::route::unported(crate::scx::gaps::Gap::Helper, format!("a helix segment as a curve: {NOEXACT}"))),
    }
}

/// The circle of an arc about `center` with `normal` and `radius`, from `start` turning `sweep`
/// radians counter-clockwise about `normal`, on `[0, sweep]`.
pub fn arc_curve(center: Vec3, normal: Vec3, radius: f64, start: Vec3, sweep: f64) -> Result<(Curve, [f64; 2])> {
    let f = od::plane_new(point(center), vector(normal), vector(start - center)).map_err(|e| err("arc_curve", e))?;
    let circle = scx_curve::Circle::new(f, Length::from_mm(radius), scx_num::frame::Sense::Forward)
        .map_err(|e| KernelError::Invalid(format!("arc_curve: {e}")))?;
    Ok((Curve::Circle(circle), [0.0, sweep]))
}
