//! The router's points and picks, as `solidcraft_kernel::points`: distances and centroids of
//! points, a polyline's closest point, stored picks checked against their face or edge, and
//! flush contacts between bodies (`scx_num`, `scx_algo`, `scx_planar`, `scx_bodyq`).
//!
//! A body's faces and edges are named by their index in scx's id order (`crate::scx::Ids`).

use scx_brep::Brep;
use scx_num::extent3d::Extent3d;
use scx_num::units::Length;
use scx_num::vector2d::Point2;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_values::{Plane, Vec3};

pub use solidcraft_kernel_api::points::{ClassifiedPoint, Distance, EdgeEnd, PointNormalFace, PointSetSummary, PointsRefused, UnitNormal};

use super::planar::{p3, v3, x3};
use crate::body::Body;

fn point([x, y, z]: [f64; 3]) -> Point3 {
    Point3::new(x, y, z)
}

fn finite(v: &[f64]) -> bool {
    v.iter().all(|x| x.is_finite())
}

fn not_finite() -> PointsRefused {
    PointsRefused("a coordinate is not finite".into())
}

fn budget() -> crate::scx::WorkBudget {
    crate::scx::budget()
}

/// The distance from `a` to `b`, with its proved rounding bound.
pub fn point_distance(a: [f64; 3], b: [f64; 3]) -> Result<Distance, PointsRefused> {
    if !(finite(&a) && finite(&b)) {
        return Err(not_finite());
    }
    let d = scx_num::certified::distance(point(a), point(b));
    if !d.value.is_finite() {
        return Err(PointsRefused("the distance overflows".into()));
    }
    Ok(Distance { value: d.value, bound: d.bound })
}

/// The centre of the tight 3D box around the finite input points.
pub fn point_bounds_center(points: impl IntoIterator<Item = [f64; 3]>) -> Option<[f64; 3]> {
    let mid = Extent3d::hull(points.into_iter().filter(|p| finite(p)).map(point))?.mid();
    Some([mid.x, mid.y, mid.z])
}

/// The least-squares plane through `points` within `tolerance`: a point on it and its unit
/// normal, `None` for a set that is a point or a line.
pub fn best_fit_plane(points: &[[f64; 3]], tolerance: f64) -> Result<Option<([f64; 3], [f64; 3])>, PointsRefused> {
    use scx_algo::geom::fit::PointSetType;
    let pts: Vec<Point3> = points.iter().copied().map(point).collect();
    let fit = scx_algo::geom::fit::best_fit_plane(&pts, tolerance).map_err(|e| PointsRefused(e.to_string()))?;
    Ok(match (fit.set_type, fit.direction) {
        (PointSetType::Planar | PointSetType::Scattered, Some(n)) => Some(([fit.point.x, fit.point.y, fit.point.z], [n.x, n.y, n.z])),
        _ => None,
    })
}

/// The finite point where the line meets a plane.
pub fn line_plane_point(plane: &Plane, origin: Vec3, direction: Vec3) -> Option<Vec3> {
    let normal = x3(plane.x).cross(x3(plane.y));
    let t = scx_algo::geom::line::line_plane_intersect(p3(origin), x3(direction), p3(plane.origin), normal)?;
    let p = p3(origin) + x3(direction) * t;
    finite(&[p.x, p.y, p.z]).then(|| v3(p))
}

/// Approximate a polyline within the given tolerance and merge points closer than `min_step`.
pub fn simplify_polyline(points: &[Vec3], tolerance: f64, min_step: f64) -> Vec<Vec3> {
    let pts: Vec<Point3> = points.iter().copied().map(p3).collect();
    scx_algo::geom::polyline::simplify(&pts, tolerance, min_step).into_iter().map(v3).collect()
}

/// Whether `a` and `b` meet: their rounded distance is not more than `tol`.
pub fn points_meet(a: [f64; 3], b: [f64; 3], tol: f64) -> Result<bool, PointsRefused> {
    Ok(point_distance(a, b)?.value <= tol)
}

/// The vector from `from` to `to`.
pub fn point_displacement(from: [f64; 2], to: [f64; 2]) -> Result<[f64; 2], PointsRefused> {
    if !(finite(&from) && finite(&to)) {
        return Err(not_finite());
    }
    let d = [to[0] - from[0], to[1] - from[1]];
    if finite(&d) { Ok(d) } else { Err(PointsRefused("the displacement overflows".into())) }
}

/// The centroid and mean radial distance of a non-empty planar point set.
pub fn centroid_and_mean_radius(points: &[[f64; 2]]) -> Result<PointSetSummary, PointsRefused> {
    let pts: Vec<Point2> = points.iter().map(|p| Point2::new(p[0], p[1])).collect();
    let s = scx_num::math::centroid_and_mean_radius(&pts).map_err(|e| PointsRefused(e.to_string()))?;
    Ok(PointSetSummary { centroid: [s.centroid.x, s.centroid.y], mean_distance: s.mean_distance })
}

/// The distance from `point` to the polyline through `points`, and its closest point; `None`
/// for a polyline of no points.
pub fn polyline_2d_closest_point(point: [f64; 2], points: &[[f64; 2]]) -> Result<Option<(f64, [f64; 2])>, PointsRefused> {
    if points.is_empty() {
        return if finite(&point) { Ok(None) } else { Err(not_finite()) };
    }
    let pts: Vec<Point2> = points.iter().map(|p| Point2::new(p[0], p[1])).collect();
    let c = scx_planar::polyline_closest(Point2::new(point[0], point[1]), &pts).map_err(|e| PointsRefused(e.to_string()))?;
    Ok(Some((c.distance, [c.at.x, c.at.y])))
}

/// A point of the trace within the axis's linearly varying radius.
pub fn segment_band_contact(trace: [[f64; 2]; 2], axis: [[f64; 2]; 2], radii: [f64; 2]) -> Option<[f64; 2]> {
    let p = |q: [f64; 2]| Point2::new(q[0], q[1]);
    scx_algo::geom::segment_band::contact(trace.map(p), axis.map(p), radii).map(|c| [c.x, c.y])
}

/// How far a stored pick may lie from its face or edge: a thousandth of the body's box
/// diagonal, at least a thousandth of a unit and the body's resolution.
fn stored_tolerance(body: &Brep) -> Result<f64, PointsRefused> {
    let boxed = body.bounding_box().ok_or_else(|| PointsRefused("the body has no box".into()))?;
    let allowance = (boxed.max_distance_to_point(boxed.min()) * 1e-3).max(1e-3).max(body.resolution().zone().mm());
    if allowance.is_finite() { Ok(allowance) } else { Err(PointsRefused("the body's box is not finite".into())) }
}

/// Whether `point` still lies on face `face` of `body` (its index in the body's id order), within
/// its trims and within a thousandth of the body's box diagonal of its surface: a stored face pick
/// still names that face. A mesh body has no exact faces: `false`.
pub fn stored_face(body: &Body, face: usize, point_at: [f64; 3]) -> Result<bool, PointsRefused> {
    if !finite(&point_at) {
        return Err(not_finite());
    }
    if body.is_mesh() {
        return Ok(false);
    }
    let body = body.scx().map_err(|e| PointsRefused(e.to_string()))?;
    let Some(id) = body.faces().nth(face).map(|f| f.id()) else { return Ok(false) };
    let stop = crate::scx::call_stop();
    if scx_bodyq::face_contains(body, id, point(point_at), &mut budget(), &stop).map_err(|e| PointsRefused(e.to_string()))? {
        return Ok(true);
    }
    // A saved pick may sit off a curved face by a mesh chord: the same allowance as an edge.
    let tolerance = stored_tolerance(body)?;
    let foot = scx_bodyq::face_uv(body, id, point(point_at), &mut budget(), &stop).map_err(|e| PointsRefused(e.to_string()))?;
    Ok(foot.gap.mm() <= tolerance && matches!(foot.side, Some(scx_brep::UvSide::Inside | scx_brep::UvSide::Near)))
}

/// Whether `point` still lies on edge `edge` of `body` (its index in the body's id order), its
/// distance within a thousandth of the body's box diagonal: a stored edge pick still names that
/// edge. A mesh body has no exact edges: `false`.
pub fn stored_edge(body: &Body, edge: usize, point_at: [f64; 3]) -> Result<bool, PointsRefused> {
    if !finite(&point_at) {
        return Err(not_finite());
    }
    if body.is_mesh() {
        return Ok(false);
    }
    let body = body.scx().map_err(|e| PointsRefused(e.to_string()))?;
    let Some(id) = crate::scx::edges_of(body).nth(edge).map(|e| e.id()) else { return Ok(false) };
    let tolerance = stored_tolerance(body)?;
    let stop = crate::scx::call_stop();
    let d = scx_bodyq::edge_distance(body, id, point(point_at), &mut budget(), &stop).map_err(|e| PointsRefused(e.to_string()))?;
    Ok(d.mm() <= tolerance)
}

/// What `point`, picked for the end of an extrusion along `direction`, stands for when it lies
/// within `tolerance` of an edge of `body`: the one face at the edge that can end the
/// extrusion (by its index in `body`'s id order), both of two flat faces at an angle (a ridge
/// or a valley), or no edge pick.
///
/// # Errors
/// The kernel's refusal, in its words: a coordinate not finite, a direction of no length, a
/// tolerance not positive.
pub fn edge_end(body: &Brep, point_at: [f64; 3], direction: [f64; 3], tolerance: f64) -> Result<EdgeEnd, PointsRefused> {
    let stop = crate::scx::call_stop();
    let [x, y, z] = direction;
    let end = scx_bodyq::edge_end(body, point(point_at), XVec3::new(x, y, z), Length::from_mm(tolerance), &mut budget(), &stop)
        .map_err(|e| PointsRefused(e.to_string()))?;
    Ok(match end {
        scx_bodyq::EdgeEnd::NotEdge => EdgeEnd::NotEdge,
        scx_bodyq::EdgeEnd::Both => EdgeEnd::Both,
        scx_bodyq::EdgeEnd::Face(f) => match body.faces().position(|g| g.id() == f) {
            Some(i) => EdgeEnd::Face(i),
            None => EdgeEnd::NotEdge,
        },
    })
}

/// Whether `a` and `b` touch along a tangent generator line on analytic faces (parallel
/// cylinders, or a cylinder and a plane) within `tol` (main's `bodies_touch_along_line`,
/// #34981). scx has no such query (row needed): unanswered, counted as unported, so a joined
/// pair recorded only by vertex contacts is reported by what its record holds.
pub fn bodies_touch_along_line(a: &Body, b: &Body, tol: f64) -> Option<bool> {
    let _ = (a, b, tol);
    super::held_kernel::unported("points::bodies_touch_along_line: scx has no line-contact query between analytic faces");
    None
}

/// Points inside where `tool`'s planar faces lie back to back on a planar face of `target`, one
/// per flush pair; `None` where either is not a B-rep body or the kernel fails.
pub fn flush_contact_points(target: &Body, tool: &Body) -> Option<Vec<[f64; 3]>> {
    let (a, b) = (target.scx().ok()?, tool.scx().ok()?);
    let stop = crate::scx::call_stop();
    let contact = scx_bodyq::flush_contact(a, b, &mut budget(), &stop).ok()?;
    let mut points = Vec::new();
    for flush in &contact.flush {
        let scx_bodyq::Chart::Plane { frame } = flush.chart else { continue };
        // A point inside each overlap region: the mean of its outer loop's corners, where that
        // lies inside it.
        for region in &flush.overlap {
            let segs = region.outer().segments();
            if segs.is_empty() {
                continue;
            }
            #[allow(clippy::cast_precision_loss)] // a count of segments
            let n = segs.len() as f64;
            let (sx, sy) = segs.iter().fold((0.0, 0.0), |(x, y), s| (x + s.start().x, y + s.start().y));
            let mid = Point2::new(sx / n, sy / n);
            if region.classify(mid) == Ok(scx_planar::Place::Inside) {
                let p = frame.origin() + *frame.x() * mid.x + *frame.y() * mid.y;
                points.push([p.x, p.y, p.z]);
            }
        }
    }
    Some(points)
}

/// `direction` made unit, however short it is: only a direction that is exactly zero or not finite
/// has none.
#[must_use]
pub fn unit_direction(direction: [f64; 3]) -> Option<[f64; 3]> {
    let [x, y, z] = direction;
    XVec3::new(x, y, z).length_and_unit().map(|(_, u)| [u.x, u.y, u.z])
}

/// Whether two directions point the same way: their unit vectors have a dot product of at least
/// 1 - 1e-8 (about 0.008 degrees, the tolerance a drill axis is called parallel to a wall by).
/// A zero or non-finite direction has no way, so it is never the same as another.
#[must_use]
pub fn same_direction(a: [f64; 3], b: [f64; 3]) -> bool {
    match (unit_direction(a), unit_direction(b)) {
        (Some(a), Some(b)) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2] >= 1.0 - 1e-8,
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two directions are the same when they point one way, whatever their length: [0, 0, 5] and
    /// [0, 0, 1] are, [0, 0, 1] and [0.3, 0, 1] (16.7 degrees apart) or [0, 0, -1] are not.
    #[test]
    fn same_direction_ignores_length_and_nothing_else() {
        assert!(same_direction([0.0, 0.0, 5.0], [0.0, 0.0, 1.0]));
        assert!(!same_direction([0.0, 0.0, 1.0], [0.3, 0.0, 1.0]));
        assert!(!same_direction([0.0, 0.0, 1.0], [0.0, 0.0, -1.0]));
        assert!(!same_direction([0.0; 3], [0.0; 3]));
    }

    #[test]
    fn points_measure() {
        let d = point_distance([0.0; 3], [3.0, 4.0, 0.0]).unwrap();
        assert!((d.value - 5.0).abs() <= d.bound + 1e-15);
        assert_eq!(points_meet([0.0; 3], [0.0, 0.0, 1e-12], 1e-9), Ok(true));
        let pts = [[0.0, 0.0], [2.0, 0.0], [1.0, 3.0]];
        let s = centroid_and_mean_radius(&pts).unwrap();
        assert!((s.centroid[0] - 1.0).abs() < 1e-12 && (s.centroid[1] - 1.0).abs() < 1e-12);
        assert!(polyline_2d_closest_point([1.0, -1.0], &pts).unwrap().is_some_and(|(d, p)| (d - 1.0).abs() < 1e-12 && p == [1.0, 0.0]));
        assert_eq!(unit_direction([3.0, 4.0, 0.0]), Some([0.6, 0.8, 0.0]));
        assert_eq!(unit_direction([0.0; 3]), None);
        assert!(unit_direction([1e-300, 0.0, 0.0]).is_some());
        assert!(point_distance([f64::NAN, 0.0, 0.0], [0.0; 3]).is_err());
    }
}
