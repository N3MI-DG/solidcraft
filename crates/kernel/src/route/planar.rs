//! The router's planar helpers, as `solidcraft_kernel::planar`: the arcs a sketch tool draws from
//! its picks, the circle a curve drawn as short lines lies on, the side of a sketch curve a region
//! lies on, the turn between two path directions, a frame section's corners, where a board's
//! drilled hole reaches, whether a path runs through a profile's inside, and a sketch plane's
//! normal and points as a sketch solver holds them (`scx_num::math`, `scx_bodyq`, `scx_frames`,
//! `scx_algo`, `scx_sketch`).
//!
//! Also the router's conversions of SolidCraft's planar profiles to scx's loose and checked
//! profiles, which the other router modules share.

use scx_num::frame::Frame;
use scx_num::units::{Length, Resolution};
use scx_num::vector2d::Point2;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

pub use solidcraft_kernel_api::planar::PlanarRefused;

// ---- Conversions shared by the router ----

/// `p` as scx's 2D point.
pub fn pt(p: Vec2) -> Point2 {
    Point2::new(p.x, p.y)
}

/// scx's 2D point as SolidCraft's.
pub fn v2(p: Point2) -> Vec2 {
    Vec2::new(p.x, p.y)
}

/// `v` as scx's 3D point.
pub fn p3(v: Vec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

/// `v` as scx's 3D vector.
pub fn x3(v: Vec3) -> XVec3 {
    XVec3::new(v.x, v.y, v.z)
}

/// scx's 3D point as SolidCraft's.
pub fn v3(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// `s` as scx's loose segment; `None` for a Bézier scx's loose form does not hold.
pub fn loose_seg(s: &Seg2) -> Option<scx_profile::Seg2> {
    Some(match *s {
        Seg2::Line { a, b } => scx_profile::Seg2::Line { a: pt(a), b: pt(b) },
        Seg2::Arc { center, radius, start, sweep } => scx_profile::Seg2::Arc { centre: pt(center), radius, start, sweep },
        Seg2::Cubic { p0, p1, p2, p3 } => scx_profile::Seg2::Cubic { p0: pt(p0), p1: pt(p1), p2: pt(p2), p3: pt(p3) },
        Seg2::Conic { a, apex, b, w } => scx_profile::Seg2::Conic { a: pt(a), apex: pt(apex), b: pt(b), w },
        Seg2::Bezier { n, ref p } => {
            let controls: Vec<Point2> = p.iter().take(usize::from(n) + 1).map(|q| pt(*q)).collect();
            scx_profile::Seg2::Bezier(scx_profile::Bezier::new(&controls).ok()?)
        }
    })
}

/// `lp` as scx's loose loop.
pub fn loose_loop(lp: &Loop2) -> Option<scx_profile::Loop2> {
    Some(scx_profile::Loop2 { segs: lp.segs.iter().map(loose_seg).collect::<Option<_>>()? })
}

/// `region` as scx's loose region.
pub fn loose_region(region: &Region2) -> Option<scx_profile::Region2> {
    Some(scx_profile::Region2::new(loose_loop(&region.outer)?, region.holes.iter().map(loose_loop).collect::<Option<_>>()?))
}

/// `region` as scx's checked region at the default resolution, or scx's refusal in its words.
pub fn checked_region(region: &Region2) -> Result<scx_planar::Region, String> {
    let loose = loose_region(region).ok_or_else(|| "a Bézier segment scx does not hold".to_owned())?;
    scx_planar::Region::from_loose(&loose, Resolution::DEFAULT).map_err(|e| e.to_string())
}

/// The checked segments of `lp`, each on its own.
pub fn checked_segments(lp: &Loop2) -> Option<Vec<scx_planar::Segment>> {
    lp.segs.iter().map(|s| scx_planar::Segment::from_loose(&loose_seg(s)?, Resolution::DEFAULT).ok()).collect()
}

/// scx's checked segment as SolidCraft's; `None` for an ellipse, hyperbola or Bézier arc.
pub fn seg2_of(s: &scx_planar::Segment) -> Option<Seg2> {
    use scx_planar::Segment as S;
    let turn = |sense: scx_num::frame::Sense| sense.sign();
    Some(match *s {
        S::Line { start, end } => Seg2::Line { a: v2(start), b: v2(end) },
        S::Arc { centre, start, end, sense } => {
            let a0 = scx_num::fmath::atan2(start.y - centre.y, start.x - centre.x);
            let a1 = scx_num::fmath::atan2(end.y - centre.y, end.x - centre.x);
            let ccw = (a1 - a0).rem_euclid(std::f64::consts::TAU);
            let sweep = if turn(sense) > 0.0 { ccw } else { ccw - std::f64::consts::TAU };
            Seg2::Arc { center: v2(centre), radius: start.distance(centre), start: a0, sweep }
        }
        S::Circle { centre, radius, seam, sense } => {
            Seg2::Arc { center: v2(centre), radius, start: scx_num::fmath::atan2(seam.y, seam.x), sweep: std::f64::consts::TAU * turn(sense) }
        }
        S::Cubic { start, c1, c2, end } => Seg2::Cubic { p0: v2(start), p1: v2(c1), p2: v2(c2), p3: v2(end) },
        _ => return None,
    })
}

/// scx's checked region as SolidCraft's, an ellipse arc as the conic arcs it is made of; `None`
/// for a segment SolidCraft's profiles do not hold.
pub fn region2_of(r: &scx_planar::Region) -> Option<Region2> {
    crate::prism::loose::region_from(r).ok()
}

/// `plane` as scx's frame: its origin, its normal `x × y` and its x axis.
pub(crate) fn frame(plane: &Plane) -> Option<Frame> {
    let (x, y) = (x3(plane.x), x3(plane.y));
    Frame::new(p3(plane.origin), x.cross(y), x)
}

// ---- Sketch arcs ----

/// The middle of the shorter piece the circle about `c` of radius `r` is cut into by a crossing `x`
/// and its mirror image across the line from `c` towards `toward`: the piece that faces `toward`
/// when the crossings lie within a right angle of it, else the one facing away
/// (`scx_num::math::shorter_piece_middle_2d`). `None` where `toward` is on `c`.
#[must_use]
pub fn shorter_piece_middle(c: [f64; 2], r: f64, toward: [f64; 2], x: [f64; 2]) -> Option<[f64; 2]> {
    scx_num::math::shorter_piece_middle_2d(c, r, toward, x).ok()
}

/// The unit direction from `from` to `to`; `None` where they coincide or are not finite.
#[must_use]
pub fn unit_between(from: [f64; 2], to: [f64; 2]) -> Option<[f64; 2]> {
    scx_num::math::unit_between_2d(from, to).ok()
}

/// The unit direction from `from` to `to` turned a quarter turn counter-clockwise; `None` where
/// they coincide or are not finite.
#[must_use]
pub fn left_normal_between(from: [f64; 2], to: [f64; 2]) -> Option<[f64; 2]> {
    scx_num::math::left_normal_between_2d(from, to).ok()
}

/// The centre and radius of the circle through `from` and `other` that touches the unit direction
/// `dir` at `from`; `None` where the points coincide or `dir` runs along their chord.
#[must_use]
pub fn tangent_arc_centre(from: [f64; 2], other: [f64; 2], dir: [f64; 2]) -> Option<([f64; 2], f64)> {
    scx_num::math::tangent_arc_centre_2d(from, other, dir).ok().map(|c| (c.centre, c.radius))
}

/// The point of the perpendicular bisector of the chord `start`-`end` nearest `p`: the centre of
/// the arc through both ends that has it; `None` where the ends coincide.
#[must_use]
pub fn bisector_centre(start: [f64; 2], end: [f64; 2], p: [f64; 2]) -> Option<[f64; 2]> {
    scx_num::math::bisector_centre_2d(start, end, p).ok().map(|c| c.point)
}

/// Whether the unit direction `dir` at `p` is square to the radius from `centre`, within a
/// millionth; `false` where `p` is on `centre`.
#[must_use]
pub fn is_square_to_radius(centre: [f64; 2], p: [f64; 2], dir: [f64; 2]) -> bool {
    scx_num::math::is_square_to_radius_2d(centre, p, dir).unwrap_or(false)
}

/// Whether `p` lies on the line through `origin` along `dir`, within `tol` of it; `false` where
/// `dir` is of no length.
#[must_use]
pub fn on_line(p: [f64; 2], origin: [f64; 2], dir: [f64; 2], tol: f64) -> bool {
    scx_num::math::unit_2d(dir).is_some_and(|u| (-u[1] * (p[0] - origin[0]) + u[0] * (p[1] - origin[1])).abs() <= tol)
}

/// The centre of the circle through `a`, `b` and `c`; `None` for points on one line.
#[must_use]
pub fn circumcentre(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<[f64; 2]> {
    scx_num::math::circumcentre_2d(a, b, c).ok().map(|c| c.point)
}

/// The circle the short lines `lines` (each its two ends) all lie on, as a curve drawn as its
/// chords does, such as a spline edge on paper: its centre and radius. `None` unless there are
/// at least three lines, every end lies on one circle within `tol` times one more than the
/// lines' span, and no line is longer than the radius, so that a few lines meeting at corners
/// on one circle are no arc.
#[must_use]
pub fn lines_on_circle(lines: &[[[f64; 2]; 2]], tol: f64) -> Option<([f64; 2], f64)> {
    scx_num::math::lines_on_circle_2d(lines, tol).ok().map(|c| (c.centre, c.radius))
}

/// The circle through `s`, `e` and `t`: its centre, radius and the sweep (radians) of the arc from
/// `s` to `e` that passes through `t`; `None` for points on one line.
#[must_use]
pub fn three_point_circle(s: [f64; 2], e: [f64; 2], t: [f64; 2]) -> Option<([f64; 2], f64, f64)> {
    scx_num::math::three_point_circle_2d(s, e, t).ok().map(|a| (a.circle.centre, a.circle.radius, a.sweep))
}

/// The third point of the arc from `s` to `e` for the cursor `h` with a radius or a sweep (radians;
/// the sweep wins when both are given): on the arc of that size whose middle is nearest the cursor.
/// `None`: no such arc.
#[must_use]
pub fn arc_third_point(s: [f64; 2], e: [f64; 2], h: [f64; 2], radius: Option<f64>, sweep: Option<f64>) -> Option<[f64; 2]> {
    scx_num::math::arc_third_point_2d(s, e, h, radius, sweep).ok().map(|p| p.point)
}

/// The distance between two points (an arc's radius, from its centre and an end).
#[must_use]
pub fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    Point2::new(a[0], a[1]).distance(Point2::new(b[0], b[1]))
}

/// Whether the region on the left of the piece from `a` to `b` of a counter-clockwise loop lies
/// left of the line from `p` to `q` (`Some(true)`) or right of it (`Some(false)`); `None` when the
/// piece is not on that line, within `tol` times its size.
#[must_use]
pub fn left_side_along_line(a: [f64; 2], b: [f64; 2], p: [f64; 2], q: [f64; 2], tol: f64) -> Option<bool> {
    let u = [q[0] - p[0], q[1] - p[1]];
    let len = distance(p, q);
    let size = 1.0 + len + distance([0.0, 0.0], p);
    if !(tol.is_finite() && tol >= 0.0 && len.is_finite() && size.is_finite() && len > tol * (1.0 + len)) {
        return None;
    }
    let off = |x: [f64; 2]| ((x[0] - p[0]) * u[1] - (x[1] - p[1]) * u[0]).abs();
    if !(off(a) <= tol * size * len && off(b) <= tol * size * len) {
        return None;
    }
    let along = (b[0] - a[0]) * u[0] + (b[1] - a[1]) * u[1];
    if along > 0.0 {
        Some(true)
    } else if along < 0.0 {
        Some(false)
    } else {
        None
    }
}

/// Whether the region on the left of an arc piece of a counter-clockwise loop (about `centre` with
/// `radius`, sweeping `sweep` radians) lies inside the circle about `c` of radius `r` (`Some(true)`)
/// or outside it (`Some(false)`); `None` when the piece is not on that circle, within `tol` times its
/// size.
#[must_use]
pub fn left_side_inside_circle(centre: [f64; 2], radius: f64, sweep: f64, c: [f64; 2], r: f64, tol: f64) -> Option<bool> {
    let size = 1.0 + r.abs() + distance([0.0, 0.0], c);
    if !(tol.is_finite() && tol >= 0.0 && size.is_finite() && sweep.is_finite() && sweep != 0.0) {
        return None;
    }
    let on = distance(centre, c) <= tol * size && (radius.abs() - r.abs()).abs() <= tol * size;
    on.then_some(sweep > 0.0)
}

/// The angle in radians, in `[0, PI]`, between the planar directions `before` (the first curve's
/// end tangent) and `after` (the next curve's start tangent): 0 where the path runs straight on,
/// `PI` where it doubles back. The directions need not be unit.
///
/// # Errors
/// The kernel's refusal, in its words.
pub fn joint_turn(before: [f64; 2], after: [f64; 2]) -> Result<f64, PlanarRefused> {
    scx_bodyq::joint_turn(before, after).map_err(|e| PlanarRefused(e.to_string()))
}

// ---- Frame sections ----

/// How `outline` turns at its corners (`scx_frames::corners::corners`).
fn corners(outline: &Loop2) -> Option<scx_frames::corners::Corners> {
    let region = checked_region(&Region2 { outer: outline.clone(), holes: Vec::new() }).ok()?;
    scx_frames::corners::corners(&region).ok()
}

/// For each segment of `outline`, whether it is an inside corner's fillet: an arc turning against
/// the outline's winding (an angle's or a channel's root).
#[must_use]
pub fn inside_corner_arcs(outline: &Loop2) -> Vec<bool> {
    corners(outline).map(|c| c.inward_arcs().to_vec()).unwrap_or_else(|| vec![false; outline.segs.len()])
}

/// Whether the section `outline` is open, like an angle, a channel or a beam: some arc is an
/// inside fillet or some joint an inside corner.
#[must_use]
pub fn is_open(outline: &Loop2) -> bool {
    corners(outline).is_some_and(|c| c.is_open())
}

/// How far past `end` along `toward` any point of a member's end leaves the box round a
/// section, `rect` its rectangle's corners in order: the farthest over `end` and the rectangles
/// `sections` placed square to the line at `end` (mm). `None` for a zero `toward`, a degenerate
/// `rect` or every line along the box.
#[must_use]
pub fn reach_through_box(end: Vec3, toward: Vec3, sections: &[[Vec3; 4]], rect: [Vec3; 4]) -> Option<f64> {
    let sections: Vec<[Point3; 4]> = sections.iter().map(|r| r.map(p3)).collect();
    let section_box = scx_frames::corners::SectionBox::new(rect.map(p3), Resolution::DEFAULT).ok()?;
    section_box.reach(p3(end), x3(toward), &sections).ok().flatten()
}

/// How far past `end` along `toward` a member's end is built to leave the round bars `rounds`
/// (each its axis's ends and radius, mm) that `end` lies in: the farthest any point of its
/// section runs on before leaving such a bar's far side, the section bounded by `sections` (each a
/// rectangle's corners in order, placed at `end`), from 0 to `most`; `Ok(0.0)` where the end meets
/// no bar.
///
/// # Errors
/// The kernel's refusal, in its words: a non-finite point or length, a zero `toward`, or a bad
/// radius for a bar the end lies in.
pub fn reach_through_rounds(end: Vec3, toward: Vec3, sections: &[[Vec3; 4]], rounds: &[(Vec3, Vec3, f64)], most: f64) -> Result<f64, PlanarRefused> {
    let sections: Vec<[Point3; 4]> = sections.iter().map(|r| r.map(p3)).collect();
    let rounds: Vec<scx_frames::corners::RoundBar> =
        rounds.iter().map(|&(a, b, radius)| scx_frames::corners::RoundBar { a: p3(a), b: p3(b), radius }).collect();
    scx_frames::corners::reach_through_rounds(p3(end), x3(toward), &sections, &rounds, most).map_err(|e| PlanarRefused(e.to_string()))
}

/// Whether the polyline `path` runs through the inside of one of `regions` (each its outer
/// loop and then its holes, each loop a list of corners that closes back to its first), not
/// only along their outline or through one of its corners: a piece of it lies in a region
/// farther than `margin` from every loop, or it crosses a profile thinner than that from one
/// side to the other.
#[must_use]
pub fn path_runs_inside(path: &[[f64; 2]], regions: &[Vec<Vec<[f64; 2]>>], margin: f64) -> bool {
    let p = |q: &[f64; 2]| Point2::new(q[0], q[1]);
    let path: Vec<Point2> = path.iter().map(p).collect();
    let regions: Vec<scx_algo::geom::footprint::Region> = regions.iter().map(|r| r.iter().map(|l| l.iter().map(p).collect()).collect()).collect();
    scx_algo::geom::footprint::path_runs_inside(&path, &regions, margin)
}

// ---- Sketch planes as a solver holds them ----

/// The three points a sketch solver holds a circle by, in the orthonormal frame `x`, `y` about
/// `c`, at `radius` and starting `from` radians.
#[must_use]
pub fn circle_points(c: Vec3, x: Vec3, y: Vec3, radius: f64, from: f64) -> [Vec3; 3] {
    match frame(&Plane { origin: c, x, y }) {
        Some(f) => scx_sketch::operand::circle_points(&f, Point2::new(0.0, 0.0), radius, from).map(v3),
        None => [Vec3::new(f64::NAN, f64::NAN, f64::NAN); 3],
    }
}

/// The three points a sketch solver holds a 2D arc's circle by, through its sketch `plane`: its
/// centre `c` and the arc's start `start`, in sketch coordinates.
#[must_use]
pub fn arc_circle_points(c: [f64; 2], start: [f64; 2], plane: &Plane) -> [Vec3; 3] {
    match frame(plane) {
        Some(f) => scx_sketch::operand::arc_circle_points(&f, Point2::new(c[0], c[1]), Point2::new(start[0], start[1])).map(v3),
        None => [Vec3::new(f64::NAN, f64::NAN, f64::NAN); 3],
    }
}

/// How far the planes of [`same_plane`] may stand apart (mm).
const SAME_PLANE_HEIGHT: f64 = 1e-6;

/// Whether two planes lie on the same support, whichever way each faces: within a millionth of
/// a millimetre over a sketch a millimetre across.
#[must_use]
pub fn same_plane(a: &Plane, b: &Plane) -> bool {
    let (Some(fa), Some(fb)) = (frame(a), frame(b)) else { return false };
    let Some(res) = Resolution::new(Length::from_mm(SAME_PLANE_HEIGHT)) else { return false };
    scx_sketch::operand::same_plane(&fa, &fb, res, Length::from_mm(1.0))
}

/// The normal of an orthonormal plane.
#[must_use]
pub fn plane_normal(plane: &Plane) -> Vec3 {
    match frame(plane) {
        Some(f) => {
            let n = *scx_sketch::operand::plane_normal(&f);
            Vec3::new(n.x, n.y, n.z)
        }
        None => Vec3::new(f64::NAN, f64::NAN, f64::NAN),
    }
}

/// Sketch point `point` in space, through its orthonormal plane.
#[must_use]
pub fn plane_point(plane: &Plane, point: Vec2) -> Vec3 {
    match frame(plane) {
        Some(f) => v3(scx_sketch::operand::plane_point(&f, pt(point))),
        None => Vec3::new(f64::NAN, f64::NAN, f64::NAN),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn planar_helpers_answer() {
        let (a, b, c) = ([0.0, 0.0], [4.0, 0.0], [2.0, 2.0]);
        assert!(circumcentre(a, b, c).is_some_and(|p| distance(p, [2.0, 0.0]) < 1e-9));
        let arc = [[[5.0, 0.0], [4.0, 3.0]], [[4.0, 3.0], [3.0, 4.0]], [[3.0, 4.0], [0.0, 5.0]]];
        assert!(lines_on_circle(&arc, 1e-9).is_some_and(|(centre, r)| distance(centre, a) < 1e-9 && (r - 5.0).abs() < 1e-9));
        assert!(on_line(c, a, [1.0, 1.0], 1e-9));
        assert!(!on_line(c, a, b, 1e-9));
        assert_eq!(distance(a, b), 4.0);
        assert_eq!(left_side_along_line(a, [2.0, 0.0], a, b, 1e-9), Some(true));
        let quarter = std::f64::consts::FRAC_PI_2;
        assert_eq!(left_side_inside_circle(a, 2.0, quarter, a, 2.0, 1e-9), Some(true));
        assert!(joint_turn([1.0, 0.0], [0.0, 1.0]).is_ok_and(|t| (t - quarter).abs() < 1e-12));
        assert!(joint_turn([0.0, 0.0], [0.0, 1.0]).is_err());
        let square = vec![vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]]];
        assert!(path_runs_inside(&[[-5.0, 5.0], [15.0, 5.0]], std::slice::from_ref(&square), 0.1));
        let tilted = Plane { origin: Vec3::new(1.0, 2.0, 3.0), x: Vec3::new(0.0, 1.0, 0.0), y: Vec3::new(0.0, 0.0, 1.0) };
        assert_eq!(plane_normal(&tilted), Vec3::new(1.0, 0.0, 0.0));
        assert_eq!(plane_point(&tilted, Vec2::new(2.0, -1.0)), Vec3::new(1.0, 4.0, 2.0));
        assert!(same_plane(&tilted, &tilted));
        assert!(!same_plane(&Plane::XY, &tilted));
    }

    #[test]
    fn profiles_go_to_scx_and_back() {
        let disc = Region2 { outer: Loop2::circle(Vec2::new(1.0, 2.0), 3.0), holes: Vec::new() };
        let checked = checked_region(&disc).unwrap();
        let back = region2_of(&checked).unwrap();
        assert_eq!(back.outer.segs.len(), 1);
    }
}
