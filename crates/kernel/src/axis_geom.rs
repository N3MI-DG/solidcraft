//! An axis (a line through a point along a direction) and what is seen about it: whether a
//! direction is square to it, the way it runs in a plane, how far a run of points turns round it
//! and reaches along it, whether a direction at a point points to it, and how wide a cone about
//! it is within a box; and the point of an axis line a pointer's ray passes nearest.
//!
//! Main's cad-geom `axis_geom`, operation for operation, but for the ray's nearest point, which is
//! scx's.
//!
//! Adapter code until scx has these (row PF6687); then the calls go to scx's.

use std::f64::consts::{PI, TAU};

use solidcraft_math::det::DetMath;
use solidcraft_math::vec_geom::{Vec2Geom, Vec3Geom, span_along};
use solidcraft_values::{Plane, Vec2, Vec3};

/// Whether directions `a` and `b` are square to each other: their dot product is within `slack`
/// of zero. For unit directions the dot product is the cosine of the angle between them, so
/// `slack` is about how far from square, in radians, they may be.
#[must_use]
pub fn is_square_to(a: Vec3, b: Vec3, slack: f64) -> bool {
    a.dot(b).abs() <= slack
}

/// The unit direction in `plane` that `direction` runs along, seen square on: its components
/// along the plane's x and y axes, normalised ([`Vec2Geom::normalized`]). `None` where
/// `direction` is square to the plane, its shadow shorter than [`EPS`](solidcraft_math::EPS).
#[must_use]
pub fn direction_in_plane(plane: &Plane, direction: Vec3) -> Option<Vec2> {
    Vec2::new(direction.dot(plane.x), direction.dot(plane.y)).normalized()
}

/// How far the run of points `points` turns round the axis through `on_axis` along `axis`, in
/// radians: the sum of the turns from each point to the next, each the shorter way round (from
/// -π up to π), positive from `zero` toward `axis × zero`. The angle of a point is measured
/// from the half-plane `zero` points into; `axis` and `zero` are unit directions square to each
/// other. A run that closes once round the axis turns by ±2π (or nearly, where its points are
/// far apart), one that does not by less. 0 for fewer than two points.
#[must_use]
pub fn winding_turn(points: &[Vec3], on_axis: Vec3, axis: Vec3, zero: Vec3) -> f64 {
    let side = axis.cross(zero);
    let angle = |p: Vec3| {
        let from = p - on_axis;
        from.dot(side).det_atan2(from.dot(zero))
    };
    points.windows(2).fold(0.0, |turned, pair| match *pair {
        [last, p] => turned + (angle(p) - angle(last) + PI).rem_euclid(TAU) - PI,
        _ => turned,
    })
}

/// The point of the circle of `radius` round `axis` (any length) about `centre` that lies
/// farthest along `along` (any length): scx's [`Curve::ends_along`](scx_curve::Curve::ends_along)
/// over the whole circle (main's cad-geom `cylinder::circle_extreme`, #32409: a drawing's dimension
/// to the outermost point of a round edge). `None` where `along` runs along the axis, so every
/// point is as far along it, or where scx makes no such circle.
#[must_use]
pub fn circle_extreme(centre: Vec3, axis: Vec3, radius: f64, along: Vec3) -> Option<Vec3> {
    use crate::loft_shape::{xp, xv};
    let along = along.normalized()?;
    let square = along - axis.normalized()? * along.dot(axis.normalized()?);
    let frame = scx_num::frame::Frame::new(xp(centre), xv(axis), xv(square.normalized()?))?;
    let circle = scx_curve::Circle::new(frame, scx_num::units::Length::from_mm(radius), scx_num::frame::Sense::Forward).ok()?;
    let [_, most] = scx_curve::Curve::Circle(circle).ends_along(0.0, TAU, xv(along))?;
    Some(Vec3::new(most.x, most.y, most.z)).filter(|p| p.is_finite())
}

/// How far the points `points` reach along the axis through `on_axis` along `axis` (any length
/// but zero, taken as its unit direction): the least and the most of `(p - on_axis) · unit`.
/// `None` for no points, or an `axis` with no direction ([`Vec3Geom::normalized`]).
#[must_use]
pub fn span_along_axis(points: &[Vec3], on_axis: Vec3, axis: Vec3) -> Option<[f64; 2]> {
    let unit = axis.normalized()?;
    let mut along = points.iter().map(|p| (*p - on_axis).dot(unit));
    let first = along.next()?;
    Some(along.fold([first, first], |[lo, hi], t| [lo.min(t), hi.max(t)]))
}

/// Whether `direction`, at `point`, points to the axis through `on_axis` along the unit `axis`:
/// its dot product with the way out from the axis to `point` (`point - on_axis` less its part
/// along the axis) is below `-slack` times their two lengths, so `slack` is the cosine of the
/// least angle it must make past square. False for a point on the axis.
#[must_use]
pub fn points_to_axis(direction: Vec3, point: Vec3, on_axis: Vec3, axis: Vec3, slack: f64) -> bool {
    let from = (point - on_axis) - axis * (point - on_axis).dot(axis);
    direction.dot(from) < -slack * direction.len() * from.len()
}

/// The radius of the cone with its apex at `apex`, about the unit `axis`, of half angle
/// `half_angle` (radians), where the box `min`..`max` reaches farthest along the half of the
/// cone that `on` lies on: the half along `axis` where `on` is level with the apex or past it
/// that way, else the half along `-axis`. That is how far the box reaches that way from the apex
/// ([`span_along`]; 0 where all of it is behind the apex) times the tangent of the half angle.
/// The widest the cone is anywhere in the box, on that half.
#[must_use]
pub fn cone_radius_within(apex: Vec3, axis: Vec3, half_angle: f64, on: Vec3, min: Vec3, max: Vec3) -> f64 {
    let way = if (on - apex).dot(axis) >= 0.0 { axis } else { -axis };
    let [_, far] = span_along(min, max, apex, way);
    far.max(0.0) * half_angle.det_tan()
}

/// The point of the line through `through` along `axis` nearest the line of the ray from
/// `origin` along `direction`, no farther than `reach` from `through`: where a pointer's ray
/// through the view crosses an axis line drawn through a point. `axis` and `direction` need not
/// be unit. `None` for an axis or a direction of no length ([`Vec3Geom::normalized`]), for an
/// axis whose direction is within `end_on` of the ray's (the absolute cosine of the angle
/// between them is `end_on` or more: the axis is seen end on, as a dot), and for numbers that
/// are not finite.
///
/// The nearest point is scx's (`line_line_closest_point`), held to `reach` either way.
#[must_use]
pub fn axis_line_nearest_ray(through: Vec3, axis: Vec3, origin: Vec3, direction: Vec3, end_on: f64, reach: f64) -> Option<Vec3> {
    let a = axis.normalized()?;
    let d = direction.normalized()?;
    let c = a.dot(d);
    // Also refuses a cosine that is not finite, and an `end_on` that is not a number.
    if !c.is_finite() || end_on.is_nan() || c.abs() >= end_on {
        return None;
    }
    let point = |p: Vec3| scx_num::vector3d::Point3::new(p.x, p.y, p.z);
    let way = |v: Vec3| scx_num::vector3d::Vec3::new(v.x, v.y, v.z);
    let (s, _) = scx_algo::geom::line::line_line_closest_point(point(through), way(a), point(origin), way(d))?;
    (s.is_finite() && reach.is_finite()).then(|| through + a * s.clamp(-reach.abs(), reach.abs()))
}

#[cfg(test)]
mod tests {
    use super::*;

    use solidcraft_math::PlaneGeom;

    /// Directions within the slack of square are square; (1, 0, 0) and (1, 1e-6, 0)/|..| are not.
    #[test]
    fn directions_are_square_within_the_slack() {
        let x = Vec3::new(1.0, 0.0, 0.0);
        assert!(is_square_to(x, Vec3::new(0.0, 1.0, 0.0), 0.0));
        assert!(is_square_to(x, Vec3::new(1e-10, 1.0, 0.0), 1e-9));
        assert!(!is_square_to(x, Vec3::new(1e-8, 1.0, 0.0), 1e-9));
        assert!(!is_square_to(x, x, 1e-9));
    }

    /// A direction slanted out of the xy plane runs along its shadow there; one along the normal
    /// runs nowhere.
    #[test]
    fn a_direction_runs_in_a_plane_along_its_shadow() {
        let plane = Plane::from_normal(Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0)).unwrap();
        let d = plane.dir_to_world(Vec2::new(3.0, 4.0)) + plane.normal() * 7.0;
        let run = direction_in_plane(&plane, d).unwrap();
        assert!((run.x - 0.6).abs() < 1e-15 && (run.y - 0.8).abs() < 1e-15, "{run:?}");
        assert_eq!(direction_in_plane(&plane, plane.normal() * 5.0), None);
    }

    /// Points round a circle about the z axis turn by a full turn each way they go, whatever the
    /// axis's height or the circle's radius; half a circle by half a turn; and points that go out
    /// and back across a quarter by nothing.
    #[test]
    fn a_run_of_points_turns_round_an_axis() {
        let (on_axis, axis, zero) = (Vec3::new(1.0, 2.0, -5.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0));
        let round = |from: f64, to: f64, n: u32| -> Vec<Vec3> {
            (0..=n)
                .map(|k| {
                    let a = from + (to - from) * f64::from(k) / f64::from(n);
                    Vec3::new(1.0 + 3.0 * a.det_cos(), 2.0 + 3.0 * a.det_sin(), 7.0)
                })
                .collect()
        };
        let once = winding_turn(&round(0.0, TAU, 16), on_axis, axis, zero);
        assert!((once - TAU).abs() < 1e-12, "{once}");
        let back = winding_turn(&round(TAU, 0.0, 16), on_axis, axis, zero);
        assert!((back + TAU).abs() < 1e-12, "{back}");
        let half = winding_turn(&round(1.0, 1.0 + PI, 8), on_axis, axis, zero);
        assert!((half - PI).abs() < 1e-12, "{half}");
        let mut there_and_back = round(0.0, 1.5, 4);
        there_and_back.extend(round(1.5, 0.0, 4));
        assert!(winding_turn(&there_and_back, on_axis, axis, zero).abs() < 1e-12);
        assert_eq!(winding_turn(&round(0.0, 1.0, 1)[..1], on_axis, axis, zero), 0.0);
    }

    /// Points reach along an axis by their offsets along its unit direction, however long the
    /// axis is given.
    #[test]
    fn points_reach_along_an_axis() {
        let points = [Vec3::new(4.0, 9.0, 1.0), Vec3::new(-2.0, 0.0, 3.0), Vec3::new(0.0, -1.0, 2.5)];
        let on_axis = Vec3::new(0.0, 0.0, 2.0);
        let span = span_along_axis(&points, on_axis, Vec3::new(0.0, 0.0, 10.0));
        assert_eq!(span, Some([-1.0, 1.0]));
        assert_eq!(span_along_axis(&points, on_axis, Vec3::new(-2.0, 0.0, 0.0)), Some([-4.0, 2.0]));
        assert_eq!(span_along_axis(&[], on_axis, Vec3::new(0.0, 0.0, 1.0)), None);
        assert_eq!(span_along_axis(&points, on_axis, Vec3::ZERO), None);
    }

    /// On a hole's wall about the z axis the normal out of the material points to the axis; on a
    /// boss's, away from it; a direction along the axis, or a point on it, points to it nowhere.
    #[test]
    fn a_direction_at_a_point_points_to_an_axis() {
        let (on_axis, axis) = (Vec3::new(1.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
        let wall = Vec3::new(4.0, 1.0, 6.0);
        let inward = Vec3::new(-1.0, 0.0, 0.0);
        assert!(points_to_axis(inward, wall, on_axis, axis, 1e-6));
        assert!(!points_to_axis(-inward, wall, on_axis, axis, 1e-6));
        assert!(!points_to_axis(axis, wall, on_axis, axis, 1e-6));
        // Barely past square: below the slack's cosine, not past it.
        let slanted = Vec3::new(-1e-7, 1.0, 0.0);
        assert!(!points_to_axis(slanted, wall, on_axis, axis, 1e-6));
        assert!(points_to_axis(slanted, wall, on_axis, axis, 1e-8));
        assert!(!points_to_axis(inward, Vec3::new(1.0, 1.0, 9.0), on_axis, axis, 1e-6));
    }

    /// A cone of half angle 45° with its apex at the origin about z, in the box -1..1 by -1..1 by
    /// -2..3: 3 wide on the half above the apex, 2 on the half below; a box all below the apex has
    /// none of the half above.
    #[test]
    fn a_cone_is_as_wide_as_the_box_reaches_along_its_half() {
        let (apex, axis, half) = (Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), PI / 4.0);
        let (min, max) = (Vec3::new(-1.0, -1.0, -2.0), Vec3::new(1.0, 1.0, 3.0));
        let up = cone_radius_within(apex, axis, half, Vec3::new(0.5, 0.0, 0.5), min, max);
        assert!((up - 3.0).abs() < 1e-15, "{up}");
        let down = cone_radius_within(apex, axis, half, Vec3::new(0.5, 0.0, -0.5), min, max);
        assert!((down - 2.0).abs() < 1e-15, "{down}");
        let below = Vec3::new(1.0, 1.0, -1.0);
        let none = cone_radius_within(apex, axis, half, Vec3::new(0.0, 0.5, 1.0), min, below);
        assert_eq!(none, 0.0);
    }

    /// The cone's width is the most over the box's corners of how far each is along the half,
    /// bit for bit, as a caller that took the corners one by one had it.
    #[test]
    fn a_cone_is_as_wide_as_its_farthest_box_corner() {
        let (apex, axis) = (Vec3::new(0.3, -1.7, 2.9), Vec3::new(0.6, 0.0, 0.8));
        let (min, max) = (Vec3::new(-3.1, -2.2, 0.4), Vec3::new(5.3, 1.9, 7.7));
        for on in [Vec3::new(4.0, 0.0, 6.0), Vec3::new(-4.0, 0.0, -6.0)] {
            let way = if (on - apex).dot(axis) >= 0.0 { axis } else { -axis };
            let corners = (0..8).map(|k| Vec3::new([min.x, max.x][k & 1], [min.y, max.y][(k >> 1) & 1], [min.z, max.z][k >> 2]));
            let far = corners.map(|c| (c - apex).dot(way)).fold(0.0, f64::max);
            let width = cone_radius_within(apex, axis, 0.3, on, min, max);
            assert_eq!(width.to_bits(), (far * 0.3_f64.det_tan()).to_bits());
        }
    }

    /// The Z line through (1, 2, 3), seen by a ray along -Y from (5, 10, 7): the nearest point
    /// of the line is level with the ray, (1, 2, 7). Held to a reach of 2 it stops at (1, 2, 5).
    /// A ray along Z sees the line end on; so does one within the cosine limit of it.
    #[test]
    fn an_axis_line_meets_the_ray_where_the_two_pass_nearest() {
        let v = Vec3::new;
        let (through, z) = (v(1., 2., 3.), v(0., 0., 2.));
        let near = |o, d, reach| axis_line_nearest_ray(through, z, o, d, 0.999, reach);
        assert_eq!(near(v(5., 10., 7.), v(0., -3., 0.), 1e6), Some(v(1., 2., 7.)));
        assert_eq!(near(v(5., 10., 7.), v(0., -3., 0.), 2.), Some(v(1., 2., 5.)));
        assert_eq!(near(v(5., 10., 7.), v(0., 0., -1.), 1e6), None);
        assert_eq!(near(v(5., 10., 7.), v(0.01, 0., 1.), 1e6), None);
        assert_eq!(near(v(5., 10., 7.), v(0., 0., 0.), 1e6), None);
        assert_eq!(near(v(f64::NAN, 10., 7.), v(0., -1., 0.), 1e6), None);
    }

    /// A circle of radius 50 round z about (10, 0, 5) reaches x = 60 and x = -40; along (0, 1, 1)
    /// only the part in its plane counts, so it reaches (10, 50, 5). Along the axis every point is
    /// as far, and a direction with no length, no radius or a number not finite gives none.
    #[test]
    fn a_circles_extreme_is_its_radius_out_along_the_direction_square_to_its_axis() {
        let v = Vec3::new;
        let centre = v(10., 0., 5.);
        let near = |axis, along, want: Vec3| {
            let p = circle_extreme(centre, axis, 50.0, along).unwrap();
            assert!(p.dist(want) < 1e-12, "{p:?} for {want:?}");
        };
        near(Vec3::Z, Vec3::X, v(60., 0., 5.));
        near(Vec3::Z, v(-3., 0., 0.), v(-40., 0., 5.));
        near(v(0., 0., 2.), v(0., 1., 1.), v(10., 50., 5.));
        assert_eq!(circle_extreme(centre, Vec3::Z, 50.0, Vec3::Z), None);
        assert_eq!(circle_extreme(centre, Vec3::Z, 50.0, Vec3::ZERO), None);
        assert_eq!(circle_extreme(centre, Vec3::ZERO, 50.0, Vec3::X), None);
        assert_eq!(circle_extreme(centre, Vec3::Z, 0.0, Vec3::X), None);
        assert_eq!(circle_extreme(v(f64::NAN, 0., 0.), Vec3::Z, 50.0, Vec3::X), None);
        assert_eq!(circle_extreme(centre, Vec3::Z, f64::INFINITY, Vec3::X), None);
    }
}
