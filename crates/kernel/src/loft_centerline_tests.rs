//! A loft along a centerline (#20229), checked against analytic solids: equal circles along a
//! quarter and a half circle make that part of a torus, a straight centerline leaves the plain
//! loft, and a centerline the loft cannot follow is refused.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::PI;

use solidcraft_values::{Loop2, Plane, Seg2, Vec2, Vec3};

use crate::{KernelError, PathSeg, loft, loft_along_centerline, measure};

/// The radius of the bends.
const R: f64 = 20.0;

fn circle(r: f64) -> Loop2 {
    Loop2::circle(Vec2::ZERO, r)
}

/// A sketch plane standing on the XY plane at `origin`, its x along `x` and its y up.
fn standing(origin: Vec3, x: Vec3) -> Plane {
    Plane { origin, x, y: Vec3::Z }
}

/// The arc of radius [`R`] about the z axis from `(R, 0, 0)`, turning by `angle`.
fn bend(angle: f64) -> Vec<PathSeg> {
    vec![PathSeg::Arc { a: Vec3::new(R, 0.0, 0.0), center: Vec3::ZERO, axis: Vec3::Z, angle }]
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs()
}

/// How far `p` is from the nearest face of the body.
fn off(b: &crate::Body, p: Vec3) -> f64 {
    let body = b.scx().unwrap();
    let faces: Vec<scx_brep::FaceId> = body.faces().map(|f| f.id()).collect();
    let mut budget = scx_num::budget::Budget::unlimited();
    let stop = scx_num::budget::Stop::new();
    let near = scx_bodyq::closest_to_point(body, &faces, &[], crate::loft_shape::xp(p), &mut budget, &stop).unwrap();
    near.map_or(f64::INFINITY, |n| n.distance.mm())
}

/// Circles of radius 5 at the two ends of a quarter circle of radius 20, each square to it:
/// every section between is the same circle square to the centerline, so the solid is a
/// quarter of the torus, `pi r^2 * (pi R / 2) = 250 pi^2` (to the accuracy of its fitted
/// circles), and the torus's outermost point halfway round is on it.
#[test]
fn equal_circles_along_a_quarter_circle_make_a_quarter_torus() {
    let sections = [(standing(Vec3::new(R, 0.0, 0.0), Vec3::X), circle(5.0)), (standing(Vec3::new(0.0, R, 0.0), Vec3::Y), circle(5.0))];
    let b = loft_along_centerline(&sections, &bend(PI / 2.0), false).unwrap();
    let m = measure(&b).unwrap();
    assert!(close(m.volume, 250.0 * PI * PI, 1e-3), "volume {} vs {}", m.volume, 250.0 * PI * PI);
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let d = off(&b, Vec3::new((R + 5.0) * s, (R + 5.0) * s, 0.0));
    assert!(d <= 1e-3, "{d}");
}

/// A U bend: both circles are drawn on the same plane, 40 apart, and the centerline is the
/// half circle between their middles. In space the two sections face opposite ways along the
/// centerline; paired along the straightened centerline they make half of the torus,
/// `pi r^2 * pi R = 500 pi^2`. The plain loft refuses these sections: they span no volume.
#[test]
fn circles_on_one_plane_joined_by_a_half_circle_make_half_a_torus() {
    let sections = [(standing(Vec3::new(R, 0.0, 0.0), Vec3::X), circle(5.0)), (standing(Vec3::new(-R, 0.0, 0.0), Vec3::X), circle(5.0))];
    assert!(loft(&sections).is_err());
    let b = loft_along_centerline(&sections, &bend(PI), false).unwrap();
    let m = measure(&b).unwrap();
    assert!(close(m.volume, 500.0 * PI * PI, 1e-3), "volume {} vs {}", m.volume, 500.0 * PI * PI);
    // The top of the bend, the farthest point from both sections.
    let d = off(&b, Vec3::new(0.0, R + 5.0, 0.0));
    assert!(d <= 1e-3, "{d}");
}

/// A straight centerline never turns the sections, so the loft is the plain loft: a cone
/// frustum between circles of radius 10 and 5, 40 apart, `pi h (r0^2 + r0 r1 + r1^2) / 3`. The
/// centerline runs beside the circles' middles and on past both sections.
#[test]
fn a_straight_centerline_leaves_the_plain_loft() {
    let at = |z: f64| Plane { origin: Vec3::new(0.0, 0.0, z), x: Vec3::X, y: Vec3::Y };
    let sections = [(at(0.0), circle(10.0)), (at(40.0), circle(5.0))];
    let line = [PathSeg::Line { a: Vec3::new(3.0, 0.0, -5.0), b: Vec3::new(3.0, 0.0, 50.0) }];
    let m = measure(&loft_along_centerline(&sections, &line, false).unwrap()).unwrap();
    let plain = measure(&loft(&sections).unwrap()).unwrap();
    let cone = PI * 40.0 * 175.0 / 3.0;
    assert!(close(m.volume, cone, 1e-3), "volume {} vs {cone}", m.volume);
    assert!(close(m.volume, plain.volume, 1e-6), "{} vs the plain loft's {}", m.volume, plain.volume);
}

/// The surface along a centerline is the solid's walls: the same walls in the same order, from the
/// same section segments and facing the same way, and the solid's area less its two ends. A square
/// of side 6 to one of side 4 round a quarter circle, and straight up beside their middles.
#[test]
fn a_sheet_along_a_centerline_is_the_solids_walls() {
    use solidcraft_kernel_api::history::FaceOrigin;
    let square = |r: f64| Loop2::polygon(&[Vec2::new(-r, -r), Vec2::new(r, -r), Vec2::new(r, r), Vec2::new(-r, r)]);
    let at = |z: f64| Plane { origin: Vec3::new(0.0, 0.0, z), x: Vec3::X, y: Vec3::Y };
    let bent = [(standing(Vec3::new(R, 0.0, 0.0), Vec3::X), square(3.0)), (standing(Vec3::new(0.0, R, 0.0), Vec3::Y), square(2.0))];
    let level = [(at(0.0), square(3.0)), (at(40.0), square(2.0))];
    let line = vec![PathSeg::Line { a: Vec3::new(1.0, 0.0, -5.0), b: Vec3::new(1.0, 0.0, 50.0) }];
    for (sections, path) in [(&bent, bend(PI / 2.0)), (&level, line)] {
        let solid = loft_along_centerline(sections, &path, false).unwrap();
        let sheet = crate::loft_sheet_along_centerline(sections, &path, false).unwrap();
        assert!(sheet.is_surface() && crate::failing_check(&sheet).unwrap().passed(), "{:?}", crate::failing_check(&sheet));
        let origins = |b: &crate::Body| -> Vec<Vec<FaceOrigin>> { b.history().unwrap().faces.iter().map(|f| f.origins.clone()).collect() };
        let is_end = |o: &Vec<FaceOrigin>| o.iter().any(|o| matches!(o, FaceOrigin::Cap { .. }));
        let of_solid = origins(&solid);
        let ends: Vec<usize> = (0..of_solid.len()).filter(|&i| is_end(&of_solid[i])).collect();
        assert_eq!((ends.len(), of_solid.len()), (2, 6));
        assert_eq!(origins(&sheet), of_solid.iter().filter(|o| !is_end(o)).cloned().collect::<Vec<_>>());
        let walls = crate::surfaces::remove_faces(&solid, &ends).unwrap();
        let facings = crate::sheet_facings(&walls, &sheet);
        assert!(facings.turned.is_empty() && facings.unavailable.is_empty(), "{facings:?}");
        let area = |b: &crate::Body| measure(b).unwrap().area;
        assert!(close(area(&sheet), area(&solid) - 36.0 - 16.0, 1e-9), "{} of {}", area(&sheet), area(&solid));
    }
}

/// Refused, saying why: a centerline that stops short of the last section's plane, one with a
/// corner, and one with a spline in it.
#[test]
fn a_centerline_the_loft_cannot_follow_is_refused() {
    let sections = [(standing(Vec3::new(R, 0.0, 0.0), Vec3::X), circle(5.0)), (standing(Vec3::new(0.0, R, 0.0), Vec3::Y), circle(5.0))];
    let said = |centerline: &[PathSeg]| match loft_along_centerline(&sections, centerline, false) {
        Err(KernelError::Invalid(why)) => why,
        Err(e) => panic!("{e}"),
        Ok(_) => panic!("the loft was built"),
    };
    let short = said(&bend(1.0));
    assert!(short.contains("does not reach a section's plane"), "{short}");
    let corner = Vec3::new(R, R, 0.0);
    let cornered = said(&[PathSeg::Line { a: Vec3::new(R, 0.0, 0.0), b: corner }, PathSeg::Line { a: corner, b: Vec3::new(0.0, R, 0.0) }]);
    assert!(cornered.contains("a centerline with a corner"), "{cornered}");
    let spline = Seg2::Line { a: Vec2::ZERO, b: Vec2::new(1.0, 0.0) };
    // scx has no frame along a spline centerline: the gap, listed as unported.
    let splined =
        loft_along_centerline(&sections, &[PathSeg::Curve { plane: Plane::XY, seg: spline }], false).err().map(|e| e.to_string()).unwrap_or_default();
    assert!(splined.contains("unported") && splined.contains("spline centerline"), "{splined}");
}
