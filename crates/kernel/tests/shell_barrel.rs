//! #2421: shelling a circular-meridian barrel must retain its curved wall through the rim.

use solidcraft_math::det;
use solidcraft_math::det::DetMath;
use solidcraft_geom::prelude::*;
use std::f64::consts::PI;

use solidcraft_kernel::history::FaceOrigin;
use solidcraft_kernel::*;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

const RADIUS: f64 = 24.0;
const CENTRE: f64 = -10.0;
const HALF_HEIGHT: f64 = 13.4;

fn barrel() -> Body {
    let angle = (HALF_HEIGHT / RADIUS).det_asin();
    let end_radius = CENTRE + RADIUS * angle.det_cos();
    let region = Region2 {
        outer: Loop2 {
            segs: vec![
                Seg2::Line { a: Vec2::ZERO, b: Vec2::new(end_radius, 0.0) },
                Seg2::Arc { center: Vec2::new(CENTRE, HALF_HEIGHT), radius: RADIUS, start: -angle, sweep: 2.0 * angle },
                Seg2::Line { a: Vec2::new(end_radius, 2.0 * HALF_HEIGHT), b: Vec2::new(0.0, 2.0 * HALF_HEIGHT) },
                Seg2::Line { a: Vec2::new(0.0, 2.0 * HALF_HEIGHT), b: Vec2::ZERO },
            ],
        },
        holes: vec![],
    };
    let plane = Plane::new(Vec3::ZERO, Vec3::X, Vec3::Z).unwrap();
    revolve(&plane, &[region], Vec2::ZERO, Vec2::Y, 2.0 * PI).unwrap().pop().unwrap()
}

// Integral of pi * (CENTRE + sqrt(r^2 - (z-HALF_HEIGHT)^2))^2.
fn integral(r: f64, z: f64) -> f64 {
    let u = z - HALF_HEIGHT;
    PI * ((CENTRE * CENTRE + r * r) * u - u.det_powi(3) / 3.0 + CENTRE * (u * (r * r - u * u).sqrt() + r * r * (u / r).det_asin()))
}

fn check_volume(body: &Body, lo: f64, hi: f64) {
    let want = integral(RADIUS, 2.0 * HALF_HEIGHT) - integral(RADIUS, 0.0) - (integral(RADIUS - 2.0, hi) - integral(RADIUS - 2.0, lo));
    let volume = measure(body).unwrap().volume;
    assert!((volume - want).abs() < want * 1e-3, "{volume} vs {want}");
}

#[test]
fn shell_of_a_revolved_barrel() {
    let barrel = barrel();
    // The side is the inner (lemon) zone of a spindle torus: a torus surface describes only its
    // outer zone, so the side is the exact rational surface of revolution of the arc. Two flat
    // caps and that side; the solid is the closed-form barrel, 14 mm round at mid height (`contains` asks the display mesh, so a margin round it).
    assert_eq!(barrel.face_count(), 3);
    let planes = (0..barrel.face_count()).filter(|i| matches!(face_surface(&barrel, *i), Some(FaceSurface::Plane { .. }))).count();
    assert_eq!(planes, 2, "two caps and the curved side");
    let full = integral(RADIUS, 2.0 * HALF_HEIGHT) - integral(RADIUS, 0.0);
    let volume = measure(&barrel).unwrap().volume;
    assert!((volume - full).abs() < full * 1e-3, "{volume} vs {full}");
    for turn in [0.0, 1.0, 2.5, 4.0] {
        let (c, s) = (det::cos(turn), det::sin(turn));
        assert!(
            barrel.classify_point(Vec3::new(13.8 * c, 13.8 * s, HALF_HEIGHT)).unwrap() == solidcraft_kernel::PointClass::Inside
                && barrel.classify_point(Vec3::new(14.2 * c, 14.2 * s, HALF_HEIGHT)).unwrap() == solidcraft_kernel::PointClass::Outside
        );
    }
    let result = shell(&barrel, &[Vec3::new(0.0, 0.0, 2.0 * HALF_HEIGHT)], 2.0).unwrap();
    assert!(result.validity().is_empty(), "{:?}", result.validity());
    assert_eq!(result.shell_count(), 1);
    let mesh = result.mesh(&crate::MeshTolerance::chord(0.005)).unwrap();
    assert!(mesh.contains(Vec3::new(0.0, 0.0, 1.0)), "closed floor");
    assert!(!mesh.contains(Vec3::new(0.0, 0.0, 3.0)), "open cavity");
    assert!(mesh.contains(Vec3::new(13.0, 0.0, HALF_HEIGHT)), "barrel wall");
    assert!(!mesh.contains(Vec3::new(11.0, 0.0, HALF_HEIGHT)), "inside wall");
    assert!(mesh.contains(Vec3::new(8.0, 0.0, 26.7)), "curved wall reaches the rim without a cylindrical lip cutting it away");
    check_volume(&result, 2.0, 2.0 * HALF_HEIGHT);
    let history = result.history().expect("exact shell face history");
    assert_eq!(history.operands, 1);
    // The inner wall and the inner floor, offsets of the barrel's side and bottom (the top opened).
    assert_eq!(history.faces.iter().filter(|f| matches!(f.origins.as_slice(), [FaceOrigin::Offset { operand: 0, .. }])).count(), 2);
    let step = step_export(&[&result], "barrel shell").unwrap();
    let imported = step_import(&step).unwrap();
    assert_eq!(imported.bodies.len(), 1);
    let round_trip = &imported.bodies.first().unwrap().body;
    assert!(round_trip.validity().is_empty());
    check_volume(round_trip, 2.0, 2.0 * HALF_HEIGHT);
}

/// Test change (behaviour decision 52): this asserted a shell of 11 opening the bottom cap is
/// refused, as the pin refuses it (LoopGapUncertified, a bug of the pin's). scx builds it, and the
/// body is right. Offset 11 inwards, the side is the arc of radius 24 - 11 = 13 about the same
/// centre (x = -10 + sqrt(13^2 - u^2), u = z - 13.4), which stays off the axis only for
/// |u| < sqrt(13^2 - 10^2) = sqrt(69): a lemon, tip on the axis at z = 13.4 - sqrt(69) = 5.09,
/// 5.09 above the opened bottom cap, so the opening never reaches the cavity. The top cap,
/// offset 11 down, is the plane z = 26.8 - 11 = 15.8 (u = 2.4). The cavity is the lemon from its
/// lower tip to that plane, closed inside the barrel: the integral of pi x(u)^2 over
/// [-sqrt(69), 2.4] ([`integral`] at r = 13), 194.407413 mm3, and the body is the barrel,
/// 13673.689217 mm3, less it: 13479.281804 mm3. The surfaces are exact (planes and the arc's
/// surfaces of revolution), so the body's volume is that up to scx's integration accuracy
/// (1e-9 of it, `measure`), plus the closed form's rounding (under 1e-12 of it). A shell of 24
/// leaves no side at all (radius 0) and is still refused.
#[test]
fn barrel_shell_opens_either_or_both_caps_keeps_a_lemon_void_at_11_and_refuses_a_vanished_cavity() {
    let barrel = barrel();
    for both in [false, true] {
        let mut opened = vec![Vec3::ZERO];
        if both {
            opened.push(Vec3::new(0.0, 0.0, 2.0 * HALF_HEIGHT));
        }
        let result = shell(&barrel, &opened, 2.0).unwrap();
        assert!(result.validity().is_empty());
        let mesh = result.mesh(&crate::MeshTolerance::chord(0.005)).unwrap();
        assert!(!mesh.contains(Vec3::new(0.0, 0.0, 1.0)));
        assert_eq!(mesh.contains(Vec3::new(0.0, 0.0, 25.8)), !both);
        check_volume(&result, 0.0, 2.0 * HALF_HEIGHT - if both { 0.0 } else { 2.0 });
    }
    let void = shell(&barrel, &[Vec3::ZERO], 11.0).unwrap();
    assert!(void.validity().is_empty(), "{:?}", void.validity());
    assert_eq!(solidcraft_kernel::full_check_findings(&void).unwrap(), None, "Full check");
    let tip = HALF_HEIGHT - 69.0_f64.sqrt();
    let lemon = integral(RADIUS - 11.0, 2.0 * HALF_HEIGHT - 11.0) - integral(RADIUS - 11.0, tip);
    let want = integral(RADIUS, 2.0 * HALF_HEIGHT) - integral(RADIUS, 0.0) - lemon;
    let volume = measure(&void).unwrap().volume;
    assert!((volume - want).abs() <= (1e-9 + 1e-12) * want, "{volume} vs {want} (the lemon {lemon})");
    // Material below the lemon's tip and round it; the lemon's middle (3 mm round at z = 13.4) empty.
    assert_eq!(void.classify_point(Vec3::new(0.0, 0.0, 2.5)).unwrap(), PointClass::Inside, "below the tip");
    assert_eq!(void.classify_point(Vec3::new(0.0, 0.0, HALF_HEIGHT)).unwrap(), PointClass::Outside, "in the lemon");
    assert_eq!(void.classify_point(Vec3::new(8.0, 0.0, HALF_HEIGHT)).unwrap(), PointClass::Inside, "round the lemon");
    assert!(shell(&barrel, &[Vec3::ZERO], 24.0).is_err());
}
