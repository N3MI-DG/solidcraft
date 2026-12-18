//! Sweeps and lofts on scx through the router, against solidcore and closed forms.
//! `cargo test -p solidcraft-kernel-scx --test sweep -- --nocapture`.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::collections::BTreeSet;
use std::f64::consts::PI;
use std::sync::Arc;

use solidcraft_kernel::history::FaceOrigin;
use solidcraft_kernel::scx::{NAME, ScxKernel};
use solidcraft_kernel::{Body, PathSeg, held_kernel};
use solidcraft_kernel_api::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

fn on_scx(b: &Body) -> bool {
    b.held_body().is_some_and(|h| h.backend().0 == NAME)
}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop2 {
    Loop2::polygon(&[Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)])
}

fn region(outer: Loop2) -> Region2 {
    Region2 { outer, holes: Vec::new() }
}

/// The origins of every face, as a set of sorted lists: what names the faces.
fn roles(b: &Body) -> BTreeSet<Vec<String>> {
    let h = b.history().expect("a history");
    h.faces
        .iter()
        .map(|f| {
            let mut o: Vec<String> = f.origins.iter().map(|o| format!("{o:?}")).collect();
            o.sort();
            o
        })
        .collect()
}

/// `make` on scx: scx holds its body, every face has a role, and the volume is `truth` (when
/// given). (It was compared against solidcore's body too, which is gone.)
fn same(what: &str, truth: Option<f64>, make: impl Fn() -> Body) -> Body {
    let scx = make();
    assert!(on_scx(&scx), "{what}: scx holds it");
    let a = scx.volume_at(1e-9).unwrap();
    if let Some(t) = truth {
        assert!((a - t).abs() <= 1e-6 * t.abs().max(1.0), "{what}: volume {a} vs {t}");
    }
    assert!(roles(&scx).iter().all(|o| !o.is_empty()), "{what}: a face with no role");
    scx
}

#[test]
fn a_square_swept_along_a_line_is_a_box() {
    let made = same("square along a line", Some(10.0 * 6.0 * 30.0), || {
        solidcraft_kernel::sweep(&Plane::XY, &region(rect(0.0, 0.0, 10.0, 6.0)), &[PathSeg::Line { a: v(0.0, 0.0, 0.0), b: v(0.0, 0.0, 30.0) }])
            .unwrap()
    });
    assert_eq!(made.face_count(), 6);
    let h = made.history().unwrap();
    assert!(h.faces.iter().any(|f| f.origins == [FaceOrigin::Cap { end: true }]));
    assert!(h.faces.iter().any(|f| f.origins == [FaceOrigin::Profile { segment: 3 }]));
}

#[test]
fn a_square_swept_down_against_its_normal() {
    same("square along -z", Some(10.0 * 6.0 * 30.0), || {
        solidcraft_kernel::sweep(&Plane::XY, &region(rect(-5.0, -3.0, 5.0, 3.0)), &[PathSeg::Line { a: v(0.0, 0.0, 0.0), b: v(0.0, 0.0, -30.0) }])
            .unwrap()
    });
}

#[test]
fn a_ring_swept_along_a_line_and_a_bend() {
    let r = 20.0;
    let ring = Region2 { outer: Loop2::circle(Vec2::ZERO, 5.0), holes: vec![Loop2::circle(Vec2::ZERO, 3.0)] };
    let path = [
        PathSeg::Line { a: v(0.0, 0.0, 0.0), b: v(0.0, 0.0, 40.0) },
        PathSeg::Arc { a: v(0.0, 0.0, 40.0), center: v(r, 0.0, 40.0), axis: v(0.0, 1.0, 0.0), angle: PI / 2.0 },
    ];
    let length = 40.0 + r * PI / 2.0;
    same("ring along a line and a bend", Some(PI * (25.0 - 9.0) * length), || solidcraft_kernel::sweep(&Plane::XY, &ring, &path).unwrap());
}

#[test]
fn a_rectangle_swept_round_a_mitred_corner() {
    let path = [PathSeg::Line { a: v(0.0, 0.0, 0.0), b: v(0.0, 0.0, 30.0) }, PathSeg::Line { a: v(0.0, 0.0, 30.0), b: v(40.0, 0.0, 30.0) }];
    // A centred profile: the mitre's two halves trade volume, so the volume is the area times the
    // centreline's length.
    same("rectangle round a corner", Some(8.0 * 4.0 * 70.0), || {
        solidcraft_kernel::sweep(&Plane::XY, &region(rect(-4.0, -2.0, 4.0, 2.0)), &path).unwrap()
    });
}

#[test]
fn a_twisted_square_keeps_its_volume() {
    // scx holds a twisted wall as a procedural surface.
    let ctl = solidcraft_kernel::SweepControl { twist: PI / 2.0, ..Default::default() };
    let made = held_kernel::with(Arc::new(ScxKernel), || {
        solidcraft_kernel::sweep_with(
            &Plane::XY,
            &region(rect(-5.0, -5.0, 5.0, 5.0)),
            &[PathSeg::Line { a: v(0.0, 0.0, 0.0), b: v(0.0, 0.0, 30.0) }],
            &ctl,
        )
    });
    let made = made.unwrap();
    assert!(on_scx(&made));
    let vol = made.volume_at(1e-9).unwrap();
    assert!((vol - 3000.0).abs() <= 1e-6 * 3000.0, "{vol}");
}

#[test]
fn a_helix_is_made() {
    let xz = Plane::XZ;
    // A square wire 2 x 1 at radius 10..12 (sketch x is world x, sketch y is world -z): scx's
    // screw wall is procedural.
    let wire = region(rect(10.0, -1.0, 12.0, 0.0));
    let made = held_kernel::with(Arc::new(ScxKernel), || solidcraft_kernel::sweep_helix(&xz, &wire, v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 3.0, 2.0));
    assert!(on_scx(&made.unwrap()));
}

#[test]
fn a_loft_between_two_squares_is_a_frustum() {
    let sections = [(Plane::XY, rect(-5.0, -5.0, 5.0, 5.0)), (Plane { origin: v(0.0, 0.0, 10.0), ..Plane::XY }, rect(-3.0, -3.0, 3.0, 3.0))];
    same("loft square to square", Some(10.0 / 3.0 * (100.0 + 36.0 + 60.0)), || solidcraft_kernel::loft(&sections).unwrap());
}

#[test]
fn a_loft_to_a_point_is_a_pyramid() {
    let made = held_kernel::with(Arc::new(ScxKernel), || {
        solidcraft_kernel::loft_to_point(&Plane::XY, &rect(-5.0, -5.0, 5.0, 5.0), v(0.0, 0.0, 15.0)).unwrap()
    });
    println!("pyramid: on scx {}, volume {:?}", on_scx(&made), made.volume_at(1e-9));
    assert!((made.volume_at(1e-9).unwrap() - 500.0).abs() < 1e-6 * 500.0);
}

/// A profile with a cubic side swept straight: a prism of the profile's area times the run,
/// with a face per segment and two caps. The area (Green's theorem, exact): the 10 × 8
/// rectangle and the cubic's bulge of 0.3, so 80.3 × 30 = 2409.
#[test]
fn a_profile_with_a_cubic_sweeps_into_its_prism() {
    let lp = Loop2 {
        segs: vec![
            Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(10.0, 0.0) },
            Seg2::Cubic { p0: Vec2::new(10.0, 0.0), p1: Vec2::new(12.0, 3.0), p2: Vec2::new(8.0, 6.0), p3: Vec2::new(10.0, 8.0) },
            Seg2::Line { a: Vec2::new(10.0, 8.0), b: Vec2::new(0.0, 8.0) },
            Seg2::Line { a: Vec2::new(0.0, 8.0), b: Vec2::new(0.0, 0.0) },
        ],
    };
    let made = held_kernel::with(Arc::new(ScxKernel), || {
        same("cubic profile along a line", Some(80.3 * 30.0), || {
            solidcraft_kernel::sweep(&Plane::XY, &region(lp.clone()), &[PathSeg::Line { a: v(0.0, 0.0, 0.0), b: v(0.0, 0.0, 30.0) }]).unwrap()
        })
    });
    assert_eq!(made.face_count(), 6);
}

/// A loft between sections of different segment counts (a square to a triangle): scx pairs
/// them and names each wall by the segments of each section it runs over (gap 26).
#[test]
fn a_loft_between_unlike_sections_names_its_walls() {
    let tri = Loop2::polygon(&[Vec2::new(-4.0, -3.0), Vec2::new(4.0, -3.0), Vec2::new(0.0, 4.0)]);
    let sections = [(Plane::XY, rect(-5.0, -5.0, 5.0, 5.0)), (Plane { origin: v(0.0, 0.0, 10.0), ..Plane::XY }, tri)];
    same("square to triangle", None, || solidcraft_kernel::loft(&sections).unwrap());
}
