//! Sketch-based solids (extrude, tapered extrude, revolve) on scx through the router, each
//! compared with solidcore's: volume, face count, each face's history and construction source.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use solidcraft_math::det::DetMath as _;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use solidcraft_kernel::{Body, held_kernel};
use solidcraft_kernel_api::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use solidcraft_kernel::scx::{NAME, ScxKernel};

fn on_scx(b: &Body) -> bool {
    b.held_body().is_some_and(|h| h.backend().0 == NAME)
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * b.abs().max(1.0)
}

fn p(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop2 {
    Loop2::polygon(&[p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)])
}

/// The faces' histories (sorted origins) and sources (whether each has one), sorted: what the
/// names are made of, independent of face order.
fn signature(b: &Body) -> Vec<String> {
    let h = b.history().expect("a history");
    let sources = b.face_sources();
    let mut out: Vec<String> = h
        .faces
        .iter()
        .enumerate()
        .map(|(i, f)| {
            let src =
                sources.and_then(|s| s.get(i)).and_then(|s| s.as_ref()).map(|s| format!("{s:?}").split(['{', '(']).next().unwrap_or("").to_string());
            format!("{:?} {:?} {:?}", f.origins, f.change, src)
        })
        .collect();
    out.sort();
    out
}

fn compare(what: &str, make: impl Fn() -> Vec<Body>, volumes: &[f64]) {
    let theirs = make();
    let ours = held_kernel::with(Arc::new(ScxKernel), &make);
    assert_eq!(ours.len(), theirs.len(), "{what}: bodies");
    for (i, (a, b)) in ours.iter().zip(&theirs).enumerate() {
        assert!(on_scx(a), "{what}: scx made body {i} (fallbacks {:?})", held_kernel::unported_counts());
        let (va, vb) = (a.volume_at(1e-9).unwrap(), b.volume_at(1e-9).unwrap());
        assert!(close(va, vb), "{what}: volume {va} on scx, {vb} on solidcore");
        if let Some(v) = volumes.get(i) {
            assert!(close(va, *v), "{what}: volume {va}, closed form {v}");
        }
        assert_eq!(a.face_count(), b.face_count(), "{what}: faces");
        assert_eq!(a.edge_count(), b.edge_count(), "{what}: edges");
        assert_eq!(signature(a), signature(b), "{what}: history and sources");
    }
}

fn slot() -> Region2 {
    // A slot: two lines and two half circles, with a round hole.
    Region2 {
        outer: Loop2 {
            segs: vec![
                Seg2::Line { a: p(0.0, 0.0), b: p(20.0, 0.0) },
                Seg2::Arc { center: p(20.0, 5.0), radius: 5.0, start: -FRAC_PI_2, sweep: PI },
                Seg2::Line { a: p(20.0, 10.0), b: p(0.0, 10.0) },
                Seg2::Arc { center: p(0.0, 5.0), radius: 5.0, start: FRAC_PI_2, sweep: PI },
            ],
        },
        holes: vec![Loop2::circle(p(10.0, 5.0), 2.0)],
    }
}

#[test]
fn extrusions_match_solidcore() {
    let plane = Plane::XY;
    let box_r = Region2 { outer: rect(0.0, 0.0, 30.0, 20.0), holes: vec![rect(5.0, 5.0, 10.0, 10.0)] };
    compare("box with hole", || solidcraft_kernel::extrude(&plane, std::slice::from_ref(&box_r), 0.0, 7.0).unwrap(), &[(600.0 - 25.0) * 7.0]);
    compare("box down", || solidcraft_kernel::extrude(&plane, std::slice::from_ref(&box_r), 3.0, -4.0).unwrap(), &[(600.0 - 25.0) * 7.0]);
    let disc = Region2 { outer: Loop2::circle(p(3.0, 4.0), 5.0), holes: vec![] };
    compare("disc", || solidcraft_kernel::extrude(&plane, std::slice::from_ref(&disc), 0.0, 10.0).unwrap(), &[PI * 25.0 * 10.0]);
    let s = slot();
    let slot_area = 200.0 + PI * 25.0 - PI * 4.0;
    compare("slot", || solidcraft_kernel::extrude(&plane, std::slice::from_ref(&s), 0.0, 5.0).unwrap(), &[slot_area * 5.0]);
    let tilted = Plane { origin: Vec3::new(1.0, 2.0, 3.0), x: Vec3::new(0.0, 1.0, 0.0), y: Vec3::new(0.0, 0.0, 1.0) };
    compare("slot tilted", || solidcraft_kernel::extrude(&tilted, std::slice::from_ref(&s), -2.0, 5.0).unwrap(), &[slot_area * 7.0]);
    // Two regions apart, the second drawn clockwise.
    let two =
        [Region2 { outer: rect(0.0, 0.0, 5.0, 5.0), holes: vec![] }, Region2 { outer: rect(10.0, 0.0, 15.0, 5.0).reversed_loop(), holes: vec![] }];
    compare("two", || solidcraft_kernel::extrude(&plane, &two, 0.0, 2.0).unwrap(), &[50.0, 50.0]);
    // A side drawn in two collinear pieces: one face with Whole, two as drawn.
    let split_side = Region2 { outer: Loop2::polygon(&[p(0.0, 0.0), p(5.0, 0.0), p(10.0, 0.0), p(10.0, 4.0), p(0.0, 4.0)]), holes: vec![] };
    let no = |_: &Seg2, _: &Seg2| false;
    compare(
        "split side whole",
        || solidcraft_kernel::extrude_whole_sides(&plane, std::slice::from_ref(&split_side), 0.0, 3.0, &no).unwrap(),
        &[120.0],
    );
    compare("split side as drawn", || solidcraft_kernel::extrude(&plane, std::slice::from_ref(&split_side), 0.0, 3.0).unwrap(), &[120.0]);
    // An ellipse drawn as four conic quarters, each its own wall.
    let (a, b) = (6.0, 3.0);
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let ellipse = Region2 {
        outer: Loop2 {
            segs: vec![
                Seg2::Conic { a: p(a, 0.0), apex: p(a, b), b: p(0.0, b), w },
                Seg2::Conic { a: p(0.0, b), apex: p(-a, b), b: p(-a, 0.0), w },
                Seg2::Conic { a: p(-a, 0.0), apex: p(-a, -b), b: p(0.0, -b), w },
                Seg2::Conic { a: p(0.0, -b), apex: p(a, -b), b: p(a, 0.0), w },
            ],
        },
        holes: vec![],
    };
    compare("ellipse", || solidcraft_kernel::extrude(&plane, std::slice::from_ref(&ellipse), 0.0, 2.0).unwrap(), &[PI * a * b * 2.0]);
    println!("fallbacks: {:?}", held_kernel::unported_counts());
}

trait Reversed {
    fn reversed_loop(self) -> Loop2;
}
impl Reversed for Loop2 {
    fn reversed_loop(self) -> Loop2 {
        use solidcraft_geom::Loop2Geom;
        self.reversed()
    }
}

#[test]
fn revolutions_match_solidcore() {
    let plane = Plane::XY;
    // A rectangle beside the y axis: a tube.
    let ring = Region2 { outer: rect(2.0, 0.0, 5.0, 4.0), holes: vec![] };
    let tube = PI * (25.0 - 4.0) * 4.0;
    compare("tube", || solidcraft_kernel::revolve(&plane, std::slice::from_ref(&ring), p(0.0, 0.0), p(0.0, 1.0), TAU).unwrap(), &[tube]);
    compare(
        "quarter tube",
        || solidcraft_kernel::revolve(&plane, std::slice::from_ref(&ring), p(0.0, 0.0), p(0.0, 1.0), FRAC_PI_2).unwrap(),
        &[tube / 4.0],
    );
    compare(
        "quarter tube back",
        || solidcraft_kernel::revolve(&plane, std::slice::from_ref(&ring), p(0.0, 0.0), p(0.0, 1.0), -FRAC_PI_2).unwrap(),
        &[tube / 4.0],
    );
    // A profile on the axis: a cone with a flat top.
    let tri = Region2 { outer: Loop2::polygon(&[p(0.0, 0.0), p(3.0, 0.0), p(0.0, 6.0)]), holes: vec![] };
    compare(
        "cone",
        || solidcraft_kernel::revolve(&plane, std::slice::from_ref(&tri), p(0.0, 0.0), p(0.0, 1.0), TAU).unwrap(),
        &[PI * 9.0 * 6.0 / 3.0],
    );
    // The other side of the axis, about the x axis.
    let below = Region2 { outer: rect(0.0, -3.0, 4.0, -1.0), holes: vec![] };
    compare(
        "about x",
        || solidcraft_kernel::revolve(&plane, std::slice::from_ref(&below), p(0.0, 0.0), p(1.0, 0.0), PI).unwrap(),
        &[PI * (9.0 - 1.0) * 4.0 / 2.0],
    );
    // A half disc on the axis: a sphere.
    let half = Region2 {
        outer: Loop2 {
            segs: vec![Seg2::Arc { center: p(0.0, 0.0), radius: 3.0, start: -FRAC_PI_2, sweep: PI }, Seg2::Line { a: p(0.0, 3.0), b: p(0.0, -3.0) }],
        },
        holes: vec![],
    };
    compare(
        "sphere",
        || solidcraft_kernel::revolve(&plane, std::slice::from_ref(&half), p(0.0, 0.0), p(0.0, 1.0), TAU).unwrap(),
        &[4.0 / 3.0 * PI * 27.0],
    );
    println!("fallbacks: {:?}", held_kernel::unported_counts());
}

#[test]
fn tapered_extrusions_match_solidcore() {
    let plane = Plane::XY;
    let sq = Region2 { outer: rect(0.0, 0.0, 10.0, 10.0), holes: vec![] };
    let t = 5f64.to_radians();
    let theirs = solidcraft_kernel::extrude_tapered(&plane, &sq, 4.0, 1.0, -t, solidcraft_kernel_api::DraftCorner::PreserveCurvature).unwrap();
    let ours = held_kernel::with(Arc::new(ScxKernel), || {
        solidcraft_kernel::extrude_tapered(&plane, &sq, 4.0, 1.0, -t, solidcraft_kernel_api::DraftCorner::PreserveCurvature).unwrap()
    });
    assert!(on_scx(&ours), "scx made it (fallbacks {:?})", held_kernel::unported_counts());
    let s = 10.0 - 2.0 * 4.0 * t.det_tan();
    let frustum = 4.0 / 3.0 * (100.0 + s * s + 10.0 * s);
    assert!(close(ours.volume_at(1e-9).unwrap(), frustum), "{} vs {frustum}", ours.volume_at(1e-9).unwrap());
    assert!(close(theirs.volume_at(1e-9).unwrap(), frustum));
    assert_eq!(ours.face_count(), theirs.face_count());
    assert_eq!(signature(&ours), signature(&theirs));
}

/// A taper with a straight foot (scx_taper::extrude_footed): the prism of the foot, then the
/// frustum sloping from the knee to where the plain taper would end, as solidcore makes it.
#[test]
fn a_footed_taper_matches_solidcore() {
    let plane = Plane::XY;
    let sq = Region2 { outer: rect(0.0, 0.0, 10.0, 10.0), holes: vec![] };
    let t = 5f64.to_radians();
    let make = || {
        solidcraft_kernel::extrude_tapered_between(&plane, &sq, 0.0, 6.0, 2.0, 1.0, -t, solidcraft_kernel_api::DraftCorner::PreserveCurvature)
            .unwrap()
    };
    let theirs = make();
    let ours = held_kernel::with(Arc::new(ScxKernel), make);
    assert!(on_scx(&ours), "scx made it (unported {:?})", held_kernel::unported_counts());
    let s = 10.0 - 2.0 * 6.0 * t.det_tan();
    let truth = 2.0 * 100.0 + 4.0 / 3.0 * (100.0 + s * s + 10.0 * s);
    let (v_ours, v_theirs) = (ours.volume_at(1e-9).unwrap(), theirs.volume_at(1e-9).unwrap());
    println!("footed taper: scx {v_ours} ({} faces), solidcore {v_theirs} ({} faces), truth {truth}", ours.face_count(), theirs.face_count());
    assert!(close(v_ours, truth), "{v_ours} vs {truth}");
    assert!(close(v_theirs, truth));
    assert_eq!(ours.face_count(), theirs.face_count());
    assert_eq!(signature(&ours), signature(&theirs));
}

/// Whole circles seamed at different angles keep their sketch seams on scx (gap 6): a ring
/// whose outer circle is seamed at a quarter turn and its hole at none.
#[test]
fn circles_keep_their_seams() {
    let plane = Plane::XY;
    let circle = |r: f64, start: f64| solidcraft_kernel_api::Loop2 {
        segs: vec![solidcraft_kernel_api::Seg2::Arc { center: p(0.0, 0.0), radius: r, start, sweep: TAU }],
    };
    let ring = Region2 { outer: circle(10.0, PI / 2.0), holes: vec![circle(4.0, 0.0)] };
    let make = || solidcraft_kernel::extrude(&plane, std::slice::from_ref(&ring), 0.0, 5.0).unwrap().remove(0);
    let theirs = make();
    let ours = held_kernel::with(Arc::new(ScxKernel), make);
    assert!(on_scx(&ours), "scx made it (unported {:?})", held_kernel::unported_counts());
    let truth = PI * (100.0 - 16.0) * 5.0;
    assert!(close(ours.volume_at(1e-9).unwrap(), truth));
    assert_eq!(signature(&ours), signature(&theirs));
}

/// Profile pieces scx now reads (gap 4): a parabola (a conic of weight 1), a hyperbola (above
/// 1) and a Bézier of degree 5, each extruded as solidcore extrudes it.
#[test]
fn conics_and_high_beziers_extrude() {
    use solidcraft_kernel_api::Seg2;
    let plane = Plane::XY;
    let line = |a: (f64, f64), b: (f64, f64)| Seg2::Line { a: p(a.0, a.1), b: p(b.0, b.1) };
    let conic = |w: f64| Seg2::Conic { a: p(10.0, 0.0), apex: p(14.0, 5.0), b: p(10.0, 10.0), w };
    let mut bez = [p(0.0, 0.0); 10];
    for (i, q) in [p(10.0, 0.0), p(12.0, 2.0), p(14.0, 4.0), p(14.0, 6.0), p(12.0, 8.0), p(10.0, 10.0)].into_iter().enumerate() {
        bez[i] = q;
    }
    let pieces = [("parabola", conic(1.0)), ("hyperbola", conic(2.0)), ("degree-5 Bézier", Seg2::Bezier { n: 5, p: bez })];
    for (what, side) in pieces {
        let region = Region2 {
            outer: solidcraft_kernel_api::Loop2 {
                segs: vec![line((0.0, 0.0), (10.0, 0.0)), side, line((10.0, 10.0), (0.0, 10.0)), line((0.0, 10.0), (0.0, 0.0))],
            },
            holes: vec![],
        };
        let make = || solidcraft_kernel::extrude(&plane, std::slice::from_ref(&region), 0.0, 5.0).unwrap().remove(0);
        let theirs = make();
        let ours = held_kernel::with(Arc::new(ScxKernel), make);
        assert!(on_scx(&ours), "{what}: scx made it (unported {:?})", held_kernel::unported_counts());
        let (a, b) = (
            held_kernel::with(Arc::new(ScxKernel), || solidcraft_kernel::measure_mass(&ours).map(|m| m.volume)),
            solidcraft_kernel::measure_mass(&theirs).map(|m| m.volume).unwrap_or_else(|e| panic!("{what}: solidcore volume: {e}")),
        );
        let a = a.unwrap_or_else(|e| panic!("{what}: scx volume: {e}"));
        println!("{what}: scx {a} ({} faces), solidcore {b} ({} faces)", ours.face_count(), theirs.face_count());
        assert!((a - b).abs() <= 1e-6 * b, "{what}: {a} vs {b}");
        assert_eq!(signature(&ours), signature(&theirs), "{what}");
    }
}

/// One wall over a run of pieces of one curve (gap 5, `extrude_joined`/`revolve_joined`) and a
/// revolve that keeps an arc per wall or joins arcs of one circle (gap 7, `revolve_joined` /
/// `revolve_arcs_joined`).
#[test]
fn runs_join_as_solidcore_joins_them() {
    use solidcraft_kernel_api::Seg2;
    let plane = Plane::XY;
    let line = |a: (f64, f64), b: (f64, f64)| Seg2::Line { a: p(a.0, a.1), b: p(b.0, b.1) };
    // A cubic from (10, 0) to (10, 10) split at its middle into two cubics of one curve.
    let (q0, q1, q2, q3) = (p(10.0, 0.0), p(16.0, 2.0), p(16.0, 8.0), p(10.0, 10.0));
    let mid = |a: Vec2, b: Vec2| (a + b) * 0.5;
    let (a1, b1, c1) = (mid(q0, q1), mid(q1, q2), mid(q2, q3));
    let (a2, b2) = (mid(a1, b1), mid(b1, c1));
    let m = mid(a2, b2);
    let spline = Region2 {
        outer: solidcraft_kernel_api::Loop2 {
            segs: vec![
                line((0.0, 0.0), (10.0, 0.0)),
                Seg2::Cubic { p0: q0, p1: a1, p2: a2, p3: m },
                Seg2::Cubic { p0: m, p1: b2, p2: c1, p3: q3 },
                line((10.0, 10.0), (0.0, 10.0)),
                line((0.0, 10.0), (0.0, 0.0)),
            ],
        },
        holes: vec![],
    };
    let one = |_: &Seg2, _: &Seg2| true;
    let run = |what: &str, make: &dyn Fn() -> Body| {
        let theirs = make();
        let ours = held_kernel::with(Arc::new(ScxKernel), make);
        assert!(on_scx(&ours), "{what}: scx made it (unported {:?})", held_kernel::unported_counts());
        let a = held_kernel::with(Arc::new(ScxKernel), || solidcraft_kernel::measure_mass(&ours).map(|m| m.volume))
            .unwrap_or_else(|e| panic!("{what}: scx volume: {e}"));
        let b = solidcraft_kernel::measure_mass(&theirs).map(|m| m.volume).unwrap_or_else(|e| panic!("{what}: solidcore volume: {e}"));
        println!("{what}: scx {a} ({} faces), solidcore {b} ({} faces)", ours.face_count(), theirs.face_count());
        assert!((a - b).abs() <= 1e-6 * b, "{what}: {a} vs {b}");
        assert_eq!(ours.face_count(), theirs.face_count(), "{what}");
        assert_eq!(signature(&ours), signature(&theirs), "{what}");
    };
    run("spline run extruded whole", &|| {
        solidcraft_kernel::extrude_whole_sides(&plane, std::slice::from_ref(&spline), 0.0, 5.0, &one).unwrap().remove(0)
    });
    // Turned, the run is one wall too: scx holds it as the procedural revolution of its B-spline.
    let turned = held_kernel::with(Arc::new(ScxKernel), || {
        let b = solidcraft_kernel::revolve_whole_sides(&plane, std::slice::from_ref(&spline), p(0.0, 0.0), p(0.0, 1.0), PI, &one).unwrap().remove(0);
        assert!(on_scx(&b));
        solidcraft_kernel::measure_mass(&b).map(|m| m.volume)
    });
    println!("spline run turned whole: {turned:?}");
    // A half disc of radius 8 off the axis x = 0, its round side two quarter arcs of one circle.
    let half = Region2 {
        outer: solidcraft_kernel_api::Loop2 {
            segs: vec![
                Seg2::Arc { center: p(20.0, 0.0), radius: 8.0, start: -PI / 2.0, sweep: PI / 2.0 },
                Seg2::Arc { center: p(20.0, 0.0), radius: 8.0, start: 0.0, sweep: PI / 2.0 },
                line((20.0, 8.0), (20.0, -8.0)),
            ],
        },
        holes: vec![],
    };
    run("arcs revolved as drawn", &|| {
        solidcraft_kernel::revolve(&plane, std::slice::from_ref(&half), p(0.0, 0.0), p(0.0, 1.0), PI).unwrap().remove(0)
    });
    run("arcs revolved joined", &|| {
        solidcraft_kernel::revolve_joining_arcs(&plane, std::slice::from_ref(&half), p(0.0, 0.0), p(0.0, 1.0), PI).unwrap().remove(0)
    });
}
