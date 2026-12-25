//! Main's tests of a crowned loop sheet (#34060, #37444), on the port's public reads.
use super::crown_loop_sheet;
use crate::{Body, measure};
use solidcraft_geom::prelude::*;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

/// The flat sheet of a loop.
fn flat(segs: Vec<Seg2>) -> Body {
    crate::patch_region(&Plane::XY, &Region2 { outer: Loop2 { segs }, holes: Vec::new() }).unwrap()
}

/// The crowned sheet keeps the flat one's edges, and its highest point is over `middle` at
/// `height`. The height is the face's box's end; that it is reached over `middle` is asked within
/// 1e-4: a crest 0.01 aside, as far as main's test lets it be, would leave the point over the
/// middle less than that below it (the dome bends by less than 1 per mm there).
fn raised(sheet: &Body, crown: f64, middle: Vec2, height: f64) {
    let full = crown_loop_sheet(sheet, crown, &[]).unwrap();
    assert_eq!((full.face_count(), full.edge_count()), (1, sheet.edge_count()));
    let m = measure(&full).unwrap();
    let top = if crown > 0.0 { m.bbox.max.z } else { m.bbox.min.z };
    assert!((top - height).abs() < 1e-9 * height.abs(), "crown {crown}: the crest is {top} high, wanted {height}");
    let at = Vec3::new(middle.x, middle.y, height);
    let near = Vec3::from(full.closest_to_point(&[0], &[], at.into()).unwrap().unwrap().to);
    assert!(near.dist(at) < 1e-4, "crown {crown}: nearest the crest's place is {near}, wanted {at}");
    assert!(m.area > measure(sheet).unwrap().area, "a raised patch is larger than its plan");
}

/// The 20 by 20 square's box is the square seen along its diagonals and 1% more on each side,
/// 20 sqrt 2 * 1.02 each way: its diagonal, the loop's size, is 40.8, and the dome's highest point
/// is over its middle (10, 10), by symmetry, at crown * 40.8. The equilateral triangle of side 20
/// spans 10 sqrt 3 along its first axis and 20 across, so its size is 1.02 * sqrt(300 + 400) =
/// 10.2 sqrt 7, and the highest point is over its centroid (10, 10 / sqrt 3), again by symmetry.
#[test]
fn a_crowned_loop_sheet_raises_its_middle_and_keeps_its_edges() {
    let v = Vec2::new;
    let square = flat(Loop2::polygon(&[v(0.0, 0.0), v(20.0, 0.0), v(20.0, 20.0), v(0.0, 20.0)]).segs);
    let same = crown_loop_sheet(&square, 0.0, &[]).unwrap();
    assert_eq!(measure(&same).unwrap().area, measure(&square).unwrap().area, "crown 0 is the flat patch");
    for crown in [f64::NAN, f64::INFINITY, 3.01, -0.91, 1e300] {
        let e = crown_loop_sheet(&square, crown, &[]).unwrap_err();
        assert!(e.to_string().contains("crown must be between -0.9 and 3"), "crown {crown}: {e}");
    }
    for crown in [0.5, -0.5] {
        raised(&square, crown, v(10.0, 10.0), crown * 40.8);
    }
    let tall = 10.0 * 3.0f64.sqrt();
    let triangle = flat(Loop2::polygon(&[v(0.0, 0.0), v(20.0, 0.0), v(10.0, tall)]).segs);
    raised(&triangle, 0.5, v(10.0, tall / 3.0), 0.5 * 10.2 * 7.0f64.sqrt());
}

/// A sheet facing either way keeps its side: the crowned face's normal at its middle has the sign
/// of the flat one's, and the bump goes up either way.
#[test]
fn a_crowned_loop_sheet_faces_as_its_flat_sheet() {
    let v = Vec2::new;
    let ccw = flat(Loop2::polygon(&[v(0.0, 0.0), v(20.0, 0.0), v(20.0, 20.0), v(0.0, 20.0)]).segs);
    let cw = crate::reverse_faces(&ccw, &[ccw.face_centroid(0).unwrap().unwrap().1]).unwrap();
    let mut seen = Vec::new();
    for sheet in [&ccw, &cw] {
        let facing = |b: &Body, z: f64| b.face_normal_at(0, Vec3::new(10.0, 10.0, z)).unwrap().unwrap().z.signum();
        let full = crown_loop_sheet(sheet, 0.5, &[]).unwrap();
        assert_eq!(facing(sheet, 0.0), facing(&full, 20.4));
        raised(sheet, 0.5, v(10.0, 10.0), 20.4);
        seen.push(facing(sheet, 0.0));
    }
    assert_ne!(seen[0], seen[1], "the two sheets face opposite ways");
}

/// A loop with an arc side, tangent to its neighbours (a 20 by 10 rectangle capped by a half
/// circle) or not (the square's top bowed out to radius 10 sqrt 2), keeps that edge.
#[test]
fn a_crowned_loop_sheet_with_an_arc_side_keeps_its_edge() {
    let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a: Vec2::new(a[0], a[1]), b: Vec2::new(b[0], b[1]) };
    let quarter = std::f64::consts::FRAC_PI_4;
    let bowed = Seg2::Arc { center: Vec2::new(10.0, 10.0), radius: 200.0f64.sqrt(), start: quarter, sweep: 2.0 * quarter };
    let half = Seg2::Arc { center: Vec2::new(10.0, 10.0), radius: 10.0, start: 0.0, sweep: std::f64::consts::PI };
    for (arc, top) in [(bowed, 20.0), (half, 10.0)] {
        let sheet = flat(vec![line([0.0, 0.0], [20.0, 0.0]), line([20.0, 0.0], [20.0, top]), arc, line([0.0, top], [0.0, 0.0])]);
        let full = crown_loop_sheet(&sheet, 0.25, &[]).unwrap();
        assert!(measure(&full).unwrap().area > measure(&sheet).unwrap().area);
        // Each edge is the flat sheet's own, where it was and as loose, so a body on the arc still sews.
        let of = |b: &Body, e: usize| crate::edge_geometry(b, &[e]).unwrap().remove(0);
        let history = full.history().unwrap();
        for (e, from) in history.edges.iter().enumerate() {
            let [crate::history::EdgeOrigin::Edge { operand: 0, edge }] = from.origins.as_slice() else { panic!("a new edge") };
            assert!(full.edge_tolerance(e).unwrap() >= sheet.edge_tolerance(*edge).unwrap(), "edge {edge} got tighter");
            let flat_edge = of(&sheet, *edge);
            for p in (0..=64).map(|k| flat_edge.at(f64::from(k) / 64.0).unwrap().0) {
                let near = Vec3::from(full.closest_to_point(&[], &[e], p.into()).unwrap().unwrap().to);
                assert!(near.dist(p) < 1e-9, "edge {edge} is {near} at {p}");
            }
        }
    }
}

/// Four quarter arcs of radius 50 meeting tangent (#37200): the crowned sheet is the surface of
/// revolution H (1 - r²/50²)², H = 0.12 * 1.02 * 100 sqrt 2 (the circle's box is 100 each way),
/// and H (1 - r²/50²)³ where a side asks for its curvature too. Main holds the height at a place
/// to 1e-4 H and 1e-3 H. Here the distance to the face is read, which is the height's miss times
/// the cosine of the slope: the slope is at most 1.54 H / 50 = 0.53 and 1.72 H / 50 = 0.60, so the
/// distance is held to 0.85 of main's bounds.
#[test]
fn a_crowned_circle_of_arcs_is_a_surface_of_revolution() {
    use crate::Continuity;
    use std::f64::consts::FRAC_PI_2;
    let arc = |k: u32| Seg2::Arc { center: Vec2::ZERO, radius: 50.0, start: f64::from(k) * FRAC_PI_2, sweep: FRAC_PI_2 };
    let sheet = flat((0..4).map(arc).collect());
    let h = 0.12 * 1.02 * 100.0 * 2.0f64.sqrt();
    for (orders, power, close) in
        [(vec![Continuity::G1; 4], 2, 1e-4), (vec![Continuity::G1, Continuity::G2, Continuity::G0, Continuity::G1], 3, 1e-3)]
    {
        let full = crown_loop_sheet(&sheet, 0.12, &orders).unwrap();
        assert_eq!((full.face_count(), full.edge_count()), (1, sheet.edge_count()));
        let mut seen = 0;
        for i in -20..=20 {
            for j in -20..=20 {
                let (x, y) = (2.5 * f64::from(i), 2.5 * f64::from(j));
                let inside = 1.0 - (x * x + y * y) / 2500.0;
                if inside > 0.0 {
                    let want = Vec3::new(x, y, h * (0..power).map(|_| inside).product::<f64>());
                    let near = Vec3::from(full.closest_to_point(&[0], &[], want.into()).unwrap().unwrap().to);
                    assert!(near.dist(want) < 0.85 * close * h, "power {power}: the face is {} from {want}", near.dist(want));
                    seen += 1;
                }
            }
        }
        assert!(seen > 1000, "{seen} points inside the circle");
    }
}
