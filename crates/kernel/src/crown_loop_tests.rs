//! Main's tests of a crowned loop sheet (#34060, #35547), on the port's public reads.
use super::crown_loop_sheet;
use crate::{Body, measure};
use solidcraft_geom::prelude::*;
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

/// The flat sheet of a loop.
fn flat(segs: Vec<Seg2>) -> Body {
    crate::patch_region(&Plane::XY, &Region2 { outer: Loop2 { segs }, holes: Vec::new() }).unwrap()
}

/// The crowned sheet keeps the flat one's edges and raises the point over `middle` to `height`.
fn raised(sheet: &Body, crown: f64, middle: Vec2, height: f64) {
    let full = crown_loop_sheet(sheet, crown, &[]).unwrap();
    assert_eq!((full.face_count(), full.edge_count()), (1, sheet.edge_count()));
    let at = Vec3::new(middle.x, middle.y, height);
    let near = Vec3::from(full.closest_to_point(&[0], &[], at.into()).unwrap().unwrap().to);
    assert!(near.dist(at) < 1e-9 * height.abs(), "crown {crown}: nearest the middle's place is {near}, wanted {at}");
    assert!(measure(&full).unwrap().area > measure(sheet).unwrap().area, "a raised patch is larger than its plan");
}

/// The 20 by 20 square's fill box is the square seen along its diagonals and 1% more on each
/// side, 20 sqrt 2 * 1.02 each way: its diagonal is 40.8, and its middle (10, 10) moves to
/// z = crown * 40.8. The equilateral triangle of side 20 spans 10 sqrt 3 along its first axis and
/// 20 across, so its size is 1.02 * sqrt(300 + 400) = 10.2 sqrt 7, and its box's middle lies 1.25
/// R - R from the centroid along that axis (R = 20 / sqrt 3), R / 4 towards the corner (20, 0).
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
    let (r, tall) = (20.0 / 3.0f64.sqrt(), 10.0 * 3.0f64.sqrt());
    let triangle = flat(Loop2::polygon(&[v(0.0, 0.0), v(20.0, 0.0), v(10.0, tall)]).segs);
    // From the centroid (10, tall / 3) towards (20, 0): the way (cos 30, -sin 30).
    let middle = v(10.0 + 0.25 * r * 0.75f64.sqrt(), tall / 3.0 - 0.125 * r);
    raised(&triangle, 0.5, middle, 0.5 * 10.2 * 7.0f64.sqrt());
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
/// circle) or not (the square's top bowed out to radius 10 sqrt 2), keeps that edge's length.
#[test]
fn a_crowned_loop_sheet_with_an_arc_side_keeps_its_edge() {
    let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a: Vec2::new(a[0], a[1]), b: Vec2::new(b[0], b[1]) };
    let quarter = std::f64::consts::FRAC_PI_4;
    let bowed = Seg2::Arc { center: Vec2::new(10.0, 10.0), radius: 200.0f64.sqrt(), start: quarter, sweep: 2.0 * quarter };
    let half = Seg2::Arc { center: Vec2::new(10.0, 10.0), radius: 10.0, start: 0.0, sweep: std::f64::consts::PI };
    for (arc, top) in [(bowed, 20.0), (half, 10.0)] {
        let sheet = flat(vec![line([0.0, 0.0], [20.0, 0.0]), line([20.0, 0.0], [20.0, top]), arc, line([0.0, top], [0.0, 0.0])]);
        let full = crown_loop_sheet(&sheet, 0.25, &[]).unwrap();
        let lengths = |b: &Body| -> Vec<f64> {
            let mut all: Vec<f64> = crate::edge_geometry(b, &(0..b.edge_count()).collect::<Vec<_>>())
                .unwrap()
                .iter()
                .map(|e| e.path_samples(1e-6, 100_000).unwrap().windows(2).map(|p| p[0].dist(p[1])).sum::<f64>())
                .collect();
            all.sort_by(f64::total_cmp);
            all
        };
        let (was, is) = (lengths(&sheet), lengths(&full));
        assert_eq!(was.len(), is.len());
        assert!(was.iter().zip(&is).all(|(a, b)| (a - b).abs() < 1e-9), "{was:?} became {is:?}");
        assert!(measure(&full).unwrap().area > measure(&sheet).unwrap().area);
    }
}
