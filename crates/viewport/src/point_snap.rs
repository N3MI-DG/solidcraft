//! Snapping a moving set of points onto fixed ones on screen: the picking half of a drag that
//! snaps (Assemble mode's part drag). Each moving point, shifted by the drag, looks for the fixed
//! point nearest it on screen within a reach; how far the two lie apart in depth counts as screen
//! distance too, so a point hidden behind the one in view does not pull the drag through the
//! model. A moving point with an axis also slides onto a fixed point's parallel axis, a weaker
//! pull that wins only where no point is near. Which points take part is the caller's choice.
//!
//! A moving flat face also comes flush against a fixed flat face it faces ([`snap_faces`]), when
//! the gap between them is within the reach on screen and the two faces overlap seen along their
//! normal: the drag's move then goes on along that normal by the gap. Whether two faces face and
//! overlap, and the gap, are the caller's answer ([`FaceGap`], from the faces' geometry, which is
//! not this crate's: a narrow query it names, as feature crates name theirs); this picks the pair
//! on screen. The vector measures are scx-num's.

use scx_num::vector3d::{Point3, Vec3 as Dir};
use solidcraft_values::Vec3;

/// `v` as scx's direction.
fn dir(v: Vec3) -> Dir {
    Dir::new(v.x, v.y, v.z)
}

/// `p` as scx's point.
fn point(p: Vec3) -> Point3 {
    Point3::new(p.x, p.y, p.z)
}

/// scx's direction `v` as a plain vector.
fn plain(v: Dir) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

/// A point taking part in a snap, in world coordinates: whether it snaps as a point, and its
/// axis when it snaps onto (or takes) a parallel axis (a hole's or a pin's centre).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SnapPoint {
    pub at: Vec3,
    pub point: bool,
    pub axis: Option<Vec3>,
}

/// A snap found: the move that puts the moving point `from` on `at`, which is the fixed point
/// `to` itself, or a point on its axis when `on_axis`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SnapFound {
    pub delta: Vec3,
    pub at: Vec3,
    pub from: usize,
    pub to: usize,
    pub on_axis: bool,
}

/// Axes closer to parallel than this (1 - |cos|) are parallel.
const PARALLEL: f64 = 1e-6;

/// The snap for moving points (`moving`, where they are now) about to move by `delta`, onto
/// `fixed`, seen looking along `view` through `to_screen` (world point to screen point, `None`
/// behind the eye): the pair nearest within `reach` screen units.
pub fn snap_points(
    moving: &[SnapPoint],
    fixed: &[SnapPoint],
    delta: Vec3,
    view: Vec3,
    reach: f32,
    to_screen: impl Fn(Vec3) -> Option<(f32, f32)>,
) -> Option<SnapFound> {
    let view = dir(view).normalized()?;
    // A unit step square to the view, to measure screen units per model unit.
    let side = plain(*view.make_unit_ortho_vectors(None).ok()?[1]);
    let dist = |a: (f32, f32), b: (f32, f32)| (a.0 - b.0).hypot(a.1 - b.1);
    // The fixed points on screen, by x, so each moving point looks only at those in reach.
    let mut shown: Vec<((f32, f32), usize)> =
        fixed.iter().enumerate().filter(|(_, f)| f.point).filter_map(|(i, f)| Some((to_screen(f.at)?, i))).collect();
    shown.sort_by(|a, b| a.0.0.total_cmp(&b.0.0));
    let mut best: Option<(f32, SnapFound)> = None;
    let mut keep = |score: f32, found: SnapFound| {
        if best.as_ref().is_none_or(|(b, _)| score < *b) {
            best = Some((score, found));
        }
    };
    for (i, m) in moving.iter().enumerate() {
        let moved = m.at + delta;
        let Some(screen) = to_screen(moved) else { continue };
        // Screen units per model unit at the moving point, to weigh depth against the screen.
        let Some(scale) = to_screen(moved + side).map(|s| dist(s, screen)) else { continue };
        let depth = |q: Vec3| (point(q).distance_along(point(moved), *view).abs() as f32) * scale;
        if m.point {
            let from = shown.partition_point(|(p, _)| p.0 < screen.0 - reach);
            for (p, j) in shown[from..].iter().take_while(|(p, _)| p.0 <= screen.0 + reach) {
                let d = dist(*p, screen);
                if d <= reach
                    && let Some(f) = fixed.get(*j)
                {
                    keep(d + depth(f.at), SnapFound { delta: f.at - m.at, at: f.at, from: i, to: *j, on_axis: false });
                }
            }
        }
        let Some(axis) = m.axis.and_then(|a| dir(a).normalized()) else { continue };
        for (j, f) in fixed.iter().enumerate() {
            let Some(other) = f.axis.and_then(|b| dir(b).normalized()).filter(|b| b.dot(*axis).abs() >= 1.0 - PARALLEL) else { continue };
            let on = f.at + plain(*other) * point(moved).distance_along(point(f.at), *other);
            let Some(d) = to_screen(on).map(|p| dist(p, screen)).filter(|d| *d <= reach) else { continue };
            // An axis is a weaker pull than a point: it only wins where no point is near.
            keep(d + depth(on) + reach, SnapFound { delta: on - m.at, at: on, from: i, to: j, on_axis: true });
        }
    }
    best.map(|(_, found)| found)
}

/// A face snap found: the move that puts the moving face `from` flush on the fixed face `to`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceFound {
    pub delta: Vec3,
    pub from: usize,
    pub to: usize,
}

/// How a moving flat face, moved on by the drag, comes flush on a fixed flat face it faces: the
/// answer of the caller's face query to [`snap_faces`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceGap {
    /// The moved face's signed height above the fixed face's plane.
    pub gap: f64,
    /// The fixed face's unit normal: the move `-gap` along it puts the two in one plane, facing.
    pub normal: Vec3,
    /// A point of the moved face, where the gap is measured on screen.
    pub at: Vec3,
}

/// The snap that brings one of the moving flat faces (`moving`, where they are now, about to move
/// by `delta`) flush against a fixed flat face it faces, seen looking along `view` through
/// `to_screen`: of the pairs `flush` answers (a moving face, the drag, a fixed face: `None` unless
/// the two face each other and overlap seen along the fixed face's normal), the one with the
/// smallest gap, when that gap is within `reach` screen units at the moving face. The gap is
/// measured as its own length on screen, whichever way it runs, so a face straight below one seen
/// from above does not pull the part down from any height. The move found is `delta` and then
/// along the fixed face's normal by the gap: the faces end up in one plane, facing.
pub fn snap_faces<M, F>(
    moving: &[M],
    fixed: &[F],
    delta: Vec3,
    view: Vec3,
    reach: f32,
    to_screen: impl Fn(Vec3) -> Option<(f32, f32)>,
    flush: impl Fn(&M, Vec3, &F) -> Option<FaceGap>,
) -> Option<FaceFound> {
    let view = dir(view).normalized()?;
    let side = plain(*view.make_unit_ortho_vectors(None).ok()?[1]);
    let dist = |a: (f32, f32), b: (f32, f32)| Dir::new(f64::from(a.0 - b.0), f64::from(a.1 - b.1), 0.0).length() as f32;
    let mut best: Option<(f32, FaceFound)> = None;
    for (j, f) in fixed.iter().enumerate() {
        for (i, m) in moving.iter().enumerate() {
            let Some(FaceGap { gap, normal, at }) = flush(m, delta, f) else { continue };
            let (Some(screen), Some(step)) = (to_screen(at), to_screen(at + side)) else { continue };
            let d = (gap.abs() as f32) * dist(screen, step);
            if d.is_finite() && d <= reach && best.as_ref().is_none_or(|(b, _)| d < *b) {
                best = Some((d, FaceFound { delta: delta - normal * gap, from: i, to: j }));
            }
        }
    }
    best.map(|(_, found)| found)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Looking down -z, one screen unit per model unit.
    fn top(p: Vec3) -> Option<(f32, f32)> {
        Some((p.x as f32, p.y as f32))
    }

    fn at(x: f64, y: f64, z: f64) -> SnapPoint {
        SnapPoint { at: Vec3::new(x, y, z), point: true, axis: None }
    }

    #[test]
    fn a_moving_point_lands_exactly_on_the_nearest_fixed_point_in_reach() {
        let found = snap_points(
            &[at(0.0, 0.0, 0.0)],
            &[at(10.0, 0.0, 0.0), at(30.0, 0.0, 0.0)],
            Vec3::new(9.0, 0.5, 0.0),
            Vec3::new(0.0, 0.0, -1.0),
            3.0,
            top,
        );
        let found = found.expect("in reach");
        assert_eq!((found.to, found.delta), (0, Vec3::new(10.0, 0.0, 0.0)));
        assert!(snap_points(&[at(0.0, 0.0, 0.0)], &[at(10.0, 0.0, 0.0)], Vec3::new(5.0, 0.0, 0.0), Vec3::new(0.0, 0.0, -1.0), 3.0, top).is_none());
    }

    /// Two fixed points on one screen spot: the one level with the moving point wins over the one
    /// deeper down, so the drag does not pull the part through the model.
    #[test]
    fn a_point_behind_loses_to_the_one_in_view() {
        let fixed = [at(10.0, 0.0, -8.0), at(10.0, 0.0, 0.0)];
        let found = snap_points(&[at(0.0, 0.0, 0.0)], &fixed, Vec3::new(9.5, 0.0, 0.0), Vec3::new(0.0, 0.0, -1.0), 3.0, top);
        assert_eq!(found.map(|f| f.to), Some(1));
    }

    /// The square 0..10 in x and y at height `z`, facing up or down.
    #[derive(Clone, Copy)]
    struct Square {
        z: f64,
        up: bool,
    }

    fn square(z: f64, up: bool) -> Square {
        Square { z, up }
    }

    /// The face query for level squares: they face when one faces up and the other down, and
    /// overlap when the moved one's x and y ranges meet the fixed one's.
    fn level(m: &Square, by: Vec3, f: &Square) -> Option<FaceGap> {
        let meets = |lo: f64| lo <= 10.0 && lo + 10.0 >= 0.0;
        if m.up == f.up || !meets(by.x) || !meets(by.y) {
            return None;
        }
        let n = if f.up { 1.0 } else { -1.0 };
        Some(FaceGap { gap: (m.z + by.z - f.z) * n, normal: Vec3::new(0.0, 0.0, n), at: Vec3::new(by.x, by.y, m.z + by.z) })
    }

    /// Seen from the side, one screen unit per model unit: x across, z up.
    fn side_on(p: Vec3) -> Option<(f32, f32)> {
        Some((p.x as f32, -p.z as f32))
    }

    /// A part's bottom face brought within reach of another's top face, overlapping it, lands
    /// flush on it: the move goes on along the top face's normal by exactly the gap, and the
    /// sideways part of the drag is kept.
    #[test]
    fn a_face_within_reach_lands_flush_on_the_face_it_faces() {
        let bottom = [square(12.0, false)];
        let top = [square(10.0, true)];
        let view = Vec3::new(0.0, -1.0, 0.0);
        let found = snap_faces(&bottom, &top, Vec3::new(3.0, 0.0, -0.5), view, 3.0, side_on, level).expect("in reach");
        assert_eq!(found.delta, Vec3::new(3.0, 0.0, -2.0));
        // Out of reach, facing the same way, or beside it with no overlap: nothing.
        assert!(snap_faces(&bottom, &top, Vec3::new(0.0, 0.0, 5.0), view, 3.0, side_on, level).is_none());
        assert!(snap_faces(&[square(12.0, true)], &top, Vec3::ZERO, view, 3.0, side_on, level).is_none());
        assert!(snap_faces(&bottom, &top, Vec3::new(20.0, 0.0, -1.0), view, 3.0, side_on, level).is_none());
    }

    /// Seen straight down the normal, the gap still counts by its length: a face far below
    /// does not pull the part down.
    #[test]
    fn a_gap_along_the_view_counts_by_its_length() {
        let top_face = [square(10.0, true)];
        let down = Vec3::new(0.0, 0.0, -1.0);
        assert!(snap_faces(&[square(40.0, false)], &top_face, Vec3::ZERO, down, 3.0, top, level).is_none());
        let found = snap_faces(&[square(11.0, false)], &top_face, Vec3::ZERO, down, 3.0, top, level);
        assert_eq!(found.map(|f| f.delta), Some(Vec3::new(0.0, 0.0, -1.0)));
    }

    /// A centre with an axis slides onto a parallel axis where no point is near: a pin over a hole
    /// keeps its height and lines up with the hole.
    #[test]
    fn a_centre_slides_onto_a_parallel_axis() {
        let pin = SnapPoint { at: Vec3::new(0.0, 0.0, 30.0), point: true, axis: Some(Vec3::new(0.0, 0.0, 1.0)) };
        let hole = SnapPoint { at: Vec3::new(10.0, 0.0, 0.0), point: true, axis: Some(Vec3::new(0.0, 0.0, -1.0)) };
        let view = Vec3::new(0.0, -1.0, 0.0);
        let side = |p: Vec3| Some((p.x as f32, -p.z as f32));
        let found = snap_points(&[pin], &[hole], Vec3::new(9.0, 0.0, 0.0), view, 3.0, side).expect("on the axis");
        assert!(found.on_axis);
        assert_eq!(found.at, Vec3::new(10.0, 0.0, 30.0));
    }
}
