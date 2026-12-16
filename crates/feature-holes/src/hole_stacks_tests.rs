//! Tests for [`super`]: bores read from a body's faces, and the stacks among bodies' bores.
//! Every expected value is derived by hand from the fixture's geometry.

#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use solidcraft_kernel::{BoolOp, Body, boolean, extrude, revolve};
use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

use super::{Bore, Options, Slot, bores, stacks};

fn p(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

fn line(a: Vec2, b: Vec2) -> Seg2 {
    Seg2::Line { a, b }
}

fn arc(center: Vec2, radius: f64, start: f64, sweep: f64) -> Seg2 {
    Seg2::Arc { center, radius, start, sweep }
}

/// A 20 mm square about the origin.
fn square() -> Loop2 {
    Loop2::polygon(&[p(-10.0, -10.0), p(10.0, -10.0), p(10.0, 10.0), p(-10.0, 10.0)])
}

/// `regions` on the XY plane extruded from z = `z0` to `z1`, as one body.
fn plate(regions: &[Region2], z0: f64, z1: f64) -> Body {
    let mut bodies = extrude(&Plane::XY, regions, z0, z1).unwrap();
    assert_eq!(bodies.len(), 1);
    bodies.remove(0)
}

/// The square plate from z = `z0` to `z1` with the hole `hole` (clockwise) through it.
fn holed(hole: Loop2, z0: f64, z1: f64) -> Body {
    plate(&[Region2 { outer: square(), holes: vec![hole] }], z0, z1)
}

/// The bores of `body`.
fn bores_of(body: &Body) -> Vec<Bore> {
    bores(&body.view().unwrap()).unwrap_or_default()
}

/// A bore's wall's extent in world z, low to high (each fixture's axis is along z).
fn span_z(b: &Bore) -> [f64; 2] {
    let (a, c) = (b.point.z + b.t[0] * b.axis.z, b.point.z + b.t[1] * b.axis.z);
    [a.min(c), a.max(c)]
}

fn near(a: [f64; 2], b: [f64; 2]) -> bool {
    (a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6
}

/// The plate with the profile `outline` (in the XZ half plane x >= 0, as (x, z)) turned a full
/// turn about the z axis cut out of it: a hole with the outline's steps and cones.
fn turned_hole(z0: f64, z1: f64, outline: &[Vec2]) -> Body {
    let plate = plate(&[Region2 { outer: square(), holes: Vec::new() }], z0, z1);
    // The profile plane: sketch x = +X, sketch y = +Z.
    let xz = Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z };
    let region = Region2 { outer: Loop2::polygon(outline), holes: Vec::new() };
    let cutter = revolve(&xz, &[region], Vec2::ZERO, Vec2::new(0.0, 1.0), TAU).unwrap();
    assert_eq!(cutter.len(), 1);
    boolean(&plate, &cutter[0], BoolOp::Cut).unwrap().unwrap()
}

#[test]
fn two_halves_of_one_cylinder_close_into_one_round_hole() {
    // A hole drawn as two half circles: its wall comes as two half faces on one cylinder, each
    // with two sides on one diameter and no seam, the halves' openings opposed.
    let body = holed(Loop2 { segs: vec![arc(Vec2::ZERO, 2.5, 0.0, -PI), arc(Vec2::ZERO, 2.5, PI, -PI)] }, 0.0, 2.5);
    let b = bores_of(&body);
    assert_eq!(b.len(), 1, "{b:?}");
    assert!((b[0].d - 5.0).abs() < 1e-9, "{b:?}");
    assert!(near(span_z(&b[0]), [0.0, 2.5]), "{b:?}");
    assert_eq!(b[0].slot, None, "{b:?}");
}

#[test]
fn a_round_hole_is_one_bore_with_its_extent() {
    // A 2 mm plate with a Ø5 hole through it.
    let b = bores_of(&holed(Loop2 { segs: vec![arc(Vec2::ZERO, 2.5, 0.0, -TAU)] }, 0.0, 2.0));
    assert_eq!(b.len(), 1, "{b:?}");
    assert!(b[0].point.x.abs() < 1e-9 && b[0].point.y.abs() < 1e-9, "{b:?}");
    assert!((b[0].axis.z.abs() - 1.0).abs() < 1e-9, "{b:?}");
    assert!((b[0].d - 5.0).abs() < 1e-9, "{b:?}");
    assert!(near(span_z(&b[0]), [0.0, 2.0]), "{b:?}");
    assert_eq!(b[0].slot, None);
}

#[test]
fn a_boss_is_not_a_bore() {
    // A solid round pin: its wall's material is inside the cylinder.
    let pin = plate(&[Region2 { outer: Loop2::circle(Vec2::ZERO, 2.5), holes: Vec::new() }], 0.0, 2.0);
    assert!(bores_of(&pin).is_empty());
}

#[test]
fn two_facing_half_walls_are_one_slot() {
    // An obround slot Ø6 and 3 mm thick, its ends' centres at the origin and at (0, 6): the end
    // at the origin bulges −y, the other +y, so the slot is 12 mm long overall. Clockwise.
    let slot = Loop2 {
        segs: vec![
            arc(Vec2::ZERO, 3.0, 0.0, -PI),
            line(p(-3.0, 0.0), p(-3.0, 6.0)),
            arc(p(0.0, 6.0), 3.0, PI, -PI),
            line(p(3.0, 6.0), p(3.0, 0.0)),
        ],
    };
    let b = bores_of(&holed(slot, 0.0, 3.0));
    assert_eq!(b.len(), 1, "{b:?}");
    let s = b[0].slot.expect("one slot");
    assert!(b[0].point.x.abs() < 1e-9 && (b[0].point.y - 3.0).abs() < 1e-9, "{b:?}");
    assert!((b[0].d - 6.0).abs() < 1e-9, "{b:?}");
    assert!(near(span_z(&b[0]), [0.0, 3.0]), "{b:?}");
    assert!((s.length - 12.0).abs() < 1e-9, "{s:?}");
    assert!((s.along.y.abs() - 1.0).abs() < 1e-9, "{s:?}");
}

#[test]
fn a_countersink_extends_the_walls_extent() {
    // The wall (Ø5) from z = 0 to 0.5, and above it a 90° countersink from Ø5 to Ø8 at the top
    // face z = 2, which the wall's extent runs through.
    let body = turned_hole(0.0, 2.0, &[p(0.0, -1.0), p(2.5, -1.0), p(2.5, 0.5), p(4.0, 2.0), p(4.0, 3.0), p(0.0, 3.0)]);
    let b = bores_of(&body);
    assert_eq!(b.len(), 1, "{b:?}");
    assert!((b[0].d - 5.0).abs() < 1e-9, "{b:?}");
    assert!(near(span_z(&b[0]), [0.0, 2.0]), "{b:?}");
}

#[test]
fn a_drill_point_does_not_extend_the_wall() {
    // A blind Ø5 hole from the top face z = 2 down to z = 0, and below it a cone whose rim
    // matches the wall but which narrows away from it (to Ø4 at z = -0.5): the bore's own
    // closed tip, not an opening, so the wall keeps its own extent.
    let body = turned_hole(-1.0, 2.0, &[p(0.0, -0.5), p(2.0, -0.5), p(2.5, 0.0), p(2.5, 3.0), p(0.0, 3.0)]);
    let b = bores_of(&body);
    assert_eq!(b.len(), 1, "{b:?}");
    assert!(near(span_z(&b[0]), [0.0, 2.0]), "{b:?}");
}

#[test]
fn a_bitten_wall_is_not_a_bore() {
    // A quarter of a Ø6 hole at a plate's corner: two sides a quarter turn apart, no seam.
    let outline = Loop2 {
        segs: vec![
            line(p(3.0, 0.0), p(10.0, 0.0)),
            line(p(10.0, 0.0), p(10.0, 10.0)),
            line(p(10.0, 10.0), p(0.0, 10.0)),
            line(p(0.0, 10.0), p(0.0, 3.0)),
            arc(Vec2::ZERO, 3.0, FRAC_PI_2, -FRAC_PI_2),
        ],
    };
    let body = plate(&[Region2 { outer: outline, holes: Vec::new() }], 0.0, 2.0);
    assert!(bores_of(&body).is_empty());
}

fn hole(point: [f64; 3], t: [f64; 2], d: f64) -> Bore {
    Bore { point: Vec3::from(point), axis: Vec3::new(0.0, 0.0, 1.0), d, t, slot: None, faces: Vec::new(), rims: Vec::new() }
}

fn opts() -> Options {
    Options { touching: 0.05, axis_tolerance: 0.1 }
}


#[test]
fn three_coaxial_holes_are_one_stack() {
    let (a, b, c) = (hole([20.0, 15.0, 0.0], [0.0, 2.0], 5.2), hole([20.0, 15.0, 2.0], [0.0, 3.0], 5.2), hole([20.0, 15.0, 5.0], [0.0, 2.0], 5.2));
    let s = stacks(&[&[a], &[b], &[c]], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
    let st = &s.stacks[0];
    // From the top down: −z, starting on the top plate's top face.
    assert_eq!(st.axis, Vec3::new(0.0, 0.0, -1.0));
    assert!((st.start.x - 20.0).abs() < 1e-9 && (st.start.y - 15.0).abs() < 1e-9 && (st.start.z - 7.0).abs() < 1e-9, "{st:?}");
    assert!((st.grip - 7.0).abs() < 1e-9, "{st:?}");
    assert_eq!(st.layers.iter().map(|l| l.body).collect::<Vec<_>>(), vec![2, 1, 0]);
    assert_eq!(st.layers[0].t, [0.0, 2.0]);
    assert_eq!(st.layers[1].t, [2.0, 5.0]);
    assert_eq!(st.layers[2].t, [5.0, 7.0]);
    assert!(s.lone.is_empty(), "{s:?}");
}

#[test]
fn a_hole_two_tenths_off_is_no_stack() {
    let (a, b) = (hole([0.0, 0.0, 0.0], [0.0, 2.0], 5.0), hole([0.2, 0.0, 2.0], [0.0, 2.0], 5.0));
    let s = stacks(&[std::slice::from_ref(&a), std::slice::from_ref(&b)], &opts()).unwrap();
    assert!(s.stacks.is_empty(), "{s:?}");
    assert_eq!(s.lone.iter().map(|h| (h.body, h.d)).collect::<Vec<_>>(), vec![(0, 5.0), (1, 5.0)]);
    let loose = Options { touching: 0.05, axis_tolerance: 0.3 };
    let s = stacks(&[&[a], &[b]], &loose).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
}

#[test]
fn a_counterbore_and_its_hole_are_one_layer_of_their_narrowest_opening() {
    let through = hole([0.0, 0.0, 0.0], [0.0, 0.8], 5.0);
    let cbore = hole([0.0, 0.0, 0.8], [0.0, 1.2], 9.0);
    let plate = hole([0.0, 0.0, 2.0], [0.0, 2.0], 5.5);
    let s = stacks(&[&[through, cbore], &[plate]], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
    let st = &s.stacks[0];
    assert!((st.grip - 4.0).abs() < 1e-9, "{st:?}");
    assert_eq!(st.layers.len(), 2, "{st:?}");
    assert_eq!(st.layers[0].d, 5.5);
    assert_eq!(st.layers[0].t, [0.0, 2.0]);
    assert_eq!(st.layers[1].d, 5.0);
    assert_eq!(st.layers[1].t, [2.0, 4.0]);
    assert!(s.lone.is_empty(), "{s:?}");
}

#[test]
fn plates_a_millimetre_apart_are_no_stack() {
    let (a, b) = (hole([0.0, 0.0, 0.0], [0.0, 2.0], 5.0), hole([0.0, 0.0, 3.0], [0.0, 2.0], 5.0));
    let s = stacks(&[std::slice::from_ref(&a), std::slice::from_ref(&b)], &opts()).unwrap();
    assert!(s.stacks.is_empty(), "{s:?}");
    assert_eq!(s.lone.len(), 2);
    let wide = Options { touching: 1.0, axis_tolerance: 0.1 };
    let s = stacks(&[&[a], &[b]], &wide).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
}

#[test]
fn two_stacks_on_one_axis() {
    let (a, b, c, d) = (
        hole([0.0, 0.0, 0.0], [0.0, 2.0], 5.0),
        hole([0.0, 0.0, 2.0], [0.0, 2.0], 5.0),
        hole([0.0, 0.0, 10.0], [0.0, 2.0], 5.0),
        hole([0.0, 0.0, 12.0], [0.0, 2.0], 5.0),
    );
    let s = stacks(&[&[a, c], &[b, d]], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 2, "{s:?}");
    assert!(s.stacks.iter().all(|st| (st.grip - 4.0).abs() < 1e-9), "{s:?}");
}

#[test]
fn a_round_hole_over_a_slot_is_a_stack() {
    let sl = Bore {
        point: Vec3::new(20.0, 15.0, 0.0),
        axis: Vec3::new(0.0, 0.0, 1.0),
        d: 6.0,
        t: [0.0, 3.0],
        slot: Some(Slot { length: 12.0, along: Vec3::new(0.0, 1.0, 0.0) }),
        faces: Vec::new(),
        rims: Vec::new(),
    };
    // The round hole sits 2 mm off the slot's centre, over its length.
    let round = hole([20.0, 17.0, 3.0], [0.0, 2.0], 6.0);
    let s = stacks(&[&[sl], &[round]], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
    let st = &s.stacks[0];
    assert!((st.grip - 5.0).abs() < 1e-9, "{st:?}");
    assert_eq!(st.layers.len(), 2, "{st:?}");
    assert!(st.layers[0].slot.is_none(), "{st:?}");
    assert!(st.layers[1].slot.is_some(), "{st:?}");
}

#[test]
fn slots_on_one_centre_line_stack_through_their_shared_middle() {
    let sl = |x: f64| Bore {
        point: Vec3::new(x, 10.0, 0.0),
        axis: Vec3::new(0.0, 0.0, 1.0),
        d: 6.0,
        t: [0.0, 3.0],
        slot: Some(Slot { length: 12.0, along: Vec3::new(1.0, 0.0, 0.0) }),
        faces: Vec::new(),
        rims: Vec::new(),
    };
    let s = stacks(&[&[sl(10.0)], &[sl(11.0)]], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
    assert!((s.stacks[0].grip - 3.0).abs() < 1e-9, "{s:?}");
    assert_eq!(s.stacks[0].layers.len(), 2, "{s:?}");
    // Through the middle of the length they share ([8, 13] in x): the first slot's own
    // centre (x=10) would be the wrong answer.
    let st = &s.stacks[0];
    assert!((st.start.x - 10.5).abs() < 1e-9 && (st.start.y - 10.0).abs() < 1e-9 && (st.start.z - 3.0).abs() < 1e-9, "{st:?}");
    assert!(st.axis.z < -0.999, "{st:?}");
}

#[test]
fn a_chain_of_slots_past_its_own_start_stacks_in_runs() {
    // Four slots, each centred 5 mm from the last: every pair meets its neighbour, but the
    // first and last share nothing, so no one axis runs through all four. Two bodies carry
    // the same chain: it answers two stacks (the runs [0, 5] and [10, 15]), not one on the
    // first slot's centre.
    let sl = |x: f64| Bore {
        point: Vec3::new(x, 10.0, 0.0),
        axis: Vec3::new(0.0, 0.0, 1.0),
        d: 6.0,
        t: [0.0, 3.0],
        slot: Some(Slot { length: 12.0, along: Vec3::new(1.0, 0.0, 0.0) }),
        faces: Vec::new(),
        rims: Vec::new(),
    };
    let a = [sl(0.0), sl(5.0), sl(10.0), sl(15.0)];
    let b = a.clone();
    let s = stacks(&[&a, &b], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 2, "{s:?}");
    assert_eq!(s.lone.len(), 0, "{s:?}");
    // The runs' axes: through the middle of what each shares (x = 2.5 and 12.5).
    let starts: Vec<f64> = s.stacks.iter().map(|st| st.start.x).collect();
    assert!(starts.iter().any(|x| (x - 2.5).abs() < 1e-9) && starts.iter().any(|x| (x - 12.5).abs() < 1e-9), "{s:?}");
}

#[test]
fn a_bore_far_along_the_axis_holds_no_slot() {
    // A round bore a hundred millimetres along the slots' axis, within the axis tolerance of
    // the lower slot but past it from the upper: it never runs with either, so the slots
    // still stack with each other and the bore answers lone.
    let sl = |y: f64, z0: f64| Bore {
        point: Vec3::new(0.0, y, z0),
        axis: Vec3::new(0.0, 0.0, 1.0),
        d: 6.0,
        t: [0.0, 2.0],
        slot: Some(Slot { length: 12.0, along: Vec3::new(1.0, 0.0, 0.0) }),
        faces: Vec::new(),
        rims: Vec::new(),
    };
    // Across the slots' length (their centre segments swallow any offset along it): the
    // bore 0.06 from the lower slot and 0.15 from the upper, the slots 0.09 apart.
    let a = [sl(10.0, 0.0), hole([0.0, 9.94, 100.0], [0.0, 2.0], 6.0)];
    let b = [sl(10.09, 2.0)];
    let s = stacks(&[&a, &b], &opts()).unwrap();
    assert_eq!(s.stacks.len(), 1, "{s:?}");
    assert_eq!(s.stacks[0].layers.len(), 2, "{s:?}");
    assert_eq!(s.lone.len(), 1, "{s:?}");
}

#[test]
fn a_slot_under_a_slot_under_a_round_hole_stacks_in_either_body_order() {
    // Three touching 2 mm plates on one bolt line: a round hole in the top plate (z 4…6) and a
    // slot in each plate under it (z 2…4 and z 0…2). The bottom slot touches no round hole,
    // only the slot between, so it is on the bolt whichever slotted plate the call lists
    // first: three layers and a 6 mm grip.
    let sl = |z0: f64| Bore {
        point: Vec3::new(0.0, 0.0, z0),
        axis: Vec3::new(0.0, 0.0, 1.0),
        d: 6.0,
        t: [0.0, 2.0],
        slot: Some(Slot { length: 12.0, along: Vec3::new(1.0, 0.0, 0.0) }),
        faces: Vec::new(),
        rims: Vec::new(),
    };
    let round = hole([0.0, 0.0, 4.0], [0.0, 2.0], 6.0);
    for (first, second) in [(sl(2.0), sl(0.0)), (sl(0.0), sl(2.0))] {
        let s = stacks(&[std::slice::from_ref(&round), &[first], &[second]], &opts()).unwrap();
        assert_eq!(s.stacks.len(), 1, "{s:?}");
        assert_eq!(s.stacks[0].layers.len(), 3, "{s:?}");
        assert!((s.stacks[0].grip - 6.0).abs() < 1e-9, "{s:?}");
        assert!(s.lone.is_empty(), "{s:?}");
    }
    // 2,000 slotted plates under the round hole, the farthest listed first: each slot reaches
    // the hole only through all the slots above it.
    let plates: Vec<Vec<Bore>> =
        std::iter::once(vec![hole([0.0, 0.0, 4000.0], [0.0, 2.0], 6.0)]).chain((0..2000).map(|k| vec![sl(2.0 * f64::from(k))])).collect();
    let bodies: Vec<&[Bore]> = plates.iter().map(Vec::as_slice).collect();
    let s = stacks(&bodies, &opts()).unwrap();
    assert_eq!((s.stacks.len(), s.lone.len()), (1, 0));
    assert_eq!(s.stacks[0].layers.len(), 2001);
    assert!((s.stacks[0].grip - 4002.0).abs() < 1e-9, "{}", s.stacks[0].grip);
}

#[test]
fn too_many_nearly_coaxial_holes_refuse() {
    let far: Vec<Bore> = (0..2000).map(|i| hole([0.0, 0.0, f64::from(i)], [0.0, 0.1], 5.0)).collect();
    let near: Vec<Bore> = (0..2000).map(|i| hole([0.1, 0.0, f64::from(i)], [0.0, 0.1], 5.0)).collect();
    assert!(stacks(&[&far, &near], &opts()).is_err());
}

/// Main's tests on hand-built records (the faces and rims each bore names, slots, split holes,
/// keyway pieces, a split side, the counterbore and the countersink), ported onto real bodies.
/// Each fixture is built through the kernel (extrude, revolve, boolean, split_faces). A real
/// body's face and edge numbers are the kernel's, not the ones a record wrote, so the expected
/// faces and rims are read off the body's own geometry: its cylinder (and cone) faces, and the
/// edges that run round the hole's axis at one height.
mod real_walls {
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    use scx_surface::Surface;
    use solidcraft_kernel::{Body, SplitTool, split_faces};
    use solidcraft_values::{Loop2, Plane, Region2, Vec2, Vec3};
    use solidcraft_math::det::DetMath;

    use super::{arc, bores_of, holed, line, near, p, plate, span_z, turned_hole};

    /// The point at `radius` and `angle` (radians) about the origin.
    fn on(radius: f64, angle: f64) -> Vec2 {
        p(radius * angle.det_cos(), radius * angle.det_sin())
    }

    /// The faces of `body` whose surface `kind` accepts, ascending.
    fn faces_where(body: &Body, kind: fn(&Surface) -> bool) -> Vec<usize> {
        let v = body.view().unwrap();
        (0..v.face_count()).filter(|&f| v.surface(f).is_some_and(kind)).collect()
    }

    /// The faces of `body` on a cylinder, ascending.
    fn cylinder_faces(body: &Body) -> Vec<usize> {
        faces_where(body, |s| matches!(s, Surface::Cylinder(_)))
    }

    /// The faces of `body` on a cone, ascending.
    fn cone_faces(body: &Body) -> Vec<usize> {
        faces_where(body, |s| matches!(s, Surface::Cone(_)))
    }

    /// The edges of `body` that run round one of `circles` (the centre in x, y of a circle about a
    /// line along z, and its radius) at one height: five points along the edge (its ends, its
    /// middle and the quarters between) all at that distance from that line and at the height of
    /// the first. A seam or a side runs along the axis and is no rim. Ascending.
    fn rims_on(body: &Body, circles: &[(Vec2, f64)]) -> Vec<usize> {
        let v = body.view().unwrap();
        (0..v.edge_count())
            .filter(|&e| {
                let Some((curve, [a, b])) = v.edge_curve(e) else { return false };
                let points: Option<Vec<Vec3>> =
                    (0..=4).map(|k| solidcraft_kernel::curves::curve_point(curve, a + (b - a) * f64::from(k) / 4.0)).collect();
                let Some(points) = points else { return false };
                let level = points.iter().all(|q| (q.z - points[0].z).abs() < 1e-6);
                level && circles.iter().any(|(c, r)| points.iter().all(|q| ((q.x - c.x).det_hypot(q.y - c.y) - r).abs() < 1e-6))
            })
            .collect()
    }

    /// The heights of the starts of `edges` of `body`, ascending, repeats (within 1e-6) dropped.
    fn heights(body: &Body, edges: &[usize]) -> Vec<f64> {
        let v = body.view().unwrap();
        let mut zs: Vec<f64> = edges.iter().map(|&e| v.point(v.ends(e).unwrap()[0]).unwrap().z).collect();
        zs.sort_by(f64::total_cmp);
        zs.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        zs
    }

    /// Whether `a` and `b` hold the same values, in order, each within 1e-6.
    fn same(a: &[f64], b: &[f64]) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6)
    }

    /// The 20 mm square plate, 2 mm thick, with a Ø6 hole whose wall covers the angles `from` to
    /// `to` (counterclockwise, radians, `from < to`, less than a turn apart): the rest of the turn
    /// is a notch out to radius 6, its sides radial lines at `from` and `to` and its far side a
    /// polyline of chords at radius 6, so the wall is the only round face. The loop runs
    /// clockwise: back along the wall from `to` to `from`, out, round the notch, and in.
    fn keyed(from: f64, to: f64) -> Body {
        let mut segs = vec![arc(Vec2::ZERO, 3.0, to, -(to - from)), line(on(3.0, from), on(6.0, from))];
        let gap = TAU - (to - from);
        let steps = (gap / 0.5).ceil().max(1.0) as usize;
        let mut prev = on(6.0, from);
        for k in 1..=steps {
            let next = on(6.0, from - gap * k as f64 / steps as f64);
            segs.push(line(prev, next));
            prev = next;
        }
        segs.push(line(prev, on(3.0, to)));
        holed(Loop2 { segs }, 0.0, 2.0)
    }

    /// `body` (one cylinder face) with that face split along the vertical plane through the
    /// points at radius 3 and angles `at` (inside the wall) and `beyond` (in the notch, off the
    /// face): the wall in two pieces of one cylinder, meeting at `at`.
    fn split_wall(body: &Body, at: f64, beyond: f64) -> Body {
        let walls = cylinder_faces(body);
        assert_eq!(walls.len(), 1, "{walls:?}");
        let (a, b) = (on(3.0, at), on(3.0, beyond));
        let len = (b.x - a.x).det_hypot(b.y - a.y);
        let x = Vec3::new((b.x - a.x) / len, (b.y - a.y) / len, 0.0);
        let tool = SplitTool::Plane(Plane { origin: Vec3::new(a.x, a.y, 0.0), x, y: Vec3::Z });
        let split = split_faces(body, &walls, &tool).unwrap();
        assert_eq!(cylinder_faces(&split).len(), 2, "the wall in two pieces");
        split
    }

    /// The planar face of `body` in the half plane through the z axis at `angle`: every vertex on
    /// that plane and more than 1 mm out from the axis on the side `angle` points to.
    fn radial_face(body: &Body, angle: f64) -> usize {
        let v = body.view().unwrap();
        let (c, s) = (angle.det_cos(), angle.det_sin());
        let found: Vec<usize> = (0..v.face_count())
            .filter(|&f| {
                matches!(v.surface(f), Some(Surface::Plane(_)))
                    && v.uses(f).iter().flat_map(|(e, _)| v.ends(*e).unwrap()).all(|x| {
                        let q = v.point(x).unwrap();
                        (q.y * c - q.x * s).abs() < 1e-7 && q.x * c + q.y * s > 1.0
                    })
            })
            .collect();
        assert_eq!(found.len(), 1, "{found:?}");
        found[0]
    }

    /// `body` with the planar face beside its wall's side at `angle` split at mid-height (z = 1):
    /// the split puts a vertex in the middle of that side, which the wall's loop then uses as two
    /// collinear edges.
    fn split_side(body: &Body, angle: f64) -> Body {
        let side = radial_face(body, angle);
        let mid = SplitTool::Plane(Plane { origin: Vec3::new(0.0, 0.0, 1.0), ..Plane::XY });
        let split = split_faces(body, &[side], &mid).unwrap();
        let wall = cylinder_faces(&split);
        assert_eq!(wall.len(), 1, "{wall:?}");
        assert_eq!(split.view().unwrap().uses(wall[0]).len(), 5, "the side at {angle} rad in two edges: {:?}", split.view().unwrap().uses(wall[0]));
        split
    }

    /// The square plate's corner bitten by a quarter of a Ø6 hole (as `a_bitten_wall_is_not_a_bore`):
    /// the wall from angle 0 (its side on the face y = 0) to π/2 (on the face x = 0).
    fn bitten() -> Body {
        let outline = Loop2 {
            segs: vec![
                line(p(3.0, 0.0), p(10.0, 0.0)),
                line(p(10.0, 0.0), p(10.0, 10.0)),
                line(p(10.0, 10.0), p(0.0, 10.0)),
                line(p(0.0, 10.0), p(0.0, 3.0)),
                arc(Vec2::ZERO, 3.0, FRAC_PI_2, -FRAC_PI_2),
            ],
        };
        plate(&[Region2 { outer: outline, holes: Vec::new() }], 0.0, 2.0)
    }

    /// Test change: main read a record whose wall was one cylinder face with a seam and two closed
    /// rims, numbered face 0 and edges 1 and 2. Here the 2 mm plate with a Ø5 hole is extruded;
    /// the expected faces are the body's cylinder faces (the hole's wall is the only round face)
    /// and the expected rims are its edges round the Ø5 circle at one height, which must lie at
    /// both z = 0 and z = 2 (the seam runs along the axis and is no rim).
    #[test]
    fn a_round_hole_names_its_wall_and_its_two_rims() {
        let body = holed(Loop2 { segs: vec![arc(Vec2::ZERO, 2.5, 0.0, -TAU)] }, 0.0, 2.0);
        let (wall, rims) = (cylinder_faces(&body), rims_on(&body, &[(Vec2::ZERO, 2.5)]));
        assert!(!wall.is_empty());
        assert!(same(&heights(&body, &rims), &[0.0, 2.0]), "{:?} at {:?}", rims, heights(&body, &rims));
        let b = bores_of(&body);
        assert_eq!(b.len(), 1, "{b:?}");
        assert_eq!(b[0].faces, wall, "{b:?}");
        assert_eq!(b[0].rims, rims, "{b:?}");
    }

    /// Test change: main's record held the two half faces and four half circles by hand. Here the
    /// hole is drawn as two half circles (as `two_halves_of_one_cylinder_close_into_one_round_hole`)
    /// and its wall split along the plane y = 0 through the axis, where the halves meet: the
    /// expected faces are the two half faces of one cylinder, the expected rims the four half
    /// circles, two at z = 0 and two at z = 2.5.
    ///
    /// Test change (round 24, scx KS57S1): the extrusion now joins a circle's arcs into one wall
    /// as the pin does (`join_circle_runs`), so the two drawn halves extrude to one face; the
    /// split face along y = 0 gives the two halves the test is about.
    #[test]
    fn two_half_walls_name_both_faces_and_all_four_arcs() {
        let drawn = holed(Loop2 { segs: vec![arc(Vec2::ZERO, 2.5, 0.0, -PI), arc(Vec2::ZERO, 2.5, PI, -PI)] }, 0.0, 2.5);
        let whole = cylinder_faces(&drawn);
        assert_eq!(whole.len(), 1, "the drawn halves of one circle extrude as one wall: {whole:?}");
        let along_axis = SplitTool::Plane(Plane { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z });
        let body = split_faces(&drawn, &whole, &along_axis).unwrap();
        let (wall, rims) = (cylinder_faces(&body), rims_on(&body, &[(Vec2::ZERO, 2.5)]));
        assert_eq!(wall.len(), 2, "{wall:?}");
        assert_eq!(rims.len(), 4, "{rims:?}");
        assert!(same(&heights(&body, &rims), &[0.0, 2.5]), "{:?} at {:?}", rims, heights(&body, &rims));
        let b = bores_of(&body);
        assert_eq!(b.len(), 1, "{b:?}");
        assert_eq!(b[0].faces, wall, "{b:?}");
        assert_eq!(b[0].rims, rims, "{b:?}");
    }

    /// Test change: main's record held the slot's two half-cylinder ends by hand. Here the obround
    /// slot of `two_facing_half_walls_are_one_slot` is extruded (Ø6, 3 mm thick, its ends' centres
    /// at the origin and at (0, 6)): the expected faces are its two cylinder faces, the expected
    /// rims the four half circles round those centres at radius 3, at z = 0 and z = 3.
    #[test]
    fn a_slot_names_both_ends() {
        let slot = Loop2 {
            segs: vec![
                arc(Vec2::ZERO, 3.0, 0.0, -PI),
                line(p(-3.0, 0.0), p(-3.0, 6.0)),
                arc(p(0.0, 6.0), 3.0, PI, -PI),
                line(p(3.0, 6.0), p(3.0, 0.0)),
            ],
        };
        let body = holed(slot, 0.0, 3.0);
        let (ends, rims) = (cylinder_faces(&body), rims_on(&body, &[(Vec2::ZERO, 3.0), (p(0.0, 6.0), 3.0)]));
        assert_eq!(ends.len(), 2, "{ends:?}");
        assert_eq!(rims.len(), 4, "{rims:?}");
        let b = bores_of(&body);
        assert_eq!(b.len(), 1, "{b:?}");
        assert!(b[0].slot.is_some(), "{b:?}");
        assert_eq!(b[0].faces, ends, "{b:?}");
        assert_eq!(b[0].rims, rims, "{b:?}");
    }

    /// Test change: main split a record's side edge into two collinear edges by hand, and swapped
    /// which side was numbered first. Here the planar face beside one side is split at z = 1, which
    /// puts a vertex in the middle of that side (checked: the wall's loop then uses five edges);
    /// either side is split in turn in place of the renumbering. The quarter wall (π/2, a plate's
    /// corner bitten by a Ø6 hole) stays no bore. The keyway wall (0.3 to 2π − 0.3, `keyed`) stays
    /// one bore of Ø6 whose rims are its two arcs at radius 3 (z = 0 and z = 2); its diameter is
    /// read within 1e-9 (as this file's other real-body tests do) where main compared the record's
    /// exact 6.0, since the radius comes back through the kernel's surface.
    #[test]
    fn a_corner_fillet_with_a_side_split_in_two_is_not_a_bore() {
        for angle in [0.0, FRAC_PI_2] {
            let body = split_side(&bitten(), angle);
            let b = super::super::bores(&body.view().unwrap());
            assert_eq!(b.as_ref().map(Vec::len).ok(), Some(0), "side at {angle}: {b:?}");
        }
        for angle in [0.3, TAU - 0.3] {
            let body = split_side(&keyed(0.3, TAU - 0.3), angle);
            let rims = rims_on(&body, &[(Vec2::ZERO, 3.0)]);
            assert_eq!(rims.len(), 2, "{rims:?}");
            let b = bores_of(&body);
            assert_eq!(b.len(), 1, "side at {angle}: {b:?}");
            assert!((b[0].d - 6.0).abs() < 1e-9, "{b:?}");
            assert_eq!(b[0].rims, rims, "{b:?}");
        }
    }

    /// Test change: main's record held a wall of 0.3 to 2π − 0.3 rad by hand and numbered its sides
    /// either way round. Here `keyed(0.3, 2π − 0.3)` cuts that wall out of a plate; in place of
    /// the renumbering the same wall is also built with its keyway on the other side (0.3 + π to
    /// 3π − 0.3), the body's sides then met in the other order. Expected: one round bore of Ø6 on
    /// the z axis from z = 0 to 2 (read with `span_z`, as the axis may come either way), its face
    /// the one cylinder face and its rims the two arcs at radius 3. Values within 1e-9, as this
    /// file's other real-body tests, where main compared the record's exact numbers.
    #[test]
    fn a_keyway_hole_is_a_bore_with_its_arcs() {
        for (from, to) in [(0.3, TAU - 0.3), (0.3 + PI, 3.0 * PI - 0.3)] {
            let body = keyed(from, to);
            let (wall, rims) = (cylinder_faces(&body), rims_on(&body, &[(Vec2::ZERO, 3.0)]));
            assert_eq!(wall.len(), 1, "{wall:?}");
            assert!(same(&heights(&body, &rims), &[0.0, 2.0]), "{:?} at {:?}", rims, heights(&body, &rims));
            let b = bores_of(&body);
            assert_eq!(b.len(), 1, "{from}..{to}: {b:?}");
            assert!((b[0].d - 6.0).abs() < 1e-9, "{b:?}");
            assert!(b[0].point.x.abs() < 1e-9 && b[0].point.y.abs() < 1e-9, "{b:?}");
            assert!(near(span_z(&b[0]), [0.0, 2.0]), "{b:?}");
            assert_eq!(b[0].slot, None);
            assert_eq!(b[0].faces, wall);
            assert_eq!(b[0].rims, rims);
        }
    }

    /// Test change: main joined two hand-built partial walls into one record. Here the keyed wall
    /// covering both pieces is cut out of a plate and its one cylinder face split along a vertical
    /// plane through the wall at the pieces' common angle and through a point of the notch (so it
    /// crosses the face once): two pieces of one cylinder, as main's. 0.34 to 5.94 split at 3.74
    /// (3.4 + 2.2 = 5.6 rad, over π + 0.1): one bore with both faces and all four arcs (radius 3,
    /// z = 0 and 2). 0.3 to 2.5 split at 1.3 (1.0 + 1.2 = 2.2 rad) is no bore, nor is one piece of
    /// 3.2 rad (0.3 to 3.5) alone.
    #[test]
    fn a_keyway_that_cuts_the_wall_in_two_pieces_is_one_bore_when_they_reach_over_half_a_turn() {
        let body = split_wall(&keyed(0.34, 5.94), 3.74, 6.2);
        let (wall, rims) = (cylinder_faces(&body), rims_on(&body, &[(Vec2::ZERO, 3.0)]));
        assert_eq!(rims.len(), 4, "{rims:?}");
        let b = bores_of(&body);
        assert_eq!(b.len(), 1, "{b:?}");
        assert_eq!(b[0].faces, wall);
        assert_eq!(b[0].rims, rims);
        let few = bores_of(&split_wall(&keyed(0.3, 2.5), 1.3, 4.0));
        assert!(few.is_empty(), "{few:?}");
        assert!(bores_of(&keyed(0.3, 3.5)).is_empty());
    }

    /// Test change: as above, the pieces are one keyed wall split by a vertical plane (through the
    /// wall at the split angle and a point of the notch). 0 to 5.2 split at 3.2 (3.2 + 2.0 = 5.2
    /// rad), and split at exactly π (π + 2.0584 = 5.2 rad): each one bore with both faces and the
    /// four arcs at radius 3. 0 to 3.24 split at 3.2 (3.24 rad, under π + 0.1 = 3.2416): no bore.
    #[test]
    fn a_split_keyway_wall_with_a_piece_of_about_half_a_turn_is_one_bore() {
        for at in [3.2, PI] {
            let body = split_wall(&keyed(0.0, 5.2), at, 5.8);
            let (wall, rims) = (cylinder_faces(&body), rims_on(&body, &[(Vec2::ZERO, 3.0)]));
            assert_eq!(rims.len(), 4, "{rims:?}");
            let b = bores_of(&body);
            assert_eq!(b.len(), 1, "split at {at}: {b:?}");
            assert_eq!(b[0].faces, wall);
            assert_eq!(b[0].rims, rims);
        }
        let few = bores_of(&split_wall(&keyed(0.0, 3.24), 3.2, 4.5));
        assert!(few.is_empty(), "{few:?}");
    }

    /// Test change: main's walls were hand-built records; here each is `keyed(0, span)` cut out of
    /// a plate. Spans π and π + 0.05 (no more than π + 0.1, and no other half to make a slot
    /// with) are no bore; π + 0.15 is a hole with a keyway, one bore whose face is the one
    /// cylinder face.
    #[test]
    fn a_wall_of_half_a_turn_or_a_little_over_is_no_bore() {
        for span in [PI, PI + 0.05] {
            let b = bores_of(&keyed(0.0, span));
            assert!(b.is_empty(), "span {span}: {b:?}");
        }
        let body = keyed(0.0, PI + 0.15);
        let b = bores_of(&body);
        assert_eq!(b.len(), 1, "{b:?}");
        assert_eq!(b[0].faces, cylinder_faces(&body));
    }

    /// Test change: main's record held two seamed walls by hand, numbered narrow first. Here the
    /// counterbore is turned out of a 2 mm plate: Ø5 from z = 0 to 0.8, Ø9 from 0.8 to 2. Two
    /// bores, read in order of diameter (a real body's face order is the kernel's): the Ø5 one
    /// from z = 0 to 0.8 with the Ø5 cylinder face and the edges round Ø5 at z = 0 and 0.8, the
    /// Ø9 one from z = 0.8 to 2 with the Ø9 face and the edges round Ø9 at z = 0.8 and 2.
    /// Diameters within 1e-9 (main compared the record's exact values).
    #[test]
    fn a_counterbore_is_two_bores_each_with_its_own_face_and_rims() {
        let body = turned_hole(0.0, 2.0, &[p(0.0, -1.0), p(2.5, -1.0), p(2.5, 0.8), p(4.5, 0.8), p(4.5, 3.0), p(0.0, 3.0)]);
        let mut b = bores_of(&body);
        b.sort_by(|x, y| x.d.total_cmp(&y.d));
        assert_eq!(b.len(), 2, "{b:?}");
        let v = body.view().unwrap();
        let radius_of = |f: usize| match v.surface(f) {
            Some(Surface::Cylinder(c)) => c.radius().mm(),
            _ => f64::NAN,
        };
        for (bore, (r, span)) in b.iter().zip([(2.5, [0.0, 0.8]), (4.5, [0.8, 2.0])]) {
            assert!((bore.d - 2.0 * r).abs() < 1e-9, "{bore:?}");
            assert!(near(span_z(bore), span), "{bore:?}");
            let wall: Vec<usize> = cylinder_faces(&body).into_iter().filter(|&f| (radius_of(f) - r).abs() < 1e-9).collect();
            let rims = rims_on(&body, &[(Vec2::ZERO, r)]);
            assert!(same(&heights(&body, &rims), &span), "{:?} at {:?}", rims, heights(&body, &rims));
            assert_eq!(bore.faces, wall, "{bore:?}");
            assert_eq!(bore.rims, rims, "{bore:?}");
        }
    }

    /// Test change: main gave a hand-built cone face its two circles. Here the countersunk hole of
    /// `a_countersink_extends_the_walls_extent` is turned out of the plate (Ø5 wall from z = 0 to
    /// 0.5, a 90° cone from Ø5 there to Ø8 at the top face z = 2). One bore from z = 0 to 2 whose
    /// faces are the cylinder and cone faces together and whose rims are the edges round Ø5 (at
    /// z = 0, and at 0.5 where the cone meets the wall) and round Ø8 at z = 2.
    #[test]
    fn a_countersink_cone_joins_the_bore_with_its_rims() {
        let body = turned_hole(0.0, 2.0, &[p(0.0, -1.0), p(2.5, -1.0), p(2.5, 0.5), p(4.0, 2.0), p(4.0, 3.0), p(0.0, 3.0)]);
        let mut faces = cylinder_faces(&body);
        faces.extend(cone_faces(&body));
        faces.sort_unstable();
        let rims = rims_on(&body, &[(Vec2::ZERO, 2.5), (Vec2::ZERO, 4.0)]);
        assert!(same(&heights(&body, &rims), &[0.0, 0.5, 2.0]), "{:?} at {:?}", rims, heights(&body, &rims));
        let b = bores_of(&body);
        assert_eq!(b.len(), 1, "{b:?}");
        assert!(near(span_z(&b[0]), [0.0, 2.0]), "{b:?}");
        assert_eq!(b[0].faces, faces, "{b:?}");
        assert_eq!(b[0].rims, rims, "{b:?}");
    }

    /// Main's `circular_rims_give_depth_in_either_face_parameter_order`
    /// (crates/feature-holes/src/hole_stacks_tests.rs, `mod records`; main's version is at git
    /// commit a3eca1c3c1): a round hole's record read as written and again with its cylinder
    /// face's (u, v) parameters swapped (its domain and every pcurve point), both giving the depth
    /// [0, 2]. The kernel decides a real body's face parameterisation, so no body with the
    /// parameters swapped can be built; the unswapped half is `a_round_hole_is_one_bore_with_its_extent`.
    #[test]
    #[ignore = "scx gap: no body from loose faces: a cylinder face with its (u, v) parameters swapped cannot be built through the kernel"]
    fn circular_rims_give_depth_in_either_face_parameter_order() {}
}

/// Parity of the indexed pairing and stacks passes with the all-pairs ones they replaced
/// (`reference`), on seeded random inputs and on the inputs the indexes must not trust, and the
/// counts of the comparisons the indexes save.
mod parity {
    use solidcraft_values::Vec3;
    use solidcraft_math::prelude::*;

    use super::super::{
        COAXIAL, MAX_CROSSES, NEAR, Wall, join_reached_slots, pair_walls, probe,
        reference::{join_reached_slots_ref, pair_walls_ref, stacks_ref},
    };
    use super::{Bore, Options, Slot, stacks};

    /// A small xorshift generator: the fixed seeds make every run the same.
    struct Rng(u64);

    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
        }

        fn unit(&mut self) -> f64 {
            (self.next() >> 11) as f64 / (1u64 << 53) as f64
        }

        fn below(&mut self, n: usize) -> usize {
            (self.next() % n.max(1) as u64) as usize
        }

        fn pick<T: Copy>(&mut self, xs: &[T]) -> T {
            xs[self.below(xs.len())]
        }

        fn shuffle<T>(&mut self, xs: &mut [T]) {
            for i in (1..xs.len()).rev() {
                let j = self.below(i + 1);
                xs.swap(i, j);
            }
        }
    }

    fn z() -> Vec3 {
        Vec3::new(0.0, 0.0, 1.0)
    }

    /// The unit axis tilted by `slope` from +z.
    fn tilt(slope: f64) -> Vec3 {
        Vec3::new(slope, 0.0, 1.0).normalized().unwrap_or(z())
    }

    /// Two unit vectors across `axis`, at right angles.
    fn across(axis: Vec3) -> (Vec3, Vec3) {
        let helper = if axis.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
        let e1 = axis.cross(helper).normalized().unwrap_or(Vec3::new(1.0, 0.0, 0.0));
        (e1, axis.cross(e1))
    }

    fn wall(point: Vec3, axis: Vec3, radius: f64, t: [f64; 2], opening: Option<Vec3>, piece: bool, covered: f64) -> Wall {
        Wall { point, axis, radius, t, opening, faces: Vec::new(), rims: Vec::new(), covered, piece }
    }

    /// Walls shaped like a sheet-metal record's: `holes` round holes cut as two half faces (a few
    /// a hair off coaxial, a few a hair off in radius or extent), `slots` obround slots as two
    /// end faces, `pieces` keyway pieces and `whole` closed walls, on a lattice with repeats, in
    /// random order. `hostile` also plants values the index must not trust.
    fn walls(rng: &mut Rng, holes: usize, slots: usize, pieces: usize, whole: usize, hostile: bool) -> Vec<Wall> {
        let axes = [z(), z(), z(), Vec3::new(0.0, 0.0, -1.0), tilt(1e-3), tilt(4e-3), tilt(6e-3), Vec3::new(1.0, 0.0, 0.0)];
        let radii = [1.5, 2.5, 2.5, 3.0];
        let radius_gap = [0.0, 0.0, 0.0, NEAR, -NEAR, 1.01e-6, 3e-6];
        let lengths = [2.0, 2.0, 3.0, 5.0];
        let perp = [0.0, 0.0, 5e-4, COAXIAL, COAXIAL * 1.000_001, 1.1e-3, 0.02];
        let extent_gap = [0.0, 0.0, 5e-4, COAXIAL, 1.1e-3];
        let shifts = [0.0, 0.0, 1.5, -2.0, 40.0];
        let turn = [0.0f64, 0.05, 0.4, 0.5];
        let mut out = Vec::new();
        let site = |rng: &mut Rng| {
            let (x, y, h) = (rng.below(30), rng.below(30), rng.below(3));
            Vec3::new(x as f64 * 8.0, y as f64 * 8.0, h as f64 * 0.5)
        };
        let pair = |out: &mut Vec<Wall>, rng: &mut Rng, slot: bool| {
            let axis = rng.pick(&axes);
            let (e1, e2) = across(axis);
            let r = rng.pick(&radii);
            let len = rng.pick(&lengths);
            let t = [0.0, len];
            let p = site(rng);
            let theta = rng.unit() * std::f64::consts::TAU;
            let dir = e1 * theta.det_cos() + e2 * theta.det_sin();
            let (disp, oa) = if slot { (rng.pick(&[3.0, 10.0, 25.0, 25.0]), dir) } else { (rng.pick(&perp), dir) };
            let shift = rng.pick(&shifts);
            let flip = rng.below(4) == 0;
            let bt = if flip { [shift - t[1] - rng.pick(&extent_gap), shift - t[0]] } else { [t[0] - shift, t[1] - shift + rng.pick(&extent_gap)] };
            let baxis = if flip { Vec3::new(-axis.x, -axis.y, -axis.z) } else { axis };
            let angle = rng.pick(&turn);
            let ob = (oa * -1.0) * angle.det_cos() + axis.cross(oa) * angle.det_sin();
            out.push(wall(p, axis, r, t, Some(oa), false, std::f64::consts::PI));
            out.push(wall(p + axis * shift + dir * disp, baxis, r + rng.pick(&radius_gap), bt, Some(ob), false, std::f64::consts::PI));
        };
        for _ in 0..holes {
            pair(&mut out, rng, false);
        }
        for _ in 0..slots {
            pair(&mut out, rng, true);
        }
        for _ in 0..pieces {
            let (p, r, len) = (site(rng), rng.pick(&radii), rng.pick(&lengths));
            let covered = rng.pick(&[1.0, 2.0, 2.9, 3.3, 4.0]);
            out.push(wall(p, z(), r, [0.0, len], None, true, covered));
            // Its sibling piece on the same cylinder, closing the hole.
            out.push(wall(p, z(), r, [0.0, len], None, true, covered));
        }
        for _ in 0..whole {
            let (p, r, len) = (site(rng), rng.pick(&radii), rng.pick(&lengths));
            out.push(wall(p, z(), r, [0.0, len], None, false, std::f64::consts::TAU));
        }
        if hostile {
            let bad = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e300, -1e300];
            for _ in 0..3 {
                let k = rng.below(out.len().max(1));
                if let Some(w) = out.get_mut(k) {
                    let v = rng.pick(&bad);
                    match rng.below(5) {
                        0 => w.point.x = v,
                        1 => w.t[1] = v,
                        2 => w.radius = v,
                        3 => w.axis = Vec3::new(0.0, 0.0, 0.0),
                        _ => w.point.z = v,
                    }
                }
            }
        }
        rng.shuffle(&mut out);
        for (i, w) in out.iter_mut().enumerate() {
            w.faces = vec![i];
        }
        out
    }

    fn same_walls(w: &[Wall]) {
        assert_eq!(format!("{:?}", pair_walls(w)), format!("{:?}", pair_walls_ref(w)));
    }

    #[test]
    fn indexed_pairing_matches_the_all_pairs_pairing_on_random_walls() {
        for seed in 1..=40u64 {
            let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
            let (holes, slots, pieces, whole) = (rng.below(120), rng.below(60), rng.below(12), rng.below(10));
            same_walls(&walls(&mut rng, holes, slots, pieces, whole, false));
        }
    }

    #[test]
    fn indexed_pairing_matches_with_values_the_index_cannot_trust() {
        for seed in 1..=40u64 {
            let mut rng = Rng(seed.wrapping_mul(0xD1B5_4A32_D192_ED03) | 1);
            same_walls(&walls(&mut rng, 60, 20, 4, 4, true));
        }
    }

    #[test]
    fn indexed_pairing_matches_at_the_tolerance_edges_duplicates_and_degenerate_walls() {
        let mut v = Vec::new();
        let edge = [COAXIAL, COAXIAL * (1.0 + f64::EPSILON), COAXIAL * (1.0 - f64::EPSILON), 0.0];
        for (k, e) in edge.iter().cycle().take(40).enumerate() {
            // Half pairs at the coaxial edge, a radius exactly NEAR apart, extents exactly COAXIAL apart.
            let p = Vec3::new((k % 5) as f64 * 8.0, (k / 5) as f64 * 8.0, 0.0);
            v.push(wall(p, z(), 2.5, [0.0, 2.0], Some(Vec3::new(1.0, 0.0, 0.0)), false, std::f64::consts::PI));
            v.push(wall(
                p + Vec3::new(0.0, *e, 0.0),
                z(),
                2.5 + NEAR,
                [COAXIAL, 2.0 - COAXIAL],
                Some(Vec3::new(-1.0, 0.0, 0.0)),
                false,
                std::f64::consts::PI,
            ));
        }
        // Duplicates of one wall, zero-length extents, zero radius.
        for _ in 0..8 {
            v.push(wall(Vec3::new(0.5, 0.0, 0.0), z(), 2.5, [0.0, 2.0], Some(Vec3::new(1.0, 0.0, 0.0)), false, std::f64::consts::PI));
        }
        v.push(wall(Vec3::new(9.0, 9.0, 0.0), z(), 2.5, [1.0, 1.0], Some(Vec3::new(1.0, 0.0, 0.0)), false, std::f64::consts::PI));
        v.push(wall(Vec3::new(9.0, 9.0, 0.0), z(), 0.0, [0.0, 2.0], Some(Vec3::new(-1.0, 0.0, 0.0)), false, std::f64::consts::PI));
        for (i, w) in v.iter_mut().enumerate() {
            w.faces = vec![i];
        }
        same_walls(&v);
        v.reverse();
        same_walls(&v);
    }

    /// One bore of a round hole: `x`, `y` across, the extent `t`, along `axis`.
    fn round(x: f64, y: f64, axis: Vec3, t: [f64; 2], d: f64) -> Bore {
        Bore { point: Vec3::new(x, y, 0.0), axis, d, t, slot: None, faces: Vec::new(), rims: Vec::new() }
    }

    fn slot_at(x: f64, y: f64, axis: Vec3, t: [f64; 2], d: f64, length: f64, along: Vec3) -> Bore {
        Bore { point: Vec3::new(x, y, 0.0), axis, d, t, slot: Some(Slot { length, along }), faces: Vec::new(), rims: Vec::new() }
    }

    /// Bodies of round holes and slots on a lattice, offsets at the tolerance's edges. `hostile`
    /// plants values the index must not trust.
    fn bodies(rng: &mut Rng, count: usize, holes: usize, slots: usize, tol: f64, hostile: bool) -> Vec<Vec<Bore>> {
        let axes = [z(), z(), z(), Vec3::new(0.0, 0.0, -1.0), tilt(1e-3), tilt(4e-3), tilt(6e-3)];
        let jitter = [0.0, 0.0, tol * 0.5, tol, tol * (1.0 + 1e-9), tol * (1.0 - 1e-9), tol * 2.0, 0.07];
        let alongs = [
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2, 0.0),
            Vec3::new(1.0, 1e-5, 0.0),
            Vec3::new(1.0, 1e-3, 0.0),
        ];
        let mut out: Vec<Vec<Bore>> = (0..count).map(|_| Vec::new()).collect();
        for _ in 0..holes {
            let (x, y) = (rng.below(25) as f64 * 5.0, rng.below(25) as f64 * 5.0);
            let body = rng.below(count);
            let z0 = body as f64 * 3.0 + rng.pick(&[0.0, 0.0, 0.04, 0.05, 0.06]);
            let axis = rng.pick(&axes);
            if let Some(b) = out.get_mut(body) {
                b.push(round(x + rng.pick(&jitter), y + rng.pick(&jitter), axis, [z0, z0 + 3.0], rng.pick(&[3.0, 4.0, 6.0])));
            }
        }
        for _ in 0..slots {
            let (x, y) = (rng.below(25) as f64 * 5.0, rng.below(25) as f64 * 5.0);
            let body = rng.below(count);
            let z0 = body as f64 * 3.0 + rng.pick(&[0.0, 0.0, 0.05]);
            let axis = rng.pick(&axes);
            let (d, length) = (4.0, rng.pick(&[4.0, 8.0, 16.0]));
            let (jx, jy) = (rng.pick(&jitter), rng.pick(&jitter));
            if let Some(b) = out.get_mut(body) {
                b.push(slot_at(x + jx, y + jy, axis, [z0, z0 + 3.0], d, length, rng.pick(&alongs)));
            }
        }
        if hostile {
            let bad = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e300, -1e300];
            for _ in 0..3 {
                let body = rng.below(count);
                if let Some(b) = out.get_mut(body)
                    && !b.is_empty()
                {
                    let k = rng.below(b.len());
                    let v = rng.pick(&bad);
                    if let Some(h) = b.get_mut(k) {
                        match rng.below(5) {
                            0 => h.point.x = v,
                            1 => h.t[1] = v,
                            2 => h.d = v,
                            3 => h.axis = Vec3::new(2.0, 0.0, 0.0),
                            _ => {
                                if let Some(s) = h.slot.as_mut() {
                                    s.length = v;
                                } else {
                                    h.point.y = v;
                                }
                            }
                        }
                    }
                }
            }
        }
        out
    }

    fn same_stacks(bodies: &[Vec<Bore>], o: &Options) {
        let refs: Vec<&[Bore]> = bodies.iter().map(Vec::as_slice).collect();
        assert_eq!(format!("{:?}", stacks(&refs, o)), format!("{:?}", stacks_ref(&refs, o)));
    }

    #[test]
    fn indexed_stacks_match_the_all_pairs_stacks_on_random_bodies() {
        for seed in 1..=40u64 {
            let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
            let tol = *[0.1, 0.1, 0.0, 0.5, 1e-9].get(rng.below(5)).unwrap_or(&0.1);
            let o = Options { touching: *[0.05, 0.0, 1.0].get(rng.below(3)).unwrap_or(&0.05), axis_tolerance: tol };
            let (n, holes, slots) = (1 + rng.below(4), rng.below(150), rng.below(120));
            same_stacks(&bodies(&mut rng, n, holes, slots, tol, false), &o);
        }
    }

    #[test]
    fn indexed_stacks_match_with_values_the_index_cannot_trust() {
        for seed in 1..=40u64 {
            let mut rng = Rng(seed.wrapping_mul(0xD1B5_4A32_D192_ED03) | 1);
            let o = Options { touching: 0.05, axis_tolerance: 0.1 };
            same_stacks(&bodies(&mut rng, 3, 60, 60, 0.1, true), &o);
        }
        // A tolerance that is not a number, negative or huge keeps the full scan.
        for tol in [f64::NAN, -1.0, 1e300, f64::INFINITY] {
            let mut rng = Rng(7);
            same_stacks(&bodies(&mut rng, 3, 40, 40, 0.1, false), &Options { touching: 0.05, axis_tolerance: tol });
        }
    }

    #[test]
    fn slots_join_a_line_by_one_sort_as_they_do_pass_by_pass() {
        // Stretches scattered along a line, short against the gaps or long, so that some
        // slots chain to a member's stretch through other slots and some reach none; a few
        // that are not numbers or have no end.
        let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
        let mut chained = 0;
        for case in 0..2000usize {
            let (span, long) = (rng.pick(&[5.0, 40.0, 400.0]), rng.pick(&[0.5, 3.0, 30.0]));
            let touching = rng.pick(&[0.0, 0.05, 1.0]);
            let stretch = |rng: &mut Rng| {
                let t0 = (rng.unit() * span * 4.0).round() / 4.0;
                match rng.below(60) {
                    0 => (f64::NAN, t0),
                    1 => (t0, f64::INFINITY),
                    2 => (f64::NEG_INFINITY, t0),
                    _ => (t0, t0 + (rng.unit() * long * 4.0).round() / 4.0),
                }
            };
            let stretches: Vec<(f64, f64)> = (0..rng.below(4)).map(|_| stretch(&mut rng)).collect();
            let taken: Vec<(usize, (f64, f64))> = (0..rng.below(40)).map(|k| (stretches.len() + k, stretch(&mut rng))).collect();
            let run = |ours: bool| {
                let mut members: Vec<usize> = (0..stretches.len()).collect();
                let mut threaded = vec![false; stretches.len() + taken.len()];
                if ours {
                    join_reached_slots(&mut members, &mut threaded, &taken, |m| stretches.get(m).copied(), touching);
                } else {
                    join_reached_slots_ref(&mut members, &mut threaded, &taken, |m| stretches.get(m).copied(), touching);
                }
                (members, threaded)
            };
            let (new, old) = (run(true), run(false));
            assert_eq!(new, old, "case {case}: stretches {stretches:?}, slots {taken:?}, touching {touching}");
            chained += usize::from(new.0.len() > stretches.len());
        }
        assert!(chained > 300, "only {chained} cases joined a slot");
    }

    /// `lines` lines of two round holes (one per body) at 1 mm, with `slots` slots each along one
    /// of the lines (so none is free), every comparison between lines and slots counted.
    fn lines_and_slots(lines: usize, slots: usize) -> Vec<Vec<Bore>> {
        let holes =
            |body: usize| -> Vec<Bore> { (0..lines).map(|i| round(i as f64, 0.0, z(), [body as f64 * 3.0, body as f64 * 3.0 + 3.0], 4.0)).collect() };
        let on_lines: Vec<Bore> = (0..slots).map(|i| slot_at(i as f64, 0.0, z(), [0.0, 3.0], 4.0, 8.0, Vec3::new(0.0, 1.0, 0.0))).collect();
        vec![holes(0), holes(1), on_lines]
    }

    #[test]
    fn the_refusal_comes_at_the_same_comparison_count_as_before() {
        let o = Options { touching: 0.05, axis_tolerance: 0.1 };
        // The pairs of round holes (one per line), then lines x slots: exactly the ceiling is
        // still an answer, one slot more is the refusal.
        for (slots, refused) in [(1999usize, false), (2000, true)] {
            let b = lines_and_slots(2000, slots);
            let refs: Vec<&[Bore]> = b.iter().map(Vec::as_slice).collect();
            let (new, old) = (stacks(&refs, &o), stacks_ref(&refs, &o));
            assert_eq!(new.is_err(), refused);
            assert_eq!(format!("{new:?}"), format!("{old:?}"));
        }
        assert_eq!(2000 + 2000 * 1999, MAX_CROSSES);
        // Free slots: every pair counts once, F(F-1)/2 ≤ the ceiling at 2828 slots and over it at 2829.
        for (free, refused) in [(2828usize, false), (2829, true)] {
            let one: Vec<Bore> = (0..free).map(|i| slot_at(i as f64 * 3.0, 0.0, z(), [0.0, 3.0], 4.0, 8.0, Vec3::new(0.0, 1.0, 0.0))).collect();
            let (new, old) = (stacks(&[&one], &o), stacks_ref(&[&one], &o));
            assert_eq!(new.is_err(), refused);
            assert_eq!(format!("{new:?}"), format!("{old:?}"));
        }
        const { assert!(2828u64 * 2827 / 2 <= MAX_CROSSES && 2829u64 * 2828 / 2 > MAX_CROSSES) };
    }

    /// Sheet-metal-like walls, in random order: `holes` split holes and `slots` slots on a lattice.
    fn sheet(holes: usize, slots: usize) -> Vec<Wall> {
        let mut rng = Rng(0x1234_5678_9ABC_DEF1);
        let mut v = Vec::new();
        let sites = |k: usize| Vec3::new((k % 25) as f64 * 10.0, (k / 25) as f64 * 10.0, 0.0);
        let half = |p: Vec3, o: Vec3| wall(p, z(), 2.5, [0.0, 2.0], Some(o), false, std::f64::consts::PI);
        let (x, nx) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(-1.0, 0.0, 0.0));
        for k in 0..holes {
            v.push(half(sites(k), x));
            v.push(half(sites(k), nx));
        }
        for k in 0..slots {
            let p = sites(holes + k);
            v.push(half(p, x));
            v.push(half(p + x * 6.0, nx));
        }
        rng.shuffle(&mut v);
        for (i, w) in v.iter_mut().enumerate() {
            w.faces = vec![i];
        }
        v
    }

    /// The comparison counts, new then old, of the pairing: `(one_cylinder, slot_of)`.
    fn pairing_counts(w: &[Wall]) -> ([u64; 2], [u64; 2]) {
        probe::take();
        let new = pair_walls(w);
        let n = probe::take();
        let old = pair_walls_ref(w);
        let o = probe::take();
        assert_eq!(format!("{new:?}"), format!("{old:?}"));
        ([n[probe::ONE_CYLINDER], n[probe::SLOT_OF]], [o[probe::ONE_CYLINDER], o[probe::SLOT_OF]])
    }

    /// `(line x slot tests, slot-line tests)`, new then old, of the stacks pass.
    fn stacks_counts(b: &[Vec<Bore>], o: &Options) -> ([u64; 2], [u64; 2]) {
        let refs: Vec<&[Bore]> = b.iter().map(Vec::as_slice).collect();
        probe::take();
        let new = stacks(&refs, o);
        let n = probe::take();
        let old = stacks_ref(&refs, o);
        let c = probe::take();
        assert_eq!(format!("{new:?}"), format!("{old:?}"));
        ([n[probe::LINE_SLOT], n[probe::SAME_SLOT_LINE]], [c[probe::LINE_SLOT], c[probe::SAME_SLOT_LINE]])
    }

    /// A 25 x 12 lattice of lines of two holes (one per body), and as many slots on lattice sites
    /// between them (free).
    fn plates() -> Vec<Vec<Bore>> {
        let lattice = |k: usize| ((k % 25) as f64 * 10.0, (k / 25) as f64 * 10.0);
        let holes = |body: usize| -> Vec<Bore> {
            (0..300)
                .map(|k| {
                    let (x, y) = lattice(k);
                    round(x, y, z(), [body as f64 * 3.0, body as f64 * 3.0 + 3.0], 4.0)
                })
                .collect()
        };
        let free: Vec<Bore> = (0..300)
            .map(|k| {
                let (x, y) = lattice(k);
                slot_at(x + 5.0, y + 5.0, z(), [0.0, 3.0], 4.0, 8.0, Vec3::new(0.0, 1.0, 0.0))
            })
            .collect();
        vec![holes(0), holes(1), free]
    }

    #[test]
    fn the_index_saves_most_of_the_comparisons() {
        let (new, old) = pairing_counts(&sheet(400, 100));
        // Slot ends sit a slot's length apart, so only their size can prune them: no gain on one size.
        assert!(new[0] * 20 < old[0] && new[1] <= old[1], "pairing {new:?} against {old:?}");
        let (new, old) = stacks_counts(&plates(), &Options { touching: 0.05, axis_tolerance: 0.1 });
        assert!(new[0] * 10 < old[0] && new[1] * 10 < old[1], "stacks {new:?} against {old:?}");
    }

    /// Prints the counts before and after on a realistic input:
    /// `cargo test --profile profiling -p solidcraft-feature-holes --lib -- --ignored --nocapture hole_stacks`.
    #[test]
    #[ignore = "bench: prints comparison counts"]
    fn bench_hole_stacks_comparison_counts() {
        let (n, o) = pairing_counts(&sheet(400, 100));
        println!("pairing (400 split holes + 100 slots, 1000 partial walls): one_cylinder {} -> {}, slot_of {} -> {}", o[0], n[0], o[1], n[1]);
        let (n, o) = stacks_counts(&plates(), &Options { touching: 0.05, axis_tolerance: 0.1 });
        println!("stacks (300 lines, 300 slots, none on a line): line x slot tests {} -> {}, slot pair tests {} -> {}", o[0], n[0], o[1], n[1]);
    }
}
