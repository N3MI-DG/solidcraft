//! #1488: a loft joined into a slab, flush with the slab's outer face and its bottom, takes the
//! boolean's last retry (the tool nudged a fraction of a micron). That leaves sliver faces
//! along the flush faces, one of which reads as a face whose boundary crosses itself; every
//! later round on the body was then refused for it ("the rounds would leave openings"), even
//! one 36 mm away. A round is now refused only for crossed faces it makes.

use solidcraft_derive::json;

use super::run;
use crate::Session;

/// The issue's slab `width` thick with a window through it and the pleat loft joined into it.
fn slab_with_pleat(width: f64) -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [-60, 0, 0], "length": 120, "width": width, "height": 95, "body_name": "Wall"}));
    run(
        &mut s,
        "solid.box",
        json!({"corner": [-24, -0.5, -1], "length": 48, "width": width + 1.0, "height": 91, "operation": "cut", "targets": ["Wall"]}),
    );
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "Bottom"}));
    run(
        &mut s,
        "sketch.line",
        json!({"closed": true, "infer": false, "connect": false, "points": [
            [-26, 3], [-24.76384, 3], [-16.0568, 14.97217], [-8, 4.90117], [0, 14.90117], [8, 4.90117], [16.0568, 14.97217], [24.76384, 3], [26, 3],
            [26, 0], [23.23616, 0], [15.9432, 10.02783], [8, 0.09883], [0, 10.09883], [-8, 0.09883], [-15.9432, 10.02783], [-23.23616, 0], [-26, 0]]}),
    );
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "sketch.create", json!({"plane": "XY", "offset": 90.5, "name": "Top"}));
    run(
        &mut s,
        "sketch.line",
        json!({"closed": true, "infer": false, "connect": false, "points": [
            [-26, 3], [-24, 3], [-16, 3], [-8, 3], [0, 3], [8, 3], [16, 3], [24, 3], [26, 3],
            [26, 0], [24, 0], [16, 0], [8, 0], [0, 0], [-8, 0], [-16, 0], [-24, 0], [-26, 0]]}),
    );
    run(&mut s, "sketch.finish", json!({}));
    run(
        &mut s,
        "solid.loft",
        json!({"sections": [{"sketch": "Bottom"}, {"sketch": "Top"}], "operation": "join", "targets": ["Wall"], "name": "Pleat"}),
    );
    s
}

fn wall(s: &Session) -> solidcraft_kernel::Body {
    s.model.state().body("Wall").map(|b| b.body.clone()).unwrap()
}

/// The R1 round on the slab's end edge at x = −60 works after the join, as it does on the 3 mm
/// slab (and on the 3.5 mm one before the loft), and adds no crossed face of its own.
#[test]
#[ignore = "scx PF5004: a joined loft or pleat builds a body the Full check refuses (was: scx bug: solid.loft Pleat (Bottom to Top) joined to Wall builds a body scx's own check refuses: 'TrimShape { face 2, fault: Slow }' (scx...)"]
fn a_round_far_from_the_joined_loft_works() {
    for (width, pick) in [(3.5, [-60.0, 1.75, 95.0]), (3.0, [-60.0, 1.5, 95.0])] {
        let mut s = slab_with_pleat(width);
        let before = wall(&s);
        let r = s.execute("solid.fillet", &json!({"body": "Wall", "edges": [pick], "radius": 1}));
        assert!(r.is_ok(), "{width} mm: {r:?}");
        let after = wall(&s);
        assert_eq!(after.face_count(), before.face_count() + 1, "{width} mm: one round face");
        assert_eq!(after.crossed_faces().unwrap(), before.crossed_faces().unwrap(), "{width} mm");
        // The round lies along the picked edge: the end face's top corner is gone.
        let m = solidcraft_kernel::measure(&after).unwrap();
        assert!((m.bbox.min.x + 60.0).abs() < 1e-6 && (m.bbox.max.z - 95.0).abs() < 1e-6, "{width} mm: {:?}", m.bbox);
    }
}

/// A round that does cross faces is still refused, joined loft or not (#871's check stands).
///
/// Test change (decision 39 / rule B, Brett's 12-14 ruling via scx RB3 80e0e45151): the rounds
/// were the slab's two long top edges at 2, over half its 3.5 mm thickness, which rule B now
/// builds as their `A ∩ B` (a pointed arch along the top). The rounds still too large are those
/// of a notch 2 wide and 5 deep cut through the slab's top (x −45 to −43, z 90 up), far from the
/// window and the loft: a concave round of its floor's two edges rests its ball on the floor and
/// its own wall, its centre r from both, and must clear the other wall 2 away, so past 1 neither
/// fits. At 1.5 they are refused as too large, naming 1, and 0.5 builds.
#[test]
fn rounds_that_overlap_are_still_refused() {
    let mut s = slab_with_pleat(3.5);
    run(&mut s, "solid.box", json!({"corner": [-45, -1, 90], "length": 2, "width": 5.5, "height": 6, "operation": "cut", "targets": ["Wall"]}));
    let floor = json!([[-45, 1.75, 90], [-43, 1.75, 90]]);
    let r = s.execute("solid.fillet", &json!({"body": "Wall", "edges": floor, "radius": 1.5}));
    let e = r.expect_err("rounds too large for the notch are refused");
    assert_eq!(e.largest_fit(), Some(solidcraft_kernel::BlendFit::Radius(1.0)), "{e}");
    let r = s.execute("solid.fillet", &json!({"body": "Wall", "edges": floor, "radius": 0.5}));
    assert!(r.is_ok(), "{r:?}");
}

/// `join-hairline-step-round-0.69.0.sc` was saved by SolidCraft 0.69.0 from a 40 x 30 x 20 block
/// with a 16 x 15 x 20 boss joined 0.000015 mm behind its front face, and a 1 mm round of the
/// block's front top edge picked beside the boss. 0.69.0 read the two front faces as one, so the
/// boss parted the edge and only the 8 mm beside it were rounded. The hairline step now keeps the
/// block's front face whole and the round takes the 16 mm past the boss too. Opened now, the
/// saved part is shown first, the rebuild says it came out differently and keeps it, and Undo
/// shows the new one.
#[test]
fn a_join_behind_a_hairline_step_saved_by_0_69_0_says_it_came_out_differently() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures/join-hairline-step-round-0.69.0.sc");
    let mut opened = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut opened, "doc.open", json!({"path": path}));
    let part = |s: &Session| {
        let bodies = &s.model.state().bodies;
        assert_eq!(bodies.len(), 1);
        (bodies[0].body.face_count(), solidcraft_kernel::measure(&bodies[0].body).unwrap().volume)
    };
    // The block and what stands above it of the boss, less the round along `length` mm.
    let rounded = |length: f64| 40.0 * 30.0 * 20.0 + 16.0 * 15.0 * 6.0 - (1.0 - std::f64::consts::FRAC_PI_4) * length;
    let (faces, volume) = part(&opened);
    // The block's six, the boss's five above and in front of it, and the round.
    assert_eq!(faces, 12);
    assert!((volume - rounded(8.0)).abs() < 1e-3, "shown as 0.69.0 saved it: {volume}");
    let said = opened.settle_recheck(true).join(" ");
    assert!(said.contains("A came out differently"), "{said}");
    assert!((part(&opened).1 - rounded(8.0)).abs() < 1e-3, "kept as saved");
    run(&mut opened, "edit.undo", json!({}));
    let (_, volume) = part(&opened);
    assert!((volume - rounded(24.0)).abs() < 1e-3, "{volume}");
}
