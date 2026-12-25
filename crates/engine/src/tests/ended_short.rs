//! Behaviour decision 152: walls that lean together and meet before the end asked for are said on
//! the feature, with where they meet, how far along, and how far was asked (scx PF7500). It passed
//! without a word, and the part was shorter than the number in the dialog.

use serde_json::{Value, json};
use solidcraft_doc::kernel::{EndedWhat, FeatureNote};

use super::*;

/// A square of `side` about the origin on XY, extruded with `params` into `s`; the feature's warning
/// and its typed notes.
fn square_extruded(s: &mut Session, sides: &[f64], params: Value) -> (Option<String>, Vec<FeatureNote>) {
    run(s, "sketch.create", json!({"plane": "XY", "name": "Square"}));
    for side in sides {
        let h = side / 2.0;
        run(s, "sketch.rectangle.two_point", json!({"p0": [-h, -h], "p1": [h, h]}));
    }
    run(s, "sketch.finish", json!({}));
    run(s, "solid.extrude", params);
    let last = s.model.results.last().unwrap();
    assert!(last.error.is_none(), "{:?}", last.error);
    (last.warning.clone(), last.typed_notes.as_deref().cloned().unwrap_or_default())
}

fn block(s: &mut Session, height: f64) {
    run(s, "solid.box", json!({"corner": [-30, -30, 0], "length": 60, "width": 60, "height": height, "body_name": "Block"}));
}

/// A 20 mm square leaning in at 45° closes at 10: asked 30 it is a pyramid of 20² × 10 / 3 and says
/// so; asked 10 it ends where it was asked to, and nothing is said.
#[test]
fn a_tapered_extrude_that_closes_before_its_end_says_where() {
    let mut s = Session::default();
    let (warning, notes) = square_extruded(&mut s, &[20.0], json!({"distance": 30, "taper": "-45 deg"}));
    let [FeatureNote::EndedShort { at, reached: Some(reached), asked, what: EndedWhat::Part }] = notes.as_slice() else { panic!("{notes:?}") };
    assert!(at.dist(Vec3::new(0.0, 0.0, 10.0)) < 1e-9 && (reached - 10.0).abs() < 1e-9 && *asked == 30.0, "{notes:?}");
    assert_eq!(warning.as_deref(), Some("The walls meet 10 mm along, near (0, 0, 10), so it ends there, short of the 30 mm asked"));
    assert!((volume(&mut s) - 4000.0 / 3.0).abs() < 1e-6, "{}", volume(&mut s));

    let mut s = Session::default();
    let (warning, notes) = square_extruded(&mut s, &[20.0], json!({"distance": 10, "taper": "-45 deg"}));
    assert!(warning.is_none() && notes.is_empty(), "{warning:?}");
}

/// Both ways from the sketch, 15 each: each side closes at 10 and says so for its own place.
#[test]
fn each_side_of_a_symmetric_tapered_extrude_says_where_it_closes() {
    let mut s = Session::default();
    let (_, notes) = square_extruded(&mut s, &[20.0], json!({"distance": 30, "direction": "symmetric", "taper": "-45 deg"}));
    let mut heights: Vec<f64> = notes
        .iter()
        .map(|n| match n {
            FeatureNote::EndedShort { at, reached: Some(r), .. } if (r - 10.0).abs() < 1e-9 => at.z,
            n => panic!("{n:?}"),
        })
        .collect();
    heights.sort_by(f64::total_cmp);
    assert!(heights.len() == 2 && (heights[0] + 10.0).abs() < 1e-9 && (heights[1] - 10.0).abs() < 1e-9, "{notes:?}");
}

/// A 40 mm square leaning out at 45° with a 20 mm square opening, whose walls lean together: the
/// opening closes at 10 of the 15 asked and the part goes on.
#[test]
fn an_opening_that_closes_is_said_to_be_blind() {
    let mut s = Session::default();
    let (warning, notes) = square_extruded(&mut s, &[40.0, 20.0], json!({"distance": 15, "taper": "45 deg"}));
    let [FeatureNote::EndedShort { reached: Some(reached), asked, what: EndedWhat::Opening, .. }] = notes.as_slice() else { panic!("{notes:?}") };
    assert!((reached - 10.0).abs() < 1e-9 && *asked == 15.0, "{notes:?}");
    assert!(warning.unwrap().contains("so it does not go through"));
    // Side 40 + 2z over 15 mm, less the pyramid.
    let outer = (70.0_f64.det_powi(3) - 40.0_f64.det_powi(3)) / 6.0;
    assert!((volume(&mut s) - (outer - 4000.0 / 3.0)).abs() < 1e-6, "{}", volume(&mut s));
}

/// Through All has no length of the user's: its tool runs on past every body. A cut that closes
/// inside the block says it does not go through; one that closes after it has left the block, 5 mm
/// thick, does go through, and nothing is said.
#[test]
fn a_through_all_cut_says_only_that_it_closes_inside_the_body() {
    let cut = || json!({"through_all": true, "taper": "-45 deg", "operation": "cut", "targets": ["Block"]});
    let mut s = Session::default();
    block(&mut s, 50.0);
    let (warning, _) = square_extruded(&mut s, &[20.0], cut());
    assert_eq!(warning.as_deref(), Some("The walls meet inside the body, near (0, 0, 10), so it does not go all the way through"));

    let mut s = Session::default();
    block(&mut s, 5.0);
    let (warning, notes) = square_extruded(&mut s, &[20.0], cut());
    assert!(warning.is_none() && notes.is_empty(), "{warning:?}");
    // The square is 20 - 2z wide at z.
    let gone = (20.0_f64.det_powi(3) - 10.0_f64.det_powi(3)) / 6.0;
    assert!((volume(&mut s) - (60.0 * 60.0 * 5.0 - gone)).abs() < 1e-6, "{}", volume(&mut s));
}

/// Only the bodies the cut works on count. The walls meet at (0, 0, 10), in a plate from 9 to 11
/// that is no target: a cut of a 5 mm block below it goes through that block, and nothing is said,
/// however the block is chosen. With the plate a target, or a block 50 mm thick, it says so.
#[test]
fn a_through_all_cut_that_closes_in_a_body_it_leaves_alone_says_nothing() {
    let told = |s: &mut Session, height: f64, scope: Value| {
        block(s, height);
        run(s, "solid.box", json!({"corner": [-15, -15, 9], "length": 30, "width": 30, "height": 2, "operation": "new", "body_name": "Plate"}));
        let mut params = json!({"through_all": true, "taper": "-45 deg", "operation": "cut"});
        params.as_object_mut().unwrap().extend(scope.as_object().unwrap().clone());
        square_extruded(s, &[20.0], params).0
    };
    let volume_of = |s: &Session, name: &str| solidcraft_kernel::measure(&s.model.state().body(name).unwrap().body).unwrap().volume;
    for scope in [json!({"targets": ["Block"]}), json!({"target_features": [1]})] {
        let mut s = Session::default();
        assert_eq!(told(&mut s, 5.0, scope.clone()), None, "{scope}");
        assert!((volume_of(&s, "Plate") - 1800.0).abs() < 1e-6, "{scope}: the plate is left alone");
        // The square is 20 - 2z wide at z.
        let gone = (20.0_f64.det_powi(3) - 10.0_f64.det_powi(3)) / 6.0;
        assert!((volume_of(&s, "Block") - (18000.0 - gone)).abs() < 1e-6, "{scope}");
        let said = told(&mut Session::default(), 50.0, scope.clone());
        assert!(said.is_some_and(|w| w.contains("does not go all the way through")), "{scope}");
    }
    let said = told(&mut Session::default(), 5.0, json!({"targets": ["Block", "Plate"]}));
    assert!(said.is_some_and(|w| w.contains("does not go all the way through")));
}

/// A target in a component moved 100 mm is met where it is shown: the walls meet inside it there,
/// and not in the frame its own shape is kept in.
#[test]
fn a_through_all_cut_that_closes_in_a_moved_target_says_so() {
    let told = |height: f64| {
        let mut s = Session::default();
        run(&mut s, "component.create", json!({"name": "Part", "grounded": false}));
        run(&mut s, "occurrence.move", json!({"occurrence": "Part:1", "translate": [100, 0, 0]}));
        run(&mut s, "solid.box", json!({"corner": [-30, -30, 0], "length": 60, "width": 60, "height": height, "body_name": "Block"}));
        run(&mut s, "component.activate", json!({"component": 0}));
        square_extruded(&mut s, &[20.0], json!({"through_all": true, "taper": "-45 deg", "operation": "cut", "targets": ["Block"]})).0
    };
    assert!(told(50.0).is_some_and(|w| w.contains("does not go all the way through")));
    assert_eq!(told(5.0), None);
}

/// A target that is gone is skipped with a word where a feature target still gives a body, and the
/// cut goes on without it: that the walls close inside that body is said as well, each once.
#[test]
fn a_through_all_cut_that_skips_a_missing_target_still_says_that_it_closes() {
    for (height, closes) in [(50.0, true), (5.0, false)] {
        let mut s = Session::default();
        block(&mut s, height);
        let made = s.model.results.last().unwrap().id;
        let cut = json!({"through_all": true, "taper": "-45 deg", "operation": "cut", "targets": ["Block"], "target_features": [made]});
        square_extruded(&mut s, &[20.0], cut);
        let feature = s.doc_mut().features.last_mut().unwrap();
        let solidcraft_doc::FeatureKind::Extrude { targets, .. } = &mut feature.kind else { panic!("the cut") };
        targets.push(solidcraft_doc::BodyName("Gone".into()));
        s.refresh();
        let last = s.model.results.last().unwrap();
        assert!(last.error.is_none(), "{:?}", last.error);
        let said = last.warning.clone().unwrap_or_default();
        assert_eq!(said.matches("`Gone` is missing and was skipped").count(), 1, "{height}: {said}");
        assert_eq!(said.matches("does not go all the way through").count(), usize::from(closes), "{height}: {said}");
        let notes = last.typed_notes.as_deref().cloned().unwrap_or_default();
        let ended = notes.iter().filter(|n| matches!(n, FeatureNote::EndedShort { what: EndedWhat::Through, .. })).count();
        assert_eq!(ended, usize::from(closes), "{height}: {notes:?}");
        // The square is 20 - 2z wide at z: all of the pyramid, or what is below 5.
        let gone = if closes { 4000.0 / 3.0 } else { (20.0_f64.det_powi(3) - 10.0_f64.det_powi(3)) / 6.0 };
        assert!((volume(&mut s) - (3600.0 * height - gone)).abs() < 1e-6, "{height}: {}", volume(&mut s));
    }
}

/// Offset Face with `params` on the body in `s`; its typed notes and warning.
fn moved(s: &mut Session, params: Value) -> (Option<String>, Vec<FeatureNote>) {
    run(s, "solid.offset_face", params);
    let last = s.model.results.last().unwrap();
    assert!(last.error.is_none(), "{:?}", last.error);
    (last.warning.clone(), last.typed_notes.as_deref().cloned().unwrap_or_default())
}

/// A block's top lowered past its one chamfer of 1 leaves the plain block, and the feature names the
/// chamfer (behaviour decision 172); lowered by half of it, the chamfer stays and nothing is said.
#[test]
fn an_offset_face_that_uses_up_a_chamfer_says_so() {
    for (down, gone) in [(0.5, false), (2.0, true)] {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 20, "width": 10, "height": 20, "body_name": "Block"}));
        run(&mut s, "solid.chamfer", json!({"edges": [[10, 0, 20]], "distance": 1}));
        let chamfer = s.model.state().body("Block").unwrap().body.nearest_face(Vec3::new(10.0, 0.5, 19.5)).unwrap().1;
        let (warning, notes) = moved(&mut s, json!({"faces": [[10, 5, 20]], "distance": -down}));
        // The chamfer is 1 - down high and as deep, on a block 20 - down high.
        let left = if gone { 0.0 } else { (1.0 - down) * (1.0 - down) / 2.0 };
        let truth = 20.0 * (10.0 * (20.0 - down) - left);
        assert!((volume(&mut s) - truth).abs() < 1e-6, "{down}: {}", volume(&mut s));
        if gone {
            let [FeatureNote::OffsetUsedUp { face, others: 0, .. }] = notes.as_slice() else { panic!("{notes:?}") };
            assert_eq!(*face, Some(chamfer));
            let said = format!("The move used up face {}: nothing of it is left", chamfer + 1);
            assert!(warning.as_deref().is_some_and(|w| w.starts_with(&said)), "{warning:?}");
        } else {
            assert!(warning.is_none() && notes.is_empty(), "{warning:?}");
        }
    }
}

/// The wall a round leans on is lowered to the floor it stands on: the round goes with it, the block
/// is the plain 20 x 30 x 12, and the feature says that the round is used up (scx's D163).
#[test]
fn an_offset_face_that_takes_a_rounds_wall_away_says_the_round_is_gone() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [0, -30, 0], "length": 20, "width": 30, "height": 12, "body_name": "Block"}));
    run(&mut s, "solid.box", json!({"corner": [0, -10, 12], "length": 20, "width": 10, "height": 9, "operation": "join"}));
    run(&mut s, "solid.fillet", json!({"edges": [[1, -10, 12]], "radius": 2}));
    // The middle of the round's arc, about its axis at y -12, z 14.
    let half = 2.0 * std::f64::consts::FRAC_1_SQRT_2;
    let round = s.model.state().body("Block").unwrap().body.nearest_face(Vec3::new(10.0, -12.0 + half, 14.0 - half)).unwrap().1;
    let (warning, notes) = moved(&mut s, json!({"faces": [[10, -5, 21]], "distance": -9}));
    assert!((volume(&mut s) - 7200.0).abs() < 1e-6, "{}", volume(&mut s));
    assert!(notes.iter().any(|n| matches!(n, FeatureNote::OffsetUsedUp { face: Some(f), .. } if *f == round)), "round {round}: {notes:?}");
    assert!(warning.is_some());
}
