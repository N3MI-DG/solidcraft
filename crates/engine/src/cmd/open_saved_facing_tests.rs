//! Sheets that face another way in a design's saved model than in its rebuild (decision 121).

use serde_json::{Value, json};
use solidcraft_doc::{Document, SavedModel};

use super::open_kept_tests::{numbered_otherwise, with_stale_model};
use super::open_saved_facing::facing_difference;
use super::open_saved_model::difference;
use crate::Session;

/// The change whose name in a design says that its Midsurface pairs say the facing.
const PAIR_RULE: &str = "midsurface-saved-pair-order";

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    s.execute(id, &p).unwrap_or_else(|e| panic!("{id}: {e}"))
}

/// Sheet body `body` with every face `over` names (by a point inside it) turned over. scx turns
/// no body with an edge of three faces in place: its faces are taken apart, turned and sewn again.
fn turn(body: &solidcraft_kernel::Body, over: impl Fn(solidcraft_values::Vec3) -> bool) -> solidcraft_kernel::Body {
    let faces: Vec<_> = (0..body.face_count())
        .map(|f| {
            let p = body.point_inside_face(f).unwrap();
            let face = solidcraft_kernel::copy_faces(body, &[p]).unwrap();
            if over(p) { solidcraft_kernel::reverse_faces(&face, &[]).unwrap() } else { face }
        })
        .collect();
    let turned = if let [one] = faces.as_slice() { one.clone() } else { solidcraft_kernel::stitch(&faces.iter().collect::<Vec<_>>(), 0.0).unwrap() };
    let changed = solidcraft_kernel::faces_turned_over(body, &turned);
    assert!(
        turned.face_count() == body.face_count()
            && (0..body.face_count()).filter(|f| over(body.point_inside_face(*f).unwrap())).count() == changed.len()
    );
    turned
}

/// `doc` with the model `s` has of it, each of its sheets turned over, saved by another build:
/// one from before the pair rule and on this build's scx when `older` (the scx number does not
/// tell it apart: the rule is the app's), else one with the rule and on another scx.
fn turned_over(dir: &std::path::Path, s: &Session, older: bool) -> std::path::PathBuf {
    let mut saved = s.model.saved(&s.doc).unwrap();
    for body in saved.bodies.iter_mut().filter(|b| b.is_surface()) {
        *body = turn(body, |_| true);
    }
    let mut doc = (*s.doc).clone();
    assert!(doc.format_pending.iter().any(|name| name == PAIR_RULE));
    if older {
        doc.format_pending.retain(|name| name != PAIR_RULE);
    } else {
        numbered_otherwise(&mut saved);
    }
    with_stale_model(dir, if older { "older.sc" } else { "newer.sc" }, &doc, &saved)
}

/// The design at `path` opened in a window, and what the rebuild beside it says when it ends.
fn opened(path: &std::path::Path) -> (Session, Vec<String>) {
    let mut s = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut s, "doc.open", json!({"path": path}));
    assert!(s.rechecking(), "{}: rebuilt beside the window", path.display());
    let said = s.settle_recheck(true);
    (s, said)
}

/// The z of the way sheet `body`'s one face faces.
fn up(s: &Session, body: &str) -> f64 {
    let state = s.model.state();
    let sheet = &state.body(body).unwrap_or_else(|| panic!("no body {body}")).body;
    let p = sheet.point_inside_face(0).unwrap();
    sheet.face_normal_at(0, p).unwrap().unwrap().z
}

/// The names of the Midsurface's faces, two a pair, in the order the design has them.
fn pair_names(doc: &Document) -> Vec<String> {
    doc.find_feature("Halfway").unwrap().face_names.clone()
}

/// A 10 x 10 patch and, beside it, a cube. The file's patch faces the other way than this build's:
/// that is said, the patch is kept as it was saved, and Undo shows this build's. The cube is not
/// named: a solid's faces face out.
#[test]
fn a_sheet_saved_facing_the_other_way_is_told_and_kept_as_saved() {
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
    run(&mut s, "sketch.rectangle.two_point", json!({"p0": [0, 0], "p1": [10, 10]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "surface.patch", json!({"sketch": "S", "body_name": "Sheet"}));
    run(&mut s, "solid.box", json!({"length": 5, "width": 5, "height": 5, "corner": [20, 0, 0], "body_name": "Cube"}));
    let here = up(&s, "Sheet");
    assert!((here.abs() - 1.0).abs() < 1e-9, "{here}");
    let dir = tempfile::tempdir().unwrap();
    let (mut shown, said) = opened(&turned_over(dir.path(), &s, false));
    let [one] = said.as_slice() else { panic!("{said:?}") };
    assert!(one.starts_with("Sheet came out differently") && one.contains("(it has the same shape, but faces the other way)"), "{one}");
    assert!((up(&shown, "Sheet") + here).abs() < 1e-9, "kept as saved");
    run(&mut shown, "edit.undo", json!({}));
    assert!((up(&shown, "Sheet") - here).abs() < 1e-9, "as this build makes it");
}

/// A 40 x 30 plate 2 thick and its Midsurface, Halfway, at z = 1.
fn plate() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 2, "corner": [0, 0, 0], "body_name": "Plate"}));
    run(&mut s, "surface.midsurface", json!({"body": "Plate", "body_name": "Mid", "name": "Halfway"}));
    s
}

/// The model a design file keeps as this build's, and its design.
fn read_back(path: &std::path::Path) -> (Document, SavedModel) {
    let file = solidcraft_io::read_design_file_once(&path.to_string_lossy(), None::<fn(solidcraft_io::DesignPreview)>, false).unwrap();
    (file.doc, file.model.expect("the model saved"))
}

/// The plate saved before the pair rule, its sheet facing the other way than its pair says: opening it swaps the
/// pair, once, says so and adds nothing to the timeline. An offset of 3 then lies 3 from z = 1 on
/// the side the file's sheet faces. Saved and opened as another build's again, nothing changes.
/// Undo gives the pair as it was.
#[test]
fn an_older_midsurface_takes_the_facing_its_saved_sheet_shows_once() {
    let s = plate();
    let (here, stored) = (up(&s, "Mid"), pair_names(&s.doc));
    assert!((here.abs() - 1.0).abs() < 1e-9 && stored.len() == 2 && stored[0] != stored[1], "{here} {stored:?}");
    let swapped = vec![stored[1].clone(), stored[0].clone()];
    let dir = tempfile::tempdir().unwrap();
    let (mut shown, said) = opened(&turned_over(dir.path(), &s, true));
    assert!(matches!(said.as_slice(), [one] if one.starts_with("Halfway: 1 sheet would face the other way")), "{said:?}");
    assert_eq!(pair_names(&shown.doc), swapped);
    assert_eq!(shown.doc.features.len(), s.doc.features.len());
    assert!((up(&shown, "Mid") + here).abs() < 1e-9);

    let saved = dir.path().join("saved.sc");
    run(&mut shown, "file.save_as", json!({"path": saved}));
    let (doc, mut model) = read_back(&saved);
    numbered_otherwise(&mut model);
    assert!(!doc.midsurface_facing_unsaid);
    let (mut again, said) = opened(&with_stale_model(dir.path(), "again.sc", &doc, &model));
    assert!(said.is_empty(), "{said:?}");
    assert_eq!(pair_names(&again.doc), swapped);
    assert!(!again.is_dirty());
    run(&mut again, "surface.offset", json!({"faces": [[20, 15, 1]], "distance": 3, "body": "Mid", "body_name": "Off"}));
    let off = again.model.state().body("Off").unwrap().body.exact_bounds().unwrap();
    let want = 1.0 - 3.0 * here;
    assert!((off.min.z - want).abs() < 1e-4 && (off.max.z - want).abs() < 1e-4, "{off:?}, not at z = {want}");

    run(&mut shown, "edit.undo", json!({}));
    assert_eq!(pair_names(&shown.doc), stored);
}

/// The same plate saved by a build with the pair rule: its pair says the facing, so nothing is
/// swapped. The sheet that differs is told and kept as saved, as any other result is.
#[test]
fn a_midsurface_saved_with_the_pair_rule_is_never_swapped() {
    let s = plate();
    let dir = tempfile::tempdir().unwrap();
    let (shown, said) = opened(&turned_over(dir.path(), &s, false));
    assert!(matches!(said.as_slice(), [one] if one.starts_with("Mid came out differently") && one.contains("faces the other way")), "{said:?}");
    assert_eq!(pair_names(&shown.doc), pair_names(&s.doc));
    assert!((up(&shown, "Mid") + up(&s, "Mid")).abs() < 1e-9, "kept as saved");
}

/// A tube, radius 10 outside and 8 inside: a round wall's sheet faces as its material lies,
/// whichever face its pair names first. A swap cannot turn it, so the pair stays as it was; the sheet is told and
/// kept as saved.
#[test]
fn a_swap_that_does_not_turn_its_sheet_is_taken_back() {
    let mut s = Session::default();
    run(&mut s, "solid.cylinder", json!({"radius": 10, "height": 20, "body_name": "Tube"}));
    run(&mut s, "solid.cylinder", json!({"radius": 8, "height": 20, "operation": "cut"}));
    run(&mut s, "surface.midsurface", json!({"body": "Tube", "body_name": "Mid", "name": "Halfway"}));
    let dir = tempfile::tempdir().unwrap();
    let (shown, said) = opened(&turned_over(dir.path(), &s, true));
    assert!(matches!(said.as_slice(), [one] if one.starts_with("Mid came out differently") && one.contains("faces the other way")), "{said:?}");
    assert_eq!(pair_names(&shown.doc), pair_names(&s.doc));
}

/// Bodies of one shape are not the same when a sheet of them faces the other way, however the shapes
/// were compared: the open's comparison names a turned sheet, one turned face of a T, and one turned
/// half of a face that was whole, though nothing else tells the bodies apart (as many faces and
/// edges in the same places, the same area). The same sheets are no difference.
#[test]
fn a_shape_found_the_same_is_still_asked_which_way_it_faces() {
    let body = |s: &Session, name: &str| s.model.state().body(name).unwrap().clone();
    let turned = |b: &solidcraft_doc::ModelBody, over: &dyn Fn(solidcraft_values::Vec3) -> bool| {
        let mut of = b.clone();
        of.body = turn(&b.body, over);
        of
    };
    let tee = body(&plates(true), "Left");
    assert!(difference(&tee, Some(&tee)).is_none() && facing_difference(&tee, &tee).is_none());
    for (over, words) in [(turned(&tee, &|_| true), "faces the other way"), (turned(&tee, &|p| p.z.abs() > 1.0), "1 of its 3 faces is turned")] {
        assert!(difference(&tee, Some(&over)).is_some(), "{words}");
        assert!(facing_difference(&tee, &over).unwrap().contains(words));
        assert!(facing_difference(&over, &tee).unwrap().contains(words));
    }
    // The floor in one piece, 10 x 20, against its two halves with either one turned over.
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
    run(&mut s, "sketch.rectangle.two_point", json!({"p0": [0, -10], "p1": [10, 10]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "surface.patch", json!({"sketch": "S", "body_name": "Floor"}));
    let whole = body(&s, "Floor");
    let mut halves = body(&plates(false), "Left");
    if (up(&s, "Floor") > 0.0) != (up(&plates(false), "Left") > 0.0) {
        halves = turned(&halves, &|_| true);
    }
    assert!(facing_difference(&whole, &halves).is_none());
    // Sewn sheets face one way, so one half alone is turned in place.
    for y in [-5.0, 5.0] {
        let mut over = halves.clone();
        over.body = solidcraft_kernel::reverse_faces(&halves.body, &[solidcraft_values::Vec3::new(5.0, y, 0.0)]).unwrap();
        assert!(difference(&whole, Some(&over)).is_some() && facing_difference(&whole, &over).is_some(), "the half at y = {y}");
    }
}

/// Every sheet of a Midsurface is looked at, not only those at a joint: a floor 100 x 80 with a rib
/// through its middle and a flange along its +y end, all four sheets saved facing the other way.
/// All four pairs are swapped, and nothing is left to keep as saved.
#[test]
fn every_sheet_of_an_older_midsurface_takes_its_saved_facing() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 100, "width": 80, "height": 4, "corner": [-50, -40, 0], "body_name": "Part"}));
    run(&mut s, "solid.box", json!({"length": 100, "width": 3, "height": 20, "corner": [-50, -1.5, 4], "operation": "join"}));
    run(&mut s, "solid.box", json!({"length": 100, "width": 4, "height": 30, "corner": [-50, 36, 4], "operation": "join"}));
    run(&mut s, "surface.midsurface", json!({"body": "Part", "body_name": "Mid", "name": "Halfway"}));
    assert_eq!(pair_names(&s.doc).len(), 8, "two halves of the floor, the rib and the flange");
    let dir = tempfile::tempdir().unwrap();
    let path = turned_over(dir.path(), &s, true);
    let (shown, said) = opened(&path);
    assert!(matches!(said.as_slice(), [one] if one.starts_with("Halfway: 4 sheets would face the other way")), "{said:?}");
    let (was, now) = (s.model.state(), shown.model.state());
    let turned = solidcraft_kernel::faces_turned_over(&was.body("Mid").unwrap().body, &now.body("Mid").unwrap().body);
    assert_eq!(turned.len(), 4, "each as saved");
}

/// Three 10 x 10 plates meeting along the x axis, sewn by Tee: the floor's halves Left and Right at
/// z = 0 and Rib standing on their edge. Without the rib, Tee sews the floor alone.
fn plates(rib: bool) -> Session {
    let mut s = Session::default();
    for (name, plane, to) in [("Left", "XY", [10, -10]), ("Right", "XY", [10, 10]), ("Rib", "XZ", [10, 10])] {
        run(&mut s, "sketch.create", json!({"plane": plane, "name": format!("S{name}")}));
        run(&mut s, "sketch.rectangle.two_point", json!({"p0": [0, 0], "p1": to}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "surface.patch", json!({"sketch": format!("S{name}"), "body_name": name}));
    }
    let bodies = if rib { json!(["Left", "Right", "Rib"]) } else { json!(["Left", "Right"]) };
    run(&mut s, "surface.stitch", json!({"bodies": bodies, "allow_open": true, "name": "Tee"}));
    s
}

/// `saved` with its final state only, as a file without room for the others keeps it.
fn final_only(saved: &SavedModel) -> SavedModel {
    let pieces: Vec<_> = (0..saved.bodies.len()).map(|i| vec![(i, 1)]).collect();
    saved.thinned(&pieces, 0).unwrap().0
}

/// `doc` as a build from before the pair rule saved it, with the model `saved`.
fn older(dir: &std::path::Path, name: &str, doc: &Document, saved: &SavedModel) -> std::path::PathBuf {
    let mut doc = doc.clone();
    doc.format_pending.retain(|name| name != PAIR_RULE);
    let mut saved = SavedModel { records: saved.records.clone(), bodies: saved.bodies.clone() };
    numbered_otherwise(&mut saved);
    with_stale_model(dir, name, &doc, &saved)
}

/// What opening `path` says of sheets it could not compare, in a window and by a script; the two
/// say the same.
fn told(path: &std::path::Path) -> Vec<String> {
    let of = |said: Vec<String>| said.into_iter().filter(|one| one.contains("its sheets")).collect::<Vec<_>>();
    let window = of(opened(path).1);
    // Opened twice: the first open's rebuild is not kept in place of the notice.
    for _ in 0..2 {
        let reply = run(&mut Session::default(), "doc.open", json!({"path": path}));
        let script = of(reply["warnings"].as_array().into_iter().flatten().filter_map(Value::as_str).map(str::to_owned).collect());
        assert_eq!(script, window, "{reply}");
        crate::wait_for_kept_designs();
    }
    window
}

/// Three plates sewn into a T, thickened by 2 and the T then deleted, saved by an older build whose
/// file kept only the end: nothing in it shows which way the T's sheets faced, and Thicken goes by
/// it. The open says so once, by the Stitch's name. scx thickens no sheet with an edge of three
/// faces, so the older model is that of the floor alone thickened, and the design's Stitch is
/// given the rib here. The same design saved with the rule says its facing itself: nothing is told.
#[test]
fn a_thickened_t_of_an_older_design_is_told_once_that_its_sheets_may_face_another_way() {
    let mut other = plates(false);
    run(&mut other, "surface.thicken", json!({"bodies": ["Left"], "thickness": 2, "body_name": "Slab", "name": "Wall"}));
    run(&mut other, "selection.delete", json!({"items": [{"type": "body", "name": "Left"}]}));
    let kept: Vec<String> = other.model.state().bodies.iter().map(|b| b.name.clone()).collect();
    assert_eq!(kept, ["Rib", "Slab"]);
    let mut doc = (*other.doc).clone();
    let tee = doc.features.iter_mut().find(|f| f.name == "Tee").unwrap();
    let solidcraft_doc::FeatureKind::Stitch { bodies, .. } = &mut tee.kind else { panic!("{:?}", tee.kind) };
    bodies.push("Rib".into());
    let saved = final_only(&other.model.saved(&other.doc).unwrap());
    let dir = tempfile::tempdir().unwrap();
    let said = told(&older(dir.path(), "older.sc", &doc, &saved));
    let [one] = said.as_slice() else { panic!("{said:?}") };
    assert!(one.starts_with("Tee: its sheets may face another way") && one.contains("Wall goes by the side they face"), "{one}");
    let mut renumbered = SavedModel { records: saved.records.clone(), bodies: saved.bodies.clone() };
    numbered_otherwise(&mut renumbered);
    assert_eq!(told(&with_stale_model(dir.path(), "newer.sc", &doc, &renumbered)), [""; 0], "saved with the rule");
}

/// The same T, one half of its floor offset by 3 and the T then deleted. A file that kept the
/// Stitch's own state can be compared: nothing is told when its sheets face as they do here, and
/// that they do face another way when they don't. One that kept only the end is told that they
/// may. Without the offset nothing goes by their side, and nothing is told.
#[test]
fn a_used_up_t_is_told_only_when_it_was_not_compared_or_turned() {
    let used_up = |offset: bool| {
        let mut s = plates(true);
        if offset {
            run(&mut s, "surface.offset", json!({"faces": [[5, 5, 0]], "distance": 3, "body": "Left", "body_name": "Off", "name": "Shift"}));
        }
        // A file keeps no model without a body.
        run(&mut s, "solid.box", json!({"length": 5, "width": 5, "height": 5, "corner": [30, 0, 0], "body_name": "Cube"}));
        run(&mut s, "selection.delete", json!({"items": [{"type": "body", "name": "Left"}]}));
        assert!(s.model.state().body("Left").is_none(), "the T is used up");
        s
    };
    let dir = tempfile::tempdir().unwrap();
    let s = used_up(true);
    let saved = s.model.saved(&s.doc).unwrap();
    assert_eq!(told(&older(dir.path(), "whole.sc", &s.doc, &saved)), [""; 0], "compared, and the same");

    let said = told(&older(dir.path(), "end.sc", &s.doc, &final_only(&saved)));
    assert!(matches!(said.as_slice(), [one] if one.starts_with("Tee: its sheets may face another way") && one.contains("Shift goes by")), "{said:?}");

    let mut turned = SavedModel { records: saved.records.clone(), bodies: saved.bodies.clone() };
    for body in turned.bodies.iter_mut().filter(|b| b.face_count() == 3) {
        *body = turn(body, |_| true);
    }
    let said = told(&older(dir.path(), "turned.sc", &s.doc, &turned));
    assert!(matches!(said.as_slice(), [one] if one.starts_with("Tee: its sheets face another way")), "{said:?}");

    let s = used_up(false);
    let saved = final_only(&s.model.saved(&s.doc).unwrap());
    assert_eq!(told(&older(dir.path(), "unused.sc", &s.doc, &saved)), [""; 0], "nothing goes by their side");
}
