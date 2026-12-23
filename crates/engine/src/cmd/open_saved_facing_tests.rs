//! Sheets that face another way in a design's saved model than in its rebuild (decision 121).

use serde_json::{Value, json};
use solidcraft_doc::{Document, SavedModel};

use super::open_kept_tests::with_stale_model;
use crate::Session;

/// The change whose name in a design says that its Midsurface pairs say the facing.
const PAIR_RULE: &str = "midsurface-saved-pair-order";

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    s.execute(id, &p).unwrap_or_else(|e| panic!("{id}: {e}"))
}

/// `doc` with the model `s` has of it, each of its sheets turned over, saved by another build:
/// one from before the pair rule when `older`.
fn turned_over(dir: &std::path::Path, s: &Session, older: bool) -> std::path::PathBuf {
    let mut saved = s.model.saved(&s.doc).unwrap();
    for body in saved.bodies.iter_mut().filter(|b| b.is_surface()) {
        *body = solidcraft_kernel::reverse_faces(body, &[]).unwrap();
    }
    let mut doc = (*s.doc).clone();
    assert!(doc.format_pending.iter().any(|name| name == PAIR_RULE));
    if older {
        doc.format_pending.retain(|name| name != PAIR_RULE);
    }
    with_stale_model(dir, if older { "older.sc" } else { "newer.sc" }, &doc, &saved)
}

/// The design at `path` opened in a window, and what the rebuild beside it says when it ends.
fn opened(path: &std::path::Path) -> (Session, Vec<String>) {
    let mut s = Session { open_stale: Some(Box::new(|_| panic!("nothing view-only is shown"))), ..Session::default() };
    run(&mut s, "doc.open", json!({"path": path}));
    assert!(s.rechecking(), "rebuilt beside the window");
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
    let (doc, model) = read_back(&saved);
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
