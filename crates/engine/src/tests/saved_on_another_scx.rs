//! Designs saved by builds on an earlier scx (behaviour decision 174, APP-99): their saved bodies are read,
//! whatever record format of scx's they are in, and held against the rebuild as those a release saved are.
//! `scx-record-31` files were saved by the CLI of round 42, `scx-record-27` ones by round 41's.

use super::*;

fn opened(file: &str) -> (Session, String) {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures").join(file);
    let mut s = Session::default();
    let reply = run(&mut s, "doc.open", json!({"path": path, "reuse_import": false}));
    let said = reply["warnings"].as_array().into_iter().flatten().filter_map(Value::as_str).collect::<Vec<_>>().join("\n");
    (s, said)
}

/// The saved model of `file` as an open reads it: every body of it, and none left unread.
fn saved_volumes(file: &str) -> Vec<f64> {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/tests/fixtures").join(file);
    let read = solidcraft_io::read_design_file_to_open(&path.to_string_lossy(), None::<fn(solidcraft_io::DesignPreview)>, false, false);
    let (file, unread) = read.unwrap();
    assert!(file.model.is_none(), "another build's model is never taken as this one's");
    let (stale, unread) = unread.expect("the file keeps a model").read();
    assert!(unread.is_empty(), "{} bodies are not read", unread.len());
    let state = stale.expect("its bodies are read").final_state().unwrap();
    state.bodies.iter().map(|b| solidcraft_kernel::measure(&b.body).unwrap().volume).collect()
}

/// A block of 10 x 20 x 30 comes out as it was saved, and so nothing is said.
#[test]
fn a_block_saved_on_an_earlier_scx_is_held_against_its_rebuild() {
    for file in ["block-scx-record-27.sc", "block-scx-record-31.sc"] {
        let saved = saved_volumes(file);
        assert!(saved.len() == 1 && (saved[0] - 6000.0).abs() < 1e-9, "{file}: {saved:?}");
        let (mut s, said) = opened(file);
        assert_eq!(said, "", "{file}");
        assert!(!s.is_dirty() && s.doc.find_feature("Block Saved Model").is_none(), "{file}");
        assert!((volume(&mut s) - 6000.0).abs() < 1e-9, "{file}");
    }
}

/// A ball of radius 5 cut flat at z = 3, whose file contradicts itself, was read as the cap by round 42 and
/// is read as the rest of the ball now (behaviour decision 173). The design keeps the cap it was saved with
/// and says so; Use Rebuilt Body shows the rest.
#[test]
fn a_body_that_differs_from_what_an_earlier_scx_saved_is_kept_as_saved() {
    let cap = 52.0 * PI / 3.0;
    let rest = 500.0 * PI / 3.0 - cap;
    let (mut s, said) = opened("ball-cut-flat-scx-record-31.sc");
    assert!(said.contains("Ball came out differently") && !said.contains("could not be read"), "{said}");
    assert!((volume(&mut s) - cap).abs() < 1e-6, "{} for the cap's {cap}", volume(&mut s));
    run(&mut s, "timeline.use_rebuilt", json!({}));
    assert!((volume(&mut s) - rest).abs() < 1e-6, "{} for the rest's {rest}", volume(&mut s));
}

/// A block of 10 x 20 x 30 with a hole of radius 2 through it, its history removed: the shape is the
/// design's own record, not the model beside it, and opens as it is, with nothing said.
#[test]
fn a_body_without_its_history_saved_on_an_earlier_scx_opens_with_its_shape() {
    let want = 6000.0 - 120.0 * PI;
    for file in ["block-without-history-scx-record-27.sc", "block-without-history-scx-record-31.sc"] {
        let saved = saved_volumes(file);
        assert!(saved.len() == 1 && (saved[0] - want).abs() < 1e-6, "{file}: {saved:?}");
        let (mut s, said) = opened(file);
        assert_eq!(said, "", "{file}");
        assert!((volume(&mut s) - want).abs() < 1e-6, "{file}: {}", volume(&mut s));
        assert_eq!(s.doc.features.len(), 1, "{file}: only the body as it was kept");
    }
}

/// A ball of radius 12 bored through its middle by radius 2, saved by round 41, which counted the ball's two
/// poles as edges: 4/3·π·(12² − 2²)^(3/2), read and held against the rebuild with nothing said.
#[test]
fn a_ball_saved_while_its_poles_were_edges_is_read() {
    let want = 4.0 / 3.0 * PI * 140.0 * 140.0_f64.sqrt();
    let saved = saved_volumes("ball-bored-scx-record-27.sc");
    assert!(saved.len() == 1 && (saved[0] - want).abs() < 1e-6, "{saved:?} for {want}");
    let (mut s, said) = opened("ball-bored-scx-record-27.sc");
    assert_eq!(said, "");
    assert!(!s.is_dirty() && (volume(&mut s) - want).abs() < 1e-6);
}
