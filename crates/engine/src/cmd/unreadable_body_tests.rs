//! A body frozen by Remove History whose saved record this build cannot read (behaviour decision
//! 112): the design opens without the body, says why, and never loses the record.
//!
//! The record is a real one with a format version no build writes, so the tests hold whatever
//! versions scx learns to read.

use std::collections::BTreeMap;
use std::io::{Read as _, Write as _};
use std::path::{Path, PathBuf};

use serde_json::{Value, json};

use crate::Session;

fn run(s: &mut Session, id: &str, params: Value) -> Value {
    s.execute(id, &params).unwrap_or_else(|e| panic!("{id}: {e}"))
}

/// The entries of a saved design, by name.
fn entries(path: &Path) -> BTreeMap<String, Vec<u8>> {
    let mut archive = zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap();
    (0..archive.len())
        .map(|i| {
            let mut entry = archive.by_index(i).unwrap();
            let mut data = Vec::new();
            entry.read_to_end(&mut data).unwrap();
            (entry.name().unwrap().to_string(), data)
        })
        .collect()
}

/// The records the design at `path` keeps (`blobs/<sha256>.records`), by name.
fn records(path: &Path) -> BTreeMap<String, Vec<u8>> {
    entries(path).into_iter().filter(|(name, _)| name.ends_with(".records")).collect()
}

fn hex(bytes: &[u8]) -> String {
    use sha2::Digest as _;
    sha2::Sha256::digest(bytes).iter().map(|b| format!("{b:02x}")).collect()
}

/// A 20 x 20 x 10 plate named Bracket, frozen, with a material and a colour, hidden, in a component
/// of its own joined to a 10 mm cube's, and a 5 mm box in the root: saved at `name` in `dir` and
/// its record's version put to 65000, no cache left to open it from.
fn unreadable_design(dir: &Path, name: &str) -> PathBuf {
    let path = frozen_design(dir, name);
    rewrite_record(&path, |value| value["bodies"][0]["scx"] = json!(unread(&value["bodies"][0])));
    path
}

/// The record text of `body` with the version 65000, which no build writes.
fn unread(body: &Value) -> String {
    let (magic, rest) = body["scx"].as_str().unwrap().split_once(' ').unwrap();
    let (_, rest) = rest.split_once(' ').unwrap();
    format!("{magic} 65000 {rest}")
}

fn frozen_design(dir: &Path, name: &str) -> PathBuf {
    let mut s = Session::default();
    run(&mut s, "component.create", json!({"name": "Arm"}));
    run(&mut s, "solid.box", json!({"length": 20, "width": 20, "height": 10, "corner": [0, 0, 0], "body_name": "Bracket"}));
    run(&mut s, "component.activate", json!({"component": "root"}));
    run(&mut s, "component.create", json!({"name": "Base"}));
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10, "corner": [40, 0, 0], "body_name": "Cube"}));
    run(&mut s, "component.activate", json!({"component": "root"}));
    run(&mut s, "solid.box", json!({"length": 5, "width": 5, "height": 5, "corner": [80, 0, 0], "body_name": "Other"}));
    run(&mut s, "body.remove_history", json!({"body": "Bracket"}));
    run(&mut s, "material.assign", json!({"material": "Steel", "bodies": ["Bracket"]}));
    run(&mut s, "appearance.assign", json!({"color": [255, 0, 0], "bodies": ["Bracket"]}));
    run(&mut s, "joint.as_built", json!({"type": "rigid", "a": "Base", "b": "Arm", "name": "Held"}));
    run(&mut s, "browser.visibility", json!({"items": ["Bracket"], "visible": false}));
    let path = dir.join(name);
    run(&mut s, "file.save_as", json!({"path": path}));
    path
}

/// The one record of the design at `path` changed by `change`, and its model cache left out.
fn rewrite_record(path: &Path, change: impl FnOnce(&mut Value)) {
    let mut parts = entries(path);
    parts.retain(|name, _| !name.starts_with("cache/"));
    let (old, record) = parts.iter().find(|(name, _)| name.ends_with(".records")).map(|(n, r)| (n.clone(), r.clone())).unwrap();
    let mut value: Value = serde_json::from_slice(&record).unwrap();
    change(&mut value);
    // Its fields in the order the app writes them.
    let changed: solidcraft_kernel::ImportRecords = serde_json::from_value(value).unwrap();
    let changed = solidcraft_kernel::records_text(&changed).unwrap().into_bytes();
    let (was, now) = (hex(&record), hex(&changed));
    assert_eq!(old, format!("blobs/{was}.records"));
    parts.remove(&old);
    parts.insert(format!("blobs/{now}.records"), changed);
    let document = String::from_utf8(parts["document.json"].clone()).unwrap();
    assert!(document.contains(&was));
    parts.insert("document.json".into(), document.replace(&was, &now).into_bytes());
    let mut zip = zip::ZipWriter::new(std::fs::File::create(path).unwrap());
    for (name, data) in &parts {
        zip.start_file(name.as_str(), zip::write::SimpleFileOptions::default()).unwrap();
        zip.write_all(data).unwrap();
    }
    zip.finish().unwrap();
}

fn opened(path: &Path) -> Session {
    let mut s = Session::default();
    run(&mut s, "doc.open", json!({"path": path}));
    s
}

fn bodies(s: &Session) -> Vec<String> {
    s.model.state().bodies.iter().map(|b| b.name.clone()).collect()
}

/// What the design saved at `path` keeps of Bracket by its name, beside the record.
fn kept_of_bracket(path: &Path) -> Value {
    let doc: Value = serde_json::from_slice(&entries(path)["document.json"]).unwrap();
    let base = doc["features"].as_array().unwrap().iter().find(|f| f["name"] == "Bracket Base").unwrap();
    json!({"names": base["body_names"], "component": base["component"], "material": doc["materials"]["Bracket"],
        "look": doc["appearances"]["bodies"]["Bracket"], "hidden": doc["visibility"]["hidden_bodies"], "joints": doc["assembly"]["joints"]})
}

#[test]
fn a_frozen_body_this_build_cannot_read_fails_its_feature_alone() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = opened(&unreadable_design(dir.path(), "a.sc"));
    assert_eq!(bodies(&s), ["Cube", "Other"]);
    let failed: Vec<_> = s.model.results.iter().filter_map(|r| r.error.as_ref().map(|e| (r.name.as_str(), e.as_str(), &r.warning))).collect();
    let [(name, error, warning)] = failed.as_slice() else { panic!("{failed:?}") };
    assert_eq!((*name, warning.as_deref()), ("Bracket Base", None));
    let message = "`Bracket` can't be read by this version of SolidCraft. The data is kept in the file, and the build that saved it can still open it. Details: ";
    assert!(error.contains(message) && error.contains("record version 65000"), "{error}");
    // The rest is the user's to go on with: a new box builds beside it.
    run(&mut s, "solid.box", json!({"length": 5, "width": 5, "height": 5, "corner": [120, 0, 0], "body_name": "Late"}));
    assert_eq!(bodies(&s), ["Cube", "Other", "Late"]);
    // Only what is built on the body fails with it.
    run(&mut s, "body.rename", json!({"body": "Late", "name": "Later"}));
    assert_eq!(s.model.results.iter().filter(|r| r.error.is_some()).count(), 1);
}

#[test]
fn a_record_this_build_cannot_read_is_saved_again_byte_for_byte() {
    let dir = tempfile::tempdir().unwrap();
    let from = unreadable_design(dir.path(), "a.sc");
    let want = records(&from);
    assert_eq!(want.len(), 1);
    let mut s = opened(&from);
    let kept = kept_of_bracket(&from);
    assert_eq!((&kept["names"], &kept["material"]), (&json!(["Bracket"]), &json!("Steel")));
    assert!(!kept["look"].is_null() && kept["joints"].as_array().is_some_and(|j| j.len() == 1), "{kept}");
    assert_eq!(kept["hidden"], json!(["Bracket"]));
    let check = |s: &mut Session, name: &str| {
        let path = dir.path().join(name);
        run(s, "file.save_as", json!({"path": path}));
        assert_eq!(records(&path), want, "{name}");
        assert_eq!(kept_of_bracket(&path), kept, "{name}");
    };
    check(&mut s, "untouched.sc");
    run(&mut s, "solid.box", json!({"length": 5, "width": 5, "height": 5, "corner": [120, 0, 0], "body_name": "Late"}));
    check(&mut s, "edited.sc");
    run(&mut s, "edit.undo", json!({}));
    check(&mut s, "undone.sc");
    // Deleting the base feature is the user's choice; undo brings the record back with it.
    let base = s.doc.features.iter().find(|f| f.name == "Bracket Base").unwrap().id;
    run(&mut s, "timeline.delete", json!({"feature": base}));
    assert!(s.doc.feature(base).is_none());
    run(&mut s, "edit.undo", json!({}));
    check(&mut s, "delete_undone.sc");
}

/// An import of several bodies kept as records, one of them unreadable, keeps the others (main's
/// way with a part it cannot import): the feature builds, and its warning names the body in the
/// same words.
#[test]
fn one_unreadable_body_of_several_leaves_the_others_in() {
    let dir = tempfile::tempdir().unwrap();
    let path = frozen_design(dir.path(), "several.sc");
    rewrite_record(&path, |value| {
        let mut rim = value["bodies"][0].clone();
        rim["name"] = json!("Rim");
        rim["scx"] = json!(unread(&rim));
        value["bodies"].as_array_mut().unwrap().push(rim);
    });
    let want = records(&path);
    let mut s = opened(&path);
    assert_eq!(bodies(&s), ["Bracket", "Cube", "Other"]);
    assert!(s.model.results.iter().all(|r| r.error.is_none()));
    let warning = s.model.results.iter().find(|r| r.name == "Bracket Base").and_then(|r| r.warning.clone()).unwrap();
    assert!(warning.starts_with("`Rim` can't be read by this version of SolidCraft.") && !warning.contains("not imported"), "{warning}");
    let again = dir.path().join("again.sc");
    run(&mut s, "file.save_as", json!({"path": again}));
    assert_eq!(records(&again), want);
}

/// A frozen body's record names the scx that wrote it. The name is kept as it is on every save,
/// another build's too, and only explains a refusal: a record is read whatever it says.
#[test]
fn a_frozen_record_says_which_scx_wrote_it() {
    let dir = tempfile::tempdir().unwrap();
    let path = frozen_design(dir.path(), "by.sc");
    let by = |path: &Path| {
        let kept = records(path);
        let value: Value = serde_json::from_slice(kept.values().next().unwrap()).unwrap();
        value["bodies"][0]["frozen"]["scx"].clone()
    };
    assert_eq!(by(&path), json!(solidcraft_kernel::scx_epoch()));

    // Another build's name, on a record this build reads.
    rewrite_record(&path, |value| value["bodies"][0]["frozen"]["scx"] = json!("scx-record 23 epoch 0a1b"));
    let want = records(&path);
    let mut s = opened(&path);
    assert_eq!(bodies(&s), ["Bracket", "Cube", "Other"]);
    run(&mut s, "solid.box", json!({"length": 5, "width": 5, "height": 5, "corner": [120, 0, 0], "body_name": "Late"}));
    let again = dir.path().join("again.sc");
    run(&mut s, "file.save_as", json!({"path": again}));
    assert_eq!(records(&again), want);

    // On one it can't read, the reason ends with it, unless it is no such name.
    let error = |s: &Session| s.model.results.iter().find_map(|r| r.error.clone()).unwrap();
    rewrite_record(&path, |value| value["bodies"][0]["scx"] = json!(unread(&value["bodies"][0])));
    assert!(error(&opened(&path)).ends_with("(record version 65000), written by scx-record 23 epoch 0a1b"));
    for odd in ["a\nb".to_string(), "x".repeat(101), String::new()] {
        rewrite_record(&path, |value| value["bodies"][0]["frozen"]["scx"] = json!(odd));
        assert!(error(&opened(&path)).ends_with("(record version 65000)"), "{odd:?}");
    }

    // A record from before it was kept.
    rewrite_record(&path, |value| {
        value["bodies"][0].as_object_mut().unwrap().remove("frozen");
    });
    let want = records(&path);
    let mut s = opened(&path);
    run(&mut s, "file.save_as", json!({"path": again}));
    assert_eq!(records(&again), want);
}

/// What a frozen body measured is kept beside its record, once: for a box and a cylinder the
/// volume, area and box of their formulas, within the errors stated, which are far below the sizes.
#[test]
fn a_frozen_record_keeps_what_the_body_measured() {
    let dir = tempfile::tempdir().unwrap();
    let (r, h) = (3.0_f64, 7.0_f64);
    let pi = std::f64::consts::PI;
    let cases = [
        ("solid.box", json!({"length": 2, "width": 3, "height": 5, "corner": [1, 1, 1]}), 30.0, 62.0, [[1.0, 1.0, 1.0], [3.0, 4.0, 6.0]]),
        (
            "solid.cylinder",
            json!({"radius": r, "height": h, "base": [10, 0, 0]}),
            pi * r * r * h,
            2.0 * pi * r * (r + h),
            [[7.0, -3.0, 0.0], [13.0, 3.0, 7.0]],
        ),
    ];
    for (command, params, volume, area, corners) in cases {
        let mut s = Session::default();
        run(&mut s, command, params);
        let body = bodies(&s).remove(0);
        run(&mut s, "body.remove_history", json!({"body": body}));
        let path = dir.path().join("measured.sc");
        run(&mut s, "file.save_as", json!({"path": path}));
        let kept = records(&path);
        let value: Value = serde_json::from_slice(kept.values().next().unwrap()).unwrap();
        let frozen = &value["bodies"][0]["frozen"];
        // A few roundings of the formula itself beside the error stated.
        let near = |got: &Value, want: f64| {
            let (value, error) = (got["value"].as_f64().unwrap(), got["error"].as_f64().unwrap());
            assert!((value - want).abs() <= error + 4.0 * f64::EPSILON * want && error <= 1e-6 * want, "{command}: {got}, not {want}");
        };
        near(&frozen["volume"], volume);
        near(&frozen["area"], area);
        let error = frozen["bounds"]["error"].as_f64().unwrap();
        assert!(error <= 1e-4, "{command}: {error}");
        for (side, want) in ["min", "max"].into_iter().zip(corners) {
            for (k, want) in want.into_iter().enumerate() {
                let got = frozen["bounds"][side][k].as_f64().unwrap();
                assert!((got - want).abs() <= error, "{command}: {side} {k} at {got}, not {want}");
            }
        }
        assert_eq!(frozen["accuracy"], json!(solidcraft_kernel::MASS_ACCURACY));
        run(&mut opened(&path), "file.save_as", json!({"path": path}));
        assert_eq!(records(&path), kept);
    }
}

/// A record this build reads brings its body in as before: no error, no warning.
#[test]
fn a_frozen_body_this_build_reads_opens_with_no_word_of_it() {
    let dir = tempfile::tempdir().unwrap();
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 20, "width": 20, "height": 10, "body_name": "Bracket"}));
    run(&mut s, "body.remove_history", json!({"body": "Bracket"}));
    let path = dir.path().join("read.sc");
    run(&mut s, "file.save_as", json!({"path": path}));
    let s = opened(&path);
    assert_eq!(bodies(&s), ["Bracket"]);
    assert!(s.model.results.iter().all(|r| r.error.is_none() && r.warning.is_none()));
    assert!((solidcraft_kernel::measure(&s.model.state().bodies[0].body).unwrap().volume - 4000.0).abs() < 1e-6);
}
