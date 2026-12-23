//! Sampled, not proved (decision 68): what a body's steps sampled rather than proved is listed
//! with its details whatever "Certify geometry" says, and is a feature warning only with it on,
//! worked out again from the bodies and taken off as the exact text it added.

use serde_json::Value;
use solidcraft_derive::json;

use crate::Session;

/// What a feature warning says for the checks `owed` (`inspect`'s names).
fn words(owed: &[&str]) -> String {
    use solidcraft_engine::kernel::sampled_check::{SampledCheck, in_words};
    in_words(owed.iter().copied(), SampledCheck::words).join(", ")
}

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    s.execute(id, &p).unwrap_or_else(|e| panic!("{id}: {e}"))
}

/// Sampled, not proved (decision 68): a loft through two sections in parallel planes owes the
/// proof that its walls do not fold (scx samples that check), and a loft through circles owes its
/// surface's smoothness at their full knots. Those are listed with the body's details
/// (`inspect.face_kernel_info`'s `sampled_not_proved`) whatever "Certify geometry" says, and are a
/// feature warning only with it on: a check that was sampled, not failed.
/// Test change: the warning listed scx's names, as `inspect` still does; it now says what was sampled
/// in words (behaviour decision 133), for these two checks as written here.
#[test]
fn a_parallel_loft_lists_what_it_sampled_and_warns_of_it_only_with_certify_geometry_on() {
    solidcraft_engine::kernel::rigor::following_designs(|| {
        for arcs in [false, true] {
            for certify in [false, true] {
                let mut s = crate::session();
                run(&mut s, "document.certify_geometry", json!({"on": certify}));
                for (name, z, size) in [("Low", 0.0, 10.0), ("High", 40.0, 6.0)] {
                    run(&mut s, "sketch.create", json!({"plane": "XY", "offset": z, "name": name}));
                    if arcs {
                        run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "radius": size}));
                    } else {
                        run(&mut s, "sketch.rectangle.center", json!({"center": [0, 0], "corner": [size, size]}));
                    }
                    run(&mut s, "sketch.finish", json!({}));
                }
                run(&mut s, "solid.loft", json!({"sections": [{"sketch": "Low"}, {"sketch": "High"}], "body_name": "Duct"}));
                let case = format!("arcs {arcs}, certify {certify}");
                let loft = s.model.results.iter().find(|r| r.name.starts_with("Loft")).unwrap_or_else(|| panic!("{case}: no loft"));
                let (error, warning) = (loft.error.clone(), loft.warning.clone());
                assert_eq!(error, None, "{case}");
                let info = run(&mut s, "inspect.face_kernel_info", json!({"body": "Duct", "face": 0}));
                let owed: Vec<&str> = info["sampled_not_proved"].as_array().map(|a| a.iter().filter_map(Value::as_str).collect()).unwrap_or_default();
                assert!(owed.contains(&"WallsFold"), "{case}: {info}");
                if arcs {
                    assert!(owed.contains(&"SurfaceHealth"), "{case}: {info}");
                }
                if certify {
                    let warning = warning.as_deref().unwrap_or_default();
                    assert!(warning.contains(&format!("Duct: sampled, not proved: {}", words(&owed))), "{case}: {warning:?}");
                    assert!(warning.contains("folds in the walls of a loft"), "{case}: {warning:?}");
                    assert!(!arcs || warning.contains("smoothness of a surface"), "{case}: {warning:?}");
                    assert!(owed.iter().all(|o| !warning.contains(o)), "{case}: scx's names are not shown: {warning:?}");
                } else {
                    assert_eq!(warning, None, "{case}");
                }
            }
        }
    });
}

/// Decision 68's feature warning is worked out again from the bodies (refresh, rename, opening
/// the saved design) and taken off as the exact text it added, never by what a part of the warning
/// says: a body named `Duct; East` leaves no stray `Duct` behind, and an ordinary warning that
/// reads like a note (here one put on the loft's result by hand, as a build gives one) is kept
/// whole with "Certify geometry" off and on. Switching it off drops the note, on brings it back,
/// once.
/// Test change: the note's text is in words, not scx's names (behaviour decision 133).
#[test]
fn a_loft_s_sampled_note_comes_off_exactly_with_a_punctuated_body_name_and_an_ordinary_warning() {
    solidcraft_engine::kernel::rigor::following_designs(|| {
        let ordinary = "Duct: sampled, not proved: WallsFold; check it";
        for certify in [false, true] {
            let mut s = crate::session();
            run(&mut s, "document.certify_geometry", json!({"on": certify}));
            for (name, z, size) in [("Low", 0.0, 10.0), ("High", 40.0, 6.0)] {
                run(&mut s, "sketch.create", json!({"plane": "XY", "offset": z, "name": name}));
                run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "radius": size}));
                run(&mut s, "sketch.finish", json!({}));
            }
            run(&mut s, "solid.loft", json!({"sections": [{"sketch": "Low"}, {"sketch": "High"}], "body_name": "Duct; East"}));
            let id = s.model.results.iter().find(|r| r.name.starts_with("Loft")).map(|r| r.id).expect("a loft");
            let info = run(&mut s, "inspect.face_kernel_info", json!({"body": "Duct; East", "face": 0}));
            let owed: Vec<&str> = info["sampled_not_proved"].as_array().map(|a| a.iter().filter_map(Value::as_str).collect()).unwrap_or_default();
            assert!(owed.contains(&"WallsFold") && owed.contains(&"SurfaceHealth"), "{info}");
            let note = format!("Duct; East: sampled, not proved: {}", words(&owed));
            let warning = |s: &Session| s.model.results.iter().find(|r| r.id == id).and_then(|r| r.warning.clone());
            assert_eq!(warning(&s), certify.then(|| note.clone()), "certify {certify}");
            // An ordinary warning before the notes, as a build leaves one.
            let loft = s.model.results.iter_mut().find(|r| r.id == id).unwrap();
            loft.warning = Some(match loft.warning.take() {
                Some(note) => format!("{ordinary}; {note}"),
                None => ordinary.to_owned(),
            });
            let want = if certify { format!("{ordinary}; {note}") } else { ordinary.to_owned() };
            for round in 0..3 {
                s.refresh();
                assert_eq!(warning(&s).as_deref(), Some(want.as_str()), "certify {certify}, refresh {round}");
            }
            for name in ["Duct loft", "Duct; loft"] {
                run(&mut s, "timeline.rename", json!({"feature": solidcraft_engine::doc::ids::encode(id), "name": name}));
                assert_eq!(warning(&s).as_deref(), Some(want.as_str()), "certify {certify}, renamed {name}");
            }
            // Saved and opened again: the saved warning is the ordinary one, the note worked out again.
            let saved = s.model.saved(&s.doc).expect("the model saves");
            let kept = saved.records["features"].as_array().and_then(|f| f.iter().find(|f| f["id"] == json!(id))).map(|f| f["warning"].clone());
            assert_eq!(kept, Some(json!(ordinary)), "certify {certify}: the design keeps the ordinary warning alone");
            let mut opened = s;
            opened.model = solidcraft_engine::doc::Model::adopt(&opened.doc, &saved).expect("the saved model is adopted");
            assert_eq!(warning(&opened).as_deref(), Some(want.as_str()), "certify {certify}, reopened");
            // Switching "Certify geometry" builds the loft again: the note goes and comes back,
            // once, with nothing of it left behind.
            for on in [!certify, certify, !certify, certify] {
                run(&mut opened, "document.certify_geometry", json!({"on": on}));
                let w = warning(&opened).unwrap_or_default();
                let ordinary_left = w.strip_suffix(&format!("; {note}")).unwrap_or(if w == note { "" } else { &w });
                assert!(ordinary_left.is_empty() || ordinary_left == ordinary, "certify {certify} -> {on}: {w:?}");
                assert_eq!(w.matches(&note).count(), usize::from(on), "certify {certify} -> {on}: {w:?}");
            }
        }
    });
}

/// Decision 68's feature warning passed on through the results a model keeps for another
/// ([`solidcraft_engine::doc::KeptResults`]): a fresh model primed from a settled Certify-on
/// evaluation restores the loft and keeps it in a shared store; a second fresh model evaluated
/// from that store alone restores it again with the note once (the store keeps the ordinary
/// warning, the note being worked out again from the bodies), and its saved record keeps only
/// the ordinary warning. A body named `Duct; East` and an ordinary warning that reads like a note
/// are kept whole.
/// Test change: the note's text is in words, not scx's names (behaviour decision 133).
#[test]
fn a_loft_s_sampled_note_passed_on_through_kept_results_is_added_once_and_never_saved() {
    use solidcraft_engine::doc::{KeptResults, Model};
    solidcraft_engine::kernel::rigor::following_designs(|| {
        let ordinary = "Duct: sampled, not proved: WallsFold; check it";
        let mut s = crate::session();
        run(&mut s, "document.certify_geometry", json!({"on": true}));
        for (name, z, size) in [("Low", 0.0, 10.0), ("High", 40.0, 6.0)] {
            run(&mut s, "sketch.create", json!({"plane": "XY", "offset": z, "name": name}));
            run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "radius": size}));
            run(&mut s, "sketch.finish", json!({}));
        }
        run(&mut s, "solid.loft", json!({"sections": [{"sketch": "Low"}, {"sketch": "High"}], "body_name": "Duct; East"}));
        let id = s.model.results.iter().find(|r| r.name.starts_with("Loft")).map(|r| r.id).expect("a loft");
        let info = run(&mut s, "inspect.face_kernel_info", json!({"body": "Duct; East", "face": 0}));
        let owed: Vec<&str> = info["sampled_not_proved"].as_array().map(|a| a.iter().filter_map(Value::as_str).collect()).unwrap_or_default();
        assert!(owed.contains(&"WallsFold") && owed.contains(&"SurfaceHealth"), "{info}");
        let note = format!("Duct; East: sampled, not proved: {}", words(&owed));
        let want = format!("{ordinary}; {note}");
        let warning = |m: &Model| m.results.iter().find(|r| r.id == id).and_then(|r| r.warning.clone());
        // An ordinary warning before the note, as a build leaves one; refreshed, the evaluation settled.
        let loft = s.model.results.iter_mut().find(|r| r.id == id).unwrap();
        loft.warning = Some(format!("{ordinary}; {}", loft.warning.take().unwrap_or_default()));
        s.refresh();
        assert_eq!(warning(&s.model).as_deref(), Some(want.as_str()), "settled");
        let kept = std::sync::Arc::new(KeptResults::default());
        let mut first = Model::new();
        first.prime(&s.model);
        first.keep(Some(kept.clone()));
        first.evaluate(&s.doc);
        assert_eq!(first.last_recomputed, 0, "the primed model takes every result");
        assert_eq!(warning(&first).as_deref(), Some(want.as_str()), "primed");
        // From the store alone: nothing primed, a cache of its own.
        let mut second = Model::new();
        second.keep(Some(kept));
        second.evaluate(&s.doc);
        assert_eq!(second.last_recomputed, 0, "the loft is restored from the kept results");
        let w = warning(&second).unwrap_or_default();
        assert_eq!(w, want, "restored from the kept results");
        assert_eq!(w.matches(&note).count(), 1, "{w:?}");
        let saved = second.saved(&s.doc).expect("the model saves");
        let record = saved.records["features"].as_array().and_then(|f| f.iter().find(|f| f["id"] == json!(id))).map(|f| f["warning"].clone());
        assert_eq!(record, Some(json!(ordinary)), "the design keeps the ordinary warning alone");
    });
}
