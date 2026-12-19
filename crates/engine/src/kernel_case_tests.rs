use serde_json::{Value, json};

use super::*;

/// A 30 x 8 x 10 block, as the sketch `Private sketch` makes it in the body `Secret wall`, with a
/// slot 2 wide and 5 deep cut along it (y 3 to 5, floor at z 5); its floor's two edges are
/// `FLOOR_EDGES`.
///
/// Test change (rule B, Brett's 12-14 ruling, as `a_failed_fillets_report_carries_its_kernel_code`
/// changed before): the refused fillet was the two top edges of a 30 x 2 x 10 wall at R1.5, which
/// rule B builds as the two rounds' `A ∩ B` (571.8765 mm3: 30 x (17 + 2 x 1.031275)), so it is no
/// longer a refusal. A concave round of a floor edge has its ball's centre r from the floor and
/// from its own wall, so it reaches 2r across the slot and must clear the other wall 2 away: past
/// 1 mm neither round fits, alone or with the other, so R1.5 is refused; R0.5 (1 < 2) builds.
fn wall() -> Session {
    let mut s = Session::default();
    for (c, p) in [
        ("sketch.create", json!({"plane":"XY", "name":"Private sketch"})),
        ("sketch.rectangle.two_point", json!({"p0":[0,0], "p1":[30,8]})),
        ("sketch.finish", json!({})),
        ("solid.extrude", json!({"distance":"10 mm", "body_name":"Secret wall"})),
        ("solid.box", json!({"corner": [-1, 3, 5], "length": 32, "width": 2, "height": 6, "operation": "cut"})),
    ] {
        s.execute(c, &p).unwrap();
    }
    s
}

/// The middles of the slot's two floor edges in `wall`.
const FLOOR_EDGES: [[i32; 3]; 2] = [[15, 3, 5], [15, 5, 5]];

fn gunzip(bytes: &[u8]) -> Value {
    let mut text = String::new();
    std::io::Read::read_to_string(&mut flate2::read::GzDecoder::new(bytes), &mut text).unwrap();
    serde_json::from_str(&text).unwrap()
}

/// #17926: a fillet the kernel refuses, rebuilt for its report, is a rig entry whose last call
/// is the refused blend with the code the command's error has, its operand given as a record in
/// the bodies beside it, and nothing of the design's names; rebuilding it leaves the session as
/// it was, and a fillet that builds has no case.
#[test]
fn a_refused_fillet_rebuilds_as_a_rig_entry_with_its_code() {
    let mut s = wall();
    let fillet = json!({"edges": FLOOR_EDGES, "radius": "1.5 mm"});
    let code = s.execute("solid.fillet", &fillet).unwrap_err().error_code().cloned().unwrap();
    let features = s.doc.features.len();

    let case = rebuild(&s, "solid.fillet", &fillet, "abc123").unwrap();
    assert_eq!(s.doc.features.len(), features, "the session is untouched");
    assert_eq!(case.code.as_ref(), Some(&code));
    let entry: Value = serde_json::from_slice(&case.entry).unwrap();
    let calls = entry["calls"].as_array().unwrap();
    let last = calls.last().unwrap();
    assert!(last["error"].is_string(), "{last}");
    assert_eq!(last["code"], json!({"call": code.call, "kind": code.kind, "operation": code.operation}));
    assert_eq!(entry["records"], format!("{}.bodies.json.gz", case.name));
    assert_eq!((entry["solidcraft"].as_str(), entry["operation_expressible"].as_bool()), (Some("abc123"), Some(true)));
    // every body a call takes is a record given or an earlier call's output
    let records = gunzip(&case.bodies);
    let mut have: Vec<String> = records.as_object().unwrap().keys().cloned().collect();
    assert!(!have.is_empty());
    assert_eq!(entry["bodies"].as_object().unwrap().keys().cloned().collect::<Vec<_>>(), have);
    for c in calls {
        for i in c["inputs"].as_array().unwrap() {
            assert!(have.contains(&i.as_str().unwrap().to_owned()), "{i} in {c}");
        }
        have.extend(c["outputs"].as_array().into_iter().flatten().map(|o| o.as_str().unwrap().to_owned()));
    }
    let text = format!("{}{records}", String::from_utf8_lossy(&case.entry));
    assert!(!text.contains("Secret wall") && !text.contains("Private sketch"), "no names of the design");

    // `KERNEL_CASE_OUT=<dir>` leaves the case there, to replay it in solidcore's rig
    // (`KERNEL_CASES_ENTRY`)
    if let Some(dir) = std::env::var_os("KERNEL_CASE_OUT") {
        let dir = std::path::PathBuf::from(dir);
        std::fs::write(dir.join(case.entry_name()), &case.entry).unwrap();
        std::fs::write(dir.join(case.bodies_name()), &case.bodies).unwrap();
    }

    let fits = json!({"edges": FLOOR_EDGES, "radius": "0.5 mm"});
    assert!(rebuild(&s, "solid.fillet", &fits, "abc123").is_err(), "a fillet that builds has no case");
}

/// #19546: the application's error for a failed operation names the design's feature and body
/// (here a refused fillet reported under its feature's name); the case built from it names
/// neither, in its entry or its records.
#[test]
fn a_case_holds_no_name_the_applications_error_quotes() {
    let s = wall();
    let fillet = json!({"edges": FLOOR_EDGES, "radius": "1.5 mm"});
    let mut scratch = s.scratch();
    let case = solidcraft_kernel::kernel_case("solid.fillet", "abc123", || {
        scratch.execute("solid.fillet", &fillet).map_err(|e| format!("feature `Customer bracket` on body `Secret wall`: {e}"))
    })
    .unwrap();
    let entry: Value = serde_json::from_slice(&case.entry).unwrap();
    assert!(entry["outcome"].get("engine_error").is_none(), "{}", entry["outcome"]);
    assert!(entry["outcome"]["kernel_error"].is_string());
    let text = format!("{}{}", String::from_utf8_lossy(&case.entry), gunzip(&case.bodies));
    for name in ["Customer bracket", "Secret wall", "Private sketch"] {
        assert!(!text.contains(name), "{name} in the case");
    }
}
