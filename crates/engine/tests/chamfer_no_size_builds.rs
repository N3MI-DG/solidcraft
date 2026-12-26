//! solidcore#3328: a chamfer refused as too large whose search for a smaller size builds
//! nothing, the smallest size failing in the old kernel, was still refused as "larger than the faces
//! beside its edges allow", which sends users after smaller sizes that fail too.
//!
//! The part: a 20 mm cube with r 2 rounds on two top edges meeting at a corner, and a chamfer on
//! the upright edge below that corner, ending in the rounds' corner patch.
use serde_json::{Value, json};
use solidcraft_engine::Session;

fn run(s: &mut Session, id: &str, p: Value) {
    if let Err(e) = s.execute(id, &p) {
        panic!("{id} {p}: {e}");
    }
}

fn cube_with_a_rounded_corner() -> Session {
    let mut s = crate::session();
    run(&mut s, "solid.box", json!({"length": 20, "width": 20, "height": 20, "corner": [0, 0, 0], "operation": "new", "body_name": "B"}));
    run(&mut s, "solid.fillet", json!({"edges": [[10, 0, 20], [20, 10, 20]], "radius": 2}));
    s
}

/// Test change (round 25, scx sc-911 G5 [163], PF4427): the pin built no size of this chamfer,
/// so it said why instead of "too large". scx builds sizes below 2: the chamfer runs, by
/// SolidCraft's default tangent chain, from the upright edge on along the rounds' r 2 corner,
/// and an offset of a face by the chamfer's distance collapses where the distance reaches that
/// face's radius of curvature, 2. So 4 is too large, the search names the largest distance that
/// builds below 2 (1.999 at the search's 0.001 step), and that size builds a valid body (best for
/// users over the pin, which builds nothing here).
#[test]
fn a_chamfer_no_size_of_which_builds_says_why_not_too_large() {
    let mut s = cube_with_a_rounded_corner();
    let e = s.execute("solid.chamfer", &json!({"edges": [[20, 0, 10]], "distance": 4})).expect_err("built").to_string();
    assert!(e.contains("larger than the faces beside its edges allow"), "{e}");
    assert!(!e.contains("not supported yet"), "{e}");
    assert!(!e.contains("(status 1001)"), "{e}");
    // Test change: a refusal names a size that builds, not the largest that fits (behaviour decision 181).
    let fit = e
        .split("it builds at a distance of ")
        .nth(1)
        .and_then(|rest| rest.split(" mm").next())
        .and_then(|d| d.parse::<f64>().ok())
        .unwrap_or_else(|| panic!("no distance named: {e}"));
    assert!((1.99..2.0).contains(&fit), "the fit lies just below the corner's radius 2: {e}");
    run(&mut s, "solid.chamfer", json!({"edges": [[20, 0, 10]], "distance": fit}));
    let state = s.world_state().unwrap();
    let body = &state.body("B").unwrap().body;
    assert!(body.validity().is_empty(), "{fit}: {:?}", body.validity());
}
