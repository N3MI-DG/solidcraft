//! The angle a loft asks at an end (behaviour decision 159, scx PF8131): a loft made now
//! (`angle_along_end`) holds it at every point of the end, one saved before keeps the shape it was
//! made with, and an end that can't be held to it says how far off it is.
//!
//! Every angle here is read on the built bodies, against the same loft without an end angle, about
//! the section's tangent as the sketch gives it. How a loft saved by 0.69.0 with an end angle keeps
//! that release's volume is in `loft_spacing_tests` (`Circles angled`).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use serde_json::{Value, json};
use solidcraft_doc::FeatureKind;
use solidcraft_doc::kernel::{Body, FeatureNote};
use solidcraft_geom::LINEAR_TOL;
use solidcraft_geom::prelude::*;
use solidcraft_math::det::DetMath as _;
use solidcraft_values::Vec3;

use crate::Session;

/// How far the sides of the square bow in, and the radius and the centre of their arcs: through
/// (±10, -10) and (0, -8), so 10² + (r - 2)² = r².
const BOW: f64 = 2.0;
const RADIUS: f64 = 26.0;
const CENTRE: f64 = -34.0;
/// The angle asked at the square, degrees.
const ASKED: f64 = 15.0;
/// How far (degrees) an angle may be off: a wall 10 mm long, as half a side of the square is, turned
/// by it moves its end by the design's tolerance.
fn close() -> f64 {
    (LINEAR_TOL / 10.0).to_degrees()
}

fn run(s: &mut Session, cmd: &str, p: Value) -> Value {
    s.execute(cmd, &p).unwrap_or_else(|e| panic!("{cmd}: {e}"))
}

/// The bowed square in z = 0 (`Bowed`, its sides `s0` to `s3`) and a circle of radius 5 at z = 20
/// (`Ring`), their names ending in `suffix`.
fn draw_sections(s: &mut Session, suffix: &str) {
    run(s, "sketch.create", json!({"plane": "XY", "name": format!("Bowed{suffix}")}));
    for k in 0..4 {
        let at = |x: f64, y: f64| {
            let p = turned(k, Vec3::new(x, y, 0.0));
            [p.x, p.y]
        };
        let side = json!({"start": at(-10.0, -10.0), "through": at(0.0, BOW - 10.0), "end": at(10.0, -10.0), "id": format!("s{k}")});
        run(s, "sketch.arc.three_point", side);
    }
    run(s, "sketch.finish", json!({}));
    run(s, "sketch.create", json!({"plane": "XY", "offset": 20, "name": format!("Ring{suffix}")}));
    run(s, "sketch.circle.center", json!({"center": [0, 0], "radius": 5}));
    run(s, "sketch.finish", json!({}));
}

/// `v` turned `k` quarter turns about z.
fn turned(k: usize, v: Vec3) -> Vec3 {
    (0..k).fold(v, |v, _| Vec3::new(-v.y, v.x, v.z))
}

fn params(command: &str, body: &str, angle: f64) -> Value {
    let mut p = json!({"sections": [{"sketch": "Bowed"}, {"sketch": "Ring"}], "body_name": body, "name": format!("{body} loft")});
    if angle != 0.0 {
        p["leave"] = json!([{"angle": angle}, null]);
    }
    if command == "solid.loft" {
        p["operation"] = json!("new");
    }
    p
}

/// Points on the four sides of the bowed square, none at a corner: each with the section's tangent
/// and its outward normal there.
fn places() -> Vec<[Vec3; 3]> {
    let half = (10.0 / RADIUS).det_asin();
    (0..4)
        .flat_map(|k| {
            (1..20).map(move |i| {
                let (sin, cos) = (half * (f64::from(i) / 10.0 - 1.0)).det_sin_cos();
                let at = Vec3::new(RADIUS * sin, CENTRE + RADIUS * cos, 0.0);
                [at, Vec3::new(cos, -sin, 0.0), Vec3::new(-sin, -cos, 0.0)].map(|v| turned(k, v))
            })
        })
        .collect()
}

/// The angle (degrees) at which the wall of `b` leaves its section in z = 0 at `at`, about the
/// section's `tangent`: 0 square to its plane, positive towards `out`.
fn leaves_at(b: &Body, [at, tangent, out]: [Vec3; 3]) -> f64 {
    let walls: Vec<Vec3> = (0..b.face_count()).filter_map(|f| b.face_normal_at(f, at).unwrap()).filter(|n| n.x.abs().max(n.y.abs()) > 1e-6).collect();
    let [n] = walls[..] else { panic!("one wall at {at:?}: {walls:?}") };
    let up = tangent.cross(n);
    let up = if up.z < 0.0 { up * -1.0 } else { up };
    up.dot(out).det_atan2(up.z).to_degrees()
}

/// How far (degrees) the walls of `body` are off the angle `asked` at each of [`places`], moved by
/// `by`, measured from the same loft without an angle, `Plain`.
fn off(s: &Session, body: &Body, asked: f64, by: Vec3) -> Vec<f64> {
    let state = s.world_state().unwrap();
    let plain = &state.body("Plain").unwrap().body;
    places().into_iter().map(|[at, tangent, out]| leaves_at(body, [at + by, tangent, out]) - leaves_at(plain, [at, tangent, out]) - asked).collect()
}

fn off_of(s: &Session, body: &str, asked: f64) -> Vec<f64> {
    let state = s.world_state().unwrap();
    off(s, &state.body(body).unwrap().body, asked, Vec3::ZERO)
}

fn most(off: &[f64]) -> f64 {
    off.iter().fold(0.0, |m, d| d.abs().max(m))
}

fn same(a: &[f64], b: &[f64], what: &str) {
    assert_eq!(a.len(), b.len(), "{what}");
    assert!(a.iter().zip(b).all(|(a, b)| (a - b).abs() < close()), "{what}: {a:?}, {b:?}");
}

fn marked(s: &Session, loft: &str) -> bool {
    match s.doc.find_feature(loft).unwrap().kind {
        FeatureKind::Loft { angle_along_end, .. } | FeatureKind::SurfaceLoft { angle_along_end, .. } => angle_along_end,
        _ => panic!("{loft} is a loft"),
    }
}

fn reopened(s: &Session) -> Session {
    Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap())
}

/// The design as a release before the mark would have saved it: without the field.
fn saved_before(s: &Session) -> Session {
    fn unmark(v: &mut Value) {
        match v {
            Value::Object(o) => {
                o.remove("angle_along_end");
                o.values_mut().for_each(unmark);
            }
            Value::Array(a) => a.iter_mut().for_each(unmark),
            _ => {}
        }
    }
    let mut saved: Value = serde_json::from_str(&s.doc.to_json()).unwrap();
    unmark(&mut saved);
    Session::new(solidcraft_doc::Document::from_json(&saved.to_string()).unwrap())
}

/// The lofts of the bowed square and the circle: `Plain` without an angle, `Solid` and `Sheet` with
/// 15 degrees at the square.
fn lofts() -> Session {
    let mut s = crate::session();
    draw_sections(&mut s, "");
    run(&mut s, "solid.loft", params("solid.loft", "Plain", 0.0));
    run(&mut s, "solid.loft", params("solid.loft", "Solid", ASKED));
    run(&mut s, "surface.loft", params("surface.loft", "Sheet", ASKED));
    s
}

/// A loft made now leaves the bowed square at the angle asked at every point of its sides, not only
/// at the ends and the control point of each arc, as a solid and as a surface; nothing is said of
/// it. It is saved with its mark and is the same opened again.
#[test]
fn a_new_loft_holds_its_angle_at_every_point_of_the_end() {
    let s = lofts();
    let again = reopened(&s);
    for s in [&s, &again] {
        for body in ["Solid", "Sheet"] {
            assert!(marked(s, &format!("{body} loft")), "{body}");
            let off = off_of(s, body, ASKED);
            assert!(most(&off) < close(), "{body}: {off:?}");
        }
        assert!(s.model.results.iter().all(|r| r.error.is_none() && r.typed_notes.as_ref().is_none_or(|n| n.is_empty())), "nothing is said");
    }
}

/// A loft saved before the mark keeps the shape it was made with, its walls more than a degree off
/// the angle between the control points, without a word: opened, saved and opened again, and
/// through edits of its angle. Only the mark set by an edit gives it the new rule.
#[test]
fn a_loft_saved_without_the_mark_keeps_its_shape_until_it_is_given_the_mark() {
    let mut s = saved_before(&lofts());
    let was = ["Solid", "Sheet"].map(|body| off_of(&s, body, ASKED));
    let again = reopened(&s);
    for (body, was) in ["Solid", "Sheet"].iter().zip(&was) {
        assert!(most(was) > 1.0, "{body} drifts off its angle: {was:?}");
        assert!(!marked(&s, &format!("{body} loft")) && !marked(&again, &format!("{body} loft")));
        same(&off_of(&again, body, ASKED), was, body);
    }
    assert!(s.model.results.iter().all(|r| r.error.is_none() && r.typed_notes.as_ref().is_none_or(|n| n.is_empty())), "nothing is said");

    for ((body, command), was) in [("Solid", "solid.loft"), ("Sheet", "surface.loft")].into_iter().zip(&was) {
        let loft = format!("{body} loft");
        for angle in [10.0, ASKED] {
            run(&mut s, "timeline.redefine", json!({"feature": loft, "command": command, "params": params(command, body, angle)}));
            assert!(!marked(&s, &loft), "{body}");
            assert!(most(&off_of(&s, body, angle)) > 1e3 * close(), "{body} at {angle} is still held at the control points only");
        }
        same(&off_of(&s, body, ASKED), was, "back at its angle it is as it was");
        run(&mut s, "timeline.edit", json!({"feature": loft, "set": {"angle_along_end": true}}));
        assert!(marked(&s, &loft) && most(&off_of(&s, body, ASKED)) < close(), "{body}");
    }
}

/// A redefine that asks for the mark, as the window's check box does, gives an old loft its angle at
/// every point of the end, and Undo brings back the shape it had. One that says `false` keeps the old
/// rule, and one that names no rule keeps what the loft has.
#[test]
fn a_redefine_can_ask_for_the_mark_and_undo_takes_it_back() {
    let mut s = saved_before(&lofts());
    for (body, command) in [("Solid", "solid.loft"), ("Sheet", "surface.loft")] {
        let loft = format!("{body} loft");
        let was = off_of(&s, body, ASKED);
        let redefine = |s: &mut Session, mark: Value| {
            let mut p = params(command, body, ASKED);
            if !mark.is_null() {
                p["angle_along_end"] = mark;
            }
            run(s, "timeline.redefine", json!({"feature": loft, "command": command, "params": p}));
        };
        for mark in [json!(null), json!(false)] {
            redefine(&mut s, mark);
            assert!(!marked(&s, &loft), "{body}");
            same(&off_of(&s, body, ASKED), &was, body);
        }
        redefine(&mut s, json!(true));
        assert!(marked(&s, &loft) && most(&off_of(&s, body, ASKED)) < close(), "{body}");
        run(&mut s, "edit.undo", json!({}));
        assert!(!marked(&s, &loft), "{body}");
        same(&off_of(&s, body, ASKED), &was, "undone, it is as it was");
        run(&mut s, "edit.redo", json!({}));
        redefine(&mut s, json!(null));
        assert!(marked(&s, &loft) && most(&off_of(&s, body, ASKED)) < close(), "{body} keeps the mark");
    }
}

/// An old loft without an end angle has no angled shape to keep: the edit that first gives it one,
/// a redefine or `timeline.edit`, holds it at every point of the end. Until then an edit leaves the
/// loft unmarked, one that sets only a strength too.
#[test]
fn an_old_loft_without_an_angle_holds_the_first_one_it_is_given() {
    let mut s = lofts();
    for (command, body) in [("solid.loft", "Bare"), ("surface.loft", "Bare sheet")] {
        run(&mut s, command, params(command, body, 0.0));
    }
    let mut s = saved_before(&s);
    for (command, body) in [("solid.loft", "Bare"), ("surface.loft", "Bare sheet")] {
        let loft = format!("{body} loft");
        let mut strong = params(command, body, 0.0);
        strong["leave"] = json!([{"strength": 1.5}, null]);
        for mut p in [strong, params(command, body, 0.0)] {
            if p.get("leave").is_none() {
                p["leave"] = json!([null, null]);
            }
            run(&mut s, "timeline.redefine", json!({"feature": loft, "command": command, "params": p}));
            assert!(!marked(&s, &loft), "{body}: no angle yet");
        }
        let first = [
            ("timeline.redefine", json!({"feature": loft, "command": command, "params": params(command, body, ASKED)})),
            ("timeline.edit", json!({"feature": loft, "set": {"leave": [{"angle": ASKED, "strength": 1.0}, null]}})),
        ];
        for (edit, p) in first {
            run(&mut s, edit, p);
            let off = off_of(&s, body, ASKED);
            assert!(marked(&s, &loft) && most(&off) < close(), "{body} by {edit}: {off:?}");
            run(&mut s, "edit.undo", json!({}));
            assert!(!marked(&s, &loft), "{body}: undone");
            same(&off_of(&s, body, 0.0), &vec![0.0; places().len()], "undone, it has no angle");
        }
    }
}

/// An old loft's saved 0 can be read as "no angle" because an end angle is a number and nothing
/// else: an expression or a variable (here one now at 0) is refused by every way in, so none can
/// stand for an angle in another state of the design. If this fails because an expression is taken,
/// `hold_first_loft_angle` must keep the old rule for one.
#[test]
fn an_end_angle_is_never_an_expression() {
    let mut s = saved_before(&lofts());
    run(&mut s, "parameters.add", json!({"name": "lean", "expression": "0 deg"}));
    for (command, body) in [("solid.loft", "Solid"), ("surface.loft", "Sheet")] {
        let loft = format!("{body} loft");
        let before = s.doc.find_feature(&loft).unwrap().kind.clone();
        for angle in [json!("lean"), json!("0 deg")] {
            let leave = json!([{"angle": angle, "strength": 1.0}, null]);
            let mut p = params(command, body, 0.0);
            p["leave"] = leave.clone();
            for (cmd, p) in [
                (command, p.clone()),
                ("timeline.redefine", json!({"feature": loft, "command": command, "params": p})),
                ("timeline.edit", json!({"feature": loft, "set": {"leave": leave}})),
            ] {
                assert!(s.execute(cmd, &p).is_err(), "{cmd} takes {angle}");
            }
        }
        assert_eq!(s.doc.find_feature(&loft).unwrap().kind, before);
    }
}

/// A component pasted as a new one has lofts of its own, each held as the one it was copied from.
#[test]
fn a_copied_loft_is_held_as_its_source() {
    for before in [false, true] {
        let mut s = crate::session();
        draw_sections(&mut s, "");
        run(&mut s, "solid.loft", params("solid.loft", "Plain", 0.0));
        let part = run(&mut s, "component.create", json!({"name": "Part", "grounded": false}))["component"].as_u64().unwrap();
        draw_sections(&mut s, " in part");
        let mut loft = params("solid.loft", "Solid", ASKED);
        loft["sections"] = json!([{"sketch": "Bowed in part"}, {"sketch": "Ring in part"}]);
        run(&mut s, "solid.loft", loft);
        if before {
            s = saved_before(&s);
        }
        run(&mut s, "component.activate", json!({"component": 0}));
        let source = off_of(&s, "Solid", ASKED);
        assert_eq!(most(&source) < close(), !before, "{source:?}");

        let copy = run(&mut s, "component.paste_new", json!({"component": part, "translate": [0, 100, 0]}))["component"].as_u64().unwrap();
        let marks: Vec<bool> = s
            .doc
            .features
            .iter()
            .filter(|f| f.component == copy)
            .filter_map(|f| match f.kind {
                FeatureKind::Loft { angle_along_end, .. } => Some(angle_along_end),
                _ => None,
            })
            .collect();
        assert_eq!(marks, [!before]);
        let state = s.world_state().unwrap();
        let far: Vec<_> = state.bodies.iter().filter(|b| solidcraft_kernel::measure(&b.body).unwrap().bbox.min.y > 50.0).collect();
        let [copied] = far[..] else { panic!("one copy: {}", far.len()) };
        same(&off(&s, &copied.body, ASKED, Vec3::new(0.0, 100.0, 0.0)), &source, "the copy");
    }
}

/// An ellipse's end can't be held to an angle at every point. The loft is built and says how far off
/// it is, which is what its wall reads at the place the note gives; the words round it up. One saved
/// before the mark has the same shape and says nothing.
#[test]
fn an_end_that_is_no_line_or_arc_says_how_far_off_its_angle_is() {
    let mut s = crate::session();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "Oval"}));
    run(&mut s, "sketch.ellipse", json!({"center": [0, 0], "major": [12, 0], "minor_radius": 7}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "sketch.create", json!({"plane": "XY", "offset": 21, "name": "Ring"}));
    run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "radius": 5}));
    run(&mut s, "sketch.finish", json!({}));
    let asked = 20.0;
    for (command, body, angle) in [("solid.loft", "Plain", 0.0), ("solid.loft", "Solid", asked), ("surface.loft", "Sheet", asked)] {
        let mut p = params(command, body, angle);
        p["sections"] = json!([{"sketch": "Oval"}, {"sketch": "Ring"}]);
        run(&mut s, command, p);
    }
    let old = saved_before(&s);
    let result = |s: &Session, body: &str| {
        let id = s.doc.find_feature(&format!("{body} loft")).unwrap().id;
        let r = s.model.result(id).unwrap();
        (r.warning.clone(), r.typed_notes.as_deref().cloned().unwrap_or_default())
    };
    let state = s.world_state().unwrap();
    for body in ["Solid", "Sheet"] {
        let (warning, notes) = result(&s, body);
        let [FeatureNote::LoftAngleOff { last: false, by, at }] = notes[..] else { panic!("{body}: {notes:?}") };
        assert!((at.x * at.x / 144.0 + at.y * at.y / 49.0 - 1.0).abs() < LINEAR_TOL && at.z.abs() < LINEAR_TOL, "{at:?}");
        let out = Vec3::new(at.x / 144.0, at.y / 49.0, 0.0);
        let out = out * (1.0 / out.dot(out).sqrt());
        let place = [at, Vec3::new(-out.y, out.x, 0.0), out];
        let leaves = |b: &str| leaves_at(&state.body(b).unwrap().body, place);
        let read = (leaves(body) - leaves("Plain") - asked).abs();
        assert!((read - by.to_degrees()).abs() < close(), "{body}: {read} read, {} said", by.to_degrees());
        let warning = warning.unwrap();
        let said = warning.split("The angle at the first section is approximate: up to ").nth(1).and_then(|w| w.split('°').next());
        let said: f64 = said.unwrap_or_else(|| panic!("{warning}")).parse().unwrap();
        assert!(said >= by.to_degrees() && said < by.to_degrees() + 0.1 + 1e-9, "{warning}, {}", by.to_degrees());
        assert_eq!(result(&old, body), (None, Vec::new()), "{body}");
    }
}

/// A design's script makes its lofts by the rule each was made with: replayed, an angled loft saved
/// before the mark keeps its shape, and one made now holds its angle.
#[test]
fn a_script_of_the_design_makes_each_loft_by_its_own_rule() {
    let now = lofts();
    let old = saved_before(&now);
    for (source, along) in [(old, false), (now, true)] {
        let mut from = reopened(&source);
        let script = run(&mut from, "timeline.export_script", json!({}));
        let mut to = crate::session();
        to.run_script(&script["script"]).unwrap();
        for body in ["Solid", "Sheet"] {
            assert_eq!(marked(&to, &format!("{body} loft")), along, "{body}");
            let shape = off_of(&from, body, ASKED);
            assert_eq!(most(&shape) < close(), along, "{body}: {shape:?}");
            same(&off_of(&to, body, ASKED), &shape, body);
        }
    }
}
