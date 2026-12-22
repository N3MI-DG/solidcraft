//! A round on a bore's rim (a plane square to a cylinder's axis) survives save and reopen, the
//! reopened body takes later operations, and a ray onto it meets one of its faces with its
//! outward normal.

use scx_surface::Surface;
use solidcraft_geom::prelude::*;
use solidcraft_kernel::*;
use solidcraft_values::Vec3;

/// The faces of the body that are neither planes nor cylinders: the round's.
fn blends(body: &Body) -> Vec<usize> {
    let brep = body.scx().unwrap();
    (0..body.face_count())
        .filter(|&i| !matches!(brep.face(body.face_id(i).unwrap()).unwrap().surface(), Surface::Plane(_) | Surface::Cylinder(_)))
        .collect()
}

fn rounded_bore() -> Body {
    let block = box_solid(Vec3::ZERO, Vec3::new(30.0, 30.0, 10.0)).unwrap();
    let bore = cylinder(Vec3::new(15.0, 15.0, 0.0), Vec3::Z, 5.0, 10.0).unwrap();
    let drilled = boolean(&block, &bore, BoolOp::Cut).unwrap().unwrap();
    fillet(&drilled, &[Vec3::new(20.0, 15.0, 10.0)], 0.3).unwrap()
}

/// Saved and reopened, the body has the same round faces and the same measure.
#[test]
fn a_round_survives_save_and_reopen() {
    let body = rounded_bore();
    let faces = blends(&body);
    assert!(!faces.is_empty(), "the bore's rim is rounded");
    let reopened = decode_native_body(&encode_native_body(&body).unwrap()).unwrap();
    assert_eq!(blends(&reopened), faces, "reopened, the same faces are the round's");
    let (a, b) = (measure(&body).unwrap(), measure(&reopened).unwrap());
    assert_eq!((a.faces, a.edges, a.vertices), (b.faces, b.edges, b.vertices));
    assert!((a.volume - b.volume).abs() < 1e-9, "{} vs {}", a.volume, b.volume);
}

/// A reopened body with a round takes later operations: a shell open at the top.
#[test]
fn a_reopened_round_takes_a_shell() {
    let body = rounded_bore();
    let reopened = decode_native_body(&encode_native_body(&body).unwrap()).unwrap();
    let shelled = shell(&reopened, &[Vec3::new(2.0, 2.0, 0.0)], 1.0).unwrap();
    assert!(shelled.validity().is_empty(), "{:?}", shelled.validity());
}

/// A ray onto the round meets one of its blend faces, evaluated on its net: halfway around the
/// rim's torus (bore radius 5, round 0.3), at 45° between the top and the bore, the point is on
/// the round and the normal its outward one there, into the bore and up.
#[test]
fn a_ray_onto_the_round_meets_its_blend_face_with_its_normal() {
    let body = rounded_bore();
    let faces = blends(&body);
    let h = 0.5f64.sqrt();
    let normal = Vec3::new(-h, 0.0, h);
    let point = Vec3::new(15.0 + 5.3 - 0.3 * h, 15.0, 9.7 + 0.3 * h);
    let hit = body.fire_ray(point + normal * 10.0, normal * -1.0).unwrap().expect("the ray meets the round");
    assert!(faces.contains(&hit.face), "face {} is not one of the blends {faces:?}", hit.face);
    assert!((hit.point - point).len() < 1e-6, "{hit:?}");
    assert!((hit.normal - normal).len() < 1e-6, "{hit:?}");
    assert!((hit.depth - 10.0).abs() < 1e-6, "{hit:?}");
}

/// A 30 x 30 x 10 block with a radius 5 bore, its top rim rounded 2. The round is a torus, and
/// so is its image in a shell, in an offset of the whole solid and in STEP. Each volume is the
/// block and the bore, less the round's spandrel (1 - π/4) r² turned about the bore's axis, its
/// centroid (10 - 3π)/(12 - 3π) r out from the bore (Pappus). The shell's cavity is the block
/// less 1 on each closed side, about a radius 6 bore whose round is 1; the offset by 0.5 is the
/// block grown by 0.5 all round, about a radius 4.5 bore whose round is 2.5.
#[test]
fn a_bore_rims_round_is_a_torus_through_shell_offset_and_step() {
    use std::f64::consts::PI;
    let solid = |side: f64, height: f64, bore: f64, r: f64| {
        let out = bore + (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI) * r;
        (side * side - PI * bore * bore) * height - (1.0 - PI / 4.0) * r * r * 2.0 * PI * out
    };
    let tori = |b: &Body| face_kinds(b).into_iter().filter(|k| *k == FaceKind::Torus).count();
    let check = |name: &str, b: &Body, volume: f64| {
        assert!(b.validity().is_empty(), "{name}: {:?}", b.validity());
        let got = measure(b).unwrap().volume;
        assert!((got - volume).abs() < 1e-6 * volume, "{name}: volume {got}, want {volume}");
    };

    let block = box_solid(Vec3::ZERO, Vec3::new(30.0, 30.0, 10.0)).unwrap();
    let bore = cylinder(Vec3::new(15.0, 15.0, 0.0), Vec3::Z, 5.0, 10.0).unwrap();
    let drilled = boolean(&block, &bore, BoolOp::Cut).unwrap().unwrap();
    let body = fillet(&drilled, &[Vec3::new(20.0, 15.0, 10.0)], 2.0).unwrap();
    let whole = solid(30.0, 10.0, 5.0, 2.0);
    check("round", &body, whole);
    let faces = tori(&body);
    assert!(faces > 0, "{:?}", face_kinds(&body));

    let reopened = decode_native_body(&encode_native_body(&body).unwrap()).unwrap();
    assert_eq!(tori(&reopened), faces, "saved and opened");

    let shelled = shell(&reopened, &[Vec3::new(2.0, 2.0, 0.0)], 1.0).unwrap();
    check("shell", &shelled, whole - solid(28.0, 9.0, 6.0, 1.0));
    assert_eq!(tori(&shelled), 2 * faces, "shell: {:?}", face_kinds(&shelled));

    let grown = offset_solid(&reopened, 0.5, false).unwrap();
    check("offset", &grown, solid(31.0, 11.0, 4.5, 2.5));
    assert_eq!(tori(&grown), faces, "offset: {:?}", face_kinds(&grown));

    let step = step_export_bodies(&[ExportBody { name: "block".into(), body: &body, color: None }], &StepHeader::default()).unwrap();
    assert_eq!(step.matches("TOROIDAL_SURFACE(").count(), faces, "STEP");
    check("STEP", &step_import(&step).unwrap().bodies[0].body, whole);
}
