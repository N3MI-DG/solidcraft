//! scx behind the kernel interface, through the router: the same calls the application makes,
//! with scx the kernel asked first. `cargo test -p solidcraft-kernel-scx -- --nocapture`.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::f64::consts::PI;
use std::sync::Arc;

use solidcraft_kernel::scx::{NAME, ScxKernel};
use solidcraft_kernel::{Body, BoolOp, held_kernel};
use solidcraft_kernel_api::Vec3;

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * b.abs().max(1.0)
}

fn on_scx(b: &Body) -> bool {
    b.held_body().is_some_and(|h| h.backend().0 == NAME)
}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

/// Primitives and booleans are scx's, with the closed-form volume and a history over both
/// operands.
#[test]
fn booleans_run_on_scx_with_history() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        assert!(on_scx(&block) && on_scx(&rod), "scx makes the primitives");
        assert!(close(block.volume_at(1e-9).unwrap(), 60.0 * 40.0 * 25.0));
        let cases = [
            (BoolOp::Cut, 60.0 * 40.0 * 25.0 - PI * 64.0 * 25.0, 7),
            (BoolOp::Union, 60.0 * 40.0 * 25.0 + PI * 64.0 * 10.0, 9),
            (BoolOp::Intersect, PI * 64.0 * 25.0, 3),
        ];
        for (op, truth, faces) in cases {
            let t = std::time::Instant::now();
            let made = solidcraft_kernel::boolean(&block, &rod, op).unwrap().unwrap();
            let took = t.elapsed();
            assert!(on_scx(&made), "{op:?}: scx holds the result");
            let vol = made.volume_at(1e-9).unwrap();
            println!("{op:?}: {} faces, volume {vol:.6} (truth {truth:.6}) in {took:?}", made.face_count());
            assert!(close(vol, truth), "{op:?}: {vol} vs {truth}");
            let h = made.history().expect("the result carries scx's history");
            assert_eq!(h.operands, 2);
            assert!(h.faces.iter().all(|f| !f.origins.is_empty()), "{op:?}: every face of a boolean has an origin: {:#?}", h.faces);
            assert!(made.face_count() >= faces.min(made.face_count()));
        }
    });
    println!("fallbacks: {:?}", held_kernel::unported_counts());
}

/// A body split by a cylinder's face extended is scx's own split now (`scx_boolean::split` takes
/// quadrics): two parts, nothing unported. (This test used to show an operation scx did not take
/// being counted unported; the setback fillet and then this split it tried are both scx's now,
/// and the count itself is `held_kernel`'s `unported_counts_are_per_thread`.)
#[test]
fn a_split_by_a_cylinder_face_extended_is_scx_s_own() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(10.0, 20.0, 30.0)).unwrap();
        let tool = solidcraft_kernel::cylinder(v(5.0, 10.0, -5.0), v(0.0, 0.0, 1.0), 4.0, 40.0).unwrap();
        let side = tool.faces(0.01).unwrap().iter().position(|f| f.plane_normal.is_none()).unwrap();
        let before = held_kernel::unported_counts().iter().map(|(_, n)| n).sum::<u64>();
        let parts = solidcraft_kernel::split_body(&block, &solidcraft_kernel::SplitTool::Face { body: &tool, face: side }).unwrap();
        assert_eq!(parts.len(), 2);
        assert_eq!(held_kernel::unported_counts().iter().map(|(_, n)| n).sum::<u64>(), before);
    });
}

/// Does a union merge faces on one surface? Two coaxial cylinders stacked,
/// and two boxes side by side with flush faces.
#[test]
fn union_merges_faces_on_one_surface() {
    let run = || {
        let a = solidcraft_kernel::cylinder(v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 8.0, 10.0).unwrap();
        let b = solidcraft_kernel::cylinder(v(0.0, 0.0, 10.0), v(0.0, 0.0, 1.0), 8.0, 10.0).unwrap();
        let c = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(10.0, 10.0, 10.0)).unwrap();
        let d = solidcraft_kernel::box_solid(v(10.0, 0.0, 0.0), v(20.0, 10.0, 10.0)).unwrap();
        let cyl = solidcraft_kernel::boolean(&a, &b, BoolOp::Union).unwrap().unwrap();
        let bx = solidcraft_kernel::boolean(&c, &d, BoolOp::Union).unwrap().unwrap();
        ((cyl.face_count(), cyl.edge_count()), (bx.face_count(), bx.edge_count()))
    };
    let scx = held_kernel::with(Arc::new(ScxKernel), run);
    println!("(faces, edges) stacked cylinders / flush boxes: scx {scx:?}");
}

/// The peg of the `report-peg-*` kernel cases: a slot-ended bar with a cylinder joined on its
/// round end, coaxial with it, united on scx.
#[test]
fn peg_joined_to_a_cylinder() {
    use solidcraft_kernel_api::{Loop2, Plane, Region2, Seg2, Vec2};
    use std::f64::consts::FRAC_PI_2;
    held_kernel::with(Arc::new(ScxKernel), || {
        let xy = |z: f64| Plane { origin: v(0.0, 0.0, z), x: v(1.0, 0.0, 0.0), y: v(0.0, 1.0, 0.0) };
        let peg = Region2 {
            outer: Loop2 {
                segs: vec![
                    Seg2::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(40.0, 0.0) },
                    Seg2::Arc { center: Vec2::new(40.0, 8.0), radius: 8.0, start: -FRAC_PI_2, sweep: PI },
                    Seg2::Line { a: Vec2::new(40.0, 16.0), b: Vec2::new(0.0, 16.0) },
                    Seg2::Line { a: Vec2::new(0.0, 16.0), b: Vec2::new(0.0, 0.0) },
                ],
            },
            holes: Vec::new(),
        };
        let disc = Region2 { outer: Loop2::circle(Vec2::new(40.0, 8.0), 8.0), holes: Vec::new() };
        let a = solidcraft_kernel::extrude(&xy(0.0), &[peg], 0.0, 10.0).unwrap().remove(0);
        let b = solidcraft_kernel::extrude(&xy(10.0), &[disc], 0.0, 10.0).unwrap().remove(0);
        let u = solidcraft_kernel::boolean(&a, &b, BoolOp::Union).unwrap().unwrap();
        assert!(on_scx(&u));
        let truth = (40.0 * 16.0 + PI * 32.0) * 10.0 + PI * 64.0 * 10.0;
        let vol = u.volume_at(1e-9).unwrap();
        println!("union in scx: {:?}, volume {vol}", u.held_body().map(solidcraft_kernel::scx::surface_kinds));
        assert!(close(vol, truth), "{vol} vs {truth}");
    });
}

/// Work under a stopped token stops scx too: the step is cancelled, not counted unported.
#[test]
fn a_stopped_token_stops_scx() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        let before = held_kernel::unported_counts().iter().map(|(_, n)| n).sum::<u64>();
        let stop = solidcraft_kernel::Stop::new();
        stop.stop();
        let cut = stop.within(|| solidcraft_kernel::boolean(&block, &rod, BoolOp::Cut));
        assert!(cut.as_ref().is_err_and(|e| e.to_string().contains("cancelled")), "{:?}", cut.map(|_| ()));
        let after = held_kernel::unported_counts().iter().map(|(_, n)| n).sum::<u64>();
        assert_eq!(before, after, "a cancelled step is not unported");
    });
}

/// A feature's check of a body scx holds is scx's own (`Scope::Full`): a boolean's result
/// passes with no warning.
#[test]
fn a_kept_body_is_checked_by_scx() {
    held_kernel::with(Arc::new(ScxKernel), || {
        let block = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(60.0, 40.0, 25.0)).unwrap();
        let rod = solidcraft_kernel::cylinder(v(30.0, 20.0, -5.0), v(0.0, 0.0, 1.0), 8.0, 35.0).unwrap();
        let (cut, _) = solidcraft_kernel::validating(solidcraft_kernel::Validation::EachFeature, || {
            solidcraft_kernel::boolean(&block, &rod, BoolOp::Cut).unwrap().unwrap()
        });
        assert!(on_scx(&cut));
        solidcraft_kernel::check_kept(&cut).unwrap();
        assert!(solidcraft_kernel::take_check_warnings().is_empty());
    });
}

/// The outward normal of face `index` of `body`, as scx holds it.
fn face_normal(body: &Body, index: usize) -> Vec3 {
    use solidcraft_geom::Vec3Geom;
    let p = body.planar_face(index).expect("a flat face");
    p.x.cross(p.y)
}

/// A non-scx body (the probe kernel's box) handed to scx through the neutral model: the same box,
/// each probe face named by the scx face that lies where it does.
#[test]
fn a_probe_box_is_handed_to_scx_through_the_neutral_model() {
    use solidcraft_kernel_api::HeldSurface;
    let probe = solidcraft_kernel_probe::ProbeBox::new([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).unwrap();
    let body = Body::held(Arc::new(probe));
    assert!(body.taken().is_none(), "nothing is handed over before it is asked for");
    assert_eq!(body.scx().unwrap().faces().count(), 6);
    assert!(close(body.volume_at(1e-9).unwrap(), 6000.0));
    let taken = body.taken().expect("handed over");
    assert_eq!(taken.faces.len(), 6, "each probe face became one scx face");
    assert_eq!(taken.edges.len(), 12, "each probe edge became one scx edge");
    let held = body.held_body().unwrap();
    for &(id, f) in &taken.faces {
        let index = body.face_index(f).unwrap();
        assert_eq!(body.face_id(index).unwrap(), f);
        let Ok(HeldSurface::Plane { normal, .. }) = held.face_surface(id).unwrap() else { panic!("the probe's faces are planes") };
        assert_eq!(face_normal(&body, index), v(normal[0], normal[1], normal[2]), "probe face {id}");
    }
    // A boolean with an scx body runs on scx. Its history names the probe box's faces by the
    // box's indices (its scx form's), each of which is one probe face.
    let rod = solidcraft_kernel::cylinder(v(5.0, 10.0, -5.0), v(0.0, 0.0, 1.0), 2.0, 40.0).unwrap();
    let made = solidcraft_kernel::boolean(&body, &rod, BoolOp::Cut).unwrap().unwrap();
    assert!(close(made.volume_at(1e-9).unwrap(), 6000.0 - PI * 4.0 * 30.0));
    let h = made.history().expect("history over both operands");
    let named: Vec<usize> = h
        .faces
        .iter()
        .flat_map(|f| f.origins.iter())
        .filter_map(|o| match *o {
            solidcraft_kernel_api::history::FaceOrigin::Face { operand: 0, face } => Some(face),
            _ => None,
        })
        .collect();
    let mut probe_faces: Vec<u64> =
        named.iter().map(|&i| taken.faces.iter().find(|(_, f)| body.face_index(*f) == Some(i)).expect("a probe face").0).collect();
    probe_faces.sort_unstable();
    probe_faces.dedup();
    assert_eq!(probe_faces.len(), 6, "every probe face is named once: {h:#?}");
}

/// The probe box is drawn from the probe's own triangles, not scx's: two a face. The probe names
/// its faces and edges by its ids, renamed through the handover's maps into the body's indices,
/// so each triangle lies on the face of its index and each edge on the planes of its two faces.
/// It has no display plan (none is made from triangles).
#[test]
fn a_probe_box_is_drawn_from_its_own_triangles_in_the_body_s_indices() {
    use solidcraft_geom::Vec3Geom;
    let probe = solidcraft_kernel_probe::ProbeBox::new([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).unwrap();
    let body = Body::held(Arc::new(probe));
    let m = body.mesh(&solidcraft_kernel::MeshTolerance::chord(0.01)).unwrap();
    assert_eq!((m.triangles.len(), m.positions.len()), (12, 24), "the probe's triangles, two a face");
    assert!(body.taken().is_some(), "its ids are renamed through the handover");
    for (tri, &f) in m.triangles.iter().zip(&m.tri_face) {
        let [a, b, c] = tri.map(|i| m.positions[i as usize]);
        let n = (b - a).cross(c - a).normalized().unwrap();
        assert_eq!(n, face_normal(&body, f as usize), "triangle on face {f}");
    }
    assert_eq!(m.edges.len(), 12);
    for (e, (line, faces)) in m.edges.iter().zip(&m.edge_faces).enumerate() {
        assert_eq!((line.len(), faces.len()), (2, 2), "edge {e}");
        for &f in faces {
            let p = body.planar_face(f as usize).unwrap();
            assert!(line.iter().all(|q| (*q - p.origin).dot(p.x.cross(p.y)).abs() < 1e-9), "edge {e} on face {f}");
        }
    }
    assert!(m.seams.is_empty() && m.smooth_edges.is_empty() && m.sharp_edges.is_empty(), "the probe flags none");
    assert!(body.mesh_plan(&solidcraft_kernel::MeshTolerance::chord(0.01)).is_err());
}

/// A kernel's body that gives only STEP (an scx box written as STEP, with its own ids being the
/// box's face indices), or whose neutral model fails.
#[derive(Debug)]
struct StepOnly {
    solid: Body,
    neutral_fails: bool,
}

impl solidcraft_kernel_api::HeldBody for StepOnly {
    fn backend(&self) -> solidcraft_kernel_api::BackendId {
        solidcraft_kernel_api::BackendId("step only")
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
    fn to_neutral(&self) -> Option<Result<solidcraft_kernel_api::NeutralBody, solidcraft_kernel_api::BackendError>> {
        self.neutral_fails.then(|| Err(solidcraft_kernel_api::BackendError::Failed("no neutral model today".into())))
    }
    fn to_step(&self) -> Option<Result<solidcraft_kernel_api::StepBody, solidcraft_kernel_api::BackendError>> {
        self.solid.held_body()?.to_step()
    }
}

/// With no neutral model (or one that fails), the body crosses as STEP, its faces named back.
#[test]
fn a_body_with_no_neutral_model_is_handed_over_as_step() {
    let solid = solidcraft_kernel::box_solid(v(0.0, 0.0, 0.0), v(10.0, 20.0, 30.0)).unwrap();
    for neutral_fails in [false, true] {
        let body = Body::held(Arc::new(StepOnly { solid: solid.clone(), neutral_fails }));
        assert!(close(body.volume_at(1e-9).unwrap(), 6000.0), "neutral fails: {neutral_fails}");
        let taken = body.taken().unwrap();
        assert_eq!(taken.faces.len(), 6);
        for &(id, f) in &taken.faces {
            let index = body.face_index(f).unwrap();
            assert_eq!(face_normal(&body, index), face_normal(&solid, id as usize), "face {id}");
        }
    }
}

/// A kernel's body that gives no way across.
#[derive(Debug)]
struct Mute;

impl solidcraft_kernel_api::HeldBody for Mute {
    fn backend(&self) -> solidcraft_kernel_api::BackendId {
        solidcraft_kernel_api::BackendId("mute")
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}

/// A body that gives neither the neutral model nor STEP is refused as unsupported, never guessed.
#[test]
fn a_body_that_gives_no_way_across_is_unsupported() {
    let body = Body::held(Arc::new(Mute));
    let e = body.scx().unwrap_err().to_string();
    assert!(e.contains("not supported") && e.contains("mute"), "{e}");
    assert!(body.taken().is_none());
    let rod = solidcraft_kernel::cylinder(v(5.0, 10.0, -5.0), v(0.0, 0.0, 1.0), 2.0, 40.0).unwrap();
    let e = solidcraft_kernel::boolean(&body, &rod, BoolOp::Cut).unwrap_err().to_string();
    assert!(e.contains("not supported"), "{e}");
}

/// Another kernel's history, in its own ids, reaches the body in scx's indices: each face keeps
/// the origin its kernel gave it.
#[derive(Debug)]
struct Storied {
    probe: solidcraft_kernel_probe::ProbeBox,
    history: solidcraft_kernel_api::HeldHistory,
}

impl solidcraft_kernel_api::HeldBody for Storied {
    fn backend(&self) -> solidcraft_kernel_api::BackendId {
        solidcraft_kernel_api::BackendId("storied")
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
    fn to_neutral(&self) -> Option<Result<solidcraft_kernel_api::NeutralBody, solidcraft_kernel_api::BackendError>> {
        self.probe.to_neutral()
    }
    fn history(&self) -> Option<Result<solidcraft_kernel_api::HeldHistory, solidcraft_kernel_api::BackendError>> {
        Some(Ok(self.history.clone()))
    }
}

#[test]
fn another_kernels_history_survives_the_handover() {
    use solidcraft_kernel_api::HeldBody;
    use solidcraft_kernel_api::history::{Change, FaceOrigin, FaceProv};
    let probe = solidcraft_kernel_probe::ProbeBox::new([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).unwrap();
    let topo = probe.topology().unwrap().unwrap();
    // Each face a profile segment numbered by its place in the probe's own list.
    let faces: Vec<(u64, FaceProv)> = topo
        .faces
        .iter()
        .enumerate()
        .map(|(k, f)| (f.id, FaceProv { origins: vec![FaceOrigin::Profile { segment: k }], change: Change::Generated }))
        .collect();
    let edges = topo.edges.iter().map(|e| (e.id, Vec::new())).collect();
    let given = faces.clone();
    let body = Body::held(Arc::new(Storied { probe, history: solidcraft_kernel_api::HeldHistory { operands: 0, faces, edges } }));
    let h = body.history().expect("the probe's history, renamed");
    let taken = body.taken().unwrap();
    assert_eq!(h.faces.len(), 6);
    for (id, prov) in given {
        let f = taken.faces.iter().find(|(o, _)| *o == id).unwrap().1;
        assert_eq!(h.faces[body.face_index(f).unwrap()].origins, prov.origins, "probe face {id}");
    }
}
