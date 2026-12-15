//! The meshes made lately of B-rep records, kept for the next ask of the same record at the same
//! tolerance ([`Body::mesh`]).
//!
//! One feature meshes the body it works on several times at one tolerance: the command finds
//! its picks, the feature resolves its edges, the blend resolves them again and the next feature
//! starts from the result. Each ask planned and evaluated the whole body again, so the time grew
//! with the body however small the change (a fillet on a 60-feature plate meshed it seven
//! times). A mesh is a pure function of what [`Body::mesh`] reads: the record, the tolerance, the
//! body's size (the seam test's tolerance) and the lines its faces were split along on purpose
//! (the display edges it keeps sharp). An entry is found only when all four are the same, the
//! record and the split lines by identity, so the mesh given is the one meshing would make, to
//! the bit.
//!
//! Entries hold the record and the split lines weakly: the cache keeps neither alive, and a
//! dead one is never matched (its allocation stays while the weak reference does, so its address
//! cannot be reused). Few and small: at most [`MOST`] meshes and [`MOST_BYTES`] in all, the
//! oldest going first, and a mesh larger than a quarter of that is not kept.

use solidcraft_geom::prelude::*;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex, PoisonError, Weak};

use scx_brep::Brep;
use solidcraft_geom::Mesh;
use solidcraft_values::Vec3;

use crate::body::{Body, MeshTolerance};
use crate::{KernelError, Result};

/// Meshes kept at most.
const MOST: usize = 8;
/// Bytes of meshes kept at most.
const MOST_BYTES: usize = 96 << 20;

type Splits = Vec<Vec<Vec3>>;

struct Entry {
    record: Weak<Brep>,
    splits: Option<Weak<Splits>>,
    size: u64,
    tolerance: (u64, u64),
    mesh: Arc<Mesh>,
    bytes: usize,
}

impl Entry {
    fn alive(&self) -> bool {
        self.record.strong_count() > 0 && self.splits.as_ref().is_none_or(|s| s.strong_count() > 0)
    }
}

static RECENT: Mutex<VecDeque<Entry>> = Mutex::new(VecDeque::new());

/// What identifies a body's mesh at `t` ([`Body::mesh`]), borrowed from the body.
struct Key<'a> {
    record: &'a Arc<Brep>,
    splits: Option<&'a Arc<Splits>>,
    size: u64,
    tolerance: (u64, u64),
}

impl Key<'_> {
    fn finds(&self, e: &Entry) -> bool {
        e.size == self.size
            && e.tolerance == self.tolerance
            && std::ptr::eq(e.record.as_ptr(), Arc::as_ptr(self.record))
            && match (&e.splits, self.splits) {
                (None, None) => true,
                (Some(a), Some(b)) => std::ptr::eq(a.as_ptr(), Arc::as_ptr(b)),
                _ => false,
            }
    }
}

/// The heap a mesh holds, near enough to bound the cache.
fn bytes(m: &Mesh) -> usize {
    let v = std::mem::size_of::<Vec3>();
    (m.positions.len() + m.normals.len()) * v
        // a triangle's three indices and its face, one face per triangle
        + m.tri_face.len() * 16
        + m.edges.iter().map(|e| e.len() * v + 24).sum::<usize>()
        + m.edge_faces.iter().map(|f| f.len() * 4 + 24).sum::<usize>()
        + m.seams.len()
        + m.smooth_edges.len()
        + m.sharp_edges.len()
}

/// `body`'s mesh at `t`: the one kept for its record, size, split lines and `t` if there is one,
/// else `make`'s, kept. The lock is not held while `make` meshes, so bodies mesh in parallel; two
/// asks of one mesh at once may both make it (the same mesh), and one is kept.
pub(crate) fn mesh(body: &Body, t: &MeshTolerance, make: impl FnOnce() -> Result<Mesh>) -> Result<Mesh> {
    let key = Key { record: body.scx_held()?.shared(), splits: body.splits.as_ref(), size: body.size().to_bits(), tolerance: t.key() };
    let found = RECENT.lock().unwrap_or_else(PoisonError::into_inner).iter().find(|e| key.finds(e)).map(|e| e.mesh.clone());
    if let Some(m) = found {
        return Ok(Mesh::clone(&m));
    }
    let made = make()?;
    let size = bytes(&made);
    if size > MOST_BYTES / 4 {
        return Ok(made);
    }
    let entry = Entry {
        record: Arc::downgrade(key.record),
        splits: key.splits.map(Arc::downgrade),
        size: key.size,
        tolerance: key.tolerance,
        mesh: Arc::new(made.clone()),
        bytes: size,
    };
    let mut recent = RECENT.lock().unwrap_or_else(PoisonError::into_inner);
    recent.retain(|e| e.alive() && !key.finds(e));
    recent.push_back(entry);
    let mut total: usize = recent.iter().map(|e| e.bytes).sum();
    while recent.len() > MOST || total > MOST_BYTES {
        let Some(old) = recent.pop_front() else { break };
        total -= old.bytes;
    }
    Ok(made)
}

/// The work one display plan or export mesh may do (scx's budget units).
const TESS_WORK: u64 = 1 << 32;

fn tess_failed(stage: &str, e: impl std::fmt::Display) -> KernelError {
    KernelError::Failed(format!("{stage}: {e}"))
}

/// `t` as scx's tolerance, and the spec it makes for `body`.
fn spec(body: &Body, brep: &Brep, t: &MeshTolerance) -> Result<scx_tess::TessSpec> {
    let chord = finest_chord(t.chord, brep.resolution());
    scx_tess::MeshTolerance { chord, angle: t.angle }.spec(body.size(), brep.resolution()).map_err(|e| tess_failed("mesh tolerance", e))
}

/// `chord` (mm), raised to just above `resolution`'s zone where it asks for less: two points
/// closer than the zone are one point, so a finer chord bounds nothing more, and scx refuses
/// a chord that is not above the zone. A chord that is not finite or not positive is kept, for
/// scx to refuse.
pub(crate) fn finest_chord(chord: f64, resolution: scx_num::units::Resolution) -> f64 {
    let zone = resolution.zone().mm();
    if chord.is_finite() && chord > 0.0 && chord <= zone { zone * (1.0 + 1e-9) } else { chord }
}

/// `body`'s plan at `t` (`scx_tess::display_plan`), the one [`Body::mesh`] and
/// [`Body::mesh_plan`] give: sampled, under `Proofs::Defer` as the display is (behaviour
/// decision 49: the reference mesh the model reads is sampled; a proved plan is made only for
/// a certified export, [`proved_plan`]). A face or edge it leaves out is a hole; each is logged
/// as a warning ([`display_notes`]), and each face is kept with the body for the UI to show
/// ([`note_display_holes`]).
pub(crate) fn display_plan(body: &Body, t: &MeshTolerance) -> Result<scx_tess::TessPlan> {
    display_plan_with(body, t, scx_num::cert::Proofs::Defer).map(|(plan, _)| plan)
}

/// `body`'s display plan at `t` under `Proofs::Prove`: every chord bound proved. Only for a
/// certified export ([`Body::proved_mesh`], behaviour decisions 42 and 49).
pub(crate) fn proved_plan(body: &Body, t: &MeshTolerance) -> Result<scx_tess::TessPlan> {
    display_plan_with(body, t, scx_num::cert::Proofs::Prove).map(|(plan, _)| plan)
}

/// [`display_plan`] under `proofs`, with how many faces' chord proofs it deferred: none under
/// `Proofs::Prove`. Under `Proofs::Defer` (PF2835) the NURBS and procedural faces are held by the
/// sag measured at sample points: such a plan is only drawn ([`crate::SampledDisplay`]).
pub(crate) fn display_plan_with(body: &Body, t: &MeshTolerance, proofs: scx_num::cert::Proofs) -> Result<(scx_tess::TessPlan, usize)> {
    let brep = body.scx()?;
    let spec = spec(body, brep, t)?;
    let sampled = !matches!(proofs, scx_num::cert::Proofs::Prove);
    // A sampled plan that failed at this tolerance is not asked for again: the same call fails
    // the same way (behaviour decision 49).
    if sampled && let Some(why) = sampled_failure(body, t) {
        return Err(tess_failed("display plan", why));
    }
    let stop = crate::scx::call_stop();
    let mut budget = scx_num::budget::Budget::new(TESS_WORK);
    let made = if sampled && failing_sampled_for_test() {
        Err(scx_tess::TessError::Exhausted { limit: 0 })
    } else {
        scx_tess::display_plan(brep, &spec, proofs, &mut budget, &stop)
    };
    let (plan, stats) = match made {
        Ok(made) => made,
        Err(e) => {
            if sampled && !matches!(e, scx_tess::TessError::Cancelled) {
                note_sampled_failure(body, t, &e.to_string());
            }
            return Err(tess_failed("display plan", e));
        }
    };
    let plan = refused_for_test(plan);
    for f in &stats.lenient {
        log::warn!("display plan: face {:?} filled leniently: {}", f.face, f.reason);
    }
    // A plan that is not whole names each face it could not mesh; the notes below say which.
    if !plan.is_whole() {
        log::warn!("display plan: {} face(s) not meshed", plan.unmeshed.len());
    }
    for note in display_notes(body, &plan, &plan.unmeshed, &stats.unsampled_edges) {
        log::warn!("display mesh: {note}");
    }
    note_display_holes(body, &plan, proofs);
    Ok((plan, stats.deferred_sag.len()))
}

/// The faces a body's display plans left out (scx PF2907: a plan can be returned with faces in
/// `unmeshed`), a line each ([`display_notes`]), so the UI can say the body is drawn with holes
/// ([`crate::Body::display_holes`]). The sampled plans' and the proved plans' are kept apart: the
/// display is the sampled plan (behaviour decision 42), and a body is drawn from a proved plan
/// only where it has no sampled one, so the sampled plans' holes, once one is made, are the ones
/// drawn.
#[derive(Debug, Default)]
pub(crate) struct DisplayHoles {
    /// Each face a sampled (`Proofs::Defer`) plan left out, in the order found; `None` until one
    /// is made.
    sampled: Option<Vec<String>>,
    /// Each face a proved plan left out, in the order found; `None` until one is made.
    proved: Option<Vec<String>>,
    /// How many plans of the body were made proved (display plans under `Proofs::Prove` and
    /// export meshes) and sampled: what the tests of decision 42 count.
    made: (usize, usize),
    /// The sampled plans that failed (not stopped), by tolerance ([`MeshTolerance::key`]), with
    /// scx's reason: not asked for again (behaviour decision 49).
    failed: Vec<((u64, u64), String)>,
}

impl DisplayHoles {
    /// The holes of what is drawn: the sampled plans' once one is made, else the proved ones'.
    pub(crate) fn drawn(&self) -> Vec<String> {
        self.sampled.as_ref().or(self.proved.as_ref()).cloned().unwrap_or_default()
    }

    /// How many plans were made, (proved, sampled).
    pub(crate) fn made(&self) -> (usize, usize) {
        self.made
    }
}

/// Why `body`'s sampled plan at `t` failed, if it did ([`DisplayHoles::failed`]).
fn sampled_failure(body: &Body, t: &MeshTolerance) -> Option<String> {
    let held = body.scx_held().ok()?;
    let kept = held.display_holes.lock().ok()?;
    kept.failed.iter().find(|(k, _)| *k == t.key()).map(|(_, why)| why.clone())
}

/// Keeps with `body` that its sampled plan at `t` failed for `why` (not asked for again), and a
/// hole for each of its faces, none of which is drawn: the body's row names them as it names a
/// face a plan leaves out (decisions 30, 42 and 49).
fn note_sampled_failure(body: &Body, t: &MeshTolerance, why: &str) {
    log::warn!("display plan: the sampled plan failed, so the body is not drawn: {why}");
    let Ok(held) = body.scx_held() else { return };
    let Ok(mut kept) = held.display_holes.lock() else { return };
    let kept = &mut *kept;
    if !kept.failed.iter().any(|(k, _)| *k == t.key()) {
        kept.failed.push((t.key(), why.to_string()));
    }
    let count = body.ids().map_or(0, |ids| ids.faces.len());
    let list = kept.sampled.get_or_insert_with(Vec::new);
    for i in 0..count {
        let hole = format!("face {i}: no triangles (the sampled display plan failed: {why})");
        if !list.iter().any(|h| h.starts_with(&format!("face {i}: "))) {
            list.push(hole);
        }
    }
}

thread_local! {
    /// Set by [`with_sampled_display_failing_for_test`].
    static FAIL_SAMPLED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

fn failing_sampled_for_test() -> bool {
    FAIL_SAMPLED.with(std::cell::Cell::get)
}

/// Runs `f` on the current thread with every sampled display plan made in it failing as scx fails
/// one (its work budget spent), before scx is asked. For tests of what a failed sampled display does.
#[doc(hidden)]
pub fn with_sampled_display_failing_for_test<R>(f: impl FnOnce() -> R) -> R {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            FAIL_SAMPLED.with(|slot| slot.set(self.0));
        }
    }
    let _restore = Restore(FAIL_SAMPLED.with(|slot| slot.replace(true)));
    f()
}

/// Counts a plan of `body` made `proved` or not ([`DisplayHoles::made`]).
fn count_plan(body: &Body, proved: bool) {
    let Ok(held) = body.scx_held() else { return };
    let Ok(mut kept) = held.display_holes.lock() else { return };
    if proved {
        kept.made.0 += 1;
    } else {
        kept.made.1 += 1;
    }
}

/// Keeps with `body` a line for each face `plan`, a display plan of it made under `proofs`, has
/// no triangles for ([`DisplayHoles`]), and counts the plan. A face noted once stays noted (a
/// plan at another tolerance may mesh it, but the one drawn may be either).
pub(crate) fn note_display_holes(body: &Body, plan: &scx_tess::TessPlan, proofs: scx_num::cert::Proofs) {
    let holes = display_notes(body, plan, &plan.unmeshed, &[]);
    let proved = matches!(proofs, scx_num::cert::Proofs::Prove);
    count_plan(body, proved);
    let Ok(held) = body.scx_held() else { return };
    let Ok(mut kept) = held.display_holes.lock() else { return };
    let kept = &mut *kept;
    let list = if proved { kept.proved.get_or_insert_with(Vec::new) } else { kept.sampled.get_or_insert_with(Vec::new) };
    for hole in holes {
        if !list.contains(&hole) {
            list.push(hole);
        }
    }
}

thread_local! {
    /// Set by [`with_last_display_face_refused_for_test`].
    static REFUSE_LAST_FACE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Runs `f` on the current thread with every display plan made in it returned as scx returns a
/// plan with a face it could not mesh (scx PF2907): the plan's last meshed face moved from its
/// faces to its unmeshed ones, with no triangles. For tests of what a holed display does.
#[doc(hidden)]
pub fn with_last_display_face_refused_for_test<R>(f: impl FnOnce() -> R) -> R {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            REFUSE_LAST_FACE.with(|slot| slot.set(self.0));
        }
    }
    let _restore = Restore(REFUSE_LAST_FACE.with(|slot| slot.replace(true)));
    f()
}

/// `plan` with its last meshed face refused, under [`with_last_display_face_refused_for_test`].
/// The last face's triangles are the plan mesh's last, so the faces before it still index
/// their own normals.
fn refused_for_test(mut plan: scx_tess::TessPlan) -> scx_tess::TessPlan {
    if REFUSE_LAST_FACE.with(std::cell::Cell::get)
        && let Some(last) = plan.faces.pop()
    {
        let reason = scx_tess::TessError::Defect(scx_tess::TessDefect::Triangulation { face: last.face });
        plan.unmeshed.push(scx_tess::RefusedFace { face: last.face, reason });
        plan.unmeshed.sort_unstable_by_key(|r| r.face);
    }
    plan
}

/// A line for each hole in `plan`, a plan of `body`: each live face with no triangles and each
/// edge not sampled, by the body's indices, with scx's cause where `unmeshed` or `unsampled`
/// gives one. Empty for a whole plan. The display still shows what meshed; these say what is
/// missing. (When scx's plan carries its own `unmeshed`, the two lists come from it.)
pub(crate) fn display_notes(
    body: &Body,
    plan: &scx_tess::TessPlan,
    unmeshed: &[scx_tess::RefusedFace],
    unsampled: &[scx_tess::RefusedEdge],
) -> Vec<String> {
    let Ok(brep) = body.scx() else { return Vec::new() };
    holes(body, &plan.faces_with_triangles(brep.face_slots()), unmeshed, unsampled)
}

/// The holes of a mesh of `body` whose faces with triangles are `has` (by face slot): a line
/// for each live face with none, with its cause from `unmeshed` where named, and for each edge
/// in `unsampled`.
fn holes(body: &Body, has: &[bool], unmeshed: &[scx_tess::RefusedFace], unsampled: &[scx_tess::RefusedEdge]) -> Vec<String> {
    let Some(ids) = body.ids() else { return Vec::new() };
    let mut out = Vec::new();
    for (i, &f) in ids.faces.iter().enumerate() {
        if has.get(f.index()).copied().unwrap_or(false) {
            continue;
        }
        match unmeshed.iter().find(|u| scx_tess::face_id(u.face) == f) {
            Some(u) => out.push(format!("face {i}: no triangles ({})", u.reason)),
            None => out.push(format!("face {i}: no triangles")),
        }
    }
    for e in unsampled {
        let edge = ids.edge_index(scx_tess::edge_id(e.edge)).map_or_else(|| format!("{:?}", e.edge), |i| i.to_string());
        out.push(format!("edge {edge}: not sampled ({})", e.reason));
    }
    out
}

/// The display mesh of `plan`, a plan of `body` ([`display_plan`]): its nodes as vertices, shared
/// within a face and not across faces (creases keep each face's normal), each triangle's face
/// and each edge's polyline and faces by their indices in the body's id order. Not flagged
/// (seams, smooth joins): the body does that.
pub(crate) fn mesh_of_plan(body: &Body, plan: &scx_tess::TessPlan) -> Result<Mesh> {
    let nodes = plan.node_mesh().map_err(|e| tess_failed("display mesh", e))?;
    let per_vertex: Vec<_> = nodes.normals.clone();
    convert(body, &nodes.positions, &per_vertex, &nodes.triangles, &nodes.face_of, plan.mesh())
}

/// `body`'s display mesh at `t` with `guides` held as triangle sides
/// (`scx_tess::mesh_with_guides`), in SolidCraft's mesh and points.
pub(crate) fn mesh_with_guides(body: &Body, t: &MeshTolerance, guides: &[scx_tess::DisplayGuide]) -> Result<crate::GuidedMesh> {
    let brep = body.scx()?;
    let spec = spec(body, brep, t)?;
    let stop = crate::scx::call_stop();
    let mut budget = scx_num::budget::Budget::new(TESS_WORK);
    let guided = scx_tess::mesh_with_guides(brep, &spec, guides, &mut budget, &stop).map_err(|e| tess_failed("guided mesh", e))?;
    let v = |p: &scx_num::vector3d::Point3| Vec3::new(p.x, p.y, p.z);
    Ok(crate::GuidedMesh { mesh: of_scx_mesh(body, &guided.mesh)?, guides: guided.guides.iter().map(|g| g.iter().map(v).collect()).collect() })
}

/// `body` meshed at `t` for export, no side longer than `size` and shaped to the smallest
/// angle `min_angle_degrees` where given: watertight (faces share their edges' points), strict: a
/// face with no triangles or an edge not sampled is an error naming each.
pub(crate) fn export_mesh(body: &Body, t: &MeshTolerance, size: Option<f64>, min_angle_degrees: Option<f64>) -> Result<(Mesh, scx_tess::PlanStats)> {
    let brep = body.scx()?;
    let mut spec = spec(body, brep, t)?;
    if let Some(size) = size {
        spec = spec.with_edge_length(scx_num::units::Length::from_mm(size)).map_err(|e| tess_failed("mesh size", e))?;
    }
    if let Some(degrees) = min_angle_degrees {
        spec = spec.with_min_angle(degrees.to_radians()).map_err(|e| tess_failed("mesh smallest angle", e))?;
    }
    let stop = crate::scx::call_stop();
    let mut budget = scx_num::budget::Budget::new(TESS_WORK);
    // Proved only for a certified export (behaviour decision 42): with "Certify geometry" off
    // (this thread's rigor, [`crate::rigor`]) the mesh is the plan under `Proofs::Sample`, its
    // NURBS and procedural faces held to the chord by the sag measured, as the design was built.
    if crate::rigor::rigor() == crate::rigor::Rigor::Fast {
        let (plan, stats) =
            scx_tess::display_plan(brep, &spec, scx_num::cert::Proofs::Sample, &mut budget, &stop).map_err(|e| tess_failed("mesh", e))?;
        count_plan(body, false);
        // Strict: a mesh with a hole is never exported.
        let missing = holes(body, &plan.faces_with_triangles(brep.face_slots()), &plan.unmeshed, &stats.unsampled_edges);
        if !missing.is_empty() {
            return Err(KernelError::Failed(format!("mesh: {}", missing.join("; "))));
        }
        return Ok((mesh_of_plan(body, &plan)?, stats));
    }
    let (m, stats) = scx_tess::plan(brep, &spec, &mut budget, &stop).map_err(|e| tess_failed("mesh", e))?;
    count_plan(body, true);
    // Strict: a mesh with a hole is never exported.
    let missing = holes(body, &m.faces_with_triangles(brep.face_slots()), &stats.unmeshed, &stats.unsampled_edges);
    if !missing.is_empty() {
        return Err(KernelError::Failed(format!("mesh: {}", missing.join("; "))));
    }
    Ok((of_scx_mesh(body, &m)?, stats))
}

/// SolidCraft's mesh of scx's mesh of `body`, each triangle's face by its index in the body. A
/// point is shared within a face, not across faces: each face has its own normal at a corner it
/// shares (scx's corner normal), so a crease stays sharp. Each point keeps its index for the first
/// face that uses it, and its copies for other faces come after all of scx's points, so a weld
/// by position (STL, 3MF) gives the same vertices in the same order.
pub(crate) fn of_scx_mesh(body: &Body, m: &scx_tess::Mesh) -> Result<Mesh> {
    let mut positions = m.positions.clone();
    let mut normals = vec![scx_num::vector3d::Vec3::ZERO; m.positions.len()];
    let mut owner: Vec<Option<scx_tess::FaceIndex>> = vec![None; m.positions.len()];
    let mut copies: std::collections::HashMap<(scx_tess::FaceIndex, u32), u32> = std::collections::HashMap::new();
    let mut triangles = Vec::with_capacity(m.triangles.len());
    let lost = || KernelError::Internal("mesh: a triangle past its points".into());
    for ((tri, ns), &f) in m.triangles.iter().zip(&m.normals).zip(&m.face_of) {
        let mut out = *tri;
        for (slot, (&i, &n)) in out.iter_mut().zip(tri.iter().zip(ns)) {
            let (Some(first), Some(&p)) = (owner.get_mut(i as usize), m.positions.get(i as usize)) else { return Err(lost()) };
            match *first {
                None => {
                    *first = Some(f);
                    if let Some(k) = normals.get_mut(i as usize) {
                        *k = n;
                    }
                }
                Some(g) if g == f => {}
                Some(_) => {
                    *slot = match copies.get(&(f, i)) {
                        Some(&c) => c,
                        None => {
                            let c = u32::try_from(positions.len()).map_err(|_| lost())?;
                            positions.push(p);
                            normals.push(n);
                            copies.insert((f, i), c);
                            c
                        }
                    };
                }
            }
        }
        triangles.push(out);
    }
    convert(body, &positions, &normals, &triangles, &m.face_of, m)
}

/// SolidCraft's mesh of scx's points, normals (one per point), triangles and faces, with the
/// edge polylines of `lines`.
fn convert(
    body: &Body,
    positions: &[scx_num::vector3d::Point3],
    normals: &[scx_num::vector3d::Vec3],
    triangles: &[[u32; 3]],
    face_of: &[scx_tess::FaceIndex],
    lines: &scx_tess::Mesh,
) -> Result<Mesh> {
    let held = body.scx_held()?;
    let (brep, ids) = (held.brep(), held.ids());
    let v = |p: scx_num::vector3d::Point3| Vec3::new(p.x, p.y, p.z);
    let lost = || KernelError::Internal("display mesh: a triangle past its points".into());
    let mut out = Mesh { positions: positions.iter().map(|&p| v(p)).collect(), ..Mesh::default() };
    // Each face's normals turned to agree with its triangles' winding (counter-clockwise from
    // outside), whichever way its surface faces.
    let mut agree: std::collections::HashMap<scx_brep::FaceId, f64> = std::collections::HashMap::new();
    for (tri, &f) in triangles.iter().zip(face_of) {
        let f = scx_tess::face_id(f);
        let p = |k: usize| tri.get(k).and_then(|&i| positions.get(i as usize)).copied();
        let (Some(a), Some(b), Some(c)) = (p(0), p(1), p(2)) else { return Err(lost()) };
        let w = (b - a).cross(c - a);
        let along: f64 = tri.iter().filter_map(|&i| normals.get(i as usize)).map(|n| n.dot(w)).sum();
        *agree.entry(f).or_insert(0.0) += along;
    }
    let mut flip = vec![false; positions.len()];
    for (tri, &f) in triangles.iter().zip(face_of) {
        let f = &scx_tess::face_id(f);
        let index = ids.face_index(*f).ok_or_else(|| KernelError::Internal("display mesh: a face the body does not have".into()))?;
        let index = u32::try_from(index).map_err(|_| lost())?;
        let turned = agree.get(f).copied().unwrap_or(0.0) < 0.0;
        for &i in tri {
            if let Some(slot) = flip.get_mut(i as usize) {
                *slot = turned;
            }
        }
        out.push_triangle(*tri, index);
    }
    out.normals = normals
        .iter()
        .zip(&flip)
        .map(|(n, &turned)| {
            let n = if turned { *n * -1.0 } else { *n };
            let len = n.length();
            if len.is_finite() && len > 0.0 { Vec3::new(n.x / len, n.y / len, n.z / len) } else { Vec3::ZERO }
        })
        .collect();
    // A normal scx could not give (a pole) is its triangle's.
    for tri in &out.triangles {
        let p = |k: usize| tri.get(k).and_then(|&i| out.positions.get(i as usize)).copied().unwrap_or_default();
        let n = (p(1) - p(0)).cross(p(2) - p(0));
        let Some(n) = n.normalized() else { continue };
        for &i in tri {
            if let Some(slot) = out.normals.get_mut(i as usize)
                && *slot == Vec3::ZERO
            {
                *slot = n;
            }
        }
    }
    // Edges by index in the body's edge order.
    let by_edge: std::collections::HashMap<scx_brep::EdgeId, &scx_tess::EdgePolyline> =
        lines.edges.iter().map(|l| (scx_tess::edge_id(l.edge), l)).collect();
    for &e in &ids.edges {
        let points = match by_edge.get(&e) {
            Some(line) => line.points.iter().map(|&i| lines.positions.get(i as usize).map(|&p| v(p))).collect::<Option<Vec<_>>>().ok_or_else(lost)?,
            None => Vec::new(),
        };
        let edge = brep.edge(e).ok_or_else(|| KernelError::Internal("display mesh: an edge the body does not have".into()))?;
        let mut faces: Vec<u32> = edge.fins().filter_map(|fin| ids.face_index(fin.face)).filter_map(|i| u32::try_from(i).ok()).collect();
        let fins = faces.len();
        faces.sort_unstable();
        faces.dedup();
        out.seams.push(fins == 2 && faces.len() == 1);
        out.edges.push(points);
        out.edge_faces.push(faces);
    }
    Ok(out)
}

/// The value of a raw id in [`Body::plan_face_numbers`] and [`Body::plan_edge_numbers`] that
/// names no live face or edge.
pub const NO_NUMBER: u32 = u32::MAX;

/// For each raw id (`id.index()`), the position of `ids` holding it, [`NO_NUMBER`] where none.
fn numbers<I: Copy>(ids: &[I], index: impl Fn(I) -> usize) -> Vec<u32> {
    let mut out = vec![NO_NUMBER; ids.iter().map(|&i| index(i) + 1).max().unwrap_or(0)];
    for (n, &id) in ids.iter().enumerate() {
        if let (Some(slot), Ok(n)) = (out.get_mut(index(id)), u32::try_from(n)) {
            *slot = n;
        }
    }
    out
}

impl Body {
    /// The plan's name ([`scx_tess::FaceIndex`]) of this body's face `index`.
    pub fn plan_face_index(&self, index: usize) -> Result<scx_tess::FaceIndex> {
        Ok(scx_tess::face_index(self.face_id(index)?))
    }

    /// The plan's name ([`scx_tess::EdgeIndex`]) of this body's edge `index`.
    pub fn plan_edge_index(&self, index: usize) -> Result<scx_tess::EdgeIndex> {
        Ok(scx_tess::edge_index(self.edge_id(index)?))
    }

    /// This body's index of the face a plan or mesh names `f`; `None` when no live face has it.
    pub fn face_of_plan(&self, f: scx_tess::FaceIndex) -> Option<usize> {
        self.face_index(scx_tess::face_id(f))
    }

    /// The body's face index of each scx face id a display plan names (`FacePlan::face`,
    /// `TessPlan::edge_faces`), indexed by the id's raw number: scx's ids can have gaps, so a raw
    /// id is not a face index. [`NO_NUMBER`] for a raw id with no live face; empty for a mesh body.
    pub fn plan_face_numbers(&self) -> Vec<u32> {
        self.ids().map_or_else(Vec::new, |ids| numbers(&ids.faces, |f| f.index()))
    }

    /// As [`Body::plan_face_numbers`], for edges: `TessPlan::edges` and `TessPlan::edge_faces`
    /// are slotted by raw edge id.
    pub fn plan_edge_numbers(&self) -> Vec<u32> {
        self.ids().map_or_else(Vec::new, |ids| numbers(&ids.edges, |e| e.index()))
    }
}

/// `body`'s display mesh from its own kernel's triangles ([`HeldBody::tessellate`]) when another
/// kernel (not scx) holds it, so it is drawn and picked without being handed to scx. `None` when
/// scx holds it, it is a mesh body, or its kernel gives no triangles: it is then meshed by scx.
///
/// Faces and edges come in the body's indices. A kernel that gives no topology numbers them so
/// already; one that does names them by its ids, renamed through the handover's maps (scx's
/// order is the body's), which then takes the body over to get them. The seam, smooth and sharp
/// flags are the kernel's, none where it gives none.
///
/// [`HeldBody::tessellate`]: solidcraft_kernel_api::HeldBody::tessellate
pub(crate) fn held_mesh(body: &Body, t: &MeshTolerance) -> Option<Result<Mesh>> {
    let (held, given) = held_triangles(body, t)?;
    Some(given.and_then(|m| of_held_mesh(body, held, m)))
}

/// The triangles another kernel (not scx) gives of `body` at `t`, as it gives them; `None` as
/// [`held_mesh`] gives none.
pub(crate) fn held_triangles<'a>(body: &'a Body, t: &MeshTolerance) -> Option<(&'a dyn solidcraft_kernel_api::HeldBody, Result<solidcraft_kernel_api::HeldMesh>)> {
    let held = body.held_body()?;
    if held.as_any().downcast_ref::<crate::scx::ScxBody>().is_some() {
        return None;
    }
    Some((held, held.tessellate(t.chord, t.angle)?.map_err(KernelError::from)))
}

fn of_held_mesh(body: &Body, held: &dyn solidcraft_kernel_api::HeldBody, m: solidcraft_kernel_api::HeldMesh) -> Result<Mesh> {
    let bad = |what: String| KernelError::Invalid(format!("{} kernel's mesh: {what}", held.backend().0));
    let n = m.positions.len();
    if m.normals.len() != n || m.tri_face.len() != m.triangles.len() || m.edge_faces.len() != m.edges.len() {
        return Err(bad("its normals, faces or edge faces do not match its points, triangles or edges".into()));
    }
    if m.triangles.iter().flatten().any(|&i| i as usize >= n) {
        return Err(bad("a triangle past its points".into()));
    }
    for (what, flags) in [("seam", &m.seams), ("smooth", &m.smooth), ("sharp", &m.sharp)] {
        if !flags.is_empty() && flags.len() != m.edges.len() {
            return Err(bad(format!("{} {what} flags for {} edges", flags.len(), m.edges.len())));
        }
    }
    let ids = !m.edge_ids.is_empty() || held.topology().is_some();
    // Each face and edge of the mesh as the body's index, and where each edge goes.
    let (face_index, edge_slot, edge_count): (std::collections::HashMap<u64, u32>, Vec<usize>, usize) = if ids {
        if m.edge_ids.len() != m.edges.len() {
            return Err(bad(format!("{} edge ids for {} edges", m.edge_ids.len(), m.edges.len())));
        }
        let taken = body.handed_over(held)?;
        let scx = taken.body.ids();
        let one = |what: &str, id: u64, found: Vec<usize>| match found.as_slice() {
            [i] => u32::try_from(*i).map_err(|_| bad(format!("{what} {id}: too many"))),
            _ => Err(bad(format!("{what} {id} became {} faces or edges in scx's form", found.len()))),
        };
        let mut faces = std::collections::HashMap::new();
        for &f in m.tri_face.iter().chain(m.edge_faces.iter().flatten()) {
            if faces.contains_key(&f) {
                continue;
            }
            let found = taken.faces.iter().filter(|(k, _)| *k == f).filter_map(|(_, s)| scx.face_index(*s)).collect();
            faces.insert(f, one("face", f, found)?);
        }
        let mut slots = Vec::with_capacity(m.edges.len());
        for &e in &m.edge_ids {
            let found = taken.edges.iter().filter(|(k, _)| *k == e).filter_map(|(_, s)| scx.edge_index(*s)).collect();
            slots.push(one("edge", e, found)? as usize);
        }
        (faces, slots, scx.edges.len())
    } else {
        let (faces, edges) = held.counts().map_or((None, None), |(f, e)| (Some(f), Some(e)));
        if let Some(e) = edges
            && e != m.edges.len()
        {
            return Err(bad(format!("{} edges where the body has {e}", m.edges.len())));
        }
        let mut index = std::collections::HashMap::new();
        for &f in m.tri_face.iter().chain(m.edge_faces.iter().flatten()) {
            let i = u32::try_from(f).ok().filter(|&i| i != NO_NUMBER && faces.is_none_or(|n| (i as usize) < n));
            index.insert(f, i.ok_or_else(|| bad(format!("face {f}, where the body has {}", faces.map_or("fewer".into(), |n| n.to_string()))))?);
        }
        (index, (0..m.edges.len()).collect(), m.edges.len())
    };
    let v = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
    let mut out = Mesh { positions: m.positions.iter().copied().map(v).collect(), normals: m.normals.iter().copied().map(v).collect(), ..Mesh::default() };
    for (tri, f) in m.triangles.iter().zip(&m.tri_face) {
        out.push_triangle(*tri, face_index.get(f).copied().ok_or_else(|| bad(format!("face {f}")))?);
    }
    // Edges in the body's order; one the kernel did not draw has no points and no faces.
    out.edges = vec![Vec::new(); edge_count];
    out.edge_faces = vec![Vec::new(); edge_count];
    let flags = |given: &[bool]| if given.is_empty() { Vec::new() } else { vec![false; edge_count] };
    let (mut seams, mut smooth, mut sharp) = (flags(&m.seams), flags(&m.smooth), flags(&m.sharp));
    for (k, &slot) in edge_slot.iter().enumerate() {
        let (Some(points), Some(faces)) = (out.edges.get_mut(slot), m.edge_faces.get(k)) else { return Err(bad(format!("edge {k}"))) };
        if !points.is_empty() {
            return Err(bad(format!("two polylines for edge {slot}")));
        }
        *points = m.edges[k].iter().copied().map(v).collect();
        let mut faces: Vec<u32> = faces.iter().filter_map(|f| face_index.get(f).copied()).collect();
        faces.sort_unstable();
        faces.dedup();
        out.edge_faces[slot] = faces;
        for (to, from) in [(&mut seams, &m.seams), (&mut smooth, &m.smooth), (&mut sharp, &m.sharp)] {
            if let (Some(to), Some(&from)) = (to.get_mut(slot), from.get(k)) {
                *to = from;
            }
        }
    }
    (out.seams, out.smooth_edges, out.sharp_edges) = (seams, smooth, sharp);
    Ok(out)
}
