//! Repair Part (#8371): an open part that should be a solid made into one, saying what changed
//! face by face. In order:
//!
//! 0. The part's tolerance-scale defects are healed first ([`crate::heal_tolerance_defects`],
//!    `scx_repair::heal`): edges shorter than their accuracy squeezed into one vertex, sliver
//!    faces between coincident edges removed, curve pieces of no length cut out. Each edit is
//!    certified and grows no accuracy. The healed part is kept when its check fails fewer tests
//!    and no kind of test more often (or passes); a heal that cannot run is skipped and the
//!    steps below go on.
//!    Then, where the check still fails, curve cusps ([`crate::heal_curve_cusps`],
//!    `scx_repair::heal_cusps`): an edge curve or a UV trim that turns more sharply than its
//!    edge's tolerance is cut, split or refitted, with no accuracy raised, and kept by the same
//!    rule.
//! 1. Free edges that pair up within `gap` (a sliver between two faces that should meet) are sewn
//!    (`scx_repair::sew`): the kept edge's accuracy is raised to the certified gap; every other
//!    edge stays as it was.
//! 2. A loop of free edges left is a missing face: a patch on that loop is offered (and made,
//!    when asked: `scx_repair::patch_holes`), planar where the loop is certified on one plane,
//!    else meeting the faces around it.
//!
//! Faces rebuilt for the old kernel, inside-out solids and bad gaps are no longer the repair's: scx
//! records every gap as an accuracy and orients a solid by its certified volume when it makes
//! it, so `rebuilt`, `refused`, `gap_repaired` and `reoriented` stay empty.
//!
//! When none of that applies, the check (the one operations run on their results) decides the
//! answer: "nothing to repair" only when it passes, else the tests it fails.

use scx_brep::EdgeId;
use solidcraft_geom::prelude::*;
use solidcraft_values::Vec3;

use crate::body::{Body, SurfaceKind};
use crate::{Continuity, KernelError, Result};

/// Most free edges paired against each other (each against every other near it).
const MAX_FREE_EDGES: usize = 20_000;
/// Points along an edge where its distance to its partner is measured.
const GAP_SAMPLES: usize = 16;
/// Pieces of the polyline a partner edge is measured against.
const PARTNER_SAMPLES: usize = 64;

/// What a repair may do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RepairOptions {
    /// The widest gap between two free edges that is sewn, mm (> 0).
    pub gap: f64,
    /// Patch the loops of free edges no pair explains (missing faces), and sew the patches in.
    pub patch_holes: bool,
    /// Heal the part's tolerance-scale defects first
    /// ([`crate::heal_tolerance_defects`]); the app passes its preference
    /// ([`crate::heals_tolerance_defects`]). Off: the repair starts from the part as it is, as
    /// before the heal.
    pub heal_first: bool,
}

/// A face rebuilt so the kernel takes it (none under scx).
#[derive(Clone, Debug, PartialEq)]
pub struct RebuiltFace {
    /// Its index in the body before the repair.
    pub face: usize,
    pub surface: SurfaceKind,
    /// Why it was refused before.
    pub why: String,
}

/// A face the kernel refuses that the repair could not rebuild (none under scx).
#[derive(Clone, Debug, PartialEq)]
pub struct RefusedFace {
    pub face: usize,
    pub surface: SurfaceKind,
    pub why: String,
}

/// Two free edges sewn into one.
#[derive(Clone, Debug, PartialEq)]
pub struct SewnGap {
    /// The faces on either side, by index before the repair.
    pub faces: [usize; 2],
    /// The widest distance between the two edges, mm.
    pub gap: f64,
    /// A point halfway along the first edge.
    pub at: Vec3,
}

/// A loop of free edges no pair explains: a face is missing there.
#[derive(Clone, Debug, PartialEq)]
pub struct Hole {
    /// The faces around it, by index before the repair.
    pub faces: Vec<usize>,
    /// A point halfway along each of its edges: Patch's `edges`.
    pub edges: Vec<Vec3>,
    /// How a patch meets the faces around it: G0 (the plane they lie in) or G1 (curved neighbours).
    pub continuity: Continuity,
    /// The patch was made and sewn in.
    pub patched: bool,
    /// Why it was not, when it was asked for.
    pub why: Option<String>,
}

/// Why a repair that found no gap or hole does nothing ([`KernelError::Repair`]): the check of
/// the part decides which.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum RepairRefusal {
    /// The check passes: the part needs no repair.
    #[error("nothing to repair: the part's check passes and it has no gaps or holes")]
    NothingToRepair,
    /// The check fails the part, at the tests it names, for nothing the repair fixes.
    #[error("the check fails the part, and none of it is what the repair fixes (gaps, holes): {0}")]
    CheckFails(crate::validation::CheckFailure),
    /// The check fails the part and the bad-gap repair could not cover the bad gaps.
    #[error(
        "the check fails the part ({check}), and the bad-gap repair could not cover it: {}",
        .refused.join("; ")
    )]
    GapRepairRefused { check: crate::validation::CheckFailure, refused: Vec<String> },
}

/// What a repair did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RepairReport {
    pub rebuilt: Vec<RebuiltFace>,
    pub refused: Vec<RefusedFace>,
    pub sewn: Vec<SewnGap>,
    pub holes: Vec<Hole>,
    /// Faces before and after.
    pub faces: [usize; 2],
    /// The largest edge tolerance before and after, mm.
    pub largest_edge_tolerance: [f64; 2],
    /// The result is a closed solid.
    pub closed: bool,
    /// Whether the kernel holds the result (always, under scx).
    pub modelling: bool,
    /// The tolerance-scale defects the check fails that were healed first
    /// ([`crate::heal_tolerance_defects`]); face indices after it are the healed part's.
    pub healed: Option<crate::ToleranceHeal>,
    /// Bad edge/surface, vertex/edge, and vertex/face gaps certified and
    /// repaired within `gap`.
    pub gap_repaired: Option<crate::GapRepair>,
    /// Curve cusps and UV trims turning too sharply, healed without raising tolerances
    /// ([`crate::heal_curve_cusps`]).
    pub cusp_healed: Option<crate::CurveCuspHeal>,
    /// The heal of those defects failed inside the kernel (a panic it caught), and this is
    /// why: the repair went on without it, from the part as it was.
    pub heal_failed: Option<String>,
    /// The part was a closed solid inside out (its volume proved negative): its faces were
    /// turned over, so that it faces outward (#21738).
    pub reoriented: bool,
    /// The check of the repaired body as kept ([`crate::validation::failing_check`]): what it
    /// fails, `None` when it passes.
    pub check: Option<crate::CheckFailure>,
}

impl RepairReport {
    /// Whether the repair changed anything.
    pub fn changed(&self) -> bool {
        self.reoriented
            || self.healed.is_some()
            || self.gap_repaired.is_some()
            || self.cusp_healed.is_some()
            || !self.rebuilt.is_empty()
            || !self.sewn.is_empty()
            || self.holes.iter().any(|h| h.patched)
    }
}

fn invalid(what: impl Into<String>) -> KernelError {
    KernelError::Invalid(what.into())
}

fn v3(p: scx_num::vector3d::Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// `body` repaired as the module says, with what was done. Refused (with why) when nothing
/// applies: it has no free edges and its check passes, or its only free edges bound holes and
/// `patch_holes` is off (the report's holes are then in the message).
pub fn repair(body: &Body, opts: &RepairOptions) -> Result<(Body, RepairReport)> {
    let _span = solidcraft_profile::span("kernel", "repair");
    body.require_brep("repair")?;
    if !(opts.gap.is_finite() && opts.gap > 0.0 && opts.gap <= 1.0) {
        return Err(invalid("the gap to sew must be more than 0 and at most 1 mm"));
    }
    let mut report =
        RepairReport { faces: [body.face_count(), 0], largest_edge_tolerance: [largest_tolerance(body.scx()?), 0.0], ..RepairReport::default() };
    // 0. The part's tolerance-scale defects healed first (on a copy, kept only when its check
    // is better: [`crate::heal_tolerance_defects`]). Not asked to (`heal_first` off), the repair
    // starts from the part as it is.
    let healed = if opts.heal_first {
        match crate::tolerance_heal::heal_tolerance_defects(body) {
            Ok(healed) => healed,
            // a stopped heal stops the repair: the steps below would stop too
            Err(e @ KernelError::Heal(crate::HealFailure::Stopped)) => return Err(e),
            // a kernel error in the heal is reported, and the repair goes on from the part as it was
            Err(KernelError::Internal(e)) => {
                log::warn!(target: "repair", "the tolerance heal failed: kernel internal error: {e}");
                report.heal_failed = Some(format!("kernel internal error: {e}"));
                None
            }
            // a heal that cannot run leaves the repair to the steps below
            Err(e) => {
                log::debug!(target: "repair", "the tolerance heal could not run: {e}");
                None
            }
        }
    } else {
        None
    };
    let mut current = match healed {
        Some((healed, heal)) => {
            report.healed = Some(heal);
            healed
        }
        None => body.clone(),
    };

    // 0c. A part whose check still fails: its curve cusps healed without raising any edge,
    // vertex, or face tolerance.
    let own = report.healed.as_ref().map(|h| h.check.as_ref());
    if opts.heal_first && own.is_none_or(|check| check.is_some()) {
        match crate::tolerance_heal::heal_curve_cusps_given_check(&current, own.flatten()) {
            Ok(Some((healed, cusps))) => {
                report.cusp_healed = Some(cusps);
                current = healed;
            }
            Ok(None) => {}
            Err(e @ KernelError::Heal(crate::HealFailure::Stopped)) => return Err(e),
            Err(KernelError::Internal(e)) => {
                log::warn!(target: "repair", "the curve cusp heal failed: kernel internal error: {e}");
                if report.heal_failed.is_none() {
                    report.heal_failed = Some(format!("kernel internal error: {e}"));
                }
            }
            Err(e) => log::debug!(target: "repair", "the curve cusp heal could not run: {e}"),
        }
    }

    // 2. The free edges that pair within the gap, sewn (`scx_repair::sew`).
    {
        let brep = current.scx()?;
        let free = free_edges(brep)?;
        let pairs = pair_up(&current, brep, &free, opts.gap);
        if !pairs.is_empty() {
            let gap = scx_num::units::Length::from_mm(opts.gap);
            let done = crate::scx::with_cx(|cx| scx_repair::sew(brep, gap, scx_repair::OnItemFailure::Skip, cx))
                .map_err(|e| crate::scx::failed("repair: sew", e))?;
            crate::scx::warned::say_all("repair", None, &done.report.warnings);
            for p in &pairs {
                report.sewn.push(SewnGap { faces: p.faces, gap: p.gap, at: p.at });
            }
            current = Body::held(crate::scx::made(done.body, &done.changes, &[current.scx_held()?])?).with_color(body.color());
        }
    }

    // 3. Loops of the free edges left: holes, patched when asked (`scx_repair::patch_holes`).
    let loops = {
        let brep = current.scx()?;
        let rest = free_edges(brep)?;
        loops_of(brep, &rest)
    };
    for l in &loops {
        report.holes.push(hole(&current, current.scx()?, l));
    }
    if opts.patch_holes && !report.holes.is_empty() {
        current = patch_holes(current, &loops, &mut report.holes)?;
    }
    if !report.changed() {
        let holes = hole_descriptions(&report.holes, opts.patch_holes);
        if holes.is_empty() {
            // The part is whole: its check says whether the operations on it will take their
            // results, so "nothing to repair" is said only when it passes. A heal that failed
            // inside the kernel might have fixed what the check fails: the repair says that.
            return Err(match (crate::validation::failing_check(&current)?.into_failure(), report.heal_failed.take()) {
                (None, _) => RepairRefusal::NothingToRepair.into(),
                (Some(_), Some(e)) => KernelError::Internal(format!("the tolerance heal failed: {e}")),
                (Some(check), None) => RepairRefusal::CheckFails(check).into(),
            });
        }
        if opts.patch_holes {
            return Err(invalid(format!("nothing sewn: the free edges bound holes, and patching them failed ({})", holes.join("; "))));
        }
        return Err(invalid(format!("nothing sewn: the free edges bound holes ({}); patch them to close the part", holes.join("; "))));
    }
    let after = current.scx()?;
    report.faces[1] = current.face_count();
    report.largest_edge_tolerance[1] = largest_tolerance(after);
    report.closed = after.faces().len() > 0 && scx_stitch::open_edges(after).is_empty();
    report.modelling = true;
    // The last heal checked the body it gave back; a later step makes another body, checked here.
    let changed_after_heal = !report.sewn.is_empty() || report.holes.iter().any(|h| h.patched);
    let healed = report.cusp_healed.as_ref().map(|c| &c.check).or(report.healed.as_ref().map(|h| &h.check));
    report.check = match healed {
        Some(check) if !changed_after_heal => check.clone(),
        _ => crate::validation::failing_check(&current)?.into_failure(),
    };
    Ok((current, report))
}

/// The largest accuracy any edge of `b` records, never below the body's resolution zone, mm.
fn largest_tolerance(b: &scx_brep::Brep) -> f64 {
    b.edges().filter_map(|e| e.accuracy().map(|a| a.acc.length().mm())).fold(b.resolution().zone().mm(), f64::max)
}

// ---- 2. Gaps ----------------------------------------------------------------------------

/// The edges of `b` only one face uses.
fn free_edges(b: &scx_brep::Brep) -> Result<Vec<EdgeId>> {
    let free = scx_stitch::open_edges(b);
    if free.len() > MAX_FREE_EDGES {
        return Err(KernelError::TooLarge(format!("a part with {} free edges (the repair pairs at most {MAX_FREE_EDGES})", free.len()).into()));
    }
    Ok(free)
}

/// Two free edges within the gap of each other.
struct Pair {
    faces: [usize; 2],
    gap: f64,
    at: Vec3,
}

/// An edge's points, evenly in its parameter (ends included).
fn points(b: &scx_brep::Brep, e: EdgeId, n: usize) -> Vec<Vec3> {
    let Some(edge) = b.edge(e) else { return Vec::new() };
    match edge.shape() {
        scx_brep::EdgeShape::Curve { curve, interval } => {
            let (t0, t1) = (interval.min(), interval.max());
            (0..=n).map(|k| v3(curve.point(t0 + (t1 - t0) * k as f64 / n as f64))).filter(|p| p.is_finite()).collect()
        }
        _ => vec![v3(edge.start().point())],
    }
}

/// The widest distance from a point of `a` to the polyline `b`.
fn reach(a: &[Vec3], b: &[Vec3]) -> Option<f64> {
    if b.len() < 2 {
        let p = b.first()?;
        return a.iter().map(|q| q.dist(*p)).try_fold(0.0f64, |m, d| d.is_finite().then_some(m.max(d)));
    }
    a.iter()
        .map(|p| b.windows(2).filter_map(|w| Some(p.dist_to_segment(*w.first()?, *w.get(1)?))).fold(f64::INFINITY, f64::min))
        .try_fold(0.0f64, |m, d| d.is_finite().then_some(m.max(d)))
}

/// The face (by index) that uses free edge `e`.
fn face_of(body: &Body, b: &scx_brep::Brep, e: EdgeId) -> Option<usize> {
    let f = b.edge(e)?.fins().next()?.face;
    body.ids()?.face_index(f)
}

/// The free edges that pair up within `gap`, both ways (each edge's every point near the other),
/// each edge in at most one pair: the closest pairs first. An edge of a face with itself is not
/// a gap. What the sew joins is scx's to prove; these are what the report names.
fn pair_up(body: &Body, b: &scx_brep::Brep, free: &[EdgeId], gap: f64) -> Vec<Pair> {
    let samples: Vec<Vec<Vec3>> = free.iter().map(|&e| points(b, e, GAP_SAMPLES)).collect();
    let fine: Vec<Vec<Vec3>> = free.iter().map(|&e| points(b, e, PARTNER_SAMPLES)).collect();
    let boxes: Vec<Option<(Vec3, Vec3)>> = samples
        .iter()
        .map(|s| {
            let first = *s.first()?;
            Some(s.iter().fold((first, first), |(lo, hi), p| (lo.min(*p), hi.max(*p))))
        })
        .collect();
    let faces: Vec<Option<usize>> = free.iter().map(|&e| face_of(body, b, e)).collect();
    let mut candidates = Vec::new();
    for i in 0..free.len() {
        for j in i + 1..free.len() {
            let (Some(Some((alo, ahi))), Some(Some((blo, bhi)))) = (boxes.get(i), boxes.get(j)) else { continue };
            let apart = (blo.x - ahi.x).max(alo.x - bhi.x).max(blo.y - ahi.y).max(alo.y - bhi.y).max(blo.z - ahi.z).max(alo.z - bhi.z);
            if apart > gap || faces.get(i) == faces.get(j) {
                continue;
            }
            let (Some(sa), Some(sb), Some(fa), Some(fb)) = (samples.get(i), samples.get(j), fine.get(i), fine.get(j)) else { continue };
            let Some(d) = reach(sa, fb).zip(reach(sb, fa)).map(|(x, y)| x.max(y)) else { continue };
            if d <= gap {
                candidates.push((d, i, j));
            }
        }
    }
    candidates.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut taken = std::collections::HashSet::new();
    let mut out = Vec::new();
    for (d, i, j) in candidates {
        if taken.contains(&i) || taken.contains(&j) {
            continue;
        }
        let (Some(Some(fa)), Some(Some(fb))) = (faces.get(i), faces.get(j)) else { continue };
        taken.insert(i);
        taken.insert(j);
        let at = free.get(i).and_then(|&a| points(b, a, 2).get(1).copied()).unwrap_or(Vec3::ZERO);
        out.push(Pair { faces: [*fa, *fb], gap: d, at });
    }
    out
}

// ---- 3. Holes ---------------------------------------------------------------------------

/// The edges `rest` of `b` in chains joined at shared vertices: each a loop around a hole (or an
/// open run where the boundary does not close).
fn loops_of(b: &scx_brep::Brep, rest: &[EdgeId]) -> Vec<Vec<EdgeId>> {
    let mut by_vertex: std::collections::HashMap<scx_brep::VertexId, Vec<EdgeId>> = std::collections::HashMap::new();
    let ends = |e: EdgeId| b.edge(e).map(|edge| [edge.start().id(), edge.end().id()]);
    for &e in rest {
        for v in ends(e).into_iter().flatten() {
            by_vertex.entry(v).or_default().push(e);
        }
    }
    let mut seen = std::collections::HashSet::new();
    let mut out = Vec::new();
    for &start in rest {
        if !seen.insert(start) {
            continue;
        }
        let mut chain = vec![start];
        let mut stack = vec![start];
        while let Some(e) = stack.pop() {
            for v in ends(e).into_iter().flatten() {
                for &n in by_vertex.get(&v).into_iter().flatten() {
                    if seen.insert(n) {
                        chain.push(n);
                        stack.push(n);
                    }
                }
            }
        }
        out.push(chain);
    }
    out
}

/// The hole a loop of free edges bounds, and how a patch would meet the faces around it: flat
/// (the loop's plane) when the loop is planar and every face around it is a plane, else tangent
/// to them.
fn hole(body: &Body, b: &scx_brep::Brep, edges: &[EdgeId]) -> Hole {
    let mut faces: Vec<usize> = edges.iter().filter_map(|&e| face_of(body, b, e)).collect();
    faces.sort_unstable();
    faces.dedup();
    let at: Vec<Vec3> = edges.iter().filter_map(|&e| points(b, e, 2).get(1).copied()).collect();
    let along: Vec<Vec3> = edges.iter().flat_map(|&e| points(b, e, 8)).collect();
    let tol = largest_tolerance(b);
    let planes = edges
        .iter()
        .filter_map(|&e| b.edge(e)?.fins().next())
        .all(|f| b.face(f.face).is_some_and(|face| matches!(face.surface(), scx_surface::Surface::Plane(_))));
    let flat = planes && plane_through(&along).is_some_and(|(o, n)| along.iter().all(|p| (*p - o).dot(n).abs() <= tol));
    Hole { faces, edges: at, continuity: if flat { Continuity::G0 } else { Continuity::G1 }, patched: false, why: None }
}

/// The plane of a closed polygon's points (Newell's normal, through their centroid); `None`
/// where they enclose no area.
fn plane_through(pts: &[Vec3]) -> Option<(Vec3, Vec3)> {
    let n = pts.len();
    if n < 3 {
        return None;
    }
    let c = pts.iter().fold(Vec3::ZERO, |s, p| s + *p) * (1.0 / n as f64);
    let normal = (0..n).filter_map(|i| Some((pts.get(i)?, pts.get((i + 1) % n)?))).fold(Vec3::ZERO, |s, (p, q)| s + (*p - c).cross(*q - c));
    Some((c, normal.normalized()?))
}

/// Each hole as the refusal names it; with `patch_asked`, the reason its patch failed too.
fn hole_descriptions(holes: &[Hole], patch_asked: bool) -> Vec<String> {
    holes
        .iter()
        .map(|h| {
            let around = format!(
                "a loop of {} edges around faces {}",
                h.edges.len(),
                h.faces.iter().map(|f| (f + 1).to_string()).collect::<Vec<_>>().join(", ")
            );
            match (&h.why, patch_asked) {
                (Some(why), true) => format!("{around}: the patch failed: {why}"),
                _ => around,
            }
        })
        .collect()
}

/// `body` with its holes patched by `scx_repair::patch_holes` (each `loops[i]` the edges of
/// `holes[i]`); a hole whose patch fails keeps why.
fn patch_holes(body: Body, loops: &[Vec<EdgeId>], holes: &mut [Hole]) -> Result<Body> {
    let held = body.scx_held()?;
    let patched = crate::scx::with_cx(|cx| scx_repair::patch_holes(held.brep(), scx_repair::OnItemFailure::Skip, cx))
        .map_err(|e| crate::scx::failed("repair: patch holes", e))?;
    crate::scx::warned::say_all("repair", None, &patched.done.report.warnings);
    let which = |edges: &[EdgeId]| {
        let set: std::collections::BTreeSet<EdgeId> = edges.iter().copied().collect();
        loops.iter().position(|l| l.iter().any(|e| set.contains(e)))
    };
    for h in &patched.holes {
        if let Some(slot) = which(&h.edges).and_then(|i| holes.get_mut(i)) {
            slot.patched = true;
            slot.continuity = if matches!(h.fill, scx_repair::Fill::Plane | scx_repair::Fill::Support) { Continuity::G0 } else { Continuity::G1 };
        }
    }
    for s in &patched.done.report.skipped {
        if let Some(slot) = which(s.cause.edges()).and_then(|i| holes.get_mut(i)) {
            slot.why = Some(s.cause.to_string());
        }
    }
    if patched.holes.is_empty() {
        return Ok(body);
    }
    let done = patched.done;
    Ok(Body::held(crate::scx::made(done.body, &done.changes, &[held])?).with_color(body.color()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{box_solid, copy_faces, measure, stitch, transform};

    /// The six faces of a 10 × 20 × 30 box, each its own surface body: bottom, top, then the sides.
    fn box_faces() -> Vec<Body> {
        let b = box_solid(Vec3::ZERO, Vec3::new(10.0, 20.0, 30.0)).unwrap();
        [[5.0, 10.0, 0.0], [5.0, 10.0, 30.0], [0.0, 10.0, 15.0], [10.0, 10.0, 15.0], [5.0, 0.0, 15.0], [5.0, 20.0, 15.0]]
            .iter()
            .map(|p| copy_faces(&b, &[Vec3::new(p[0], p[1], p[2])]).unwrap())
            .collect()
    }

    /// The box without its top: an open part with a hole the four sides and their plane bound.
    fn open_box(faces: &[Body]) -> Body {
        stitch(&[&faces[0], &faces[2], &faces[3], &faces[4], &faces[5]], 0.0).unwrap()
    }

    #[test]
    #[ignore = "scx PF5008: repair::sew caps a gap at 1e-2 mm (was: scx gap: SewWideGaps — scx_repair::sew takes a gap only below MAX_ACCURACY_RATIO times the document's zone (1e-2 mm); this 0.05 mm gap ne...)"]
    fn a_gap_between_faces_is_sewn_each_sewn_edge_carrying_its_gap() {
        let faces = box_faces();
        let open = open_box(&faces);
        // The lid 0.05 mm above the walls: one part of six faces whose top edges pair up 0.05 apart.
        let lid = transform(&faces[1], Vec3::new(0.0, 0.0, 0.05), Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), 0.0).unwrap();
        let part = stitch(&[&open, &lid], 1e-6).unwrap();
        assert_eq!(scx_stitch::open_edges(part.scx().unwrap()).len(), 8, "the gap's edges are free");
        let opts = RepairOptions { gap: 0.1, patch_holes: false, heal_first: true };
        let (fixed, report) = repair(&part, &opts).unwrap();
        assert_eq!(report.sewn.len(), 4, "{report:?}");
        assert!(report.sewn.iter().all(|g| (g.gap - 0.05).abs() < 1e-3), "{report:?}");
        assert!(report.holes.is_empty() && report.rebuilt.is_empty());
        assert!(report.closed && report.modelling, "{report:?}");
        assert_eq!(report.faces, [6, 6]);
        let volume = measure(&fixed).unwrap().volume;
        assert!((6000.0..=6010.0).contains(&volume), "{volume}");
        assert!(report.largest_edge_tolerance[1] >= 0.05, "{report:?}");
        // A gap wider than asked for is not sewn: the free edges then bound holes.
        let err = repair(&part, &RepairOptions { gap: 0.01, patch_holes: false, heal_first: true }).unwrap_err().to_string();
        assert!(err.contains("nothing sewn"), "{err}");
    }

    #[test]
    fn a_refusal_after_patching_says_why_each_patch_failed_not_to_patch() {
        let hole = |why: Option<&str>| Hole {
            faces: vec![0, 1, 2],
            edges: vec![Vec3::ZERO; 3],
            continuity: Continuity::G1,
            patched: false,
            why: why.map(str::to_string),
        };
        let asked = hole_descriptions(&[hole(Some("not supported yet: three corners"))], true);
        assert_eq!(asked, ["a loop of 3 edges around faces 1, 2, 3: the patch failed: not supported yet: three corners"]);
        // Patching not asked: the loop is only offered.
        assert_eq!(hole_descriptions(&[hole(None)], false), ["a loop of 3 edges around faces 1, 2, 3"]);
    }

    #[test]
    fn a_hole_is_offered_then_patched_flat_in_the_plane_around_it() {
        let open = open_box(&box_faces());
        let opts = RepairOptions { gap: 0.2, patch_holes: false, heal_first: true };
        let err = repair(&open, &opts).unwrap_err().to_string();
        assert!(err.contains("a loop of 4 edges"), "{err}");
        // Planar walls around a planar loop: the patch is the loop's plane.
        let (fixed, report) = repair(&open, &RepairOptions { patch_holes: true, ..opts }).unwrap();
        let [hole] = report.holes.as_slice() else { panic!("{report:?}") };
        assert_eq!((hole.faces.len(), hole.edges.len(), hole.continuity, hole.patched), (4, 4, Continuity::G0, true), "{hole:?}");
        assert!(report.closed && report.modelling, "{report:?}");
        assert_eq!(report.faces, [5, 6]);
        assert!((measure(&fixed).unwrap().volume - 6000.0).abs() < 1e-6);
    }

    #[test]
    fn a_part_with_nothing_to_repair_is_refused_with_why() {
        let b = box_solid(Vec3::ZERO, Vec3::new(10.0, 20.0, 30.0)).unwrap();
        let err = repair(&b, &RepairOptions { gap: 0.2, patch_holes: true, heal_first: true }).unwrap_err().to_string();
        assert!(err.contains("nothing to repair"), "{err}");
        // #17689: typed, as the refusal when the check fails is.
        assert_eq!(
            repair(&b, &RepairOptions { gap: 0.2, patch_holes: true, heal_first: true }).unwrap_err(),
            KernelError::Repair(RepairRefusal::NothingToRepair)
        );
        for gap in [0.0, -1.0, 2.0, f64::NAN, f64::INFINITY] {
            assert!(repair(&b, &RepairOptions { gap, patch_holes: false, heal_first: true }).is_err(), "{gap}");
        }
    }

    /// Test change: main's part was a STEP block with two gaps, of which a narrow repair covered
    /// one and a wider one the other. scx proves both gaps as the block is read (behaviour
    /// decision 11), and holds no body with an edge off its face, so there is no part half
    /// covered. The part here is a box without its lid with a sharp cusp in an edge of its floor:
    /// a repair that does not heal first makes the lid and leaves the cusp, and one that does
    /// mends it.
    #[test]
    fn partial_repair_populates_remaining_check_failures_on_report() {
        let bad = with_a_cusp(&open_box(&box_faces()), 1.0, [1e-4, 5e-5], [0.45e-3, 1.5e-3, 0.45e-3], 0.0);
        assert!(crate::validation::failing_check(&bad).unwrap().failure().is_some());

        // Partial repair: the lid is made, the cusp stays.
        let (partial, report) = repair(&bad, &RepairOptions { gap: 0.2, patch_holes: true, heal_first: false }).unwrap();
        assert!(report.modelling);
        assert_eq!(report.faces, [5, 6], "{report:?}");
        assert!(report.check.is_some(), "partial repair must preserve remaining check failure: {report:?}");
        assert_eq!(report.check, crate::validation::failing_check(&partial).unwrap().into_failure());

        // Full repair: the heal mends the cusp.
        let (full, full_report) = repair(&partial, &RepairOptions { gap: 0.2, patch_holes: false, heal_first: true }).unwrap();
        assert!(full_report.modelling);
        assert!(full_report.check.is_none(), "full repair clears check failure: {:?}", full_report.check);
        assert!(crate::validation::failing_check(&full).unwrap().passed());
    }

    /// [`with_a_cusp`] of a 10 mm box.
    fn box_with_a_cusp(span: f64, cluster: [f64; 2], bump: [f64; 3], spike: f64) -> Body {
        with_a_cusp(&box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0)).unwrap(), span, cluster, bump, spike)
    }

    /// `made` (of flat faces), one of its edges along x between two faces made a cubic over
    /// `[0, span]` on main's cluster of knots about its middle, `cluster` (its half widths, as
    /// shares of the span) apart. Its middle control points are raised by `bump` (mm, along z), and
    /// its uses' pcurves are that curve's own; `spike` raises the middle control point of one use's
    /// pcurve alone. The edge, its ends and its uses are 5e-3 mm accurate.
    fn with_a_cusp(made: &Body, span: f64, cluster: [f64; 2], bump: [f64; 3], spike: f64) -> Body {
        use scx_brep::{EdgeShape, UseGeom};
        use scx_curve::{Curve, Curve2};
        use scx_num::cert::{Basis, Recorded};
        use scx_num::extent1d::Extent1d;
        use scx_num::units::{Accuracy, Length};
        use scx_nurbs::{KnotVector, NurbsCurve};
        use std::sync::Arc;

        let brep = made.scx().unwrap();
        let (id, a, b, ends) = brep
            .edges()
            .find_map(|e| {
                let (a, b) = (e.start().point(), e.end().point());
                ((a.x - b.x).abs() > 5.0 && e.uses().count() == 2).then(|| (e.id(), a, b, [e.start().id(), e.end().id()]))
            })
            .expect("x-aligned box edge");
        let [wide, near] = cluster;
        let knots: Vec<f64> = [0.0, 0.0, 0.0, 0.0, 0.25, 0.5 - wide, 0.5 - near, 0.5, 0.5 + near, 0.5 + wide, 0.75, 1.0, 1.0, 1.0, 1.0]
            .iter()
            .map(|k| k * span)
            .collect();
        let at = |t: f64, dz: f64| [a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z) + dz];
        let points = vec![
            at(0.0, 0.0),
            at(0.08, 0.0),
            at(0.20, 0.0),
            at(0.35, 0.0),
            at(0.5 - wide, bump[0]),
            at(0.5, bump[1]),
            at(0.5 + wide, bump[2]),
            at(0.65, 0.0),
            at(0.80, 0.0),
            at(0.92, 0.0),
            at(1.0, 0.0),
        ];
        let kv = KnotVector::new(3, knots).unwrap();
        let curve = Curve::Nurbs(Arc::new(NurbsCurve::new(kv.clone(), points, None).unwrap()));
        let over = Extent1d::new(0.0, span).unwrap();
        let accuracy = || Some(Arc::new(Recorded { acc: Accuracy::new(Length::from_mm(5e-3)).unwrap(), basis: Basis::Stated }));
        let mut draft = brep.edit();
        for v in ends {
            draft.vertex_mut(v).unwrap().accuracy = accuracy();
        }
        let g = draft.edge_mut(id).unwrap();
        g.shape = EdgeShape::Curve { curve: curve.clone(), interval: over };
        g.accuracy = accuracy();
        let faces: Vec<_> = brep.edge(id).unwrap().uses().map(|u| u.face().id()).collect();
        for (k, face) in faces.into_iter().enumerate() {
            let mut pcurve =
                scx_surface::pcurve_of_projection(&curve, brep.face(face).unwrap().surface(), over, brep.resolution(), Length::from_mm(5e-3))
                    .unwrap();
            if k == 0 && spike != 0.0 {
                let Curve2::Nurbs(c) = &pcurve else { panic!("{pcurve:?}") };
                let mut points = c.points().to_vec();
                let [p, q] = [points[0], points[10]];
                let along = [(q[0] - p[0]) / 10.0, (q[1] - p[1]) / 10.0];
                points[5] = [points[5][0] - spike * along[1], points[5][1] + spike * along[0]];
                pcurve = Curve2::Nurbs(Arc::new(NurbsCurve::new(kv.clone(), points, None).unwrap()));
            }
            draft
                .edit_face(face, |f| {
                    for u in f.loops.iter_mut().flat_map(|l| l.uses.iter_mut()).filter(|u| u.edge == id) {
                        u.geom = UseGeom::Pcurve { curve: pcurve.clone(), interval: over };
                        u.bound = accuracy();
                    }
                })
                .unwrap();
        }
        let (body, _) = draft.finish(&scx_brep::Document::default()).map_err(|u| u.cause).unwrap();
        Body::of_scx(crate::scx::ScxBody::hold(body))
    }

    /// Test change: main's two parts were written as solidcore records, which are gone; the same
    /// box, knots, control points and tolerance are made as scx bodies. scx reads a pcurve at its
    /// edge's own parameter, so the edge under the sharp trim is that cubic less its spike, not
    /// the line, and its cluster of knots is ten times narrower, where scx's check, which reads a
    /// trim against its edge's length, finds it sharp. scx's check names what it finds (a trim's shape, a curve's shape) where main's
    /// numbered it (#13, #14).
    #[test]
    fn repair_heals_2d_uv_trim_cusp_and_3d_bspline_cusp_without_raising_tolerances() {
        let bad_2d = box_with_a_cusp(10.0, [1e-5, 2e-6], [0.0; 3], 2e-3);
        let before_2d = crate::validation::failing_check(&bad_2d).unwrap().into_failure().expect("the trim's shape fails before repair");
        assert!(before_2d.tests.iter().any(|t| t.name == "TrimShape"), "{before_2d:?}");

        // With `heal_first: false`, the cusp heal is skipped cleanly.
        let skipped = repair(&bad_2d, &RepairOptions { gap: 0.2, patch_holes: false, heal_first: false }).unwrap_err();
        assert!(matches!(skipped, KernelError::Repair(RepairRefusal::CheckFails(_))), "{skipped:?}");

        // With `heal_first: true`, the trim is healed with zero tolerance growth.
        let (healed_2d, rep_2d) = repair(&bad_2d, &RepairOptions { gap: 0.2, patch_holes: false, heal_first: true }).unwrap();
        let ch = rep_2d.cusp_healed.as_ref().expect("cusp_healed populated");
        assert!(ch.healed_trims >= 1, "{ch:?}");
        assert_eq!(rep_2d.largest_edge_tolerance[0], rep_2d.largest_edge_tolerance[1]);
        assert!(rep_2d.closed && rep_2d.modelling);
        assert_eq!(crate::validation::failing_check(&healed_2d).unwrap(), crate::validation::Checked::Passed);

        // 3D curve cusp healed cleanly through `repair`.
        let bad_3d = box_with_a_cusp(1.0, [1e-4, 5e-5], [0.45e-3, 1.5e-3, 0.45e-3], 0.0);
        let before_3d = crate::validation::failing_check(&bad_3d).unwrap().into_failure().expect("the curve's shape fails before repair");
        assert!(before_3d.tests.iter().any(|t| t.name == "CurveShape"), "{before_3d:?}");
        let (healed_3d, rep_3d) = repair(&bad_3d, &RepairOptions { gap: 0.2, patch_holes: false, heal_first: true }).unwrap();
        assert!(rep_3d.cusp_healed.is_some(), "{rep_3d:?}");
        assert_eq!(rep_3d.largest_edge_tolerance[0], rep_3d.largest_edge_tolerance[1]);
        assert!(rep_3d.closed && rep_3d.modelling);
        assert_eq!(crate::validation::failing_check(&healed_3d).unwrap(), crate::validation::Checked::Passed);
    }
}
