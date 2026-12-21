//! Filling a closed loop of a body's open edges: `scx_repair::patch_loop` patches the hole with
//! the faces round it (a plane when the loop is certified on one, a Coons or n-sided patch
//! otherwise, made tangent to the planes and cylinders round it at G1 and G2). The result is the
//! body with its hole closed; its history is over `[body]` from scx's changes.
//!
//! Points to pass through go to scx as asked. What the general fill did beyond that (a crown,
//! G3 and G4, orders that differ edge to edge) is refused as unported.
//!
//! Singular subdivision charts are recharted on scx's exact pole atlas
//! (`scx_forms::fill::rechart`).

use solidcraft_values::Vec3;

use crate::body::Body;
use crate::bridge::Continuity;
use crate::scx::gaps::{Gap, unported};
use crate::{KernelError, Result};

mod rechart;

/// Rebuild one singular subdivision chart on its original exact rim. This is
/// deliberately separate from exact generic NURBS sheet construction.
pub(crate) fn rechart_tensor(
    body: &Body,
    source: &solidcraft_geom::bspline::NurbsSurface,
    wires: &[Vec<[f64; 2]>],
    tolerance: f64,
) -> Result<(Body, f64)> {
    rechart_tensor_at_depth(body, source, wires, tolerance, 0)
}

fn rechart_tensor_at_depth(
    body: &Body,
    source: &solidcraft_geom::bspline::NurbsSurface,
    wires: &[Vec<[f64; 2]>],
    tolerance: f64,
    depth: usize,
) -> Result<(Body, f64)> {
    let [wire] = wires else {
        return Err(KernelError::Invalid("recharting a singular subdivision patch requires one simple exterior trim".into()));
    };
    let trim = scx_forms::fill::rechart::chart::trim(wire).map_err(|error| KernelError::Invalid(error.to_string()))?;
    let (domain, rectangular) = (trim.domain, trim.rectangular);
    if rectangular && let Some(sheet) = rechart::pole_atlas(source, domain)? {
        return Ok((sheet, 0.0));
    }
    if depth < 3 && rectangular {
        // Small exact restrictions make the new corner chart both more accurate
        // and cheaper than exhausting a large, potentially folded single fit.
        return partition_tensor(source, tolerance, depth, domain);
    }
    let _ = (body, tolerance);
    Err(KernelError::from(unported(
        Gap::Helper,
        "a fitted regular chart over a singular subdivision chart's rim (scx_forms::fill::rechart::chart::Source::fit needs the rim as scx edges and an iso fill on scx types)",
    )))
}

fn partition_tensor(source: &solidcraft_geom::bspline::NurbsSurface, tolerance: f64, depth: usize, domain: [[f64; 2]; 2]) -> Result<(Body, f64)> {
    let domains = scx_forms::fill::rechart::chart::quarters(domain).map_err(|error| KernelError::Invalid(error.to_string()))?;
    let mut sheets = Vec::with_capacity(4);
    let mut deviation = 0.0_f64;
    for domain in domains {
        let cropped = rechart::restricted(source, domain)?;
        let boundaries = [rechart::rectangle(domain).to_vec()];
        let exact = crate::nurbs_region_sheet(&cropped, &boundaries)?;
        let (sheet, distance) = if checked_rechart(&exact).is_ok() {
            (exact, 0.0)
        } else {
            rechart_tensor_at_depth(&exact, &cropped, &boundaries, tolerance, depth + 1)?
        };
        sheets.push(sheet);
        deviation = deviation.max(distance);
    }
    let sheet = crate::stitch(&sheets.iter().collect::<Vec<_>>(), 1e-7)?;
    checked_rechart(&sheet)?;
    Ok((sheet, deviation))
}

/// The full scx check of a recharted sheet: a definite finding fails it; an undecided item
/// passes (the check ruling).
fn checked_rechart(sheet: &Body) -> Result<()> {
    let brep = sheet.scx()?;
    let found = crate::scx::with_cx(|cx| scx_check::check(brep, cx, scx_check::Scope::Full))
        .map_err(|e| KernelError::Failed(format!("recharted subdivision sheet: {e}")))?;
    if !found.list.is_empty() {
        return Err(KernelError::Invalid(format!("recharted subdivision sheet failed validation: {:?}", found.list)));
    }
    Ok(())
}

/// How far (degrees) a G1 … G4 patch's normal may turn from its neighbour's along the loop.
pub const PATCH_ANGLE_TOL_DEG: f64 = 0.05;

/// What a patch on a loop of edges must do besides filling it.
#[derive(Clone, Debug, PartialEq)]
pub struct PatchSpec {
    /// How every edge's neighbour is met (G0 … G4).
    pub continuity: Continuity,
    /// Edges met otherwise: a point on the edge and its continuity.
    pub edges: Vec<(Vec3, Continuity)>,
    /// Points the patch passes through.
    pub points: Vec<Vec3>,
    /// How full the patch's middle is, `crown` times the loop's size (−0.9…3).
    pub crown: f64,
}

impl Default for PatchSpec {
    fn default() -> PatchSpec {
        PatchSpec { continuity: Continuity::G0, edges: Vec::new(), points: Vec::new(), crown: 0.0 }
    }
}

impl PatchSpec {
    /// Whether this is the plain patch of [`patch_edges_crowned`]: G0 everywhere, no points.
    pub fn is_plain(&self) -> bool {
        self.continuity == Continuity::G0 && self.edges.iter().all(|(_, g)| *g == Continuity::G0) && self.points.is_empty()
    }
}

/// What a patch achieved.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PatchReport {
    /// Whether the patch is not a plane (a Coons, n-sided or tangent patch).
    pub general: bool,
    /// The farthest loop station from the surface.
    pub gap: f64,
    /// The largest angle (degrees) between the patch's normal and a G1/G2 neighbour's, away from
    /// corners where the neighbours themselves disagree, and anywhere.
    pub normal_deviation_deg: f64,
    pub normal_deviation_all_deg: f64,
    /// The largest angle (degrees) by which the patch's normal misses a neighbour's beyond the
    /// loop edge's own lean out of that neighbour's tangent plane.
    pub normal_excess_deg: f64,
    /// `jumps[k]`, k = 2 … 4: the largest jump across the edges asked for order k or more of the
    /// k-th derivative across the seam; scx reports the curvature jump (k = 2) of a G2 patch.
    pub jumps: [f64; solidcraft_geom::linkage::MAX_CONTINUITY + 1],
    /// The farthest point from the surface.
    pub point_gap: f64,
}

/// [`crate::patch_edges`] meeting the faces beside the loop with the continuity `spec` asks for;
/// a plain spec is exactly [`patch_edges_crowned`]. The patch alone, as a sheet on `body`'s
/// edges ([`patch_alone`]): its history is over `[body]`, its faces new, its edges `body`'s.
pub fn patch_edges_with(body: &Body, at: &[Vec3], spec: &PatchSpec) -> Result<Body> {
    let (closed, _) = patch_edges_report(body, at, spec)?;
    patch_alone(body, &closed)
}

/// [`patch_edges_with`] on a loop whose picks may lie on several surfaces (each surface of a ring
/// made by separate blends, #23659). `bodies[0]` is the body the patch names; the others are the
/// surfaces a pick may also lie on. When some pick lies on an edge of another surface and not of
/// the first, those surfaces and the first are sewn together (tolerance 0) and the loop is filled
/// on that; otherwise, or with per-edge continuity (whose edges are the first body's), on the first.
pub fn patch_edges_across(bodies: &[&Body], at: &[Vec3], spec: &PatchSpec) -> Result<Body> {
    let first = *bodies.first().ok_or_else(|| KernelError::Invalid("a patch needs a body".into()))?;
    if spec.edges.is_empty()
        && let Some(owners) = loop_owners(bodies, at)
    {
        let parts: Vec<&Body> = owners.iter().filter_map(|k| bodies.get(*k).copied()).collect();
        let joined = crate::surfaces::stitch(&parts, 0.0)?;
        return patch_edges_with(&joined, at, spec);
    }
    patch_edges_with(first, at, spec)
}

/// How far from an edge of `body` a pick may lie and still be that edge's: the features before
/// the patch may build the edge a little away from where it was when the design was saved.
fn pick_reach(body: &Body) -> f64 {
    body.size() * 0.05 + 1e-6
}

/// The drawing tolerance edges are sampled to for picks.
fn drawn(b: &Body) -> f64 {
    (b.size() * 1e-4).max(1e-6)
}

/// The bodies (indices into `bodies`, the first among them) holding the edges picked at `at`,
/// when some pick is on another body than the first; `None` when every pick is on the first, or
/// one is on none (the fill then reports it).
fn loop_owners(bodies: &[&Body], at: &[Vec3]) -> Option<Vec<usize>> {
    let nearest = |b: &Body, p: Vec3, tol: f64| b.nearest_edge(p, tol).ok().flatten().map(|(_, d)| d);
    let first = bodies.first()?;
    let mut owners = vec![0];
    for p in at {
        // A pick within ten times the drawing tolerance of an edge's polyline lies on that edge.
        let tol = drawn(first);
        if nearest(first, *p, tol).is_some_and(|d| d <= tol * 10.0) {
            continue;
        }
        // The first of the nearest wins a tie, so the first body before any other.
        let within = |(k, b): (usize, &&Body)| nearest(b, *p, drawn(b)).filter(|d| *d <= pick_reach(b)).map(|d| (k, d));
        let (k, _) = bodies.iter().enumerate().filter_map(within).min_by(|a, b| a.1.total_cmp(&b.1))?;
        if !owners.contains(&k) {
            owners.push(k);
        }
    }
    (owners.len() > 1).then_some(owners)
}

/// The edge of `body` picked by `p`: the nearest within [`pick_reach`].
fn picked_edge(body: &Body, p: Vec3) -> Result<usize> {
    if !p.is_finite() {
        return Err(KernelError::Invalid(format!("no edge at {p}")));
    }
    match body.nearest_edge(p, drawn(body))? {
        Some((e, d)) if d <= pick_reach(body) => Ok(e),
        _ => Err(KernelError::Invalid(format!("no edge at {p}"))),
    }
}

/// The fill of [`patch_edges_with`] and what it achieved, as `body` with its hole closed
/// (scx's `patch_loop` edits the sheet it is given): [`patch_alone`] takes the patch out of it.
pub fn patch_edges_report(body: &Body, at: &[Vec3], spec: &PatchSpec) -> Result<(Body, PatchReport)> {
    if at.is_empty() || at.len() > scx_surfacing::fill::MAX_PICKS {
        return Err(KernelError::Invalid("pick the edges of a closed loop".into()));
    }
    // A range test also throws out NaN.
    if !(scx_surfacing::fill::MIN_CROWN..=scx_surfacing::fill::MAX_CROWN).contains(&spec.crown) {
        return Err(KernelError::Invalid("a patch's crown must be between -0.9 and 3".into()));
    }
    if spec.edges.len() > scx_surfacing::fill::MAX_PICKS || spec.edges.iter().any(|(p, _)| !p.is_finite()) {
        return Err(KernelError::Invalid("pick at most 10000 edges, each by a finite point, for their continuity".into()));
    }
    let max_points = scx_surfacing::fill::MAX_FILL_POINTS;
    if spec.points.len() > max_points || spec.points.iter().any(|p| !p.is_finite()) {
        return Err(KernelError::Invalid(format!("a patch passes through at most {max_points} finite points")));
    }
    body.require_brep("patch")?;
    let mut picked: Vec<usize> = Vec::with_capacity(at.len());
    for p in at {
        let e = picked_edge(body, *p)?;
        if !picked.contains(&e) {
            picked.push(e);
        }
    }
    let mut orders = vec![spec.continuity; picked.len()];
    for (p, g) in &spec.edges {
        let e = picked_edge(body, *p)?;
        let k = picked.iter().position(|c| *c == e).ok_or_else(|| KernelError::Invalid("a continuity pick is not on an edge of the loop".into()))?;
        if let Some(slot) = orders.get_mut(k) {
            *slot = *g;
        }
    }
    let order = orders.first().copied().unwrap_or(spec.continuity);
    if orders.iter().any(|g| *g != order) {
        return Err(KernelError::from(unported(
            Gap::ScxRefuses,
            "a patch whose edges ask different continuity (scx_repair::patch_loop takes one order for the loop)",
        )));
    }
    let continuity = match order {
        Continuity::G0 => scx_repair::Continuity::G0,
        Continuity::G1 => scx_repair::Continuity::G1,
        Continuity::G2 => scx_repair::Continuity::G2,
        Continuity::G3 | Continuity::G4 => {
            return Err(KernelError::from(unported(Gap::ScxRefuses, format!("a {order:?} patch (scx_repair::patch_loop builds G0 to G2)"))));
        }
    };
    if spec.crown != 0.0 {
        return Err(KernelError::from(unported(
            Gap::ScxRefuses,
            "a crowned patch (scx_repair::patch_loop's crown, PF1848, is not taken up here yet)",
        )));
    }
    let points: Vec<scx_num::vector3d::Point3> = spec.points.iter().map(|p| scx_num::vector3d::Point3::new(p.x, p.y, p.z)).collect();
    patched(body, &picked, continuity, &points)
}

/// The hole of `body` bounded by its edges `edges` (indices) patched with `continuity`, through
/// `points` (scx refuses what it does not build).
fn patched(body: &Body, edges: &[usize], continuity: scx_repair::Continuity, points: &[scx_num::vector3d::Point3]) -> Result<(Body, PatchReport)> {
    let held = body.scx_held()?;
    let ids = edges.iter().map(|e| body.edge_id(*e)).collect::<Result<Vec<_>>>()?;
    let done = crate::scx::with_cx(|cx| scx_repair::patch_loop(held.brep(), &ids, continuity, points, 0.0, cx));
    #[cfg(test)]
    crate::test_repro::call(
        "patch_loop",
        &[("body", held.brep())],
        &format!(
            "scx_repair::patch_loop(body, &edges, {continuity:?}, &points, 0.0, cx) on with_cx (PlainCx::with_budget(work_budget()))\nedges = {ids:?}\npoints = {points:?}\n{}\n",
            match &done {
                Ok(d) => format!("Ok: {} faces; holes {:#?}", d.done.body.faces().count(), d.holes),
                Err(e) => format!("Err: {e}\n{e:#?}"),
            }
        ),
    );
    let done = done.map_err(|e| KernelError::Invalid(format!("cannot patch the loop: {e}")))?;
    let mut report = PatchReport::default();
    for hole in &done.holes {
        report.general |= !matches!(hole.fill, scx_repair::Fill::Plane);
        if let Some(m) = &hole.matched {
            report.point_gap = report.point_gap.max(m.points);
        }
        for j in &hole.jumps {
            let jump = match *j {
                scx_make::CurvatureJump::Within { jump, .. } => jump,
                scx_make::CurvatureJump::Unbounded { sampled } => sampled,
                #[allow(unreachable_patterns)]
                _ => 0.0,
            };
            if let Some(slot) = report.jumps.get_mut(2) {
                *slot = slot.max(jump);
            }
        }
    }
    let made = crate::scx::made(done.done.body, &done.done.changes, &[held]).map_err(KernelError::from)?;
    Ok((Body::held(made), report))
}

/// The patch's own faces of `closed` (a body [`patched`] from `body`), as a sheet on `body`'s
/// edges: what the patch commands make (scx's `patch_loop` returns `body` with its hole closed).
/// Its history is over `[body]`: its faces new, its edges `body`'s.
pub fn patch_alone(body: &Body, closed: &Body) -> Result<Body> {
    let history = closed.history().ok_or_else(|| KernelError::Failed("the patch has no history".into()))?;
    let kept: Vec<usize> = history.faces.iter().enumerate().filter(|(_, f)| f.change != crate::history::Change::Generated).map(|(i, _)| i).collect();
    if kept.len() == closed.face_count() {
        return Err(KernelError::Failed("the patch made no face".into()));
    }
    // Every face is the patch's own (scx returns the patch alone when the loop is a solid's rim,
    // not a hole, PF2701): `closed` already is the sheet, its history over `[body]`.
    if kept.is_empty() {
        return Ok(closed.clone());
    }
    let faces = crate::surfaces::remove_faces(closed, &kept)?;
    let over = faces.history().ok_or_else(|| KernelError::Failed("the patch's faces have no history".into()))?.clone().substituted(0, history)?;
    faces.with_history(over, &[body])
}

/// [`crate::patch_edges`] with a crown: refused unless `crown` is 0, which is the plain patch.
/// Its history is over `[body]`.
pub fn patch_edges_crowned(body: &Body, at: &[Vec3], crown: f64) -> Result<Body> {
    body.require_brep("patch")?;
    if at.is_empty() || at.len() > 10_000 {
        return Err(KernelError::Invalid("pick the edges of a closed loop".into()));
    }
    // A range test also throws out NaN.
    if !(scx_surfacing::fill::MIN_CROWN..=scx_surfacing::fill::MAX_CROWN).contains(&crown) {
        return Err(KernelError::Invalid("a patch's crown must be between -0.9 and 3".into()));
    }
    patch_loop(body, at, crown)
}

/// A one-face sheet — the flat patch of a loop of three or four sketch curves (Surface › Boundary,
/// #34060) — with its middle raised by `crown` times the loop's size, its edges kept (main's
/// #35547). `crown` 0 gives the sheet back as it is. A crown is unported: scx's patch at G0 keeps
/// a planar loop on its plane whatever the crown (`scx_repair::patch_loop`), and nothing else in
/// scx raises the middle of a flat face.
///
/// # Errors
/// A crown out of -0.9…3, a mesh body, a sheet of more than one face or with a hole, or any crown
/// but 0.
pub fn crown_loop_sheet(sheet: &Body, crown: f64) -> Result<Body> {
    sheet.require_brep("crown")?;
    // A range test also throws out NaN.
    if !(scx_surfacing::fill::MIN_CROWN..=scx_surfacing::fill::MAX_CROWN).contains(&crown) {
        return Err(KernelError::Invalid("a patch's crown must be between -0.9 and 3".into()));
    }
    if crown == 0.0 {
        return Ok(sheet.clone());
    }
    Err(unported(Gap::ScxRefuses, "a crown on a flat sheet (scx_repair::patch_loop keeps a planar loop on its plane at G0 whatever the crown)")
        .into())
}

/// The patch on the closed loop of `body`'s edges picked by `at`, crowned by `crown`: what
/// `crate::patch_edges` makes with `crown` 0.
pub(crate) fn patch_loop(body: &Body, at: &[Vec3], crown: f64) -> Result<Body> {
    patch_edges_with(body, at, &PatchSpec { crown, ..PatchSpec::default() })
}

/// The patch filling the hole of `body` bounded by `chain` (its edges, each with whether the face
/// beside it runs it forwards) meeting every face beside it with G2 (`scx_repair::patch_loop`).
/// `curvature_tol` bounds the curvature jump scx reports across the seams; past it the patch is
/// refused. The body is `body` with the hole closed, its history over `[body]`.
pub(crate) fn matched_patch(body: &Body, chain: &[(usize, bool)], curvature_tol: f64) -> Result<(Body, PatchReport)> {
    body.require_brep("patch")?;
    if chain.len() < 2 {
        return Err(KernelError::Invalid("a patch needs a loop of two or more edges".into()));
    }
    let edges: Vec<usize> = chain.iter().map(|(e, _)| *e).collect();
    let (made, report) = patched(body, &edges, scx_repair::Continuity::G2, &[])?;
    if let Some(&jump) = report.jumps.get(2)
        && jump > curvature_tol
    {
        return Err(KernelError::Invalid(format!(
            "a G2 patch's curvature jumps {jump:e} /mm across the hole's edges, more than the {curvature_tol:e} /mm allowed"
        )));
    }
    Ok((made, report))
}

#[cfg(test)]
#[path = "fill_general_tests.rs"]
mod general_tests;

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]
#[path = "crown_loop_tests.rs"]
mod crown_loop_tests;
