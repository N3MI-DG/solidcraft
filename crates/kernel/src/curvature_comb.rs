//! Curvature combs on a body's edges and along a face's isoparametric curves, from the exact
//! geometry: each tooth stands at an even step of the curve's own parameter and carries the
//! curvature vector there, worked out from the record's derivatives (never from the display
//! mesh), so a comb does not depend on the tessellation and has as many teeth as asked for.
//!
//! An edge's tooth is its curve's curvature vector `κ N`, scx's (`scx_bodyq::edge_comb`). A face's tooth along an iso line is the surface's normal
//! curvature in the line's direction times the surface normal, `κₙ n` with
//! `κₙ = n · S_tt / |S_t|²` (the second fundamental form over the first, in that direction).

use scx_bodyq::{Running, Tooth};
use scx_num::budget::Budget;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::iso::IsoLine;
use crate::{KernelError, Result};

/// Fewest and most teeth along one curve.
pub const MIN_COMB_TEETH: usize = 2;
pub const MAX_COMB_TEETH: usize = 2000;

/// The work one comb or pick may do (scx's budget units).
const WORK: u64 = 1 << 28;

/// One tooth of a comb.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CombTooth {
    /// Where the tooth stands, on the curve.
    pub at: Vec3,
    /// The curvature vector there, 1/mm: towards the centre of curvature, its length the
    /// curvature (a face's: the normal curvature along the iso line, along the surface normal).
    pub curvature: Vec3,
}

fn check_density(density: usize) -> Result<()> {
    if (MIN_COMB_TEETH..=MAX_COMB_TEETH).contains(&density) {
        Ok(())
    } else {
        Err(KernelError::Invalid(format!("a comb has {MIN_COMB_TEETH}…{MAX_COMB_TEETH} teeth")))
    }
}

fn failed(e: impl std::fmt::Display) -> KernelError {
    KernelError::Failed(format!("curvature comb: {e}"))
}

fn tooth(t: &Tooth) -> CombTooth {
    CombTooth { at: Vec3::new(t.point.x, t.point.y, t.point.z), curvature: Vec3::new(t.curvature.x, t.curvature.y, t.curvature.z) }
}

/// The edge of `body` nearest `at` and its exact distance (`scx_bodyq::comb_edge_near`): the
/// distance to the edge's own curve over its interval, not to a tessellation. A periodic face's
/// own seam and a degenerate edge (a pole) are not edges a comb is drawn on. `None` when the
/// body has no such edge.
pub fn comb_edge_near(body: &Body, at: Vec3) -> Result<Option<(f64, usize)>> {
    if !at.is_finite() {
        return Err(KernelError::Invalid("the point must be finite".into()));
    }
    let held = body.scx_held()?;
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let near = scx_bodyq::comb_edge_near(held.brep(), crate::scx::point([at.x, at.y, at.z]), &mut budget, &stop).map_err(failed)?;
    Ok(near.and_then(|(d, e)| held.ids().edge_index(e).map(|i| (d, i))))
}

/// The exact distance from `at` to edge `edge` of `body` (its index in the body's edge order):
/// to the edge's own curve over its interval, ends included (`scx_bodyq::edge_distance`). `None`
/// for an edge that is a periodic face's own seam or a pole, or that is not there; an error where
/// it could not be measured.
pub fn edge_distance(body: &Body, edge: usize, at: Vec3) -> Result<Option<f64>> {
    if !at.is_finite() {
        return Err(KernelError::Invalid("the point must be finite".into()));
    }
    let held = body.scx_held()?;
    let Some(&id) = held.ids().edges.get(edge) else { return Ok(None) };
    let brep = held.brep();
    let Some(e) = brep.edge(id) else { return Ok(None) };
    let mut faces: Vec<_> = e.fins().map(|f| f.face).collect();
    let fins = faces.len();
    faces.dedup();
    if (fins >= 2 && faces.len() == 1) || matches!(e.shape(), scx_brep::EdgeShape::Collapsed) {
        return Ok(None);
    }
    let mut budget = Budget::new(WORK);
    let stop = crate::scx::call_stop();
    scx_bodyq::edge_distance(brep, id, crate::scx::point([at.x, at.y, at.z]), &mut budget, &stop).map(|d| Some(d.mm())).map_err(failed)
}

/// The point of edge `edge` of `body` (its index in the body's edge order) closest to `at`, exactly
/// (`scx_bodyq::edge_closest_point`, the foot on the edge's own curve over its interval, ends
/// included); `None` when the edge is not there, is collapsed, or cannot be measured.
pub fn edge_closest_point(body: &Body, edge: usize, at: Vec3) -> Result<Option<Vec3>> {
    if !at.is_finite() {
        return Err(KernelError::Invalid("the point must be finite".into()));
    }
    let held = body.scx_held()?;
    let Some(&id) = held.ids().edges.get(edge) else { return Ok(None) };
    let mut budget = Budget::new(WORK);
    let stop = crate::scx::call_stop();
    Ok(scx_bodyq::edge_closest_point(held.brep(), id, crate::scx::point([at.x, at.y, at.z]), &mut budget, &stop)
        .ok()
        .map(|c| Vec3::new(c.point.x, c.point.y, c.point.z))
        .filter(|p| p.is_finite()))
}

/// The point of edge `edge` of `body` (its index in the body's edge order) at the middle of its
/// parameter interval, on the edge's own curve (`scx_bodyq::edge_middle`). `None` for an edge
/// that is not there or whose curve does not evaluate.
pub fn edge_middle(body: &Body, edge: usize) -> Result<Option<Vec3>> {
    let held = body.scx_held()?;
    let Some(&id) = held.ids().edges.get(edge) else { return Ok(None) };
    Ok(scx_bodyq::edge_middle(held.brep(), id).map(|p| Vec3::new(p.x, p.y, p.z)))
}

/// How far the middle of edge `edge` of `body` ([`edge_middle`]) lies from `other`: the exact
/// distance to `other`'s nearest face however far it lies (`scx_bodyq::closest_to_point` over
/// every face). `None` for an edge that is not there, or a mesh body on either side.
pub fn edge_middle_offset(body: &Body, edge: usize, other: &Body) -> Result<Option<f64>> {
    if body.is_mesh() || other.is_mesh() {
        return Ok(None);
    }
    let Some(p) = edge_middle(body, edge)? else { return Ok(None) };
    let brep = other.scx()?;
    let faces: Vec<_> = brep.faces().map(|f| f.id()).collect();
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let near = scx_bodyq::closest_to_point(brep, &faces, &[], crate::scx::point([p.x, p.y, p.z]), &mut budget, &stop)
        .map_err(|e| crate::body::bodyq_error("edge middle offset", e))?;
    Ok(near.map(|n| n.distance.mm()))
}

/// The comb of edge `edge` of `body` (its index in the body's edge order): `density` teeth at
/// even steps of the edge curve's parameter over the edge, ends included, each with the curve's
/// exact curvature vector (`scx_bodyq::edge_comb`).
pub fn edge_comb(body: &Body, edge: usize, density: usize) -> Result<Vec<CombTooth>> {
    body.require_brep("a curvature comb")?;
    check_density(density)?;
    let id = body.edge_id(edge).map_err(|_| KernelError::Invalid(format!("the body has no edge {edge}")))?;
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let teeth = scx_bodyq::edge_comb(body.scx()?, id, density, &mut budget, &stop).map_err(failed)?;
    Ok(teeth.iter().map(tooth).collect())
}

/// The comb along `line`, an isoparametric curve of face `face` of `body` ([`crate::iso_grid`]):
/// `density` teeth at even steps of the surface parameter that runs along it, ends included, each
/// the surface's normal curvature in the line's direction along its normal
/// (`scx_bodyq::iso_comb`).
pub fn iso_comb(body: &Body, face: usize, line: &IsoLine, density: usize) -> Result<Vec<CombTooth>> {
    body.require_brep("a curvature comb")?;
    check_density(density)?;
    let id = body.face_id(face).map_err(|_| KernelError::Invalid(format!("the body has no face {face}")))?;
    let running = if line.along_u { Running::U } else { Running::V };
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let teeth = scx_bodyq::iso_comb(body.scx()?, id, running, line.fixed, line.span, density, &mut budget, &stop).map_err(failed)?;
    Ok(teeth.iter().map(tooth).collect())
}

/// Rows across a face, and stations along each, of the first look for its smallest radius.
const RADIUS_GRID: usize = 32;
/// Most steps of the search that closes in on the sharpest point found by the first look.
const RADIUS_STEPS: usize = 400;
/// Curvatures this small (1/mm) are a face with no bend: no radius.
const FLAT: f64 = 1e-6;

/// The smallest radius of curvature the search finds on face `face` of `body`, and where: the
/// largest principal curvature (either sign) it meets on the face's exact surface, from the
/// surface's own derivatives (`scx_surface::Surface::principal_curvatures`, never the display
/// mesh; main's `face_min_radius`, #32050). A first look samples a grid of [`RADIUS_GRID`] by
/// [`RADIUS_GRID`] points of the face's uv box that its trims do not prove outside; a compass
/// search then climbs from the sharpest of them, staying inside the face, until its step is a
/// billionth of the box. A sampled search, not a proved maximum: a bend sharper than the grid
/// sees, away from where it climbs, can be missed. `None` for a face that does not bend (every
/// curvature under [`FLAT`]) or with no point inside its trims to sample.
///
/// # Errors
/// A face the body does not have, a mesh body.
pub fn face_min_radius(body: &Body, face: usize) -> Result<Option<(f64, Vec3)>> {
    use scx_brep::UvSide;
    use scx_num::vector2d::Point2;
    const ABOVE: [scx_nurbs::Approach; 2] = [scx_nurbs::Approach::Above, scx_nurbs::Approach::Above];
    let brep = body.scx()?;
    let id = body.face_id(face)?;
    let f = brep.face(id).ok_or_else(|| KernelError::Invalid(format!("the body has no face {face}")))?;
    let Some(uv) = f.uv_box() else { return Ok(None) };
    let (u0, u1, v0, v1) = (uv.x_min(), uv.x_max(), uv.y_min(), uv.y_max());
    if !(u1 > u0 && v1 > v0 && (u1 - u0).is_finite() && (v1 - v0).is_finite()) {
        return Ok(None);
    }
    let surface = f.surface();
    let inside = |u: f64, v: f64| f.contains_uv(Point2::new(u, v)).is_some_and(|s| s != UvSide::Outside);
    let sharpness = |u: f64, v: f64| -> Option<(f64, Vec3)> {
        let q = Point2::new(u, v);
        let [k1, k2] = surface.principal_curvatures(q, ABOVE)?;
        let p = surface.point(q);
        let (k, at) = (k1.abs().max(k2.abs()), Vec3::new(p.x, p.y, p.z));
        (k.is_finite() && at.is_finite()).then_some((k, at))
    };
    let (du, dv) = ((u1 - u0) / RADIUS_GRID as f64, (v1 - v0) / RADIUS_GRID as f64);
    let mut best: Option<(f64, [f64; 2], Vec3)> = None;
    for row in 0..RADIUS_GRID {
        if crate::watch::cancelled() {
            return Err(crate::watch::cancelled_error("minimum radius"));
        }
        let v = v0 + dv * (row as f64 + 0.5);
        for col in 0..RADIUS_GRID {
            let u = u0 + du * (col as f64 + 0.5);
            if !inside(u, v) {
                continue;
            }
            if let Some((k, at)) = sharpness(u, v)
                && best.is_none_or(|b| k > b.0)
            {
                best = Some((k, [u, v], at));
            }
        }
    }
    let Some((mut k, mut uv, mut at)) = best else { return Ok(None) };
    // Close in: a step each way in u and v, the sharpest that stays in the face; the step halved
    // when none is sharper.
    let (mut su, mut sv) = (du, dv);
    let stop = 1e-9;
    for _ in 0..RADIUS_STEPS {
        if su < (u1 - u0) * stop && sv < (v1 - v0) * stop {
            break;
        }
        let mut moved = false;
        for [mu, mv] in [[su, 0.0], [-su, 0.0], [0.0, sv], [0.0, -sv]] {
            let q = [uv[0] + mu, uv[1] + mv];
            if let Some((c, p)) = sharpness(q[0], q[1])
                && c > k
                && inside(q[0], q[1])
            {
                (k, uv, at) = (c, q, p);
                moved = true;
            }
        }
        if !moved {
            su *= 0.5;
            sv *= 0.5;
        }
    }
    Ok((k > FLAT).then(|| (1.0 / k, at)))
}
