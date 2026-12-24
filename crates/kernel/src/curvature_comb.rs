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
use solidcraft_math::Vec3Geom as _;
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

/// Fewest rows across a face, and stations along each, of the look for its smallest radius.
const RADIUS_GRID: usize = 32;
/// Rows and stations the look takes in each knot span of a spline face, both ways: the first of
/// these with which the whole look has no more stations than beside it, else one. Two show a bend
/// that turns over between one knot and the next, which one in the middle can miss.
const SPAN_STATIONS: [(usize, usize); 3] = [(8, 4096), (4, 4096), (2, 65536)];
/// Peaks of the look, the sharpest first, that the search starts from: this many, or one to every
/// [`CELLS_PER_START`] of its cells where that is more.
const RADIUS_STARTS: usize = 32;
const CELLS_PER_START: usize = 64;
/// A peak under this part of the sharpest curvature reached so far is not climbed.
const WORTH_A_CLIMB: f64 = 0.25;
/// Rounds of the short climb each of them gets, and the part of its piece it closes in to.
const SHORT_CLIMB: (usize, f64) = (40, 1.0 / 16.0);
/// How many of them, the sharpest after that, are climbed to the end, and the most rounds and
/// the part of the face's parameter extent that ends it.
const FULL_CLIMBS: usize = 4;
const FULL_CLIMB: (usize, f64) = (400, 1e-9);
/// Curvatures of two neighbouring stations this close (relative) are one level, not two peaks:
/// a round bends the same all along, up to rounding.
const LEVEL: f64 = 1e-9;
/// Curvatures this small (1/mm) are a face with no bend: no radius.
const FLAT: f64 = 1e-6;
/// How near (mm) a pole of the surface's parameters a point is not read: the partials shrink to
/// nothing there, and the curvature worked out from them is rounding noise.
const POLE_REACH: f64 = 1e-3;

/// The knots strictly inside `[lo, hi]`, each once, in order; those of a closed surface moved by
/// whole periods into it.
fn knots_inside(knots: &[f64], [lo, hi]: [f64; 2], period: Option<f64>) -> Vec<f64> {
    let gap = 1e-9 * (hi - lo);
    let shift = |t: f64| period.filter(|p| *p > 0.0).map_or(t, |p| t + p * ((lo - t) / p).ceil());
    let mut inside: Vec<f64> = knots.iter().map(|t| shift(*t)).filter(|t| *t > lo + gap && *t < hi - gap).collect();
    inside.sort_by(f64::total_cmp);
    inside.dedup_by(|b, a| *b - *a <= gap);
    inside
}

/// `[lo, hi]` cut at `knots` (inside it, in order), and each span into `per_span` equal pieces,
/// or more where they would be longer than a [`RADIUS_GRID`]th of the whole.
fn look_pieces([lo, hi]: [f64; 2], knots: &[f64], per_span: usize) -> Vec<[f64; 2]> {
    let ends = knots.iter().copied().chain([hi]);
    let mut pieces = Vec::new();
    let mut a = lo;
    for b in ends {
        let share = (b - a) / (hi - lo) * RADIUS_GRID as f64;
        let n = per_span.max((share - 1e-6).ceil() as usize);
        let at = |k: usize| a + (b - a) * k as f64 / n as f64;
        pieces.extend((0..n).map(|k| [at(k), at(k + 1)]));
        a = b;
    }
    pieces
}

/// The look's pieces along u and along v over `extent`, whose knot spans `knots` cut
/// ([`SPAN_STATIONS`]).
fn look_grid(extent: [[f64; 2]; 2], knots: &[Vec<f64>; 2]) -> [Vec<[f64; 2]>; 2] {
    let ([u, v], [ku, kv]) = (extent, knots);
    let grid = |per_span| [look_pieces(u, ku, per_span), look_pieces(v, kv, per_span)];
    for (per_span, most) in SPAN_STATIONS {
        let [us, vs] = grid(per_span);
        if us.len().saturating_mul(vs.len()) <= most {
            return [us, vs];
        }
    }
    grid(1)
}

/// The cells of `look` (curvatures in rows of `across`) that no neighbour, corners included, is
/// sharper than, the sharpest first. Of neighbours on one level only the first counts.
fn look_peaks(look: &[(f64, [f64; 2])], across: usize) -> Vec<usize> {
    let beaten = |i: usize, k: f64| {
        let (row, col) = (i / across, i % across);
        (row.saturating_sub(1)..=row + 1).any(|r| {
            (col.saturating_sub(1)..=(col + 1).min(across - 1)).any(|c| {
                let n = r * across + c;
                look.get(n).is_some_and(|(h, _)| n != i && if n < i { *h >= k * (1.0 - LEVEL) } else { *h > k * (1.0 + LEVEL) })
            })
        })
    };
    let mut peaks: Vec<(f64, usize)> =
        look.iter().enumerate().filter(|(i, (k, _))| *k > FLAT && !beaten(*i, *k)).map(|(i, (k, _))| (*k, i)).collect();
    peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
    peaks.into_iter().map(|(_, i)| i).collect()
}

/// A point the search has reached: its curvature, where it is, and the size of the look's piece it
/// set out from.
struct Bend {
    k: f64,
    uv: [f64; 2],
    at: Vec3,
    piece: [f64; 2],
}

/// The smallest radius of curvature the search finds on face `face` of `body`, and where: the
/// largest principal curvature (either sign) it meets on the face's exact surface, from the
/// surface's own derivatives (`scx_surface::Surface::principal_curvatures`, never the display
/// mesh; main's `face_min_radius`, #32050).
///
/// A first look samples the middles of a grid over the face's uv box, in every knot span of a
/// spline ([`look_grid`]), where its trims do not prove them outside; a compass search then climbs
/// from each of the look's peaks ([`RADIUS_STARTS`]), staying inside the face, and the sharpest
/// few are followed until the step is a billionth of the box (#36220). The work is bounded by the
/// look ([`SPAN_STATIONS`]) and the climbs' rounds.
///
/// It is a sampled search, not a proved maximum: the radius is one the face has, but a bend that
/// is narrower than the look's pieces within one knot span can be missed. `None` for a face that
/// does not bend (every curvature under [`FLAT`]) or with no point inside its trims to sample.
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
    let surface = f.surface();
    if matches!(surface, scx_surface::Surface::Plane(_)) {
        return Ok(None);
    }
    let Some(uv) = f.uv_box() else { return Ok(None) };
    let (u0, u1, v0, v1) = (uv.x_min(), uv.x_max(), uv.y_min(), uv.y_max());
    if !(u1 > u0 && v1 > v0 && (u1 - u0).is_finite() && (v1 - v0).is_finite()) {
        return Ok(None);
    }
    let point = |[u, v]: [f64; 2]| {
        let p = surface.point(Point2::new(u, v));
        Vec3::new(p.x, p.y, p.z)
    };
    let poles = poles_of(surface, [[u0, u1], [v0, v1]]);
    let at_pole = |p: Vec3| poles.iter().any(|q| q.dist(p) <= POLE_REACH);
    let inside = |[u, v]: [f64; 2]| f.contains_uv(Point2::new(u, v)).is_some_and(|s| s != UvSide::Outside);
    let sharpness = |[u, v]: [f64; 2]| -> Option<(f64, Vec3)> {
        let [k1, k2] = surface.principal_curvatures(Point2::new(u, v), ABOVE)?;
        let (k, at) = (k1.abs().max(k2.abs()), point([u, v]));
        (k.is_finite() && at.is_finite() && !at_pole(at)).then_some((k, at))
    };
    let [us, vs] = look_grid([[u0, u1], [v0, v1]], &span_knots(surface, [[u0, u1], [v0, v1]]));
    let across = us.len();
    // The curvature at the middle of each cell; a cell with its middle outside the face does not bend.
    let mut look = Vec::with_capacity(across.saturating_mul(vs.len()));
    for [a, b] in &vs {
        if crate::watch::cancelled() {
            return Err(crate::watch::cancelled_error("minimum radius"));
        }
        for [c, d] in &us {
            let q = [0.5 * (c + d), 0.5 * (a + b)];
            let k = if inside(q) { sharpness(q).map_or(0.0, |(k, _)| k) } else { 0.0 };
            look.push((k, q));
        }
    }
    // Close in: try a step each way in u and v, take the sharpest that stays in the face, halve
    // the step when none is sharper.
    let climb = |bend: &mut Bend, rounds: usize, mut step: [f64; 2], stop: [f64; 2]| {
        for _ in 0..rounds {
            let [su, sv] = step;
            if su < stop[0] && sv < stop[1] {
                break;
            }
            let mut moved = false;
            for [mu, mv] in [[su, 0.0], [-su, 0.0], [0.0, sv], [0.0, -sv]] {
                let q = [bend.uv[0] + mu, bend.uv[1] + mv];
                // The trims are asked only of a sharper point.
                if let Some((k, at)) = sharpness(q).filter(|(k, _)| *k > bend.k && inside(q)) {
                    (bend.k, bend.uv, bend.at) = (k, q, at);
                    moved = true;
                }
            }
            if !moved {
                step = [0.5 * su, 0.5 * sv];
            }
        }
    };
    let part = |[u, v]: [f64; 2], of: f64| [u * of, v * of];
    let starts = RADIUS_STARTS.max(look.len() / CELLS_PER_START);
    let mut bends: Vec<Bend> = Vec::new();
    let mut sharpest = 0.0;
    for i in look_peaks(&look, across).into_iter().take(starts) {
        if crate::watch::cancelled() {
            return Err(crate::watch::cancelled_error("minimum radius"));
        }
        let (Some((k, uv)), Some(pu), Some(pv)) = (look.get(i).copied(), us.get(i % across), vs.get(i / across)) else { continue };
        // The sharpest come first: the rest are no nearer.
        if k < sharpest * WORTH_A_CLIMB {
            break;
        }
        let piece = [pu[1] - pu[0], pv[1] - pv[0]];
        let mut bend = Bend { k, uv, at: point(uv), piece };
        climb(&mut bend, SHORT_CLIMB.0, piece, part(piece, SHORT_CLIMB.1));
        sharpest = bend.k.max(sharpest);
        bends.push(bend);
    }
    bends.sort_by(|a, b| b.k.total_cmp(&a.k));
    bends.truncate(FULL_CLIMBS);
    for bend in &mut bends {
        climb(bend, FULL_CLIMB.0, part(bend.piece, SHORT_CLIMB.1), part([u1 - u0, v1 - v0], FULL_CLIMB.1));
    }
    let tightest = bends.into_iter().max_by(|a, b| a.k.total_cmp(&b.k));
    Ok(tightest.filter(|b| b.k > FLAT).map(|b| (1.0 / b.k, b.at)))
}

/// The knots of a spline surface (or of a procedural one's net, in the same parameters) inside
/// `extent`, along u and along v; none for another kind.
fn span_knots(surface: &scx_surface::Surface, [u, v]: [[f64; 2]; 2]) -> [Vec<f64>; 2] {
    use scx_nurbs_surface::ParamAxis;
    let net = match surface {
        scx_surface::Surface::Nurbs(n) => Some(&**n),
        scx_surface::Surface::Procedural(p) => Some(p.net()),
        _ => None,
    };
    let Some(net) = net else { return [Vec::new(), Vec::new()] };
    let domain = surface.domain();
    [knots_inside(net.knots(ParamAxis::U), u, domain.u.period()), knots_inside(net.knots(ParamAxis::V), v, domain.v.period())]
}

/// The points that whole sides of the parameter box collapse to (a surface's poles), by scx's one
/// test of a pole for every kind of surface ([`scx_surface::Surface::collapse`]). A side it can't
/// decide is taken for none.
fn poles_of(surface: &scx_surface::Surface, [[u0, u1], [v0, v1]]: [[f64; 2]; 2]) -> Vec<Vec3> {
    use scx_nurbs_surface::ParamAxis::{U, V};
    [(u0, v0, U), (u0, v1, U), (u0, v0, V), (u1, v0, V)]
        .into_iter()
        .filter_map(|(u, v, along)| {
            let uv = scx_num::vector2d::Point2::new(u, v);
            let p = surface.point(uv);
            let reach = 1e-9 * (1.0 + p.to_vec().length());
            surface.collapse(uv, reach).is_ok_and(|c| c.along(along)).then(|| Vec3::new(p.x, p.y, p.z))
        })
        .collect()
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;

    /// Knots of a clamped cubic with the breaks `breaks`.
    fn cubic(breaks: &[f64]) -> Vec<f64> {
        let (first, last) = (breaks[0], breaks[breaks.len() - 1]);
        [vec![first; 3], breaks.to_vec(), vec![last; 3]].concat()
    }

    /// The breaks 0, 1, … `n`.
    fn whole(n: usize) -> Vec<f64> {
        (0..=n).map(|k| k as f64).collect()
    }

    /// One B-spline face, the graph `z = f(x) + g(y)` over `trim` in x and [0, 8] in y, with u = x
    /// and v = y (the controls stand at the knots' averages), in unit spans along y.
    ///
    /// `f` is a cubic spline over `breaks` with the one control of each of `bumps` (the break it
    /// is centred on, its height) off zero, and `g = 0.05 (y − 4)²`. Where the breaks round a bump
    /// are `h` apart, `f″` is piecewise linear with its extreme `−2a/h²` at the bump's centre,
    /// where `f′ = 0`. A graph's principal curvatures are at most the largest entry of its
    /// (diagonal) Hessian, `max(|f″|, |g″|)`, and reach it where the slope is zero. So the face's
    /// largest curvature is `2a/h²` of its sharpest bump inside the trim (over g″ = 0.1), at that
    /// bump's centre and y = 4 and nowhere else, at the height `f = 2a/3`.
    ///
    /// The trim's ends are breaks where `f` is zero.
    fn graph(breaks: &[f64], bumps: &[(usize, f64)], trim: [f64; 2]) -> Body {
        let (ku, kv) = (cubic(breaks), cubic(&whole(8)));
        let mean = |k: &[f64], i: usize| (k[i + 1] + k[i + 2] + k[i + 3]) / 3.0;
        let xs: Vec<[f64; 2]> =
            (0..ku.len() - 4).map(|i| [mean(&ku, i), bumps.iter().filter(|(at, _)| at + 1 == i).map(|(_, a)| *a).sum()]).collect();
        // The blossom of 0.05 (y − 4)².
        let ys: Vec<[f64; 2]> = (0..kv.len() - 4)
            .map(|j| {
                let [p, q, r] = [kv[j + 1], kv[j + 2], kv[j + 3]].map(|t| t - 4.0);
                [mean(&kv, j), 0.05 * (p * q + q * r + r * p) / 3.0]
            })
            .collect();
        let points: Vec<Vec3> = ys.iter().flat_map(|y| xs.iter().map(|x| Vec3::new(x[0], y[0], x[1] + y[1]))).collect();
        let weights = vec![1.0; points.len()];
        let surface = solidcraft_geom::bspline::NurbsSurface::new([3, 3], [ku, kv], &points, &weights).unwrap();
        let ([x0, x1], y1) = (trim, 8.0);
        crate::nurbs_region_sheet(&surface, &[vec![[x0, 0.0], [x1, 0.0], [x1, y1], [x0, y1]]]).unwrap()
    }

    /// The radius read on the face, and that its place is (`x`, 4, `z`) and the radius `want`.
    fn reads(body: &Body, want: f64, x: f64, z: f64) {
        let (r, at) = face_min_radius(body, 0).unwrap().unwrap();
        assert!((r - want).abs() < 1e-6 * want, "radius {r} at {at:?}, not {want}");
        assert!(at.dist(Vec3::new(x, 4.0, z)) < 1e-5, "{at:?}, not ({x}, 4, {z})");
    }

    /// Two bends of 1 mm (at x = 21) and 1.5 mm (at x = 44) on one face of 64 spans: the 1 mm one
    /// is read (#36107). 32 even stations stand on every other knot, so on the wider bend's
    /// centre and a whole span off the tighter one's, where the face bends less: a search from
    /// the sharpest station alone read 1.5.
    #[test]
    fn the_tighter_of_two_bends_is_read() {
        reads(&graph(&whole(64), &[(21, 0.5), (44, 1.0 / 3.0)], [0.0, 64.0]), 1.0, 21.0, 1.0 / 3.0);
    }

    /// The same face cut at x = 30: the tighter bend is on the surface but not on the face, so the
    /// other one is its smallest radius; cut the other way, the tighter one stays.
    #[test]
    fn a_bend_the_trim_cuts_away_is_not_read() {
        let bumps = [(21, 0.5), (44, 1.0 / 3.0)];
        reads(&graph(&whole(64), &bumps, [30.0, 64.0]), 1.5, 44.0, 2.0 / 9.0);
        reads(&graph(&whole(64), &bumps, [0.0, 30.0]), 1.0, 21.0, 1.0 / 3.0);
    }

    /// A bend in spans of 0.03 mm, all of it between two of 32 even stations over the face, is
    /// read: every knot span has its own.
    #[test]
    fn a_bend_in_short_knot_spans_is_read() {
        let breaks = [0.0, 1.0, 2.0, 3.0, 4.0, 4.31, 4.34, 4.37, 4.4, 4.43, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0, 16.0];
        // 2a/h² = 1 at 4.37 (break 7), 2/3 at 12 (break 17).
        let short = 0.5 * 0.03 * 0.03;
        reads(&graph(&breaks, &[(7, short), (17, 1.0 / 3.0)], [0.0, 16.0]), 1.0, 4.37, 2.0 * short / 3.0);
    }

    /// The look takes every knot span, with fewer stations to each the more there are, down to one.
    #[test]
    fn the_look_takes_every_span_within_its_budget() {
        for (n, stations) in [(1, 32 * 32), (4, 32 * 32), (8, 64 * 64), (10, 40 * 40), (100, 200 * 200), (300, 300 * 300)] {
            let breaks = whole(n);
            let extent = [0.0, n as f64];
            let knots = knots_inside(&cubic(&breaks), extent, None);
            assert_eq!(knots.len(), n - 1);
            let [us, vs] = look_grid([extent; 2], &[knots.clone(), knots]);
            assert_eq!(us.len() * vs.len(), stations, "{n} spans each way");
            assert!(breaks.windows(2).all(|s| us.iter().any(|p| p[0] >= s[0] - 1e-9 && p[1] <= s[1] + 1e-9)), "{n} spans each way");
        }
        // A closed surface's knots, seen from a face that starts elsewhere round it.
        assert_eq!(knots_inside(&whole(4), [2.5, 6.5], Some(4.0)), [3.0, 4.0, 5.0, 6.0]);
    }

    /// A sphere's parameters collapse at its poles, where a curvature worked out from them can be
    /// rounding noise: it is not taken for a bend.
    #[test]
    fn a_pole_is_not_read_as_a_bend() {
        let ball = crate::sphere(Vec3::new(100.0, 0.0, 50.0), 10.0).unwrap();
        for face in 0..ball.face_count() {
            let (r, _) = face_min_radius(&ball, face).unwrap().unwrap();
            assert!((r - 10.0).abs() < 1e-8, "face {face}: {r}");
        }
    }

    /// The curvature-continuous rounds and corner patch of a box, faces with several bends (#36107):
    /// the radius read on each is no larger than that at any point of the face on a grid of 150 by
    /// 150, each a radius the face has.
    #[test]
    fn no_point_of_a_g2_corner_bends_tighter_than_the_radius_read() {
        use scx_num::vector2d::Point2;
        const ABOVE: [scx_nurbs::Approach; 2] = [scx_nurbs::Approach::Above, scx_nurbs::Approach::Above];
        let block = crate::box_solid(Vec3::ZERO, Vec3::new(60.0, 40.0, 20.0)).unwrap();
        let edges = [Vec3::new(30.0, 40.0, 20.0), Vec3::new(60.0, 20.0, 20.0), Vec3::new(60.0, 40.0, 10.0)];
        let body = crate::fillet_g2_corners(&block, &edges, 5.0, &[]).unwrap();
        let mut bent = 0;
        for face in 0..body.face_count() {
            let f = body.scx().unwrap().face(body.face_id(face).unwrap()).unwrap();
            if matches!(f.surface(), scx_surface::Surface::Plane(_)) {
                continue;
            }
            bent += 1;
            let (r, _) = face_min_radius(&body, face).unwrap().unwrap();
            let uv = f.uv_box().unwrap();
            let mut tightest = f64::INFINITY;
            for row in 0..150 {
                let v = uv.y_min() + (uv.y_max() - uv.y_min()) * (f64::from(row) + 0.5) / 150.0;
                for k in 0..150 {
                    let q = Point2::new(uv.x_min() + (uv.x_max() - uv.x_min()) * (f64::from(k) + 0.5) / 150.0, v);
                    if f.contains_uv(q) == Some(scx_brep::UvSide::Inside) {
                        let [k1, k2] = f.surface().principal_curvatures(q, ABOVE).unwrap();
                        tightest = tightest.min(1.0 / k1.abs().max(k2.abs()));
                    }
                }
            }
            assert!(r <= tightest * (1.0 + 1e-9), "face {face}: {r} read, {tightest} on the grid");
        }
        assert!(bent >= 4, "three rounds and a patch: {bent}");
    }
}
