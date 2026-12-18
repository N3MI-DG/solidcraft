//! An SVG path's filled shape where its outline crosses itself (decision 62): the path is read as
//! a browser fills it, by its fill rule (`fill-rule`: `nonzero`, the default, or `evenodd`), and
//! what reaches the sketch is the boundary of that shape, simple loops that do not cross.
//!
//! 1. The path's pieces are put end to end in its subpaths (a clockwise arc is read the way the
//!    path runs). Every subpath must close, or the path is left as drawn.
//! 2. Each cubic that loops over itself is cut between its two passes through its double point,
//!    so no piece crosses itself.
//! 3. Every pair of pieces is crossed by scx's exact crossings
//!    ([`solidcraft_kernel::curves::planar_meets`]); each piece is cut where it meets another,
//!    the exact part between two cuts kept (a cubic stays a cubic, an arc an arc).
//! 4. The parts make a planar arrangement. Its faces are traced, and each face's winding number
//!    is found from its neighbours across each part (one more on a part's left than on its
//!    right, as the path runs), starting from the outside of each connected group of parts,
//!    whose winding about the other groups is scx's ([`solidcraft_kernel::curves::planar_winding`]).
//! 5. A face is filled when the fill rule says so of its winding number. The parts with a filled
//!    face on one side only are the boundary: each is walked into loops with the filled side on
//!    its left, turning as tightly as it can at a vertex, so two filled faces that touch only at
//!    a point are two loops meeting there. Parts between two filled faces (nonzero's overlapping
//!    lobes) and parts between two empty ones are left out.
//!
//! A path that does not cross or touch itself is left as drawn, and so is a piece of another
//! kind. One that crosses or touches itself and that this cannot settle is left as drawn with a
//! warning ([`FillWarning`]): a subpath that does not close, pieces that run along each other, a
//! crossing or a winding scx cannot decide, a curve kept as drawn with its own warning, or more
//! than [`MAX_PIECES`] pieces (too many to cross every pair, so not checked at all).

use solidcraft_geom::prelude::*;
use solidcraft_kernel::curves::{planar_meets, planar_winding};
use solidcraft_math::det::DetMath as _;
use solidcraft_values::{Seg2, Vec2};
use std::collections::HashMap;
use std::f64::consts::TAU;

use crate::sketch2d::Geom2;

/// How an SVG path says which areas its outline fills (`fill-rule`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum FillRule {
    /// A point is inside where the outline winds about it any number of times but none.
    #[default]
    NonZero,
    /// A point is inside where the outline winds about it an odd number of times.
    EvenOdd,
}

impl FillRule {
    fn fills(self, winding: i64) -> bool {
        match self {
            FillRule::NonZero => winding != 0,
            FillRule::EvenOdd => winding % 2 != 0,
        }
    }
}

/// How far apart (mm) the ends of consecutive pieces of a path may be and still join.
const JOIN: f64 = 1e-7;
/// How far apart (mm) two meets may be and still be one vertex of the arrangement: the sketch's
/// own merge distance.
const VERTEX: f64 = 1e-6;
/// The most pieces of one path resolved: every pair is crossed.
const MAX_PIECES: usize = 4096;

/// A piece of the path, in the way the path runs, with its two ends as given.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Piece {
    pub(crate) seg: Seg2,
    pub(crate) from: Vec2,
    pub(crate) to: Vec2,
}

impl Piece {
    fn reversed(self) -> Piece {
        Piece { seg: self.seg.reversed(), from: self.to, to: self.from }
    }
}

/// The piece of the sketch geometry `g`, as drawn; `None` for one this does not read.
fn piece_of(g: &Geom2) -> Option<Piece> {
    let (seg, from, to) = match g {
        Geom2::Line(a, b) => (Seg2::Line { a: *a, b: *b }, *a, *b),
        Geom2::Spline { pts, control: true, degree: 3 } => {
            let [p0, p1, p2, p3] = pts.as_slice() else { return None };
            (Seg2::Cubic { p0: *p0, p1: *p1, p2: *p2, p3: *p3 }, *p0, *p3)
        }
        Geom2::Conic { a, apex, b, rho } if *rho > 0.0 && *rho < 1.0 => (Seg2::Conic { a: *a, apex: *apex, b: *b, w: rho / (1.0 - rho) }, *a, *b),
        Geom2::Arc { c, a, b } => {
            let radius = a.dist(*c);
            let start = (*a - *c).angle();
            let sweep = ((*b - *c).angle() - start).rem_euclid(TAU);
            if !(radius > 0.0 && sweep > 0.0) {
                return None;
            }
            (Seg2::Arc { center: *c, radius, start, sweep }, *a, *b)
        }
        _ => return None,
    };
    let finite = |p: Vec2| p.x.is_finite() && p.y.is_finite();
    (finite(from) && finite(to)).then_some(Piece { seg, from, to })
}

/// The path's pieces as its subpaths, each piece the way the path runs (`backwards`: the pieces
/// given against it, its clockwise arcs); `None` when a piece is of a kind this does not read.
fn subpaths(geometry: &[Geom2], backwards: &[bool]) -> Option<Vec<Vec<Piece>>> {
    let pieces: Vec<Piece> = geometry
        .iter()
        .enumerate()
        .map(|(i, g)| piece_of(g).map(|p| if backwards.get(i).copied().unwrap_or(false) { p.reversed() } else { p }))
        .collect::<Option<_>>()?;
    let mut out: Vec<Vec<Piece>> = Vec::new();
    let mut chain: Vec<Piece> = Vec::new();
    let near = |a: Vec2, b: Vec2| a.dist(b) <= JOIN;
    for p in &pieces {
        if chain.last().is_some_and(|last| !near(last.to, p.from)) {
            out.push(std::mem::take(&mut chain));
        }
        chain.push(*p);
    }
    if !chain.is_empty() {
        out.push(chain);
    }
    Some(out)
}

/// Whether every subpath closes.
fn all_closed(subpaths: &[Vec<Piece>]) -> bool {
    subpaths.iter().all(|c| matches!((c.first(), c.last()), (Some(f), Some(l)) if f.from.dist(l.to) <= JOIN))
}

/// Why a filled path that crosses or touches itself, or may, comes in as drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FillUnsettled {
    /// A subpath of it does not close.
    Open,
    /// Pieces of it run along each other.
    Overlap,
    /// Where it crosses itself, or how often it winds about an area, could not be decided.
    Undecided,
    /// It has more than [`MAX_PIECES`] pieces: whether it crosses itself was not checked.
    TooMany,
    /// A curve of it is kept as drawn with a curve warning of its own.
    CurveKept,
}

/// A filled path of an imported drawing that crosses or touches itself, or may, and comes in as
/// drawn because its filled shape could not be settled (decision 62): a profile made from it may
/// be refused, or not be the area the drawing shows filled.
#[derive(Clone, Debug, PartialEq)]
pub struct FillWarning {
    /// The number of the path's first curve or line among the drawing's imported ones, from 1.
    pub number: usize,
    /// Where the path starts, in the drawing's millimetres.
    pub at: Vec2,
    /// Why its fill could not be settled.
    pub why: FillUnsettled,
}

impl std::fmt::Display for FillWarning {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let (n, a) = (self.number, self.at);
        write!(f, "the filled path from curve {n} of the drawing, at ({:.4}, {:.4}) mm, ", a.x, a.y)?;
        f.write_str(match self.why {
            FillUnsettled::Open => "crosses or touches itself, but a part of it does not close",
            FillUnsettled::Overlap => "has pieces that run along each other",
            FillUnsettled::Undecided => "crosses or touches itself, and where it does, or which areas it fills, could not be decided exactly",
            FillUnsettled::TooMany => "has more than 4096 pieces, too many to check whether it crosses itself",
            FillUnsettled::CurveKept => "crosses or touches itself through a curve kept as drawn with a warning",
        })?;
        f.write_str(": it comes in as drawn, not as the area its fill rule fills, so a profile made from it may be refused or differ from the drawing. Redraw it as separate shapes that do not cross")
    }
}

/// What a filled path comes in as.
pub(crate) enum Fill {
    /// As drawn: it does not cross or touch itself (or has a piece of a kind this does not read).
    AsDrawn,
    /// The boundary loops of its filled shape.
    Loops(Vec<Vec<Piece>>),
    /// As drawn, with a warning: it crosses or touches itself (or may), and its fill could not be
    /// settled.
    Unsettled(FillUnsettled),
}

/// Whether the path drawn by `geometry` (as [`filled_loops`] reads it) crosses or touches
/// itself anywhere but where one piece runs on into the next.
pub(crate) fn crosses_itself(geometry: &[Geom2], backwards: &[bool]) -> Result<bool, FillUnsettled> {
    let Some(subs) = subpaths(geometry, backwards) else { return Ok(false) };
    crossing(&subs)
}

fn crossing(subs: &[Vec<Piece>]) -> Result<bool, FillUnsettled> {
    // Each piece with its subpath and its place in it.
    let pieces: Vec<(Piece, usize, usize)> = subs.iter().enumerate().flat_map(|(k, s)| s.iter().enumerate().map(move |(i, p)| (*p, k, i))).collect();
    if pieces.len() > MAX_PIECES {
        return Err(FillUnsettled::TooMany);
    }
    if pieces.iter().any(|(p, ..)| matches!(p.seg, Seg2::Cubic { p0, p1, p2, p3 } if loop_cut([p0, p1, p2, p3]).is_some())) {
        return Ok(true);
    }
    let boxes: Vec<[f64; 4]> = pieces.iter().map(|(p, ..)| bounds(&p.seg)).collect();
    for (i, (a, ka, ia)) in pieces.iter().enumerate() {
        for (j, (b, kb, ib)) in pieces.iter().enumerate().skip(i + 1) {
            let (Some(ba), Some(bb)) = (boxes.get(i), boxes.get(j)) else { return Err(FillUnsettled::Undecided) };
            if !boxes_meet(ba, bb) {
                continue;
            }
            let met = planar_meets(&a.seg, &b.seg).map_err(|_| FillUnsettled::Undecided)?;
            if met.overlap {
                return Ok(true);
            }
            // Where one piece runs on into the next of its subpath (the last into the first in a
            // closed one) they share that end and no more.
            let same = ka == kb;
            let on = same && *ib == ia + 1;
            let round = same && *ia == 0 && subs.get(*ka).is_some_and(|sub| *ib + 1 == sub.len() && all_closed(std::slice::from_ref(sub)));
            let joint =
                |m: Vec2| (on && m.dist(a.to) <= VERTEX && m.dist(b.from) <= VERTEX) || (round && m.dist(a.from) <= VERTEX && m.dist(b.to) <= VERTEX);
            if met.meets.iter().any(|m| !joint(m.at)) {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// What the filled path drawn by `geometry` comes in as under `rule` ([`Fill`]).
pub(crate) fn fill_of(geometry: &[Geom2], backwards: &[bool], rule: FillRule) -> Fill {
    let Some(subs) = subpaths(geometry, backwards) else { return Fill::AsDrawn };
    if !all_closed(&subs) {
        return match crossing(&subs) {
            Ok(false) => Fill::AsDrawn,
            Ok(true) => Fill::Unsettled(FillUnsettled::Open),
            Err(why) => Fill::Unsettled(why),
        };
    }
    let (mut why, mut simple) = (FillUnsettled::Undecided, false);
    match filled_loops(subs, rule, &mut why, &mut simple) {
        Some(loops) => Fill::Loops(loops),
        None if simple => Fill::AsDrawn,
        None => Fill::Unsettled(why),
    }
}

/// Where the cubic `p` passes its double point between the two passes, if it loops over itself
/// there: half way between the parameters of its two passes. From the cubic's polynomial form
/// `a t^3 + b t^2 + c t + d`: two parameters `s != t` at one point give
/// `a (s^2 + s t + t^2) + b (s + t) + c = 0`, so `s + t = -(a x c) / (a x b)`.
fn loop_cut(p: [Vec2; 4]) -> Option<f64> {
    let [p0, p1, p2, p3] = p;
    let a = (p3 - p0) + (p1 - p2) * 3.0;
    let b = (p0 - p1 * 2.0 + p2) * 3.0;
    let c = (p1 - p0) * 3.0;
    let (axb, axc, aa) = (a.cross(b), a.cross(c), a.len2());
    if !(axb.abs() > 0.0 && aa > 0.0) {
        return None;
    }
    let sum = -axc / axb;
    let product = sum * sum + (b * sum + c).dot(a) / aa;
    let disc = sum * sum - 4.0 * product;
    if !(disc > 0.0 && sum.is_finite()) {
        return None;
    }
    let half = 0.5 * disc.sqrt();
    let (s, t) = (0.5 * sum - half, 0.5 * sum + half);
    (s > 0.0 && t < 1.0).then_some(0.5 * sum)
}

/// A box round a piece, its control points' for a curve (which hold it).
fn bounds(seg: &Seg2) -> [f64; 4] {
    let pts: Vec<Vec2> = match *seg {
        Seg2::Line { a, b } => vec![a, b],
        Seg2::Cubic { p0, p1, p2, p3 } => vec![p0, p1, p2, p3],
        Seg2::Conic { a, apex, b, .. } => vec![a, apex, b],
        Seg2::Arc { center, radius, .. } => vec![center - Vec2::new(radius, radius), center + Vec2::new(radius, radius)],
        Seg2::Bezier { .. } => vec![seg.start(), seg.end()],
    };
    pts.iter().fold([f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY], |b, p| {
        [b[0].min(p.x), b[1].max(p.x), b[2].min(p.y), b[3].max(p.y)]
    })
}

fn boxes_meet(a: &[f64; 4], b: &[f64; 4]) -> bool {
    a[0] <= b[1] + VERTEX && b[0] <= a[1] + VERTEX && a[2] <= b[3] + VERTEX && b[2] <= a[3] + VERTEX
}

/// The arrangement's vertices, found by position: points within [`VERTEX`] are one.
#[derive(Default)]
struct Vertices {
    at: Vec<Vec2>,
    grid: HashMap<(i64, i64), Vec<usize>>,
}

impl Vertices {
    fn cell(p: Vec2) -> (i64, i64) {
        ((p.x / VERTEX).floor() as i64, (p.y / VERTEX).floor() as i64)
    }
    fn of(&mut self, p: Vec2) -> usize {
        let (cx, cy) = Self::cell(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(found) = self
                    .grid
                    .get(&(cx.saturating_add(dx), cy.saturating_add(dy)))
                    .and_then(|v| v.iter().find(|&&i| self.at.get(i).is_some_and(|q| q.dist(p) <= VERTEX)))
                {
                    return *found;
                }
            }
        }
        self.at.push(p);
        let i = self.at.len() - 1;
        self.grid.entry((cx, cy)).or_default().push(i);
        i
    }
}

/// One part of the arrangement: an exact part of a piece between two vertices, the way the path
/// runs.
struct Edge {
    seg: Seg2,
    from: usize,
    to: usize,
}

/// Half-edge `h` of edge `h / 2`: even the way the path runs, odd against it.
fn half_seg(edges: &[Edge], h: usize) -> Option<Seg2> {
    let e = edges.get(h / 2)?;
    Some(if h.is_multiple_of(2) { e.seg } else { e.seg.reversed() })
}

fn half_ends(edges: &[Edge], h: usize) -> Option<(usize, usize)> {
    let e = edges.get(h / 2)?;
    Some(if h.is_multiple_of(2) { (e.from, e.to) } else { (e.to, e.from) })
}

/// The direction a half-edge leaves its start in (radians, 0 to a turn), and its curvature there
/// (positive turning left), which orders two that leave the same way.
fn leaving(seg: &Seg2) -> Option<(f64, f64)> {
    let d = seg.derivatives(0.0, 3)?;
    let (d1, d2) = (*d.first()?, *d.get(1)?);
    let dir = d.iter().copied().find(|v| v.len2() > 0.0)?;
    let k = if d1.len2() > 0.0 { d1.cross(d2) / d1.len().det_powi(3) } else { 0.0 };
    Some((dir.y.det_atan2(dir.x).rem_euclid(TAU), k))
}

/// The filled shape of the path whose closed `subpaths` are given (each piece the way the path
/// runs) under `rule`: the boundary loops, each with the filled side on its left. `None` leaves
/// the path as drawn: `simple` set where it does not cross or touch itself, else `why` says why
/// it cannot be settled (left `Undecided` where the arrangement does not close up).
fn filled_loops(subpaths: Vec<Vec<Piece>>, rule: FillRule, why: &mut FillUnsettled, simple: &mut bool) -> Option<Vec<Vec<Piece>>> {
    // No piece crosses itself: a looping cubic is two.
    let mut pieces: Vec<(Piece, usize)> = Vec::new();
    for (k, sub) in subpaths.iter().enumerate() {
        for p in sub {
            if let Seg2::Cubic { p0, p1, p2, p3 } = p.seg
                && let Some(t) = loop_cut([p0, p1, p2, p3])
            {
                let (a, b) = p.seg.split_at(t);
                let m = a.end();
                pieces.push((Piece { seg: a, from: p.from, to: m }, k));
                pieces.push((Piece { seg: b, from: m, to: p.to }, k));
            } else {
                pieces.push((*p, k));
            }
        }
    }
    if pieces.len() > MAX_PIECES {
        *why = FillUnsettled::TooMany;
        return None;
    }
    let mut vertices = Vertices::default();
    let mut ends: Vec<(usize, usize)> = Vec::with_capacity(pieces.len());
    for (p, _) in &pieces {
        ends.push((vertices.of(p.from), vertices.of(p.to)));
    }
    // Every meet of two pieces, as a cut of each.
    let mut cuts: Vec<Vec<(f64, usize)>> = vec![Vec::new(); pieces.len()];
    let boxes: Vec<[f64; 4]> = pieces.iter().map(|(p, _)| bounds(&p.seg)).collect();
    for i in 0..pieces.len() {
        for j in i + 1..pieces.len() {
            if !boxes_meet(boxes.get(i)?, boxes.get(j)?) {
                continue;
            }
            let met = planar_meets(&pieces.get(i)?.0.seg, &pieces.get(j)?.0.seg).ok()?;
            if met.overlap {
                *why = FillUnsettled::Overlap;
                return None;
            }
            for m in met.meets {
                let v = vertices.of(m.at);
                cuts.get_mut(i)?.push((m.a, v));
                cuts.get_mut(j)?.push((m.b, v));
            }
        }
    }
    // Each piece cut into its parts between vertices.
    let mut edges: Vec<Edge> = Vec::new();
    for (i, (p, _)) in pieces.iter().enumerate() {
        let (from, to) = *ends.get(i)?;
        let mut at: Vec<(f64, usize)> = vec![(0.0, from)];
        let mut inner: Vec<(f64, usize)> = cuts.get(i)?.iter().copied().filter(|(t, _)| *t > 0.0 && *t < 1.0).collect();
        inner.sort_by(|a, b| a.0.total_cmp(&b.0));
        at.extend(inner);
        at.push((1.0, to));
        // Runs of one vertex are one cut: at an end where they hold one, else at the first.
        let mut kept: Vec<(f64, usize)> = Vec::new();
        for (t, v) in at {
            match kept.last_mut() {
                Some(last) if last.1 == v => {
                    // What is skipped must be no more than the vertex itself.
                    let mid = p.seg.point_at(0.5 * (last.0 + t));
                    if mid.dist(*vertices.at.get(v)?) > 10.0 * VERTEX {
                        return None;
                    }
                    if t >= 1.0 {
                        last.0 = 1.0;
                    }
                }
                _ => kept.push((t, v)),
            }
        }
        for w in kept.windows(2) {
            let [(t0, a), (t1, b)] = w else { continue };
            if a == b || t1 <= t0 {
                return None;
            }
            edges.push(Edge { seg: p.seg.part(*t0, *t1), from: *a, to: *b });
        }
    }
    // The half-edges leaving each vertex, counter-clockwise.
    let n_half = 2 * edges.len();
    let mut out: Vec<Vec<usize>> = vec![Vec::new(); vertices.at.len()];
    for h in 0..n_half {
        let (from, _) = half_ends(&edges, h)?;
        out.get_mut(from)?.push(h);
    }
    // A path that neither crosses nor touches itself is left as drawn.
    if out.iter().all(|o| o.len() == 2) && edges.len() == pieces.len() {
        *simple = true;
        return None;
    }
    let mut place = vec![0usize; n_half];
    for list in &mut out {
        let mut keyed: Vec<(f64, f64, usize)> = Vec::with_capacity(list.len());
        for &h in list.iter() {
            let (angle, k) = leaving(&half_seg(&edges, h)?)?;
            keyed.push((angle, k, h));
        }
        keyed.sort_by(|a, b| a.0.total_cmp(&b.0));
        // Half-edges leaving the same way are ordered by their curvature: the one turning more
        // to the left is further counter-clockwise.
        let mut s = 0;
        while s < keyed.len() {
            let mut e = s + 1;
            while e < keyed.len() && keyed.get(e)?.0 - keyed.get(e - 1)?.0 <= 1e-9 {
                e += 1;
            }
            keyed.get_mut(s..e)?.sort_by(|a, b| a.1.total_cmp(&b.1));
            s = e;
        }
        *list = keyed.into_iter().map(|(_, _, h)| h).collect();
        for (i, &h) in list.iter().enumerate() {
            *place.get_mut(h)? = i;
        }
    }
    // The next half-edge round the face on a half-edge's left: at its end, the first leaving it
    // clockwise from the way back.
    let next_of = |h: usize| -> Option<usize> {
        let (_, v) = half_ends(&edges, h)?;
        let list = out.get(v)?;
        let back = *place.get(h ^ 1)?;
        list.get((back + list.len() - 1) % list.len()).copied()
    };
    let mut face = vec![usize::MAX; n_half];
    let mut areas: Vec<f64> = Vec::new();
    for h0 in 0..n_half {
        if *face.get(h0)? != usize::MAX {
            continue;
        }
        let f = areas.len();
        let (mut h, mut area) = (h0, 0.0);
        for _ in 0..=n_half {
            *face.get_mut(h)? = f;
            area += half_seg(&edges, h)?.area_term();
            h = next_of(h)?;
            if h == h0 {
                break;
            }
        }
        if h != h0 {
            return None;
        }
        areas.push(area);
    }
    // Connected groups of parts, by their vertices.
    let mut group: Vec<usize> = (0..vertices.at.len()).collect();
    fn root(g: &mut [usize], mut i: usize) -> usize {
        while let Some(&p) = g.get(i) {
            if p == i {
                break;
            }
            let up = g.get(p).copied().unwrap_or(p);
            if let Some(x) = g.get_mut(i) {
                *x = up;
            }
            i = p;
        }
        i
    }
    for e in &edges {
        let (a, b) = (root(&mut group, e.from), root(&mut group, e.to));
        if let Some(x) = group.get_mut(a) {
            *x = b;
        }
    }
    // The half-edges round each face.
    let mut rounds: Vec<Vec<usize>> = vec![Vec::new(); areas.len()];
    for (h, &f) in face.iter().enumerate() {
        rounds.get_mut(f)?.push(h);
    }
    let mut groups: Vec<usize> = Vec::new();
    let mut face_group: Vec<usize> = Vec::with_capacity(areas.len());
    for f in 0..areas.len() {
        let h = *rounds.get(f)?.first()?;
        let g = root(&mut group, half_ends(&edges, h)?.0);
        if !groups.contains(&g) {
            groups.push(g);
        }
        face_group.push(g);
    }
    // Each face's winding number, from the outside of its group across each part.
    let mut winding: Vec<Option<i64>> = vec![None; areas.len()];
    let subpath_group: Vec<usize> =
        subpaths.iter().map(|s| s.first().map(|p| root(&mut group, vertices.of_existing(p.from))).unwrap_or(usize::MAX)).collect();
    for &g in &groups {
        // The outside: the group's face of least (most negative) area, traced clockwise.
        let outer = (0..areas.len())
            .filter(|&f| face_group.get(f) == Some(&g))
            .min_by(|&a, &b| areas.get(a).copied().unwrap_or(0.0).total_cmp(&areas.get(b).copied().unwrap_or(0.0)))?;
        let around = if groups.len() == 1 {
            0
        } else {
            let at = *vertices.at.get(g)?;
            let others: Vec<Seg2> =
                subpaths.iter().zip(&subpath_group).filter(|(_, sg)| **sg != g).flat_map(|(s, _)| s.iter().map(|p| p.seg)).collect();
            planar_winding(&others, at)?
        };
        *winding.get_mut(outer)? = Some(around);
        let mut queue = vec![outer];
        while let Some(f) = queue.pop() {
            let w = (*winding.get(f)?)?;
            for &h in rounds.get(f)? {
                // One more on a part's left than on its right, as the path runs.
                let across = *face.get(h ^ 1)?;
                let there = if h.is_multiple_of(2) { w - 1 } else { w + 1 };
                match *winding.get(across)? {
                    Some(x) if x != there => return None,
                    Some(_) => {}
                    None => {
                        *winding.get_mut(across)? = Some(there);
                        queue.push(across);
                    }
                }
            }
        }
    }
    let filled: Vec<bool> = winding.iter().map(|w| w.is_some_and(|w| rule.fills(w))).collect();
    if winding.iter().any(Option::is_none) {
        return None;
    }
    let boundary = |h: usize| -> bool {
        let (f, g) = (face.get(h).copied().unwrap_or(usize::MAX), face.get(h ^ 1).copied().unwrap_or(usize::MAX));
        filled.get(f).copied().unwrap_or(false) && !filled.get(g).copied().unwrap_or(false)
    };
    // The boundary walked into loops, turning as tightly as it can at each vertex.
    let mut used = vec![false; n_half];
    let mut loops: Vec<Vec<Piece>> = Vec::new();
    for h0 in 0..n_half {
        if !boundary(h0) || *used.get(h0)? {
            continue;
        }
        let mut lp = Vec::new();
        let mut h = h0;
        for _ in 0..=n_half {
            *used.get_mut(h)? = true;
            let (a, b) = half_ends(&edges, h)?;
            lp.push(Piece { seg: half_seg(&edges, h)?, from: *vertices.at.get(a)?, to: *vertices.at.get(b)? });
            let list = out.get(b)?;
            let back = *place.get(h ^ 1)?;
            let n = list.len();
            h = (1..=n).map(|i| list.get((back + n - i) % n).copied()).find(|g| g.is_some_and(boundary))??;
            if h == h0 {
                break;
            }
        }
        if h != h0 {
            return None;
        }
        loops.push(lp);
    }
    Some(loops)
}

impl Vertices {
    /// The vertex at `p`, which is one already found.
    fn of_existing(&self, p: Vec2) -> usize {
        let (cx, cy) = Self::cell(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(found) = self
                    .grid
                    .get(&(cx.saturating_add(dx), cy.saturating_add(dy)))
                    .and_then(|v| v.iter().find(|&&i| self.at.get(i).is_some_and(|q| q.dist(p) <= VERTEX)))
                {
                    return *found;
                }
            }
        }
        usize::MAX
    }
}
