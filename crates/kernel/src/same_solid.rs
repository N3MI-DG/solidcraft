//! Whether two solids are the same region of space (decision 97, PF6091): what an open asks of a
//! body another build saved and this build rebuilt. One geometric criterion, on scx's queries:
//!
//! - **Mutual coverage of the trimmed boundaries.** Every face of each body is probed along scx's
//!   iso lines cut to its trims (`TrimmedFace::v_spans`, `iso_pieces`), the lines' ends on its
//!   boundary included, and each probe must lie on the other body's faces as trimmed, found
//!   through its box tree (`pick_at`), within the probe's local tolerance. Each body traverses
//!   its own faces, so a face only one of them has is probed.
//! - **Modulo artificial partitions.** Which face of the other body holds a probe may change
//!   along a line (a smooth wall cut elsewhere, an extra seam): between two probes held by faces
//!   that share none, the line is halved until a probe is held by faces of both sides, so the
//!   change of face is followed down to where the two faces meet (bounded subdivision on the
//!   differences); a probe there that no face holds is a difference.
//! - **Physical boundaries.** An edge across which the faces turn (scx does not prove them
//!   tangent within `scx_surface::CREASE`), or with other than two faces, is a physical edge:
//!   its points (`edge_samples`) must lie on the other body's physical edges, the change from one
//!   edge to the next followed as on faces, or lie within a corner's own recorded tolerance of one
//!   of the other body's corners (0.60.2 records 1.2e-4 mm at the corner it cut 0.06 µm short of
//!   the slot's side), or else the other body's faces within reach must turn
//!   there as the edge's faces do (each of them continued by one of the other's, their normals
//!   proved within `scx_surface::CREASE` along the edge about the point, `tangent_between`): where
//!   a slot's side meets a bore at its tangent point, one kernel's corner may sit a little way
//!   along a sliver thinner than the tolerance from the other's, or the crease fade into the
//!   tangent join. A smooth
//!   edge (tangent faces, a seam, a split of one surface) is a partition and may lie anywhere on
//!   the other body's faces.
//! - **Components and cavities.** The shells whose faces hold each body's probes must pair off
//!   one to one, and their regions with them: a cavity filled, two pieces fused or split differ.
//! - **Local tolerances.** A probe is within reach of the other body's face at
//!   `scx_num::units::coincident` of the body's resolution and the probe's own face's (or rim's,
//!   at its boundary) accuracy, never under the caller's floor; `pick_at` adds the other face's
//!   own coincidence. One loose vertex widens only the probes about it.
//!
//! A query scx cannot answer, a change of face not followed within [`HALVINGS`], or a tangency scx
//! cannot decide where it matters makes the answer [`SolidMatch::Unverified`]: nothing is taken as
//! a match without a measurement.

use std::collections::{BTreeMap, BTreeSet};

use scx_bodyq::{BodyqError, BodyqRefusal, Running, Tangency};
use scx_brep::{Brep, EdgeId, EdgeShape, Entity, EntityKind, FaceId, FaceSide, RegionId, ShellId, UvSide};
use scx_num::budget::{Budget, Stop};
use scx_num::extent1d::Extent1d;
use scx_num::units::{Accuracy, Length, coincident};
use scx_num::vector2d::Point2;
use scx_num::vector3d::Point3;

/// Where along a face's parameter box its iso lines are drawn, each way.
const LINES: [f64; 4] = [0.125, 0.375, 0.625, 0.875];
/// Where between its ends a line or an edge is probed, besides the ends.
const ALONG: [f64; 3] = [0.25, 0.5, 0.75];
/// How many times a stretch between two probes held by different faces is halved at most before
/// the change of face is taken as not followed.
pub const HALVINGS: u32 = 60;
/// The chordal sag (mm) of the points along an edge scx's edge sampler gives.
const EDGE_SAG: f64 = 0.05;
/// The work (scx budget units) one query may do.
pub const WORK: u64 = 1 << 26;

/// How two solids compare ([`same_solid`]).
#[derive(Debug, Clone, PartialEq)]
pub enum SolidMatch {
    /// The same region: each boundary covers the other.
    Same(Coverage),
    /// Measured to differ.
    Differs(Finding),
    /// Neither shown the same nor shown to differ.
    Unverified(Finding),
}

/// What the comparison measured on two solids it found the same.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Coverage {
    /// How many points were probed, both ways.
    pub probes: usize,
    /// How many changes of face (or edge) along a line were followed down to where they meet.
    pub changes: usize,
    /// The widest gap measured from a face's probe to the other body's faces (mm).
    pub widest: f64,
    /// That probe.
    pub widest_at: [f64; 3],
    /// The widest gap measured from a physical edge's probe to the other body's physical edges
    /// that hold it (mm), within their recorded tolerances.
    pub widest_edge: f64,
}

/// What was found: on which body, where.
#[derive(Debug, Clone, PartialEq)]
pub enum Finding {
    /// A point of a face of one body (`of_first`) lies on no face of the other.
    FaceOff { of_first: bool, at: [f64; 3] },
    /// A point of a physical edge of one body lies on no physical edge of the other.
    EdgeOff { of_first: bool, at: [f64; 3] },
    /// The bodies' shells (solid pieces and cavities) do not pair off one to one.
    Pieces { first: usize, second: usize },
    /// A body has no exact form to compare.
    NoForm,
    /// A question that could not be answered: what it was, and where when it was at a point.
    Undecided { what: String, at: Option<[f64; 3]> },
}

/// An edge as the comparison reads it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    /// The faces across it are proved tangent (a seam, a split of one surface, a tangent join):
    /// a partition of a smooth wall.
    Smooth,
    /// The faces turn across it, or it has other than two faces: a physical edge.
    Crease,
    /// scx could not tell.
    Unknown,
}

/// What stops the comparison: a difference measured, or a question not answered.
enum Stopped {
    Differs(Finding),
    Unverified(Finding),
}

fn undecided(what: &str, e: &BodyqError) -> Stopped {
    Stopped::Unverified(Finding::Undecided { what: format!("{what} could not be decided ({e:?})"), at: None })
}

fn arr(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// One body of the two and what is read of it once.
struct Side<'a> {
    brep: &'a Brep,
    first: bool,
    kinds: BTreeMap<EdgeId, Kind>,
}

/// The comparison's state: the work each query may do, the stop, what was measured, and which
/// of the other body's shells hold each shell's probes, each way.
struct Run<'s> {
    work: u64,
    stop: &'s Stop,
    floor: f64,
    coverage: Coverage,
    /// For each shell of the probing body, the shells of the other body every one of its probes
    /// was held by (the meet of their sets); per direction.
    shells: [BTreeMap<ShellId, BTreeSet<ShellId>>; 2],
}

impl Run<'_> {
    fn budget(&self) -> Budget {
        Budget::new(self.work)
    }

    /// The reach of a probe on an entity of `from` of accuracy `acc`: their coincidence, never
    /// under the floor.
    fn reach(&self, from: &Brep, acc: Option<Accuracy>) -> Length {
        let c = coincident(from.resolution(), acc.unwrap_or(Accuracy::ZERO), Accuracy::ZERO).mm();
        Length::from_mm(c.max(self.floor))
    }

    /// The faces of `to` (or its physical edges, `edges`) within `reach` of `p`, nearest first;
    /// the gap to the nearest is kept as measured.
    fn held(&mut self, to: &Side<'_>, p: Point3, reach: Length, edges: bool) -> Result<Vec<Entity>, Stopped> {
        let want = if edges { EntityKind::Edge } else { EntityKind::Face };
        let mut budget = self.budget();
        let picked =
            scx_bodyq::pick_at(to.brep, &[p], want, reach, &mut budget, self.stop).map_err(|e| undecided("a point's place on the other body", &e))?;
        self.coverage.probes += 1;
        let hits: Vec<_> = picked
            .into_iter()
            .flatten()
            .filter(|h| match h.entity {
                Entity::Edge(e) => to.kinds.get(&e).is_some_and(|k| *k != Kind::Smooth),
                Entity::Face(_) => true,
                _ => false,
            })
            .collect();
        if let Some(near) = hits.first() {
            if edges {
                self.coverage.widest_edge = self.coverage.widest_edge.max(near.distance);
            } else if near.distance > self.coverage.widest {
                self.coverage.widest = near.distance;
                self.coverage.widest_at = arr(p);
            }
        }
        Ok(hits.into_iter().map(|h| h.entity).collect())
    }
}

/// The shell on the material side of face `f` of `b`: the side whose region is solid, else the
/// front.
fn material_shell(b: &Brep, f: FaceId) -> Option<ShellId> {
    let face = b.face(f)?;
    let solid = |side| face.shell(side).region().is_solid();
    let side = if solid(FaceSide::Back) && !solid(FaceSide::Front) { FaceSide::Back } else { FaceSide::Front };
    Some(face.shell(side).id())
}

fn region_of(b: &Brep, s: ShellId) -> Option<RegionId> {
    b.shell(s).map(|s| s.region().id())
}

/// Each curve edge of `b` read as smooth, a crease or unknown.
fn kinds(b: &Brep, run: &Run<'_>) -> BTreeMap<EdgeId, Kind> {
    b.edges()
        .filter(|e| matches!(e.shape(), EdgeShape::Curve { .. }))
        .map(|e| {
            let kind = if e.fins().len() != 2 {
                Kind::Crease
            } else {
                match scx_bodyq::tangent_all_along(b, e.id(), scx_surface::CREASE, &mut run.budget(), run.stop) {
                    Ok(Tangency::Tangent { .. }) => Kind::Smooth,
                    Ok(Tangency::NotTangent { .. }) => Kind::Crease,
                    Ok(_) | Err(_) => Kind::Unknown,
                }
            };
            (e.id(), kind)
        })
        .collect()
}

/// What holds a probe: the other body's entities within its reach, or `None` for a point of a
/// physical edge where its faces are proved tangent (no physical edge there to hold it), which
/// any holder may meet.
type Holders = Option<Vec<Entity>>;

/// A probe along a line on a member: its parameter and what holds it.
type Probe<P> = (P, Holders);

/// Whether two probes share a holder: no change of holder between them to follow.
fn share(a: &Holders, b: &Holders) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => a.iter().any(|x| b.contains(x)),
        _ => true,
    }
}

/// How a probe is held: its parameter, point and reach in, its holders out, or what stops.
type Hold<'h, P> = dyn FnMut(&mut Run<'_>, P, Point3, Length) -> Result<Holders, Stopped> + 'h;

/// Follow every change of holder along `chain` (probes in order along a line), halving each
/// stretch whose ends share no holder until a probe between is held by both sides. `at` gives a
/// parameter's point and reach (`None` for one off the line's member), `mid` a stretch's middle,
/// `hold` what holds a probe.
fn follow<P: Copy>(
    run: &mut Run<'_>,
    chain: &[Probe<P>],
    at: &dyn Fn(P) -> Result<Option<(Point3, Length)>, Stopped>,
    mid: &dyn Fn(P, P) -> P,
    hold: &mut Hold<'_, P>,
) -> Result<(), Stopped> {
    let mut todo: Vec<(Probe<P>, Probe<P>, u32)> = chain
        .windows(2)
        .filter_map(|w| match w {
            [a, b] => Some((a.clone(), b.clone(), 0)),
            _ => None,
        })
        .collect();
    while let Some(((pa, ha), (pb, hb), depth)) = todo.pop() {
        if share(&ha, &hb) {
            continue;
        }
        if depth >= HALVINGS {
            let at = at(pa)?.map(|(p, _)| arr(p));
            return Err(Stopped::Unverified(Finding::Undecided { what: "where the faces change could not be followed".into(), at }));
        }
        let m = mid(pa, pb);
        let Some((p, reach)) = at(m)? else { continue };
        let hm = hold(run, m, p, reach)?;
        run.coverage.changes += usize::from(share(&hm, &ha) && share(&hm, &hb));
        todo.push(((m, hm.clone()), (pb, hb), depth + 1));
        todo.push(((pa, ha), (m, hm), depth + 1));
    }
    Ok(())
}

/// The parameters along `span`: its ends and [`ALONG`] between.
fn along(span: Extent1d) -> Vec<f64> {
    let mut out = vec![span.min()];
    out.extend(ALONG.iter().map(|f| span.evaluate(*f)));
    out.push(span.max());
    out
}

/// Probe every face of `from` against `to`'s faces.
fn cover_faces(run: &mut Run<'_>, from: &Side<'_>, to: &Side<'_>) -> Result<(), Stopped> {
    let dir = usize::from(!from.first);
    for face in from.brep.faces() {
        let id = face.id();
        let tf = scx_bodyq::trimmed_face(from.brep, id).map_err(|e| undecided("a face's trims", &e))?;
        let bounds = tf.uv_bounds();
        let inner = run.reach(from.brep, face.accuracy());
        let rim = run.reach(from.brep, face.rim_accuracy());
        let at = |uv: Point2| -> Result<Option<(Point3, Length)>, Stopped> {
            match face.contains_uv(uv) {
                Some(UvSide::Outside) => Ok(None),
                side => {
                    let s = tf.sample(uv).map_err(|e| undecided("a point of a face", &e))?;
                    Ok(Some((s.point, if side == Some(UvSide::Inside) { inner } else { rim })))
                }
            }
        };
        let mid = |a: Point2, b: Point2| a.midpoint(b);
        // The lines: v running at fixed u, then u running at fixed v.
        let mut lines: Vec<Vec<Point2>> = Vec::new();
        for f in LINES {
            let corner = bounds.min().lerp(bounds.max(), f);
            let spans = tf.v_spans(corner.x, &mut run.budget(), run.stop).map_err(|e| undecided("a face's lines", &e))?;
            lines.extend(spans.into_iter().map(|s| along(s).into_iter().map(|v| Point2::new(corner.x, v)).collect()));
            match scx_bodyq::iso_pieces(from.brep, id, Running::U, corner.y, &mut run.budget(), run.stop) {
                Ok(pieces) => lines.extend(pieces.into_iter().map(|piece| along(piece.span).into_iter().map(|u| Point2::new(u, corner.y)).collect())),
                // A line through a pole has no curve; the lines the other way cross it.
                Err(BodyqError::Refused(BodyqRefusal::Singular { .. })) => {}
                Err(e) => return Err(undecided("a face's lines", &e)),
            }
        }
        if lines.is_empty() {
            return Err(Stopped::Unverified(Finding::Undecided { what: "a face could not be probed: no line crosses it".into(), at: None }));
        }
        let shell = material_shell(from.brep, id);
        let mut hold = |run: &mut Run<'_>, _: Point2, p: Point3, reach: Length| -> Result<Holders, Stopped> {
            let held = run.held(to, p, reach, false)?;
            if held.is_empty() {
                return Err(Stopped::Differs(Finding::FaceOff { of_first: from.first, at: arr(p) }));
            }
            Ok(Some(held))
        };
        for line in lines {
            let mut chain: Vec<Probe<Point2>> = Vec::new();
            for uv in line {
                let Some((p, reach)) = at(uv)? else { continue };
                let held = hold(run, uv, p, reach)?;
                if let (Some(s), Some(held)) = (shell, &held) {
                    let theirs: BTreeSet<ShellId> =
                        held.iter().filter_map(|h| if let Entity::Face(f) = h { material_shell(to.brep, *f) } else { None }).collect();
                    run.shells[dir].entry(s).and_modify(|set| set.retain(|x| theirs.contains(x))).or_insert(theirs);
                }
                chain.push((uv, held));
            }
            follow(run, &chain, &at, &mid, &mut hold)?;
        }
    }
    Ok(())
}

/// Whether face `f` of `b` faces against its surface's normal: its material is on the surface's
/// front (as `scx_bodyq::trimmed_face` turns its normal out of the material).
fn turned(b: &Brep, f: FaceId) -> bool {
    b.face(f).is_some_and(|face| face.shell(FaceSide::Front).region().is_solid())
}

/// Whether the other body `to` turns across point `p` (parameter `t` of edge `id` of `from`) as
/// `from` does there: each face of the edge is continued about `p` by a face of `to` holding it,
/// their outward normals proved within `scx_surface::CREASE` along the edge over a millionth of
/// its interval each side of `t` (`tangent_between`). `Some(true)` when both are, `Some(false)`
/// when one is refuted by every candidate, `None` when it cannot be decided. An edge with other
/// than two faces (an opening) is never continued so: it needs a physical edge.
fn turns_alike(run: &mut Run<'_>, from: &Side<'_>, id: EdgeId, t: f64, p: Point3, reach: Length, to: &Side<'_>) -> Result<Option<bool>, Stopped> {
    let b = from.brep;
    let Some(edge) = b.edge(id) else { return Ok(None) };
    let EdgeShape::Curve { curve, interval } = edge.shape() else { return Ok(None) };
    let fins: Vec<_> = edge.fins().collect();
    let [fa, fb] = fins.as_slice() else { return Ok(Some(false)) };
    let w = 1e-6 * interval.length();
    let Some(about) = Extent1d::spanning(interval.clamp_value(t - w), interval.clamp_value(t + w)) else { return Ok(None) };
    let theirs: Vec<FaceId> =
        run.held(to, p, reach, false)?.into_iter().filter_map(|h| if let Entity::Face(f) = h { Some(f) } else { None }).collect();
    let mut answer = Some(true);
    for f in [fa.face, fb.face] {
        let Some(mine) = b.face(f) else { return Ok(None) };
        let mut found = Some(false);
        for &g in &theirs {
            let Some(other) = to.brep.face(g) else { continue };
            let faces = [(mine.surface(), f, turned(b, f)), (other.surface(), g, turned(to.brep, g))];
            match scx_bodyq::tangent_between(curve, about, faces, [None, None], scx_surface::CREASE, &mut run.budget(), run.stop) {
                Ok(Tangency::Tangent { .. }) => {
                    found = Some(true);
                    break;
                }
                Ok(Tangency::NotTangent { .. }) => {}
                Ok(_) | Err(_) => found = None,
            }
        }
        answer = match (answer, found) {
            (Some(false), _) | (_, Some(false)) => Some(false),
            (Some(true), Some(true)) => Some(true),
            _ => None,
        };
    }
    Ok(answer)
}

/// Probe every physical edge of `from` against `to`'s physical edges. Where the other body has
/// no physical edge within a probe's reach, its faces there must turn as the edge's faces do
/// ([`turns_alike`]): where its edge lies a little way off along a sliver thinner than the reach
/// (a triple point moved along a tangent join), or where the edge fades into a tangent join.
fn cover_edges(run: &mut Run<'_>, from: &Side<'_>, to: &Side<'_>) -> Result<(), Stopped> {
    for (&id, &kind) in &from.kinds {
        if kind == Kind::Smooth {
            continue;
        }
        let Some(edge) = from.brep.edge(id) else { continue };
        let reach = run.reach(from.brep, edge.accuracy().map(|r| r.acc));
        let samples = scx_bodyq::edge_samples(from.brep, id, Length::from_mm(EDGE_SAG), &mut run.budget(), run.stop)
            .map_err(|e| undecided("an edge's points", &e))?;
        let brep = from.brep;
        let at = |t: f64| -> Result<Option<(Point3, Length)>, Stopped> {
            scx_bodyq::edge_at(brep, id, t).map(|e| Some((e.point, reach))).map_err(|e| undecided("a point of an edge", &e))
        };
        let mid = |a: f64, b: f64| Extent1d::spanning(a, b).map_or(a, |s| s.mid());
        let first = from.first;
        let mut hold = |run: &mut Run<'_>, t: f64, p: Point3, reach: Length| -> Result<Holders, Stopped> {
            let held = run.held(to, p, reach, true)?;
            if !held.is_empty() {
                return Ok(Some(held));
            }
            // A corner of the other body within its own recorded tolerance of the probe: its edges
            // end there within that tolerance (0.60.2 records 1.2e-4 mm at the corner it cut short).
            let mut budget = run.budget();
            let corners = scx_bodyq::pick_at(to.brep, &[p], EntityKind::Vertex, reach, &mut budget, run.stop)
                .map_err(|e| undecided("a point's place on the other body", &e))?;
            if corners.iter().any(|c| !c.is_empty()) {
                return Ok(None);
            }
            match turns_alike(run, from, id, t, p, reach, to)? {
                Some(true) => Ok(None),
                Some(false) => Err(Stopped::Differs(Finding::EdgeOff { of_first: first, at: arr(p) })),
                None => Err(Stopped::Unverified(Finding::Undecided {
                    what: "whether the faces turn across an edge could not be decided".into(),
                    at: Some(arr(p)),
                })),
            }
        };
        let mut params: Vec<f64> = Vec::new();
        for pair in samples.windows(2) {
            if let [(a, _), (b, _)] = pair {
                params.push(*a);
                params.push(mid(*a, *b));
            }
        }
        if let Some((t, _)) = samples.last() {
            params.push(*t);
        }
        let mut chain: Vec<Probe<f64>> = Vec::new();
        for t in params {
            let Some((p, reach)) = at(t)? else { continue };
            chain.push((t, hold(run, t, p, reach)?));
        }
        follow(run, &chain, &at, &mid, &mut hold)?;
    }
    Ok(())
}

/// Whether the shells holding each body's probes pair off one to one, both ways, and their
/// regions with them.
fn pieces(run: &Run<'_>, a: &Brep, b: &Brep) -> Result<(), Stopped> {
    let pieces = || Finding::Pieces { first: a.shells().len(), second: b.shells().len() };
    let image = |map: &BTreeMap<ShellId, BTreeSet<ShellId>>| -> Result<BTreeMap<ShellId, ShellId>, Stopped> {
        map.iter()
            .map(|(s, set)| match set.iter().collect::<Vec<_>>().as_slice() {
                [one] => Ok((*s, **one)),
                [] => Err(Stopped::Differs(pieces())),
                _ => Err(Stopped::Unverified(Finding::Undecided { what: "which shells correspond could not be told apart".into(), at: None })),
            })
            .collect()
    };
    let (ab, ba) = (image(&run.shells[0])?, image(&run.shells[1])?);
    let paired = ab.iter().all(|(s, t)| ba.get(t) == Some(s)) && ba.iter().all(|(t, s)| ab.get(s) == Some(t));
    if !paired {
        return Err(Stopped::Differs(pieces()));
    }
    // Regions: shells of one region go to shells of one region, and no other's.
    let mut regions: BTreeMap<RegionId, BTreeSet<RegionId>> = BTreeMap::new();
    let mut back: BTreeMap<RegionId, BTreeSet<RegionId>> = BTreeMap::new();
    for (s, t) in &ab {
        if let (Some(r), Some(q)) = (region_of(a, *s), region_of(b, *t)) {
            regions.entry(r).or_default().insert(q);
            back.entry(q).or_default().insert(r);
        }
    }
    if regions.values().chain(back.values()).any(|set| set.len() != 1) {
        return Err(Stopped::Differs(pieces()));
    }
    Ok(())
}

/// Whether `second` is the same solid as `first` (see the module notes), each probe's reach at
/// least `floor` mm, each scx query doing at most `work` units.
#[must_use]
pub fn same_solid(first: &crate::Body, second: &crate::Body, floor: f64, work: u64) -> SolidMatch {
    let (Ok(a), Ok(b)) = (first.scx(), second.scx()) else { return SolidMatch::Unverified(Finding::NoForm) };
    let stop = crate::scx::call_stop();
    let floor = if floor.is_finite() { floor.max(0.0) } else { 0.0 };
    let mut run = Run { work, stop: &stop, floor, coverage: Coverage::default(), shells: [BTreeMap::new(), BTreeMap::new()] };
    let sa = Side { brep: a, first: true, kinds: kinds(a, &run) };
    let sb = Side { brep: b, first: false, kinds: kinds(b, &run) };
    let done = cover_faces(&mut run, &sa, &sb)
        .and_then(|()| cover_faces(&mut run, &sb, &sa))
        .and_then(|()| cover_edges(&mut run, &sa, &sb))
        .and_then(|()| cover_edges(&mut run, &sb, &sa))
        .and_then(|()| pieces(&run, a, b));
    match done {
        Ok(()) => SolidMatch::Same(run.coverage),
        Err(Stopped::Differs(f)) => SolidMatch::Differs(f),
        Err(Stopped::Unverified(f)) => SolidMatch::Unverified(f),
    }
}
