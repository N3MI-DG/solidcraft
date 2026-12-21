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
//! - **Physical boundaries.** An edge across which scx proves the faces turn (past
//!   `scx_surface::CREASE`), or with other than two faces, is a physical edge:
//!   its points (`edge_samples`) must lie on the other body's physical edges, the change from one
//!   edge to the next followed as on faces, or lie within its own recorded tolerance of an end of
//!   one of this edge's counterparts (the other body's edges holding its other probes; 0.60.2
//!   records 1.2e-4 mm at the corner it cut 0.06 µm short of the slot's side), or else the other body's faces within reach must turn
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
//! - **Proof of the same.** The probes find differences; they prove nothing between them. The
//!   answer is [`SolidMatch::Same`] only when every face of each body is proved covered by the
//!   other's faces on its own surface ([`certify`]): a partition of one surface is settled by
//!   its rim and theirs. A face covered across different surfaces (a plane over a cylinder's
//!   strip, one NURBS net against another) has no certified bound from scx yet and is undecided.
//!
//! A query scx cannot answer, a change of face not followed within [`HALVINGS`], a tangency scx
//! cannot decide where it matters, or a face not proved covered makes the answer
//! [`SolidMatch::Unverified`]: nothing is taken as a match without a proof.

use std::collections::{BTreeMap, BTreeSet};

use scx_bodyq::{BodyqError, BodyqRefusal, Running, Tangency};
use scx_brep::{Brep, EdgeId, EdgeShape, Entity, EntityKind, FaceId, FaceSide, RegionId, ShellId, UvSide};
use scx_num::budget::{Budget, Stop};
use scx_num::extent1d::Extent1d;
use scx_num::units::{Accuracy, Length, coincident};
use scx_num::vector2d::Point2;
use scx_num::vector3d::Point3;
use scx_nurbs_surface::ParamAxis::{U, V};

/// Where along a face's parameter box its iso lines are drawn, each way.
const LINES: [f64; 4] = [0.125, 0.375, 0.625, 0.875];
/// Where between its ends a line or an edge is probed, besides the ends.
const ALONG: [f64; 3] = [0.25, 0.5, 0.75];
/// How many times a stretch between two probes held by different faces is halved at most before
/// the change of face is taken as not followed.
pub const HALVINGS: u32 = 60;
/// The most knot spans of a NURBS face probed each way (spread evenly past it).
const MAX_SPANS: usize = 64;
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
    /// A face of one body (`of_first`) lies on a face of the other with its material on the
    /// other side.
    Sides { of_first: bool, at: [f64; 3] },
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

    /// The faces of `to` (or its proved physical edges, `edges`) within `reach` of `p`, nearest
    /// first; the gap to the nearest is kept as measured. An edge probe near none of `to`'s
    /// proved creases but near an edge whose kind scx left undecided stops the comparison
    /// undecided: where the kind matters it needs a proof.
    fn held(&mut self, to: &Side<'_>, p: Point3, reach: Length, edges: bool) -> Result<Vec<Entity>, Stopped> {
        let want = if edges { EntityKind::Edge } else { EntityKind::Face };
        let mut budget = self.budget();
        let picked =
            scx_bodyq::pick_at(to.brep, &[p], want, reach, &mut budget, self.stop).map_err(|e| undecided("a point's place on the other body", &e))?;
        self.coverage.probes += 1;
        let picked: Vec<_> = picked.into_iter().flatten().collect();
        let kind = |h: &scx_bodyq::Picked| if let Entity::Edge(e) = h.entity { to.kinds.get(&e).copied() } else { None };
        let hits: Vec<_> = picked
            .iter()
            .copied()
            .filter(|h| match h.entity {
                Entity::Edge(_) => kind(h) == Some(Kind::Crease),
                Entity::Face(_) => true,
                _ => false,
            })
            .collect();
        if edges && hits.is_empty() && picked.iter().any(|h| kind(h) == Some(Kind::Unknown)) {
            return Err(Stopped::Unverified(Finding::Undecided {
                what: "whether the other body's edge here is physical could not be decided".into(),
                at: Some(arr(p)),
            }));
        }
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

/// Each curve edge of `b` read as smooth, a crease or unknown: smooth and crease only on scx's
/// proof (or other than two faces, an opening); a tangency scx leaves undecided or cannot read
/// (a face with no normal field it takes) is unknown, and a query that ran out of work, was
/// cancelled or failed stops the comparison.
fn kinds(b: &Brep, run: &Run<'_>) -> Result<BTreeMap<EdgeId, Kind>, Stopped> {
    b.edges()
        .filter(|e| matches!(e.shape(), EdgeShape::Curve { .. }))
        .map(|e| {
            let kind = if e.fins().len() != 2 {
                Kind::Crease
            } else {
                match scx_bodyq::tangent_all_along(b, e.id(), scx_surface::CREASE, &mut run.budget(), run.stop) {
                    Ok(Tangency::Tangent { .. }) => Kind::Smooth,
                    Ok(Tangency::NotTangent { .. }) => Kind::Crease,
                    Ok(_) | Err(BodyqError::Unsupported(_) | BodyqError::Refused(_)) => Kind::Unknown,
                    Err(e) => return Err(undecided("whether the faces turn across an edge", &e)),
                }
            };
            Ok((e.id(), kind))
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

/// The parameters along `span`: its ends, [`ALONG`] between, and those of `extra` inside it (the
/// middles of a NURBS face's knot spans), in order.
fn along(span: Extent1d, extra: &[f64]) -> Vec<f64> {
    let mut out = vec![span.min()];
    out.extend(ALONG.iter().map(|f| span.evaluate(*f)));
    out.extend(extra.iter().copied().filter(|k| span.contains_value(*k, 0.0)));
    out.push(span.max());
    out.sort_by(f64::total_cmp);
    out.dedup();
    out
}

/// The middles of the knot spans of a NURBS face's surface along `axis` inside `over`, at most
/// [`MAX_SPANS`] spread evenly; none for any other kind. Every span of a net then has probes: a
/// control point moves the surface over the four spans about it only.
fn span_middles(surface: &scx_surface::Surface, axis: scx_nurbs_surface::ParamAxis, over: Extent1d) -> Vec<f64> {
    let scx_surface::Surface::Nurbs(n) = surface else { return Vec::new() };
    let mids: Vec<f64> = n
        .knots(axis)
        .windows(2)
        .filter_map(|w| match w {
            [a, b] if a < b => Extent1d::spanning(*a, *b).map(|s| s.mid()),
            _ => None,
        })
        .filter(|m| over.contains_value(*m, 0.0))
        .collect();
    let step = mids.len().div_ceil(MAX_SPANS).max(1);
    mids.into_iter().step_by(step).collect()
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
        // The lines: v running at fixed u, then u running at fixed v; on a NURBS face also one
        // through the middle of each knot span, each probed at every span's middle too.
        let (us, vs) = (span_middles(face.surface(), U, bounds.x_interval()), span_middles(face.surface(), V, bounds.y_interval()));
        let fixed = |f: f64| bounds.min().lerp(bounds.max(), f);
        let at_u = LINES.iter().map(|f| fixed(*f).x).chain(us.iter().copied());
        let at_v = LINES.iter().map(|f| fixed(*f).y).chain(vs.iter().copied());
        let mut lines: Vec<Vec<Point2>> = Vec::new();
        for u in at_u {
            let spans = tf.v_spans(u, &mut run.budget(), run.stop).map_err(|e| undecided("a face's lines", &e))?;
            lines.extend(spans.into_iter().map(|s| along(s, &vs).into_iter().map(|v| Point2::new(u, v)).collect()));
        }
        for v in at_v {
            match scx_bodyq::iso_pieces(from.brep, id, Running::U, v, &mut run.budget(), run.stop) {
                Ok(pieces) => lines.extend(pieces.into_iter().map(|piece| along(piece.span, &us).into_iter().map(|u| Point2::new(u, v)).collect())),
                // A line through a pole has no curve; the lines the other way cross it.
                Err(BodyqError::Refused(BodyqRefusal::Singular { .. })) => {}
                Err(e) => return Err(undecided("a face's lines", &e)),
            }
        }
        if lines.is_empty() {
            return Err(Stopped::Unverified(Finding::Undecided { what: "a face could not be probed: no line crosses it".into(), at: None }));
        }
        let shell = material_shell(from.brep, id);
        // Every probe, those of the halvings too, narrows which of the other body's shells this
        // face's shell can be.
        let mut hold = |run: &mut Run<'_>, _: Point2, p: Point3, reach: Length| -> Result<Holders, Stopped> {
            let held = run.held(to, p, reach, false)?;
            if held.is_empty() {
                return Err(Stopped::Differs(Finding::FaceOff { of_first: from.first, at: arr(p) }));
            }
            if let Some(s) = shell {
                let theirs: BTreeSet<ShellId> =
                    held.iter().filter_map(|h| if let Entity::Face(f) = h { material_shell(to.brep, *f) } else { None }).collect();
                run.shells[dir].entry(s).and_modify(|set| set.retain(|x| theirs.contains(x))).or_insert(theirs);
            }
            Ok(Some(held))
        };
        for line in lines {
            let mut chain: Vec<Probe<Point2>> = Vec::new();
            for uv in line {
                let Some((p, reach)) = at(uv)? else { continue };
                chain.push((uv, hold(run, uv, p, reach)?));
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
        // The other body's edges that hold this edge's probes: its counterparts. Read first, so a
        // corner is taken only as an end of one of them.
        let mut held_at: Vec<(f64, Point3, Length, Vec<Entity>)> = Vec::new();
        for t in params {
            let Some((p, reach)) = at(t)? else { continue };
            held_at.push((t, p, reach, run.held(to, p, reach, true)?));
        }
        let paired: BTreeSet<EdgeId> =
            held_at.iter().flat_map(|(.., h)| h.iter().filter_map(|e| if let Entity::Edge(e) = e { Some(*e) } else { None })).collect();
        let corners: BTreeSet<scx_brep::VertexId> = paired.iter().filter_map(|e| to.brep.edge(*e)).flat_map(|e| e.ends()).collect();
        let mut hold = |run: &mut Run<'_>, t: f64, p: Point3, reach: Length| -> Result<Holders, Stopped> {
            let held = run.held(to, p, reach, true)?;
            if !held.is_empty() {
                return Ok(Some(held));
            }
            // An end of one of this edge's counterparts within that corner's own recorded
            // tolerance of the probe (`pick_at` reaches a vertex by its record): the stretch left
            // between the probe and the corner is within that record (0.60.2 records 1.2e-4 mm at
            // the corner it cut 0.06 µm short). A corner of any other edge is no evidence.
            let mut budget = run.budget();
            let near = scx_bodyq::pick_at(to.brep, &[p], EntityKind::Vertex, reach, &mut budget, run.stop)
                .map_err(|e| undecided("a point's place on the other body", &e))?;
            if near.iter().flatten().any(|c| matches!(c.entity, Entity::Vertex(v) if corners.contains(&v))) {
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
        let mut chain: Vec<Probe<f64>> = Vec::new();
        for (t, p, reach, held) in held_at {
            chain.push((t, if held.is_empty() { hold(run, t, p, reach)? } else { Some(held) }));
        }
        follow(run, &chain, &at, &mid, &mut hold)?;
    }
    Ok(())
}

/// Not proved covered: the comparison is undecided.
fn not_proved(what: &str, at: Option<[f64; 3]>) -> Stopped {
    Stopped::Unverified(Finding::Undecided { what: what.into(), at })
}

/// The points along edge `e` of `b` probed: scx's edge samples and the middles between them.
fn edge_params(run: &Run<'_>, b: &Brep, e: EdgeId) -> Result<Vec<f64>, Stopped> {
    let samples =
        scx_bodyq::edge_samples(b, e, Length::from_mm(EDGE_SAG), &mut run.budget(), run.stop).map_err(|err| undecided("an edge's points", &err))?;
    let mut params = Vec::new();
    for pair in samples.windows(2) {
        if let [(a, _), (c, _)] = pair {
            params.push(*a);
            params.push(Extent1d::spanning(*a, *c).map_or(*a, |s| s.mid()));
        }
    }
    params.extend(samples.last().map(|(t, _)| *t));
    Ok(params)
}

/// Whether the outward sides of face `f` of `a` and face `g` of `b`, one surface (scx
/// `same_surface`), agree: by the records when the surfaces are equal, else by scx's proof that
/// their outward normals are within `scx_surface::CREASE` along an iso line of `f` through
/// `uv` (`tangent_between`). `Some(false)` when they are opposite.
fn sides_agree(run: &Run<'_>, a: &Brep, f: FaceId, uv: Point2, b: &Brep, g: FaceId) -> Option<bool> {
    let (mine, theirs) = (a.face(f)?, b.face(g)?);
    if mine.surface() == theirs.surface() {
        return Some(turned(a, f) == turned(b, g));
    }
    let pieces = scx_bodyq::iso_pieces(a, f, Running::U, uv.y, &mut run.budget(), run.stop).ok()?;
    let piece = pieces.iter().find(|p| p.span.contains_value(uv.x, 0.0)).or(pieces.first())?;
    let w = 1e-6 * piece.interval.length();
    let about = Extent1d::spanning(piece.interval.mid() - w, piece.interval.mid() + w)?;
    let faces = [(mine.surface(), f, turned(a, f)), (theirs.surface(), g, turned(b, g))];
    match scx_bodyq::tangent_between(&piece.curve, about, faces, [None, None], scx_surface::CREASE, &mut run.budget(), run.stop) {
        Ok(Tangency::Tangent { .. }) => Some(true),
        Ok(Tangency::NotTangent { .. }) => Some(false),
        Ok(_) | Err(_) => None,
    }
}

/// Prove every face of `from` covered by the faces of `to` on its own surface (scx
/// `same_surface` over the two faces' boxes), the faces' material on the same side. On one
/// surface the face lies in the closure of their union when (i) its rim lies on them, (ii) the
/// rim of their union does not pass through its inside, and (iii) a point inside it lies on
/// them: its inside is connected and does not meet the union's rim, so it is all in or all out.
/// (i) and (ii) are read along the edges (scx's edge samples, changes of holder halved as on
/// faces). A face that no face of `to` shares a surface with, or that the faces sharing it do
/// not cover (a strip one body gives a plane and the other a cylinder, a NURBS face against
/// another net), is not proved covered: the comparison is undecided, never the same.
fn certify(run: &mut Run<'_>, from: &Side<'_>, to: &Side<'_>) -> Result<(), Stopped> {
    let res = to.brep.resolution();
    for face in from.brep.faces() {
        let id = face.id();
        let Some(fbox) = face.bounding_box() else { return Err(not_proved("a face has no box to find the faces on its surface by", None)) };
        let rim_reach = run.reach(from.brep, face.rim_accuracy());
        let Some(window) = fbox.expanded(rim_reach.mm()) else { return Err(not_proved("a face's box could not be grown", None)) };
        let cov: BTreeSet<FaceId> = to
            .brep
            .faces_meeting(window)
            .filter(|g| {
                g.bounding_box().is_some_and(|gb| scx_surface::same_surface(face.surface(), g.surface(), &fbox.union(gb), res))
                    || scx_surface::same_revolution(
                        face.surface(),
                        !turned(from.brep, id),
                        g.surface(),
                        !turned(to.brep, g.id()),
                        res,
                        &mut run.budget(),
                        run.stop,
                    )
                    .unwrap_or(false)
            })
            .map(|g| g.id())
            .collect();
        let on_cov = |held: Vec<Entity>| -> Vec<Entity> { held.into_iter().filter(|h| matches!(h, Entity::Face(g) if cov.contains(g))).collect() };
        // (iii) A point inside the face on one of them, the material on the same side.
        let tf = scx_bodyq::trimmed_face(from.brep, id).map_err(|e| undecided("a face's trims", &e))?;
        let u = tf.uv_bounds().mid().x;
        let spans = tf.v_spans(u, &mut run.budget(), run.stop).map_err(|e| undecided("a face's lines", &e))?;
        let Some(uv) = spans.iter().max_by(|a, b| a.length().total_cmp(&b.length())).map(|s| Point2::new(u, s.mid())) else {
            return Err(not_proved("a face has no line through its middle to prove it covered by", None));
        };
        let p = tf.sample(uv).map_err(|e| undecided("a point of a face", &e))?.point;
        let inner = run.reach(from.brep, face.accuracy());
        let inside = on_cov(run.held(to, p, inner, false)?);
        let Some(Entity::Face(g)) = inside.first().copied() else {
            return Err(not_proved("a face is not proved covered: no face of the other body on its surface holds its inside", Some(arr(p))));
        };
        // A sheet's face has no material on either side to compare.
        let solid = |side| face.shell(side).region().is_solid();
        let sheet = !(solid(FaceSide::Front) || solid(FaceSide::Back));
        match if sheet { Some(true) } else { sides_agree(run, from.brep, id, uv, to.brep, g) } {
            Some(true) => {}
            Some(false) => return Err(Stopped::Differs(Finding::Sides { of_first: from.first, at: arr(p) })),
            None => return Err(not_proved("which side of a face its material lies on could not be compared", Some(arr(p)))),
        }
        // (i) Its rim on them.
        let rim: BTreeSet<EdgeId> = face.uses().map(|u| u.edge().id()).collect();
        for &e in &rim {
            let Some(edge) = from.brep.edge(e) else { continue };
            if !matches!(edge.shape(), EdgeShape::Curve { .. }) {
                continue;
            }
            let reach = run.reach(from.brep, edge.accuracy().map(|r| r.acc)).mm().max(rim_reach.mm());
            let reach = Length::from_mm(reach);
            let brep = from.brep;
            let at = |t: f64| -> Result<Option<(Point3, Length)>, Stopped> {
                scx_bodyq::edge_at(brep, e, t).map(|x| Some((x.point, reach))).map_err(|err| undecided("a point of an edge", &err))
            };
            let mid = |a: f64, b: f64| Extent1d::spanning(a, b).map_or(a, |s| s.mid());
            let mut hold = |run: &mut Run<'_>, _: f64, q: Point3, r: Length| -> Result<Holders, Stopped> {
                let held = on_cov(run.held(to, q, r, false)?);
                if held.is_empty() {
                    return Err(not_proved("a face is not proved covered: its rim leaves the other body's faces on its surface", Some(arr(q))));
                }
                Ok(Some(held))
            };
            let mut chain: Vec<Probe<f64>> = Vec::new();
            for t in edge_params(run, from.brep, e)? {
                let Some((q, r)) = at(t)? else { continue };
                chain.push((t, hold(run, t, q, r)?));
            }
            follow(run, &chain, &at, &mid, &mut hold)?;
        }
        // (ii) Their union's rim not through its inside: an edge of theirs with a face off the
        // surface on its other side (or other than two faces) may touch the face only on its rim.
        let rims: BTreeSet<EdgeId> = cov
            .iter()
            .filter_map(|g| to.brep.face(*g))
            .flat_map(|g| g.uses().map(|u| u.edge()))
            .filter(|e| matches!(e.shape(), EdgeShape::Curve { .. }))
            .filter(|e| e.fins().len() != 2 || e.fins().any(|f| !cov.contains(&f.face)))
            .map(|e| e.id())
            .collect();
        for e in rims {
            let Some(edge) = to.brep.edge(e) else { continue };
            let reach = run.reach(to.brep, edge.accuracy().map(|r| r.acc));
            for t in edge_params(run, to.brep, e)? {
                let q = scx_bodyq::edge_at(to.brep, e, t).map_err(|err| undecided("a point of an edge", &err))?.point;
                let mut budget = run.budget();
                let on_face = scx_bodyq::pick_at(from.brep, &[q], EntityKind::Face, reach, &mut budget, run.stop)
                    .map_err(|err| undecided("a point's place on the other body", &err))?;
                if !on_face.iter().flatten().any(|h| h.entity == Entity::Face(id)) {
                    continue;
                }
                // Not a rim of their union where another of them goes on past it: the point lies
                // inside one of them, away from that one's own rim (overlapping sheets).
                let theirs = scx_bodyq::pick_at(to.brep, &[q], EntityKind::Face, reach, &mut budget, run.stop)
                    .map_err(|err| undecided("a point's place on the other body", &err))?;
                let mut past = false;
                for g in theirs.iter().flatten().filter_map(|h| if let Entity::Face(g) = h.entity { Some(g) } else { None }) {
                    if !cov.contains(&g) || edge.fins().any(|f| f.face == g) {
                        continue;
                    }
                    let Some(gf) = to.brep.face(g) else { continue };
                    let g_rim: BTreeSet<EdgeId> = gf.uses().map(|u| u.edge().id()).collect();
                    let near_rim = scx_bodyq::pick_at(to.brep, &[q], EntityKind::Edge, reach, &mut budget, run.stop)
                        .map_err(|err| undecided("a point's place on the other body", &err))?;
                    if !near_rim.iter().flatten().any(|h| matches!(h.entity, Entity::Edge(x) if g_rim.contains(&x))) {
                        past = true;
                        break;
                    }
                }
                if past {
                    continue;
                }
                let on_rim = scx_bodyq::pick_at(from.brep, &[q], EntityKind::Edge, reach, &mut budget, run.stop)
                    .map_err(|err| undecided("a point's place on the other body", &err))?;
                if !on_rim.iter().flatten().any(|h| matches!(h.entity, Entity::Edge(x) if rim.contains(&x))) {
                    return Err(not_proved("a face is not proved covered: the other body's faces on its surface end inside it", Some(arr(q))));
                }
            }
        }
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
    same_solid_measured(first, second, floor, work).0
}

/// [`same_solid`], with what its probes measured however it ended.
#[must_use]
pub fn same_solid_measured(first: &crate::Body, second: &crate::Body, floor: f64, work: u64) -> (SolidMatch, Coverage) {
    let (Ok(a), Ok(b)) = (first.scx(), second.scx()) else { return (SolidMatch::Unverified(Finding::NoForm), Coverage::default()) };
    let stop = crate::scx::call_stop();
    let floor = if floor.is_finite() { floor.max(0.0) } else { 0.0 };
    let mut run = Run { work, stop: &stop, floor, coverage: Coverage::default(), shells: [BTreeMap::new(), BTreeMap::new()] };
    let sides = kinds(a, &run).and_then(|ka| Ok((ka, kinds(b, &run)?)));
    let (ka, kb) = match sides {
        Ok(k) => k,
        Err(Stopped::Differs(f) | Stopped::Unverified(f)) => return (SolidMatch::Unverified(f), run.coverage),
    };
    let sa = Side { brep: a, first: true, kinds: ka };
    let sb = Side { brep: b, first: false, kinds: kb };
    let done = cover_faces(&mut run, &sa, &sb)
        .and_then(|()| cover_faces(&mut run, &sb, &sa))
        .and_then(|()| cover_edges(&mut run, &sa, &sb))
        .and_then(|()| cover_edges(&mut run, &sb, &sa))
        .and_then(|()| pieces(&run, a, b))
        .and_then(|()| certify(&mut run, &sa, &sb))
        .and_then(|()| certify(&mut run, &sb, &sa));
    let found = match done {
        Ok(()) => SolidMatch::Same(run.coverage),
        Err(Stopped::Differs(f)) => SolidMatch::Differs(f),
        Err(Stopped::Unverified(f)) => SolidMatch::Unverified(f),
    };
    (found, run.coverage)
}

#[cfg(test)]
mod tests {
    use super::{SolidMatch, WORK, same_solid};
    use solidcraft_geom::bspline::NurbsSurface;
    use solidcraft_values::Vec3;

    /// A clamped tensor sheet of `degree` both ways on `knots` both ways, its `net` u fastest.
    fn sheet(degree: usize, knots: &[f64], net: &[Vec3]) -> crate::Body {
        let surface = NurbsSurface::new([degree, degree], [knots.to_vec(), knots.to_vec()], net, &vec![1.0; net.len()]).unwrap();
        crate::tspline::nurbs_sheet(&surface).unwrap()
    }

    /// The plane through corners `a`, `b`, `c`, `d` (in turn round it) as a bilinear sheet.
    fn flat(a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]) -> crate::Body {
        let v = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
        sheet(1, &[0.0, 0.0, 1.0, 1.0], &[v(a), v(b), v(d), v(c)])
    }

    /// A 32 x 32 x 10 block whose top is one nonrational bicubic net (t2's review batch zzOL): knots 4
    /// zeros, 1/32 .. 31/32, 4 ones; a 35 x 35 grid at the Greville abscissae
    /// `32 (k[i+1] + k[i+2] + k[i+3]) / 3`, at z = 10 but for control (`bump`, 9) raised to 10.225.
    /// The abscissae reproduce x = 32 u, so the net's rim is the square's edges at z = 10, and the
    /// raised control adds 0.225 times its two basis functions' integrals (each 1/32 of the
    /// side, 32 mm x 1/32 = 1 mm): 0.225 mm³ whichever control is raised.
    fn bumped(bump: usize) -> crate::Body {
        let mut knots = vec![0.0; 4];
        knots.extend((1..32).map(|k| f64::from(k) / 32.0));
        knots.extend([1.0; 4]);
        let at = |i: usize| 32.0 * (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3.0;
        let mut net = Vec::new();
        for j in 0..35 {
            for i in 0..35 {
                net.push(Vec3::new(at(i), at(j), if (i, j) == (bump, 9) { 10.225 } else { 10.0 }));
            }
        }
        let top = sheet(3, &knots, &net);
        let (l, h) = (32.0, 10.0);
        let sides = [
            flat([0.0, 0.0, 0.0], [l, 0.0, 0.0], [l, l, 0.0], [0.0, l, 0.0]),
            flat([0.0, 0.0, 0.0], [l, 0.0, 0.0], [l, 0.0, h], [0.0, 0.0, h]),
            flat([l, 0.0, 0.0], [l, l, 0.0], [l, l, h], [l, 0.0, h]),
            flat([l, l, 0.0], [0.0, l, 0.0], [0.0, l, h], [l, l, h]),
            flat([0.0, l, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, h], [0.0, l, h]),
        ];
        let parts: Vec<&crate::Body> = std::iter::once(&top).chain(sides.iter()).collect();
        crate::surfaces::stitch(&parts, 1e-6).unwrap()
    }

    /// Decision 97, t2's review batch zzOL (a): two clean blocks whose bicubic tops carry the same bump
    /// at controls (9, 9) and (25, 9) have the same faces, edges and vertices, volume (10240.225)
    /// and area, yet at (8, 8) one top stands 0.1 above the other. The bump's four knot spans are
    /// probed, so the comparison finds a point of one top off the other: never the same solid.
    /// Each block is the same solid as itself.
    #[test]
    fn a_bump_moved_on_a_bicubic_top_is_not_the_same_solid() {
        let (a, b) = (bumped(9), bumped(25));
        let (ma, mb) = (crate::measure(&a).unwrap(), crate::measure(&b).unwrap());
        assert_eq!((ma.faces, ma.edges, ma.vertices), (mb.faces, mb.edges, mb.vertices));
        assert!((ma.volume - 10240.225).abs() < 1e-6 && (mb.volume - 10240.225).abs() < 1e-6, "{} {}", ma.volume, mb.volume);
        assert!((ma.area - mb.area).abs() < 1e-9 * ma.area, "{} {}", ma.area, mb.area);
        let found = same_solid(&a, &b, 1e-6, WORK);
        assert!(matches!(found, SolidMatch::Differs(_)), "{found:?}");
        assert!(matches!(same_solid(&a, &a.clone(), 1e-6, WORK), SolidMatch::Same(_)));
    }
}
