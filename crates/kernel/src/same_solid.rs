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
//!   answer is [`SolidMatch::Same`] only when every face of each body is proved covered, whole, by
//!   the other's faces ([`certify`]): those proved within reach of all of it (the same surface, or
//!   scx's certified gap of the face, as trimmed, from another surface), its whole rim on them and
//!   the whole rim of their union not through its inside, every edge of every loop proved over
//!   its whole length by enclosures and none by samples.
//!
//! **What each step to the same rests on.** The answer is the same only at the end of
//! [`same_solid_measured`], after every one of these; each is a certified bound or a count. A
//! recorded accuracy is what a distance is allowed, never the evidence of it. *Reach* is the
//! coincidence of the resolution and the records of the entities asked, never under the floor.
//!
//! | step | what is shown | by |
//! |---|---|---|
//! | the probes ([`cover_faces`], [`cover_edges`]) | nothing of the same: they find differences, and only witness which face, edge and shell of the other body holds a point (membership) and so which shells answer to which (pairing) | `pick_at` at points |
//! | shells and regions ([`pieces`]) | the pairing so witnessed is one to one, and the regions' with it; that paired shells are the same is the faces' steps' to show | the holders of every probe |
//! | no loose edge or point ([`certify`]) | a body that has one is not compared | the shells' own lists |
//! | a face counts as covering ([`cover_of`]) | its surface within reach of every point of the part, the material on the same side | `same_surface`, two proved forms ([`Run::form`]) or the certified gap ([`within_reach`]); the regions on both sides |
//! | a part of a cut face is skipped | none of the face is in it | `Face::side_of_cell`: outside its trims in uv, by [`PlaneMap`] from a turned plane's |
//! | a planar part is turned ([`turned_plane`]) | the turned box holds all of the part, each point within its lift, which the reach asked there gives up | [`PlaneMap`]: enclosures with the common origin cancelled first; else it is not turned |
//! | the part's inside ([`covered`], 3) | a witness: one point of it is on a covering face. A part with no such point is passed only where the face's rim runs through it | `pick_at`; `side_of_cell` not inside |
//! | the face's rim ([`rim_on`], 1), a stretch at a time | off the part: its box farther from the part's than its trim may be from it, or its trim off the part in uv | [`curve_box`], [`trim_off_part`] |
//! | | at a corner of theirs: all of it within that vertex's record | the stretch's box |
//! | | along an edge of theirs: within reach of it all along | `curve_curve_gap` |
//! | | inside a face of theirs | its image within reach all along, on one side of trims as measured ([`side_all_along`]) |
//! | their union's rim ([`rim_not_through`], 2), a stretch at a time | off the part, its box or its image in uv | [`curve_box`]; its image within reach all along and off the part in uv ([`off_part`]) |
//! | | along the face's rim: within reach of it all along, the insides on one side; no side is asked of a stretch no longer than the reach | `curve_curve_gap`, the tangents and the uses' senses |
//! | | outside the face, or inside another covering face | [`side_all_along`], [`lapped`] |
//! | | along another edge of that rim: within reach of it all along, the insides on opposite sides, so the union goes on across the two | `curve_curve_gap`, the tangents and the uses' senses ([`carried_on`]) |
//! | **the trims of every face of both bodies** ([`trims_held`]) | each use's image within its record of its edge at the same parameter, over all of it; a collapsed edge's image within the records of use, edge and vertex of its point; the straight piece of uv from each use to the next within the records of the two ends it joins | `pcurve_edge_gap`, `Surface::box_over` |
//! | the work ([`Run::goes_on`]) | the last query too ended within it | the charges |
//!
//! The steps on rims speak of edges' curves, while a face ends at its trims, so none of them is
//! enough without the trims' own step: it covers the edges the rims leave out too (the collapsed
//! ones, the seams and splits two uses cancel on, and the edges two covering faces share).
//!
//! **From uv to the model and back.** What decides a step to the same never passes through a rounded
//! point of the model: a turned plane's uv and the face's own go to each other by [`PlaneMap`] alone.
//! Points do pass through it where a rounding cannot make a proof: the probes and the inside point
//! (witnesses, held within reach by `pick_at`, their faces proved within reach of the whole part by
//! enclosures; the inside point is refused where its rounding is past the reach); the direction a
//! plane is turned to and the way a part is cut ([`turned_plane`], [`halves`]: any choice is sound);
//! the side of a surface's normal at a point ([`cover_of`]: read to
//! within [`SAME_WAY`]); a point past reach of a surface ([`cover_of`]: it only refuses a face); and an
//! edge's image on a surface ([`image_on`]), of which nothing is said before `pcurve_edge_gap` has
//! bounded it from the edge.
//!
//! **The sliver convention.** Two faces' boundaries are one physical rim where, along the whole of
//! it, the distances *add* to no more than the stated ones do (scx's rule for a vertex's ball and an
//! edge's tube): the one trim from its edge (measured, within the use's record), that edge from the
//! other body's (measured, within reach), and the other trim from its own edge (measured, within
//! its use's record), whichever way each of the trims moved; at a corner the vertex's record, and
//! between two uses the records of the ends, take the middle one's place. A sliver so narrow between
//! the two trims, with the faces on the same side of the rim, the material on the same side and
//! each body's faces covering the other's, is no difference. One that a trim leaves wider than its
//! own record is not passed, however near the edges are.
//!
//! A query scx cannot answer, a change of face not followed within [`HALVINGS`], a tangency scx
//! cannot decide where it matters, or a face not proved covered makes the answer
//! [`SolidMatch::Unverified`]: nothing is taken as a match without a proof, and no query that
//! failed as a difference. The whole comparison has one budget of work ([`work_for`]); out of it,
//! the answer is the same.

use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, BTreeSet};
use std::ops::{Deref, DerefMut};
use std::rc::Rc;

use scx_bodyq::{BodyqError, BodyqRefusal, FaceGap, Picked, Running, Tangency};
use scx_brep::{Brep, Edge, EdgeId, EdgeShape, Entity, EntityKind, Face, FaceId, FaceSide, RegionId, ShellId, Use, UseGeom, UvSide};
use scx_curve::{Curve, Curve2};
use scx_num::budget::{Budget, Stop};
use scx_num::extent1d::Extent1d;
use scx_num::extent2d::Extent2d;
use scx_num::extent3d::Extent3d;
use scx_num::frame::{Frame, Sense};
use scx_num::interval::Ivl;
use scx_num::units::{Accuracy, Length, Resolution, coincident};
use scx_num::vector2d::Point2;
use scx_num::vector3d::{Alignment, Axis, Point3};
use scx_nurbs::Approach;
use scx_nurbs_surface::ParamAxis::{U, V};
use scx_surface::{
    Aim, Bracket, GapError, SheetGap, Short, Surface, WholeCell, curve_curve_gap, pcurve_edge_gap, pcurve_of, pcurve_of_projection, sheet_surface_gap,
};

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
/// The work (scx budget units) a whole comparison may do, whatever the bodies: past it the
/// comparison is undecided. It runs while a design opens, so it is bounded as a whole and not
/// only query by query.
const WORK: u64 = 1 << 22;
/// The work more for each face of the two.
const WORK_PER_FACE: u64 = 1 << 14;
/// The work one enclosure of a stretch of an edge, or one point's place on a surface, may do.
const PIECE_WORK: u64 = 1 << 14;
/// The work more than that, for each use of an edge its loops make, one line across a face may do: a
/// line meeting a trim is halved to adjacent floats, some sixty pieces.
const LINE_WORK: u64 = 1 << 7;
/// The work one part of a face's certified gap from a surface may do before the part is cut, or
/// not proved; also one face's reading as the analytic surface its NURBS record stands for.
const FACE_WORK: u64 = 1 << 17;
/// What one proof that two curves keep apart counts as: scx's takes no budget and does not say what
/// it did. Some five times what one takes on the slot block of decision 97, about as many proved as
/// not (one ends unproved at its depth, after a piece or two a level).
const APART_WORK: u64 = 1 << 6;
/// The most stretches one edge is cut into before it is not proved.
const STRETCHES: usize = 1 << 12;
/// The most times the parts of one face are cut before it is not proved.
const CELLS: usize = 1 << 10;
/// The most times a part of a planar face is turned ([`turned_plane`]).
const TURNS: u32 = 8;
/// How many times its area a part's box may grow to when turned: twice for a square's.
const TURNED_AREA: f64 = 2.5;
/// The share of a part's reach its [`Part::lift`] may take: a plane whose axes' rounding takes more
/// (its uv are too large for its tolerance) is not turned.
const LIFTED: f64 = 1.0 / 1024.0;
/// The angle (radians) under which a direction is a plane's own axis.
const ON_AXIS: f64 = 4e-5;
/// The angle (radians) under which two surfaces' normals run the same way, or against.
const SAME_WAY: f64 = std::f64::consts::FRAC_PI_3;

/// The work [`same_solid`] is given for two bodies: some for any two, more by their faces.
#[must_use]
pub fn work_for(first: &crate::Body, second: &crate::Body) -> u64 {
    let faces = first.face_count().saturating_add(second.face_count());
    WORK.saturating_add(WORK_PER_FACE.saturating_mul(u64::try_from(faces).unwrap_or(u64::MAX)))
}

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
    /// The work done (scx budget units), never past what the comparison was given but for the
    /// last charge of the query that ran out.
    pub work: u64,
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

/// One query's budget, its work taken off what the comparison has left when it is dropped.
struct Meter<'s> {
    budget: Budget,
    spent: &'s Cell<u64>,
}

impl Deref for Meter<'_> {
    type Target = Budget;
    fn deref(&self) -> &Budget {
        &self.budget
    }
}

impl DerefMut for Meter<'_> {
    fn deref_mut(&mut self) -> &mut Budget {
        &mut self.budget
    }
}

impl Drop for Meter<'_> {
    fn drop(&mut self) {
        // One more for the query itself, so none is free.
        self.spent.set(self.spent.get().saturating_add(self.budget.used()).saturating_add(1));
    }
}

/// The comparison's state: the work it may do and has done, the stop, what was measured, and which
/// of the other body's shells hold each shell's probes, each way.
struct Run<'s> {
    work: u64,
    spent: &'s Cell<u64>,
    stop: &'s Stop,
    floor: f64,
    coverage: Coverage,
    /// For each shell of the probing body, the shells of the other body every one of its probes
    /// was held by (the meet of their sets); per direction.
    shells: [BTreeMap<ShellId, BTreeSet<ShellId>>; 2],
    /// The analytic surface each NURBS face asked so far was proved to stand for ([`Run::form`]),
    /// by whether it is of the first body.
    forms: RefCell<BTreeMap<(bool, FaceId), Option<Surface>>>,
    /// How far the trims of each face asked so far lie from its edges ([`trims_of`]), keyed as
    /// [`Self::forms`].
    trims: RefCell<BTreeMap<(bool, FaceId), Option<Rc<Vec<Trim>>>>>,
}

impl<'s> Run<'s> {
    fn new(work: u64, spent: &'s Cell<u64>, stop: &'s Stop, floor: f64) -> Self {
        Run {
            work,
            spent,
            stop,
            floor,
            coverage: Coverage::default(),
            shells: [BTreeMap::new(), BTreeMap::new()],
            forms: RefCell::default(),
            trims: RefCell::default(),
        }
    }

    /// A query's budget: all the comparison has left.
    fn budget(&self) -> Meter<'s> {
        self.budget_within(u64::MAX)
    }

    fn budget_within(&self, most: u64) -> Meter<'s> {
        Meter { budget: Budget::new(self.work.saturating_sub(self.spent.get()).min(most)), spent: self.spent }
    }

    /// Whether the comparison goes on: `Err` once its work is done or it was stopped.
    fn goes_on(&self) -> Result<(), Stopped> {
        if self.stop.check().is_err() {
            return Err(not_proved("the comparison was stopped", None));
        }
        if self.spent.get() >= self.work {
            return Err(not_proved("the comparison ran out of the work it is given", None));
        }
        Ok(())
    }

    /// Count work done outside any query's budget (scx's trim queries take none).
    fn charge(&self, work: u64) {
        self.spent.set(self.spent.get().saturating_add(work));
    }

    /// The work of one enclosure ([`PIECE_WORK`]).
    fn piece_budget(&self) -> Meter<'s> {
        self.budget_within(PIECE_WORK)
    }

    /// The analytic surface face `f` of `b` stands for: its own, or for a NURBS record the one scx
    /// proves it to be over the face's box, within an eighth of the body's resolution
    /// (`scx_surface::recognize`). `None` for any other record and where none is proved.
    fn form(&self, b: &Side<'_>, f: Face<'_>) -> Option<Surface> {
        match f.surface() {
            Surface::Nurbs(_) => {}
            Surface::Procedural(_) => return None,
            own => return Some(own.clone()),
        }
        let known = self.forms.borrow().get(&(b.first, f.id())).cloned();
        known.unwrap_or_else(|| {
            let within = Accuracy::new(Length::from_mm(b.brep.resolution().zone().mm() / 8.0));
            let found = f.uv_extent().zip(within).and_then(|(over, within)| {
                scx_surface::recognize(f.surface(), &over, within, &mut self.budget_within(FACE_WORK), self.stop).ok().flatten()
            });
            let form = found.map(|r| r.surface);
            self.forms.borrow_mut().insert((b.first, f.id()), form.clone());
            form
        })
    }

    /// The entities of `want` of `b` within `reach` of `p`, each with its distance.
    fn near(&self, b: &Side<'_>, p: Point3, reach: Length, want: EntityKind) -> Result<Vec<Picked>, Stopped> {
        self.goes_on()?;
        let picked =
            scx_bodyq::pick_at(b.brep, &[p], want, reach, &mut self.budget(), self.stop).map_err(|e| undecided("a point's place on a body", &e))?;
        Ok(picked.into_iter().flatten().collect())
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
        self.goes_on()?;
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
            run.goes_on()?;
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
        run.goes_on()?;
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
fn span_middles(surface: &Surface, axis: scx_nurbs_surface::ParamAxis, over: Extent1d) -> Vec<f64> {
    let Surface::Nurbs(n) = surface else { return Vec::new() };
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
            let near = run.near(to, p, reach, EntityKind::Vertex)?;
            if near.iter().any(|c| matches!(c.entity, Entity::Vertex(v) if corners.contains(&v))) {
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

/// The wider of two reaches.
fn wider(a: Length, b: Length) -> Length {
    if b.mm() > a.mm() { b } else { a }
}

/// Whether a gap search proved the whole of a curve within `tol` of another. A search that did
/// not decide it proves nothing: neither near nor, anywhere here, a difference. A stop ends the
/// comparison.
fn near_all_along(gap: Result<Bracket, GapError>, tol: Length) -> Result<bool, Stopped> {
    match gap {
        Ok(b) => Ok(b.exceeds(tol.mm()) == Some(false)),
        Err(GapError::Undecided { why: Short::Stopped, .. }) => Err(not_proved("the comparison was stopped", None)),
        // Not shown near: the stretch is halved, and the face not proved where halving never shows it.
        Err(_) => Ok(false),
    }
}

/// A box holding `curve` over `over` (its interval enclosure); `None` where it cannot be enclosed.
fn curve_box(curve: &Curve, over: Extent1d) -> Option<Extent3d> {
    curve_box_over(curve, Ivl::new(over.min(), over.max()))
}

/// [`curve_box`] over an interval that may be one parameter.
fn curve_box_over(curve: &Curve, over: Ivl) -> Option<Extent3d> {
    let p = curve.point_over(over);
    Extent3d::from_bounds(p.x.lo, p.y.lo, p.z.lo, p.x.hi, p.y.hi, p.z.hi)
}

/// Prove something of the whole of an edge: `holds` of a stretch of it, or of both its halves.
/// Every stretch between two events (a corner of the other body's rim, a face's end, a touch)
/// is proved whole by an enclosure, and the stretch over an event is halved until it is within
/// the tolerance of it. `holds` ends the search itself (an error) where the middle of the stretch
/// is shown not to have the property: no stretch about that point can then be proved, and halving
/// towards it would never end. A stretch not shown within [`HALVINGS`], more than
/// [`STRETCHES`] of them, or the comparison's work done, is not proved.
fn whole_length(
    run: &mut Run<'_>,
    interval: Extent1d,
    what: &str,
    at: &dyn Fn(f64) -> Point3,
    holds: &mut dyn FnMut(&mut Run<'_>, Extent1d) -> Result<bool, Stopped>,
) -> Result<(), Stopped> {
    let mut todo = vec![(interval, 0)];
    let mut looked = 0_usize;
    while let Some((over, depth)) = todo.pop() {
        run.goes_on()?;
        // An enclosure outside a query costs too.
        run.charge(1);
        if holds(run, over)? {
            continue;
        }
        looked += 1;
        let m = over.mid();
        let halves = Extent1d::new(over.min(), m).zip(Extent1d::new(m, over.max())).filter(|_| over.min() < m && m < over.max());
        match halves {
            Some((a, b)) if depth < HALVINGS && looked < STRETCHES => {
                todo.push((b, depth + 1));
                todo.push((a, depth + 1));
            }
            _ => {
                return Err(not_proved(what, Some(arr(at(m)))));
            }
        }
    }
    Ok(())
}

/// Add the uses `face` makes of its edges to `rim`: each edge's senses summed, turned by `sign`.
/// The sum's sign says on which side of the edge the faces lie; it is zero where uses cancel (a
/// seam, a split of one surface), where the faces go on past the edge.
fn add_uses(rim: &mut BTreeMap<EdgeId, i32>, face: Face<'_>, sign: i32) {
    for u in face.uses() {
        if matches!(u.edge().shape(), EdgeShape::Curve { .. }) {
            *rim.entry(u.edge().id()).or_default() += if u.sense() == Sense::Forward { sign } else { -sign };
        }
    }
}

/// The part of one face to prove covered: the face, or the part of it in a box of its uv.
struct Part<'a> {
    from: &'a Side<'a>,
    face: Face<'a>,
    /// The surface `cell` is a box of the uv of: the face's own, or its plane with its axes turned
    /// ([`turned_plane`]).
    surface: Surface,
    turned: bool,
    /// How far (mm) a point of the face in the part may be from `surface` at some uv of `cell`: 0 on
    /// the face's own surface, the rounding of the turned axes on a turned plane ([`PlaneMap`]).
    lift: f64,
    cell: Extent2d,
    /// The whole face's box of uv, uncut.
    whole: bool,
    /// A box in space holding the part.
    space: Extent3d,
    /// The face's rim: each edge its uses do not cancel on, with their sum.
    rim: &'a BTreeMap<EdgeId, i32>,
    /// How near the other body's faces must be.
    reach: Length,
    /// What one question of the face's trims counts as: the uses its loops make of edges.
    trims: u64,
}

impl Part<'_> {
    /// The face's own uv at the part's `uv` (on a turned plane, within its enclosure there).
    fn own_uv(&self, uv: Point2) -> Option<Point2> {
        if !self.turned {
            return Some(uv);
        }
        PlaneMap::between(&self.surface, self.face.surface())?.enclose(&[uv]).map(|(uv, _)| uv.mid())
    }

    /// A box of `cell`'s uv holding every point of the hull of `points`, given in the face's own uv:
    /// a point of the face there is in the part only if it is in the cell there. `None` where that
    /// is not proved.
    fn placed(&self, points: &[Point2]) -> Option<Extent2d> {
        if !self.turned {
            return Extent2d::hull(points.iter().copied());
        }
        let (uv, off) = PlaneMap::between(self.face.surface(), &self.surface)?.enclose(points)?;
        grown(uv, across(off, self.lift))
    }

    /// On which side of the face's trims all of the part's box lies.
    fn side(&self) -> Option<UvSide> {
        if !self.turned {
            return self.face.side_of_cell(self.cell);
        }
        let (uv, off) = PlaneMap::between(&self.surface, self.face.surface())?.enclose(&corners(self.cell))?;
        self.face.side_of_cell(grown(uv, across(off, self.lift))?)
    }
}

/// The corners of a box of uv.
fn corners(uv: Extent2d) -> [Point2; 4] {
    let (lo, hi) = (uv.min(), uv.max());
    [lo, Point2::new(hi.x, lo.y), hi, Point2::new(lo.x, hi.y)]
}

/// `uv` grown by `d` each way, rounded outward.
fn grown(uv: Extent2d, d: f64) -> Option<Extent2d> {
    let (lo, hi) = (uv.min(), uv.max());
    let (down, up) = (|x: f64| (x - d).next_down(), |x: f64| (x + d).next_up());
    Extent2d::from_bounds(down(lo.x), down(lo.y), up(hi.x), up(hi.y))
}

/// How far apart in uv two points of a plane may be that lie within `a` and `b` mm of one point: the
/// distance between them, twice over for axes unit and square but for their rounding.
fn across(a: f64, b: f64) -> f64 {
    outward(2.0 * outward(a + b))
}

/// The map from the uv of one plane to the uv of another through the same origin, in the same plane
/// but for the rounding of their axes. Both are placed at the world's origin first: the origin they
/// share is cancelled before anything is evaluated, so none of its size is in the rounding, however
/// far off the planes lie.
struct PlaneMap {
    from: Surface,
    to: Surface,
}

impl PlaneMap {
    /// `None` for two planes that do not share their origin to the bit (a turned plane keeps the
    /// face's: [`turned_plane`]), or are not planes.
    fn between(from: &Surface, to: &Surface) -> Option<Self> {
        let (Surface::Plane(a), Surface::Plane(b)) = (from, to) else { return None };
        if a.frame().origin() != b.frame().origin() {
            return None;
        }
        // The axes to the bit.
        let here =
            |f: &Frame| Frame::from_axes(Point3::ORIGIN, f.x().as_vec(), f.z().as_vec()).ok().map(|f| Surface::Plane(scx_surface::Plane::new(f)));
        Some(Self { from: here(a.frame())?, to: here(b.frame())? })
    }

    /// A box of the second plane's uv holding the image of the hull of `points`, uv of the first, and
    /// how far (mm) a point there may lie from its image. All by scx's enclosures: a point's box
    /// (`Surface::box_over`), the box of its foot (`Surface::foot_over`), and the distance from that
    /// foot's box back to it. The foot is affine in the point, so what holds the corners' holds the
    /// hull's, and the distance is greatest at a corner. Nothing is assumed of the axes: what they
    /// lack of unit, square or coplanar is in the distance.
    fn enclose(&self, points: &[Point2]) -> Option<(Extent2d, f64)> {
        let mut all: Option<(Extent2d, f64)> = None;
        for p in points {
            let at = self.from.box_over(Extent2d::from_point(*p)?)?;
            let [Some(u), Some(v)] = self.to.foot_over(&at, 0.0) else { return None };
            let foot = Extent2d::from_bounds(u.lo, v.lo, u.hi, v.hi)?;
            let off = outward(self.to.box_over(foot)?.max_distance(&at));
            all = Some(all.map_or((foot, off), |(uv, most)| (uv.union(foot), most.max(off))));
        }
        all.filter(|(_, off)| off.is_finite())
    }
}

/// A part of a planar face in the plane turned so that its u runs along the line at which one of
/// the surfaces `toward` touches it at `q` (a cylinder's or a cone's ruling), the box of that uv
/// holding the part ([`PlaneMap`]) and the part's [`Part::lift`] there. The strip near the touch is
/// then long boxes; slanted across the face's own axes, it is thousands of small ones.
fn turned_plane(part: &Part<'_>, toward: &[FaceId], to: &Side<'_>, q: Point3) -> Option<(Surface, Extent2d, f64)> {
    let Surface::Plane(plane) = &part.surface else { return None };
    let frame = plane.frame();
    let along = toward.iter().filter_map(|g| to.brep.face(*g)).find_map(|g| match g.surface() {
        Surface::Cylinder(c) => Some(c.frame().z().as_vec()),
        Surface::Cone(c) => Some(q - c.pole().point),
        _ => None,
    })?;
    let turned = Frame::new(frame.origin(), frame.z().as_vec(), along)?;
    let line = turned.x().as_vec();
    if [frame.x(), frame.y()].iter().any(|axis| line.is_parallel_to(axis.as_vec(), ON_AXIS)) {
        return None;
    }
    let turned = Surface::Plane(scx_surface::Plane::new(turned));
    let (cell, off) = PlaneMap::between(&part.surface, &turned)?.enclose(&corners(part.cell))?;
    let lift = outward(part.lift + off);
    // A long thin box turned is mostly beside the part: it is cut instead.
    let area = |c: Extent2d| c.x_interval().length() * c.y_interval().length();
    (lift <= LIFTED * part.reach.mm() && area(cell) <= TURNED_AREA * area(part.cell)).then_some((turned, cell, lift))
}

/// The other body's faces a part is asked covered by.
struct Cover {
    /// Each with +1 where its surface's normal runs with the part's, -1 where against.
    faces: BTreeMap<FaceId, i32>,
    /// The rim of their union: the edges their uses do not cancel on, turned to the part's normal.
    rim: BTreeMap<EdgeId, i32>,
    /// Faces as near whose material lies on the other side.
    against: BTreeSet<FaceId>,
    /// Faces in the part's box not shown within reach of the whole part: cutting it may.
    off: Vec<FaceId>,
}

/// Prove every face of `from` covered by the faces of `to`, whole: no point of it is left to
/// samples. For a part of a face (first the whole of it), the faces of `to` that count are those
/// whose surface is proved within reach of every point of the part (the same surface, or scx's
/// certified gap of the part, as trimmed, from it: `face_surface_gap`), their material on the
/// same side. A NURBS record of an analytic surface counts as that surface where scx proves it is
/// ([`Run::form`]). The part lies on their union when
///
/// 1. the face's whole rim in the part lies on them, every loop of it, and
/// 2. the whole rim of their union, every component of it (the edges on which their uses do not
///    cancel), runs along the face's rim with its inside on the same side as the face's, or off
///    the part, or inside another of them (two sheets of one body may lie over each other: the
///    union goes on there), or along another edge of that rim with the insides on opposite sides
///    (two edges kept on one line where three faces meet: [`carried_on`]), and
/// 3. where the part has a point inside the face, that point lies on them.
///
/// For a piece of the part off the union would be bounded by the union's rim: a rim through the
/// face's inside is excluded by 2; and one along the face's rim, which by 1 is on the union, has
/// the union outside it there, excluded by the side in 2; with neither the piece is the whole
/// part, excluded by 3. The rims are read by their edges' curves; that the faces end there is
/// [`trims_held`]'s to show, of both bodies. 1 and 2 are proved over the whole length of each edge
/// ([`whole_length`]), by scx's enclosures. A part they do not prove is cut in two while a face
/// of `to` near it is not within reach of all of it (a strip one body gives a plane and the other
/// a cylinder: the plane is near the wall only along the strip) and that face holds the point the
/// proof failed at; any other is not proved, and the comparison undecided. A part of a plane is
/// first turned along the ruling it touches such a face at ([`turned_plane`]).
fn certify(run: &mut Run<'_>, from: &Side<'_>, to: &Side<'_>) -> Result<(), Stopped> {
    for shell in from.brep.shells() {
        if shell.lone_vertices().len() > 0 || shell.wires().len() > 0 {
            return Err(not_proved("a body has an edge or a point on no face, which is not compared", None));
        }
    }
    for face in from.brep.faces() {
        let whole = face.uv_extent().ok_or_else(|| not_proved("a face has no box of its parameters", None))?;
        let mut rim = BTreeMap::new();
        add_uses(&mut rim, face, 1);
        rim.retain(|_, n| *n != 0);
        let reach = run.reach(from.brep, face.accuracy());
        let trims = u64::try_from(face.uses().count()).unwrap_or(u64::MAX);
        let mut todo = vec![(None::<(Surface, f64)>, whole, 0_u32, 0_u32)];
        let mut cut = 0_usize;
        while let Some((turned, cell, depth, turns)) = todo.pop() {
            run.goes_on()?;
            run.charge(trims);
            let (surface, lift) = turned.clone().unwrap_or_else(|| (face.surface().clone(), 0.0));
            let space = if depth == 0 { face.surface_box() } else { surface.box_over(cell) };
            let space = space.ok_or_else(|| not_proved("a face could not be boxed", None))?;
            let part = Part { from, face, surface, turned: turned.is_some(), lift, cell, whole: depth == 0, space, rim: &rim, reach, trims };
            if depth > 0 && part.side() == Some(UvSide::Outside) {
                continue;
            }
            let seen = inside(run, &part)?;
            let p = seen.map(|(_, p)| p);
            let cover = cover_of(run, &part, seen, to)?;
            let why = match covered(run, &part, p, &cover, to) {
                Ok(()) => continue,
                Err(Stopped::Differs(f)) => return Err(Stopped::Differs(f)),
                Err(e) => e,
            };
            run.goes_on()?;
            cut += 1;
            // Cutting helps only where a face not within reach of the whole part holds the point
            // the proof failed at.
            let Stopped::Unverified(Finding::Undecided { at: Some([x, y, z]), .. }) = &why else { return Err(why) };
            let q = Point3::new(*x, *y, *z);
            let there = run.near(to, q, reach, EntityKind::Face)?;
            let toward: Vec<FaceId> = cover.off.iter().copied().filter(|g| there.iter().any(|h| h.entity == Entity::Face(*g))).collect();
            if toward.is_empty() || depth >= HALVINGS || cut >= CELLS {
                return Err(why);
            }
            if turns < TURNS
                && let Some((plane, cell, lift)) = turned_plane(&part, &toward, to, q)
            {
                todo.push((Some((plane, lift)), cell, depth + 1, turns + 1));
                continue;
            }
            let Some([a, b]) = halves(&part, &toward, to, run) else { return Err(why) };
            todo.push((turned.clone(), b, depth + 1, turns));
            todo.push((turned, a, depth + 1, turns));
        }
    }
    Ok(())
}

/// The part cut in two across the way it leaves the faces `toward` fastest: of its middle's two iso
/// lines, the one an end of which lies farthest from the nearest of their surfaces.
fn halves(part: &Part<'_>, toward: &[FaceId], to: &Side<'_>, run: &Run<'_>) -> Option<[Extent2d; 2]> {
    let (c, surface) = (part.cell, &part.surface);
    let m = c.mid();
    let off = |uv: Point2| {
        let p = surface.point(uv);
        toward
            .iter()
            .filter_map(|g| to.brep.face(*g))
            .filter_map(|g| g.surface().invert(p, None, None, &mut run.piece_budget(), run.stop).ok())
            .map(|i| i.into_foot().distance)
            .fold(f64::INFINITY, f64::min)
    };
    let across_u = off(Point2::new(c.min().x, m.y)).max(off(Point2::new(c.max().x, m.y)));
    let across_v = off(Point2::new(m.x, c.min().y)).max(off(Point2::new(m.x, c.max().y)));
    let cut_u = (c.min().x < m.x && m.x < c.max().x, across_u);
    let cut_v = (c.min().y < m.y && m.y < c.max().y, across_v);
    let u = cut_u.0 && (!cut_v.0 || cut_u.1 >= cut_v.1);
    let (a, b) = if u {
        (Extent2d::from_bounds(c.min().x, c.min().y, m.x, c.max().y), Extent2d::from_bounds(m.x, c.min().y, c.max().x, c.max().y))
    } else if cut_v.0 {
        (Extent2d::from_bounds(c.min().x, c.min().y, c.max().x, m.y), Extent2d::from_bounds(c.min().x, m.y, c.max().x, c.max().y))
    } else {
        return None;
    };
    Some([a?, b?])
}

/// Whether scx's certified gap proves every point of the part within reach of `theirs`: of the face as
/// trimmed there, or on a turned plane of all of its box.
fn within_reach(run: &Run<'_>, part: &Part<'_>, theirs: &Surface) -> Result<bool, Stopped> {
    let mut budget = run.budget_within(FACE_WORK);
    let stopped = if part.turned {
        // The face's own points lie within the lift of the turned plane's.
        let reach = (part.reach.mm() - part.lift).next_down();
        match sheet_surface_gap(&part.surface, part.cell, &mut WholeCell, theirs, reach, &mut budget, run.stop) {
            Ok(SheetGap::Within { .. }) => return Ok(true),
            Err(GapError::Undecided { why, .. }) => matches!(why, Short::Stopped),
            Ok(_) | Err(_) => false,
        }
    } else {
        match scx_bodyq::face_surface_gap(part.from.brep, part.face.id(), Some(part.cell), theirs, part.reach, &mut budget, run.stop) {
            Ok(FaceGap::Bounded { .. }) => return Ok(true),
            Ok(FaceGap::Undecided { why, .. }) => matches!(why, Short::Stopped),
            Err(e) => matches!(e, BodyqError::Cancelled),
            Ok(_) => false,
        }
    };
    // Past reach, or not decided: it proves nothing of this part.
    if stopped { Err(not_proved("the comparison was stopped", None)) } else { Ok(false) }
}

/// The faces of `to` proved within reach of the whole of `part` (see [`certify`]).
fn cover_of(run: &Run<'_>, part: &Part<'_>, inside: Option<(Point2, Point3)>, to: &Side<'_>) -> Result<Cover, Stopped> {
    let window = part.space.expanded(part.reach.mm()).ok_or_else(|| not_proved("a face's box could not be grown", None))?;
    let mut cover = Cover { faces: BTreeMap::new(), rim: BTreeMap::new(), against: BTreeSet::new(), off: Vec::new() };
    let surface = part.face.surface();
    // A point of the part where it has one, else of its surface, to compare the normals at.
    let uv = inside.map(|(uv, _)| uv).or_else(|| part.own_uv(part.cell.mid()));
    let uv = uv.ok_or_else(|| not_proved("a point of a face could not be placed on it", None))?;
    let (p, n) = (surface.point(uv), surface.normal(uv, [Approach::Above; 2]));
    let solid = |f: Face<'_>| [FaceSide::Front, FaceSide::Back].map(|s| f.shell(s).region().is_solid());
    let mine = solid(part.face);
    for g in to.brep.faces_meeting(window) {
        run.goes_on()?;
        let theirs = g.surface();
        let same = surface == theirs
            || g.bounding_box().is_some_and(|gb| scx_surface::same_surface(surface, theirs, &window.union(gb), to.brep.resolution()));
        // A NURBS record of an analytic surface against that surface, or another record of it: each is
        // proved within an eighth of the resolution of its form, and the forms the same within half.
        let same = same
            || [surface, theirs].iter().any(|s| matches!(s, Surface::Nurbs(_)))
                && g.bounding_box().zip(Resolution::new(Length::from_mm(to.brep.resolution().zone().mm() / 2.0))).is_some_and(|(gb, half)| {
                    run.form(part.from, part.face)
                        .zip(run.form(to, g))
                        .is_some_and(|(a, b)| scx_surface::same_surface(&a, &b, &window.union(gb), half))
                });
        // A point of the part past reach of the surface already answers no, for one search.
        let past = |q| theirs.invert(q, None, None, &mut run.piece_budget(), run.stop).is_ok_and(|i| i.into_foot().distance > part.reach.mm());
        let within = same || !inside.is_some_and(|(_, q)| past(q)) && within_reach(run, part, theirs)?;
        if !within {
            cover.off.push(g.id());
            continue;
        }
        // Its normal at its point nearest, with the part's or against it.
        let along = match theirs.invert(p, None, None, &mut run.piece_budget(), run.stop) {
            Ok(i) => {
                let foot = i.into_foot();
                n.zip(theirs.normal(foot.at, [Approach::Above; 2])).map(|(a, b)| a.as_vec().alignment(b.as_vec(), SAME_WAY))
            }
            Err(_) => None,
        };
        let sign = match along {
            Some(Alignment::Same) => 1,
            Some(Alignment::Opposite) => -1,
            _ => {
                cover.off.push(g.id());
                continue;
            }
        };
        let mut across = solid(g);
        if sign < 0 {
            across.reverse();
        }
        if mine == across {
            cover.faces.insert(g.id(), sign);
            add_uses(&mut cover.rim, g, sign);
        } else {
            cover.against.insert(g.id());
        }
    }
    cover.rim.retain(|_, n| *n != 0);
    Ok(cover)
}

/// Whether `part` is proved covered by `cover` (the three points of [`certify`]).
fn covered(run: &mut Run<'_>, part: &Part<'_>, inside: Option<Point3>, cover: &Cover, to: &Side<'_>) -> Result<(), Stopped> {
    // 3. A point inside the face, in the part.
    if let Some(p) = inside {
        let held = run.held(to, p, part.reach, false)?;
        let on = |set: &dyn Fn(&FaceId) -> bool| held.iter().any(|h| matches!(h, Entity::Face(g) if set(g)));
        if held.is_empty() {
            return Err(Stopped::Differs(Finding::FaceOff { of_first: part.from.first, at: arr(p) }));
        }
        if !on(&|g| cover.faces.contains_key(g)) {
            if held.iter().all(|h| matches!(h, Entity::Face(g) if cover.against.contains(g))) {
                return Err(Stopped::Differs(Finding::Sides { of_first: part.from.first, at: arr(p) }));
            }
            return Err(not_proved(
                "a face is not proved covered: no face of the other body within reach of all of it holds its inside",
                Some(arr(p)),
            ));
        }
    } else if part.whole || part.side() == Some(UvSide::Inside) {
        return Err(not_proved("a face has no line through its middle to prove it covered by", None));
    }
    // 1. Its rim, whole, on them.
    for &e in part.rim.keys() {
        rim_on(run, part, cover, to, e)?;
    }
    // 2. Their union's rim, whole, along the face's or off the part.
    for (&e, &uses) in &cover.rim {
        rim_not_through(run, part, cover, to, e, uses)?;
    }
    Ok(())
}

/// A point of the part inside the face: at the middle of the longest stretch of one of its iso
/// lines there. Not one the model's numbers cannot hold within the part's reach (far off the origin):
/// what is asked at it would be asked elsewhere.
fn inside(run: &Run<'_>, part: &Part<'_>) -> Result<Option<(Point2, Point3)>, Stopped> {
    let tf = scx_bodyq::trimmed_face(part.from.brep, part.face.id()).map_err(|e| undecided("a face's trims", &e))?;
    let written = |uv: Point2| {
        let p = tf.sample(uv).map_err(|e| undecided("a point of a face", &e))?.point;
        let at = Extent2d::from_point(uv).and_then(|at| part.face.surface().box_over(at));
        if at.is_some_and(|at| outward(at.max_distance_to_point(p)) <= part.reach.mm()) {
            Ok(Some((uv, p)))
        } else {
            Err(not_proved("a point of a face could not be placed within its tolerance", None))
        }
    };
    let (c, vs) = (part.cell, part.cell.y_interval());
    if part.turned {
        // No iso line of the face runs along the turned box: a point of a grid over it.
        let at = [0.5, 0.25, 0.75];
        for (u, v) in at.iter().flat_map(|u| at.iter().map(move |v| (*u, *v))) {
            let Some(uv) = part.own_uv(c.evaluate(u, v)) else { continue };
            run.charge(part.trims);
            // In the part, not only near it.
            let within = part.placed(&[uv]).is_some_and(|at| at.is_contained_by(&c, 0.0));
            if within && part.face.contains_uv(uv) == Some(UvSide::Inside) {
                return written(uv);
            }
        }
        return Ok(None);
    }
    for f in [0.5, 0.25, 0.75] {
        let u = c.min().lerp(c.max(), f).x;
        // Where a trim runs along the line within the last digits, scx halves the trim down to them all
        // along: such a line is left for the next one. (It only gives a witness.)
        let spans = match tf.v_spans(u, &mut run.budget_within(PIECE_WORK.saturating_add(part.trims.saturating_mul(LINE_WORK))), run.stop) {
            Ok(spans) => spans,
            Err(BodyqError::Exhausted { .. }) => {
                run.goes_on()?;
                continue;
            }
            Err(e) => return Err(undecided("a face's lines", &e)),
        };
        let best = spans.iter().filter_map(|s| s.intersect(vs)).filter(|s| s.length() > 0.0).max_by(|a, b| a.length().total_cmp(&b.length()));
        if let Some(s) = best {
            let uv = Point2::new(u, s.mid());
            return written(uv);
        }
    }
    Ok(None)
}

/// How far a stretch of edge `e` of `b` may lie from what it is asked near: its own coincidence,
/// or, all of it within an end's own record of that end, that record.
fn stretch_reach(run: &Run<'_>, b: &Brep, e: Edge<'_>, space: &Extent3d) -> Length {
    let own = run.reach(b, e.accuracy().map(|r| r.acc));
    [e.start(), e.end()]
        .into_iter()
        .map(|v| (v.point(), run.reach(b, v.accuracy().map(|r| r.acc))))
        .filter(|(p, r)| space.max_distance_to_point(*p) <= r.mm())
        .fold(own, |a, (_, r)| wider(a, r))
}

/// The image of `curve` over `over` on `surface`, `within` of it: exact where scx has it so, else its
/// projection. scx checks a projection at samples: what is said of the curve by it needs
/// `pcurve_edge_gap` too.
fn image_on(curve: &Curve, surface: &Surface, over: Extent1d, res: Resolution, within: Length) -> Option<Curve2> {
    pcurve_of(curve, surface, over, res).or_else(|_| pcurve_of_projection(curve, surface, over, res, within)).ok()
}

/// The box in uv holding `image` over `over`.
fn uv_box(image: &Curve2, over: Extent1d) -> Option<Extent2d> {
    uv_box_over(image, Ivl::new(over.min(), over.max()))
}

/// [`uv_box`] over an interval that may be one parameter.
fn uv_box_over(image: &Curve2, over: Ivl) -> Option<Extent2d> {
    let uv = image.point_over(over);
    Extent2d::from_bounds(uv.x.lo, uv.y.lo, uv.x.hi, uv.y.hi)
}

/// Whether the box `uv` lies off the part's own box of uv, whichever turn of a periodic direction it
/// is written on. Never said of a NURBS surface: one that closes on itself has two images of its
/// seam and says so by no period.
fn off_cell(part: &Part<'_>, uv: Extent2d) -> bool {
    if matches!(part.surface, Surface::Nurbs(_) | Surface::Procedural(_)) {
        return false;
    }
    let domain = part.surface.domain();
    let off = |a: Extent1d, cell: Extent1d, period: Option<f64>| match period {
        None => a.max() < cell.min() || a.min() > cell.max(),
        Some(p) => {
            // The turn that brings the box nearest, and one each side of it.
            let k = ((cell.mid() - a.mid()) / p).round();
            a.length() < p
                && [-1.0, 0.0, 1.0].iter().all(|d| {
                    let shift = (k + d) * p;
                    a.max() + shift < cell.min() || a.min() + shift > cell.max()
                })
        }
    };
    off(uv.x_interval(), part.cell.x_interval(), domain.u.period()) || off(uv.y_interval(), part.cell.y_interval(), domain.v.period())
}

/// Points of uv whose hull holds `image` over `over`: about a line's two ends, else the corners of its
/// box. (A slanted stretch of a line is then as thin on a turned plane as it is.)
fn image_hull(image: &Curve2, over: Extent1d) -> Option<Vec<Point2>> {
    if !matches!(image, Curve2::Line(_)) {
        return uv_box(image, over).map(|uv| corners(uv).to_vec());
    }
    let ends = [over.min(), over.max()].map(|t| uv_box_over(image, Ivl::from(t)));
    ends.into_iter().map(|e| e.map(corners)).collect::<Option<Vec<_>>>().map(|e| e.concat())
}

/// Whether a stretch of an edge is proved off the part of a cut face: `image`, on the face's own
/// surface, off the part's box of uv ([`Part::placed`]), and within `within` of the stretch all along.
/// (The part's box in space holds much that is not in the part.) Every part of the face is asked of
/// the same image where it is the edge's one (`whole`), so what one part passes over another holds.
/// An image made for the stretch alone may differ from one part's stretch to the next's by as far as
/// each is off the edge: it must be off the box by more than that, which is known only of a plane's uv.
fn off_part(run: &Run<'_>, part: &Part<'_>, image: &Curve2, whole: bool, curve: &Curve, over: Extent1d, within: Length) -> Result<bool, Stopped> {
    if part.whole || !(whole || matches!(part.face.surface(), Surface::Plane(_))) {
        return Ok(false);
    }
    let Some(uv) = image_hull(image, over).and_then(|at| part.placed(&at)).filter(|uv| off_cell(part, *uv)) else { return Ok(false) };
    match pcurve_edge_gap(part.face.surface(), image, curve, &over, Aim::Against(within.mm()), &mut run.piece_budget(), run.stop) {
        Ok(gap) if gap.exceeds(within.mm()) == Some(false) => {
            Ok(whole || grown(uv, across(gap.upper(), within.mm())).is_some_and(|uv| off_cell(part, uv)))
        }
        Err(GapError::Undecided { why: Short::Stopped, .. }) => Err(not_proved("the comparison was stopped", None)),
        _ => Ok(false),
    }
}

/// Whether a stretch of the face's own rim is off the part of a cut face: every use the face makes of
/// the edge has its trim there, which is what bounds the face, off the part's box of uv
/// ([`Part::placed`]).
fn trim_off_part(part: &Part<'_>, e: EdgeId, over: Extent1d) -> bool {
    let off = |u: Use<'_>| {
        let UseGeom::Pcurve { curve, .. } = u.geom() else { return false };
        image_hull(curve, over).and_then(|at| part.placed(&at)).is_some_and(|uv| off_cell(part, uv))
    };
    !part.whole && part.face.uses().filter(|u| u.edge().id() == e).all(off)
}

/// Whether the point `q` at `t` of an edge is in the part: in its box in space, and in its box of uv
/// where the edge has an image on the face's surface there. It only ends a search early, unproved.
fn in_part(part: &Part<'_>, image: Option<&Curve2>, t: f64, q: Point3, reach: Length) -> bool {
    part.space.contains_point(q, 2.0 * reach.mm())
        && (part.whole || !image.and_then(|i| part.placed(&[i.point(t)])).is_some_and(|uv| off_cell(part, uv)))
}

/// On which side of `face`'s trims the whole of `image` over `over` lies, by one box holding it.
fn cell_side(face: Face<'_>, image: &Curve2, over: Extent1d) -> Option<UvSide> {
    face.side_of_cell(uv_box(image, over)?)
}

/// What a piece of a face's boundary in uv stands for.
enum Stands {
    /// An edge's curve.
    Edge(EdgeId),
    /// A box about a point: a collapsed edge's, or an edge's end where the uv goes on to the next use.
    Point(Extent3d),
}

/// A piece of a face's boundary as it is drawn in uv, on the surface: every point of it is within
/// `off` mm of what it stands for.
struct Trim {
    of: Stands,
    off: f64,
    /// Whether all it was measured by is within what the body allows it ([`use_reach`],
    /// [`end_reach`]).
    held: bool,
    /// Where its edge starts, to say where one that is not held is.
    at: Point3,
}

/// How far the image of `u` may lie from its edge: its own record, at least the zone (scx's rule).
fn use_reach(run: &Run<'_>, b: &Brep, u: Use<'_>) -> Length {
    run.reach(b, u.bound().map(|r| r.acc))
}

/// How far (mm) an end of the image of `u` may lie from the edge's vertex there, and a collapsed
/// edge's whole image from its point: the records of the use, of the edge and of the vertex, one on
/// the other (scx's rule for both).
fn end_reach(run: &Run<'_>, b: &Brep, u: Use<'_>, last: bool) -> f64 {
    let e = u.edge();
    let v = if (u.sense() == Sense::Forward) == last { e.end() } else { e.start() };
    use_reach(run, b, u).mm() + run.reach(b, e.accuracy().map(|r| r.acc)).mm() + run.reach(b, v.accuracy().map(|r| r.acc)).mm()
}

/// The widest [`use_reach`] of edge `e` of `b` in the faces `of` holds.
fn trim_reach(run: &Run<'_>, b: &Brep, e: Edge<'_>, of: &dyn Fn(FaceId) -> bool) -> Length {
    let faces: BTreeSet<FaceId> = e.fins().map(|f| f.face).filter(|f| of(*f)).collect();
    let uses = faces.iter().filter_map(|f| b.face(*f)).flat_map(|f| f.uses().filter(|u| u.edge().id() == e.id()));
    uses.map(|u| use_reach(run, b, u)).fold(Length::from_mm(0.0), wider)
}

/// `x` mm rounded up past the few roundings of a distance between two boxes.
fn outward(x: f64) -> f64 {
    x * (1.0 + 16.0 * f64::EPSILON)
}

/// Whether two boxes are proved more than `clear` mm apart along an axis.
fn boxes_apart(a: &Extent3d, b: &Extent3d, clear: f64) -> bool {
    let past = |p: &Extent3d, q: &Extent3d, x: Axis| (Ivl::from(p.min_at(x)) - Ivl::from(q.max_at(x))).lo > clear;
    [Axis::X, Axis::Y, Axis::Z].into_iter().any(|x| past(a, b, x) || past(b, a, x))
}

/// How far the image of use `u` lies from its edge's `curve` at most, measured: a certified upper
/// bound (`pcurve_edge_gap`), whatever the edge or the use records. Asked against the smaller of the
/// edge's reach and the use's own, and where the image leaves that, against the use's own, which it
/// may leave too: the bound is what was measured, not what was allowed. `None` where nothing bounds it.
fn lift(run: &Run<'_>, b: &Brep, u: Use<'_>, image: &Curve2, curve: &Curve, over: Extent1d) -> Result<Option<f64>, Stopped> {
    let edge = run.reach(b, u.edge().accuracy().map(|r| r.acc)).mm();
    let own = use_reach(run, b, u).mm();
    let mut least = f64::INFINITY;
    for reach in [edge.min(own), own] {
        match pcurve_edge_gap(u.face().surface(), image, curve, &over, Aim::Against(reach), &mut run.piece_budget(), run.stop) {
            Ok(gap) => least = least.min(gap.upper()),
            Err(GapError::Undecided { why: Short::Stopped, .. }) => return Err(not_proved("the comparison was stopped", None)),
            Err(GapError::Undecided { reached, .. }) => least = least.min(reached.upper()),
            Err(_) => {}
        }
        if least <= reach || own <= edge {
            break;
        }
    }
    Ok(Some(least).filter(|g| g.is_finite()))
}

/// The pieces of `face`'s whole boundary in uv, each with how far it lies from what it stands for:
/// every use's image from its edge's curve, or for a collapsed edge's use from its point, and the
/// straight piece of uv from a use's end to the next one's start (scx's boundary has it) from the
/// edge's end. All measured on the surface, never read from the records. `None` where one of them
/// cannot be bounded: nothing is then said by distance from the edges.
fn trims_of(run: &Run<'_>, b: &Side<'_>, face: Face<'_>) -> Result<Option<Rc<Vec<Trim>>>, Stopped> {
    if let Some(known) = run.trims.borrow().get(&(b.first, face.id())) {
        return Ok(known.clone());
    }
    let surface = face.surface();
    // The farthest a box of uv lies, on the surface, from a box in space.
    let from = |uv: Extent2d, at: &Extent3d| surface.box_over(uv).map(|s| outward(s.max_distance(at))).filter(|d| d.is_finite());
    let end_of = |u: Use<'_>, last: bool| match u.geom() {
        UseGeom::Pcurve { curve, interval } => {
            let t = if (u.sense() == Sense::Forward) == last { interval.max() } else { interval.min() };
            uv_box_over(curve, Ivl::from(t))
        }
        UseGeom::Point(p) => Extent2d::from_point(*p),
    };
    let mut trims = Some(Vec::new());
    for u in face.uses() {
        run.goes_on()?;
        run.charge(1);
        let edge = u.edge();
        let next = end_of(u.next(), false);
        // What the straight piece on to the next use may be off: what the two ends it joins may.
        let joined = end_reach(run, b.brep, u, true) + end_reach(run, b.brep, u.next(), false);
        let at_edge = edge.start().point();
        let found = match (edge.shape(), u.geom()) {
            (EdgeShape::Curve { curve, interval }, UseGeom::Pcurve { curve: image, interval: over }) if over == interval => {
                let t = if u.sense() == Sense::Forward { interval.max() } else { interval.min() };
                let off = lift(run, b.brep, u, image, curve, *interval)?;
                let joint = end_of(u, true).zip(next).zip(curve_box_over(curve, Ivl::from(t))).and_then(|((end, next), at)| {
                    let off = from(end.union(next), &at)?;
                    Some(Trim { of: Stands::Point(at), off, held: off <= joined, at: at_edge })
                });
                off.zip(joint).map(|(off, joint)| {
                    // Within the image's own bound, the edge's piece holds the joint's too.
                    let joint = Some(joint).filter(|j| j.off > off);
                    (Trim { of: Stands::Edge(edge.id()), off, held: off <= use_reach(run, b.brep, u).mm(), at: at_edge }, joint)
                })
            }
            (EdgeShape::Collapsed, geom) => {
                let image = match geom {
                    UseGeom::Pcurve { curve, interval } => uv_box(curve, *interval),
                    UseGeom::Point(p) => Extent2d::from_point(*p),
                };
                image.zip(next).zip(Extent3d::from_point(edge.start().point())).and_then(|((image, next), at)| {
                    let own = from(image, &at)?;
                    let off = from(image.union(next), &at)?;
                    let held = own <= end_reach(run, b.brep, u, true) && off <= joined;
                    Some((Trim { of: Stands::Point(at), off, held, at: at_edge }, None))
                })
            }
            _ => None,
        };
        let Some((trim, joint)) = found else {
            trims = None;
            break;
        };
        if let Some(trims) = &mut trims {
            trims.push(trim);
            trims.extend(joint);
        }
    }
    let trims = trims.map(Rc::new);
    run.trims.borrow_mut().insert((b.first, face.id()), trims.clone());
    Ok(trims)
}

/// Prove every trim of every face of `b` where the body says it is: each use's image within the use's
/// record of its edge, over its whole length, a collapsed edge's within its records of its point,
/// and the straight piece of uv from each use to the next within the records of the ends it joins.
/// All by [`trims_of`]'s measured bounds; a record measured by samples is not taken for one. What
/// [`certify`] shows of the edges is then so of the trims (the module's notes say within what);
/// without it, two faces with the same edges may have other trims, and the answer is not the same.
fn trims_held(run: &Run<'_>, b: &Side<'_>) -> Result<(), Stopped> {
    for face in b.brep.faces() {
        let Some(trims) = trims_of(run, b, face)? else {
            return Err(not_proved("how far a face's trims lie from its edges could not be measured", None));
        };
        if let Some(astray) = trims.iter().find(|t| !t.held) {
            return Err(not_proved("a face's trim is not shown within its recorded tolerance of its edge", Some(arr(astray.at))));
        }
    }
    Ok(())
}

/// On which side of the trims of `face` of `b` the whole of `image` over `over` is proved to lie,
/// the image itself proved (`pcurve_edge_gap`) within `within` of the stretch of `curve` it stands
/// for; `None` where neither is. One box holding the image may show it. Where it does not (a
/// slanted stretch beside an edge a hair off it, whose boxes meet however short), the image is on
/// the side its middle is on when it never meets the trims: the stretch is proved farther from
/// what each piece of the face's boundary stands for (`Curve::proved_apart` from an edge, boxes
/// from a point) than the image is from the stretch and that piece from what it stands for
/// ([`trims_of`]: a use's image may lie farther off its edge than the edge records).
fn side_all_along(
    run: &Run<'_>,
    b: &Side<'_>,
    face: Face<'_>,
    image: &Curve2,
    curve: &Curve,
    over: Extent1d,
    within: Length,
) -> Result<Option<UvSide>, Stopped> {
    run.charge(u64::try_from(face.uses().count()).unwrap_or(u64::MAX));
    let by_box = cell_side(face, image, over).filter(|s| *s != UvSide::Near);
    let Some(side) = by_box.or_else(|| face.side_of_cell(uv_box_over(image, Ivl::from(over.mid()))?)).filter(|s| *s != UvSide::Near) else {
        return Ok(None);
    };
    let gap = match pcurve_edge_gap(face.surface(), image, curve, &over, Aim::Against(within.mm()), &mut run.piece_budget(), run.stop) {
        Ok(gap) if gap.exceeds(within.mm()) == Some(false) => gap.upper(),
        Err(GapError::Undecided { why: Short::Stopped, .. }) => return Err(not_proved("the comparison was stopped", None)),
        _ => return Ok(None),
    };
    if by_box.is_some() {
        return Ok(Some(side));
    }
    let Some(space) = curve_box(curve, over) else { return Ok(None) };
    let Some(trims) = trims_of(run, b, face)? else { return Ok(None) };
    for trim in trims.iter() {
        run.goes_on()?;
        // Past the sum of the two, rounded up: at just that far the two may still touch.
        let clear = (Ivl::from(gap) + Ivl::from(trim.off)).hi.next_up();
        let e = match &trim.of {
            Stands::Point(at) if boxes_apart(&space, at, clear) => continue,
            Stands::Point(_) => return Ok(None),
            Stands::Edge(e) => *e,
        };
        let Some(EdgeShape::Curve { curve: ec, interval }) = b.brep.edge(e).map(Edge::shape) else { return Ok(None) };
        if curve_box(ec, *interval).is_some_and(|ec| boxes_apart(&space, &ec, clear)) {
            continue;
        }
        run.charge(APART_WORK);
        match curve.proved_apart(over, ec, *interval, Length::from_mm(clear), run.stop) {
            Ok(true) => {}
            Ok(false) => return Ok(None),
            Err(_) => return Err(not_proved("the comparison was stopped", None)),
        }
    }
    Ok(Some(side))
}

/// Prove edge `e` of the part's rim, as far as it is in the part, to lie on the faces of `cover`:
/// each stretch of it within reach of one of their edges all along, or on one of them: its image
/// there within reach of it all along (`pcurve_edge_gap`) and that image's enclosure inside the
/// trims (`Face::side_of_cell`). One box a stretch: `curve_lies_on_face` halves within itself, and
/// where the rims touch would spend its whole budget again at each halving here.
fn rim_on(run: &mut Run<'_>, part: &Part<'_>, cover: &Cover, to: &Side<'_>, e: EdgeId) -> Result<(), Stopped> {
    let Some(edge) = part.from.brep.edge(e) else { return Err(not_proved("an edge of a face could not be read", None)) };
    let EdgeShape::Curve { curve, interval } = edge.shape() else { return Ok(()) };
    let of_first = part.from.first;
    let what = "a face is not proved covered: its rim is not shown on the other body's faces all along";
    let own = run.reach(part.from.brep, edge.accuracy().map(|r| r.acc));
    let mine = image_on(curve, part.face.surface(), *interval, part.from.brep.resolution(), own);
    let mut images: BTreeMap<FaceId, Option<Curve2>> = BTreeMap::new();
    // The face ends at the edge's trim, which may be this far from it.
    let trim = trim_reach(run, part.from.brep, edge, &|f| f == part.face.id());
    whole_length(run, *interval, what, &|t| curve.point(t), &mut |run, over| {
        let Some(space) = curve_box(curve, over) else { return Ok(false) };
        let reach = stretch_reach(run, part.from.brep, edge, &space);
        if boxes_apart(&space, &part.space, outward(wider(reach, trim).mm() + part.lift)) || trim_off_part(part, e, over) {
            return Ok(true);
        }
        let q = curve.point(over.mid());
        // The reach at the middle itself, an end's record included: no stretch about it has more.
        let there = Extent3d::from_point(q).map_or(reach, |b| stretch_reach(run, part.from.brep, edge, &b));
        // Past the part, other faces may well hold it: only a point in the part ends the search.
        let here = in_part(part, mine.as_ref(), over.mid(), q, reach);
        let of_cover = |e: Edge<'_>| e.fins().any(|f| cover.faces.contains_key(&f.face));
        let mut by_corner = false;
        for h in run.near(to, q, reach, EntityKind::Vertex)? {
            let Entity::Vertex(v) = h.entity else { continue };
            let Some(v) = to.brep.vertex(v) else { continue };
            // All of it within a corner's own record of that corner of theirs.
            let record = run.reach(to.brep, v.accuracy().map(|r| r.acc));
            if !v.edges().any(of_cover) {
                continue;
            }
            if outward(space.max_distance_to_point(v.point())) <= record.mm() {
                return Ok(true);
            }
            by_corner |= h.distance <= record.mm();
        }
        for g in run.near(to, q, reach, EntityKind::Edge)? {
            let Entity::Edge(g) = g.entity else { continue };
            let Some(theirs) = to.brep.edge(g) else { continue };
            let EdgeShape::Curve { curve: gc, interval: gi } = theirs.shape() else { continue };
            if of_cover(theirs)
                && near_all_along(curve_curve_gap(curve, &over, gc, gi, Aim::Against(reach.mm()), &mut run.piece_budget(), run.stop), reach)?
            {
                return Ok(true);
            }
        }
        let held = run.near(to, q, there, EntityKind::Face)?;
        if held.is_empty() && !by_corner {
            return Err(Stopped::Differs(Finding::FaceOff { of_first, at: arr(q) }));
        }
        let on = |h: &Picked| matches!(h.entity, Entity::Face(g) if cover.faces.contains_key(&g));
        if here && !by_corner && !held.iter().any(|h| on(h) && h.distance <= there.mm()) {
            return Err(not_proved(what, Some(arr(q))));
        }
        for g in held {
            let Entity::Face(g) = g.entity else { continue };
            if !cover.faces.contains_key(&g) {
                continue;
            }
            let Some(theirs) = to.brep.face(g) else { continue };
            let res = to.brep.resolution();
            let whole = images.entry(g).or_insert_with(|| image_on(curve, theirs.surface(), *interval, res, reach));
            // An edge only a stretch of which is on this face has no image of it all.
            let Some(image) = whole.clone().or_else(|| image_on(curve, theirs.surface(), over, res, reach)) else { continue };
            if side_all_along(run, to, theirs, &image, curve, over, reach)? == Some(UvSide::Inside) {
                return Ok(true);
            }
        }
        Ok(false)
    })
}

/// How far a stretch of a covering face's edge is shown inside another covering face.
enum Lap {
    /// All of it, proved.
    Whole,
    /// Its middle: halving may prove the rest.
    Middle,
    No,
}

/// Whether the stretch `over` of edge `e` lies inside another of the covering faces: the union of
/// them goes on past it there, so it is no part of the union's rim.
fn lapped(run: &Run<'_>, cover: &Cover, to: &Side<'_>, e: EdgeId, curve: &Curve, over: Extent1d, reach: Length) -> Result<Lap, Stopped> {
    if cover.faces.len() < 2 {
        return Ok(Lap::No);
    }
    let mut lap = Lap::No;
    for h in run.near(to, curve.point(over.mid()), reach, EntityKind::Face)? {
        let Entity::Face(g) = h.entity else { continue };
        let Some(other) = to.brep.face(g).filter(|f| cover.faces.contains_key(&g) && !f.uses().any(|u| u.edge().id() == e)) else { continue };
        let Some(image) = image_on(curve, other.surface(), over, to.brep.resolution(), reach) else { continue };
        if side_all_along(run, to, other, &image, curve, over, reach)? == Some(UvSide::Inside) {
            return Ok(Lap::Whole);
        }
        if other.contains_uv(image.point(over.mid())) == Some(UvSide::Inside) {
            lap = Lap::Middle;
        }
    }
    Ok(lap)
}

/// Whether along the stretch `over` of edge `e` of the covering faces' rim (`uses`: which way its inside
/// lies) another edge of that rim runs within `reach` with its inside on the other side: the union goes
/// on across the two, as across one edge the uses cancel on. A kernel may keep two edges on one line
/// where three or more faces meet (0.67.0's T: two of its sheets on one, the third on the other).
/// What lies between the two is a sliver no wider than the reach (the module's sliver convention).
#[allow(clippy::too_many_arguments)]
fn carried_on(
    run: &Run<'_>,
    cover: &Cover,
    to: &Side<'_>,
    e: EdgeId,
    uses: i32,
    curve: &Curve,
    over: Extent1d,
    reach: Length,
) -> Result<Lap, Stopped> {
    let mut lap = Lap::No;
    let q = curve.point(over.mid());
    for h in run.near(to, q, reach, EntityKind::Edge)? {
        let Entity::Edge(g) = h.entity else { continue };
        let Some(&theirs) = cover.rim.get(&g).filter(|_| g != e) else { continue };
        let Some(EdgeShape::Curve { curve: gc, interval: gi }) = to.brep.edge(g).map(Edge::shape) else { continue };
        let foot =
            scx_bodyq::edge_closest_point(to.brep, g, q, &mut run.piece_budget(), run.stop).map_err(|e| undecided("an edge's nearest point", &e))?;
        let there = scx_bodyq::edge_at(to.brep, g, foot.parameter).map_err(|e| undecided("a point of an edge", &e))?.tangent;
        let here = scx_bodyq::edge_at(to.brep, e, over.mid()).map_err(|e| undecided("a point of an edge", &e))?.tangent;
        let across = if theirs.signum() == uses.signum() { Alignment::Opposite } else { Alignment::Same };
        if here.alignment(there, SAME_WAY) != across {
            continue;
        }
        if near_all_along(curve_curve_gap(curve, &over, gc, gi, Aim::Against(reach.mm()), &mut run.piece_budget(), run.stop), reach)? {
            return Ok(Lap::Whole);
        }
        lap = Lap::Middle;
    }
    Ok(lap)
}

/// Prove edge `e` of the rim of the covering faces' union (`uses`: which way its inside lies) not
/// to pass through the part: each stretch of it off the part's box, or within reach of an edge
/// of the face's rim all along with the insides on one side, or its image proved outside the
/// face's trims (`Face::side_of_cell` of its enclosure) and to stand for it all along
/// (`pcurve_edge_gap`), or proved so inside another covering face's ([`lapped`]), or carried on
/// across another edge of that rim ([`carried_on`]).
fn rim_not_through(run: &mut Run<'_>, part: &Part<'_>, cover: &Cover, to: &Side<'_>, e: EdgeId, uses: i32) -> Result<(), Stopped> {
    let Some(edge) = to.brep.edge(e) else { return Err(not_proved("an edge of a face could not be read", None)) };
    let EdgeShape::Curve { curve, interval } = edge.shape() else { return Ok(()) };
    let (brep, surface) = (part.from.brep, part.face.surface());
    let own = run.reach(to.brep, edge.accuracy().map(|r| r.acc));
    let whole = image_on(curve, surface, *interval, brep.resolution(), own);
    let what = "a face is not proved covered: the other body's faces on it are not shown to reach its rim all along";
    let trim = trim_reach(run, to.brep, edge, &|f| cover.faces.contains_key(&f));
    whole_length(run, *interval, what, &|t| curve.point(t), &mut |run, over| {
        let Some(space) = curve_box(curve, over) else { return Ok(false) };
        let reach = stretch_reach(run, to.brep, edge, &space);
        if boxes_apart(&space, &part.space, outward(wider(reach, trim).mm() + part.lift)) {
            return Ok(true);
        }
        let t = over.mid();
        let q = curve.point(t);
        // Past the part the union may end anywhere: only a point in the part ends the search.
        let q_box = Extent3d::from_point(q).unwrap_or(space);
        let aperture = wider(run.reach(brep, part.face.rim_accuracy()), wider(part.reach, stretch_reach(run, to.brep, edge, &q_box)));
        let image = whole.clone().or_else(|| image_on(curve, surface, over, brep.resolution(), aperture));
        if let Some(image) = &image
            && off_part(run, part, image, whole.is_some(), curve, over, aperture)?
        {
            return Ok(true);
        }
        let here = in_part(part, image.as_ref(), t, q, reach);
        let (mut rim_there, mut other_side) = (false, false);
        for h in run.near(part.from, q, aperture, EntityKind::Edge)? {
            let Entity::Edge(f) = h.entity else { continue };
            let Some(&mine) = part.rim.get(&f) else { continue };
            let Some(rim) = brep.edge(f) else { continue };
            let EdgeShape::Curve { curve: fc, interval: fi } = rim.shape() else { continue };
            rim_there |= h.distance <= wider(stretch_reach(run, brep, rim, &q_box), stretch_reach(run, to.brep, edge, &q_box)).mm();
            let near = wider(stretch_reach(run, brep, rim, &space), reach);
            if !near_all_along(curve_curve_gap(curve, &over, fc, fi, Aim::Against(near.mm()), &mut run.piece_budget(), run.stop), near)? {
                continue;
            }
            // A stretch no longer than the reach has no side of its own.
            if space.size().length() <= near.mm() {
                return Ok(true);
            }
            let foot =
                scx_bodyq::edge_closest_point(brep, f, q, &mut run.piece_budget(), run.stop).map_err(|e| undecided("an edge's nearest point", &e))?;
            let along = scx_bodyq::edge_at(brep, f, foot.parameter).map_err(|e| undecided("a point of an edge", &e))?.tangent;
            let theirs = scx_bodyq::edge_at(to.brep, e, t).map_err(|e| undecided("a point of an edge", &e))?.tangent;
            let runs = along.alignment(theirs, SAME_WAY);
            let one_side = if mine.signum() == uses.signum() { Alignment::Same } else { Alignment::Opposite };
            if runs == one_side {
                return Ok(true);
            }
            // Along the face's rim with its inside on the other side: a real side where the
            // stretch is longer than a corner's crossing of the reach.
            other_side |= runs != Alignment::Neither && space.size().length() > 4.0 * near.mm();
        }
        if let Some(image) = &image
            && side_all_along(run, part.from, part.face, image, curve, over, aperture)? == Some(UvSide::Outside)
        {
            return Ok(true);
        }
        let mut there = false;
        for lap in [lapped(run, cover, to, e, curve, over, reach)?, carried_on(run, cover, to, e, uses, curve, over, reach)?] {
            match lap {
                Lap::Whole => return Ok(true),
                Lap::Middle => there = true,
                Lap::No => {}
            }
        }
        run.charge(part.trims.saturating_mul(2));
        let through = !rim_there && image.is_some_and(|i| part.face.contains_uv(i.point(t)) == Some(UvSide::Inside));
        if here && !there && (other_side || through) {
            return Err(not_proved(what, Some(arr(q))));
        }
        Ok(false)
    })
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
        let (Some(r), Some(q)) = (region_of(a, *s), region_of(b, *t)) else {
            return Err(not_proved("the region of a shell could not be read", None));
        };
        regions.entry(r).or_default().insert(q);
        back.entry(q).or_default().insert(r);
    }
    if regions.values().chain(back.values()).any(|set| set.len() != 1) {
        return Err(Stopped::Differs(pieces()));
    }
    Ok(())
}

/// Whether `second` is the same solid as `first` (see the module notes), each probe's reach at
/// least `floor` mm, doing at most `work` units ([`work_for`]) in all: past it the answer is
/// [`SolidMatch::Unverified`].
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
    let spent = Cell::new(0);
    let mut run = Run::new(work, &spent, &stop, floor);
    let sides = kinds(a, &run).and_then(|ka| Ok((ka, kinds(b, &run)?)));
    let (ka, kb) = match sides {
        Ok(k) => k,
        Err(Stopped::Differs(f) | Stopped::Unverified(f)) => {
            run.coverage.work = spent.get();
            return (SolidMatch::Unverified(f), run.coverage);
        }
    };
    let sa = Side { brep: a, first: true, kinds: ka };
    let sb = Side { brep: b, first: false, kinds: kb };
    let done = cover_faces(&mut run, &sa, &sb)
        .and_then(|()| cover_faces(&mut run, &sb, &sa))
        .and_then(|()| cover_edges(&mut run, &sa, &sb))
        .and_then(|()| cover_edges(&mut run, &sb, &sa))
        .and_then(|()| pieces(&run, a, b))
        .and_then(|()| certify(&mut run, &sa, &sb))
        .and_then(|()| certify(&mut run, &sb, &sa))
        // What was shown of the edges is so of the trims.
        .and_then(|()| trims_held(&run, &sa))
        .and_then(|()| trims_held(&run, &sb))
        // The last query's work counts too, and nothing after it asked.
        .and_then(|()| run.goes_on());
    run.coverage.work = spent.get();
    let found = match done {
        Ok(()) => SolidMatch::Same(run.coverage),
        Err(Stopped::Differs(f)) => SolidMatch::Differs(f),
        Err(Stopped::Unverified(f)) => SolidMatch::Unverified(f),
    };
    (found, run.coverage)
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::collections::{BTreeMap, BTreeSet};
    use std::f64::consts::FRAC_1_SQRT_2;
    use std::sync::Arc;

    use scx_brep::{Brep, EdgeId, EdgeShape, FaceId, UseGeom, UvSide};
    use scx_curve::{Curve, Curve2, Line, Line2};
    use scx_num::cert::{Basis, Recorded};
    use scx_num::extent1d::Extent1d;
    use scx_num::extent2d::Extent2d;
    use scx_num::frame::Frame;
    use scx_num::units::{Accuracy, Length};
    use scx_num::vector2d::{Point2, Vec2 as Uv};
    use scx_num::vector3d::{Point3, Vec3 as V3};
    use scx_nurbs::{KnotVector, NurbsCurve};
    use scx_surface::Surface;

    use super::{
        Cover, Lap, Part, PlaneMap, Run, Side, SolidMatch, add_uses, carried_on, image_on, same_solid, same_solid_measured, side_all_along,
        trim_off_part, turned_plane, work_for,
    };
    use solidcraft_geom::bspline::NurbsSurface;
    use solidcraft_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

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
        let found = same_solid(&a, &b, 1e-6, work_for(&a, &b));
        assert!(matches!(found, SolidMatch::Differs(_)), "{found:?}");
        assert!(matches!(same_solid(&a, &a.clone(), 1e-6, work_for(&a, &a)), SolidMatch::Same(_)));
    }

    /// The height of [`run_of`]'s humps.
    const HUMP: f64 = 0.02;

    /// One edge from `a` to `b` (along x), a Bezier of degree 6 whose height off the straight line is
    /// `h (t (1 - t) (t - 1/2))^2 / m`, `m = 1/432` the greatest of that square (at
    /// `t = 1/2 ± 1/√12`): level with the line, and touching it, at its ends and its middle, and a hump
    /// `h` high between each two. An edge sampler that halves until a piece's middle is on its chord
    /// sees those three points alone. The square is `t²/4 - 3t³/2 + 13t⁴/4 - 3t⁵ + t⁶`, so the
    /// Bernstein heights are `Σ_k c_k C(i, k) / C(6, k)`: 0, 0, 1/60, -1/40, 1/60, 0, 0.
    fn run_of(a: Vec2, b: Vec2, h: f64) -> Seg2 {
        let y = [0.0, 0.0, 1.0 / 60.0, -1.0 / 40.0, 1.0 / 60.0, 0.0, 0.0].map(|c| 432.0 * h * c);
        let mut p = [b; 10];
        for (i, (q, y)) in p.iter_mut().zip(y).enumerate() {
            *q = Vec2::new(a.x + (b.x - a.x) * i as f64 / 6.0, a.y + y);
        }
        Seg2::Bezier { n: 6, p }
    }

    /// The loop of a 160 x 80 plate with a tab 0.3 wide and 1 long below its lower side at x = 25, the tab's
    /// end one edge with humps `h` high ([`run_of`]). No iso line at an eighth, three, five or seven eighths
    /// of the plate crosses the tab.
    fn tabbed(h: f64) -> Loop2 {
        let v = Vec2::new;
        let line = |a, b| Seg2::Line { a, b };
        Loop2 {
            segs: vec![
                line(v(0.0, 0.0), v(25.0, 0.0)),
                line(v(25.0, 0.0), v(25.0, -1.0)),
                run_of(v(25.0, -1.0), v(25.3, -1.0), h),
                line(v(25.3, -1.0), v(25.3, 0.0)),
                line(v(25.3, 0.0), v(160.0, 0.0)),
                line(v(160.0, 0.0), v(160.0, 80.0)),
                line(v(160.0, 80.0), v(0.0, 80.0)),
                line(v(0.0, 80.0), v(0.0, 0.0)),
            ],
        }
    }

    /// The plate as a sheet, with two holes: a round one and one 0.3 wide and 1 high whose upper side is
    /// one edge with humps `h` high.
    fn holed(h: f64) -> crate::Body {
        let v = Vec2::new;
        let line = |a, b| Seg2::Line { a, b };
        let slit = Loop2 {
            segs: vec![
                line(v(80.3, 41.0), v(80.3, 40.0)),
                line(v(80.3, 40.0), v(80.0, 40.0)),
                line(v(80.0, 40.0), v(80.0, 41.0)),
                run_of(v(80.0, 41.0), v(80.3, 41.0), h),
            ],
        };
        crate::patch_region(&Plane::XY, &Region2 { outer: tabbed(0.0), holes: vec![Loop2::circle(v(120.0, 40.0), 3.0), slit] }).unwrap()
    }

    fn plate(h: f64) -> crate::Body {
        crate::patch_region(&Plane::XY, &Region2 { outer: tabbed(h), holes: vec![] }).unwrap()
    }

    /// Neither way round is `a` the same as `b`, though each is the same as itself.
    fn told_apart(a: &crate::Body, b: &crate::Body) {
        for (x, y) in [(a, b), (b, a)] {
            let found = same_solid(x, y, 1e-6, work_for(x, y));
            assert!(!matches!(found, SolidMatch::Same(_)), "{found:?}");
            let itself = same_solid(x, &x.clone(), 1e-6, work_for(x, x));
            assert!(matches!(itself, SolidMatch::Same(_)), "{itself:?}");
        }
    }

    /// Decision 97, t2's second review of PF6091: an edge that leaves the other body's edge between two
    /// samples, the same edge holding it on both sides, is not the same edge. The humps (0.02 mm high,
    /// each 0.15 mm wide) are out of the plate or into it; 962e74a842 called both the same.
    #[test]
    fn an_excursion_of_a_rim_between_two_samples_is_not_the_same() {
        told_apart(&plate(0.0), &plate(-HUMP));
        told_apart(&plate(0.0), &plate(HUMP));
    }

    /// The same on a loop that is not the face's first: the third of three.
    #[test]
    fn an_excursion_of_a_holes_rim_is_not_the_same() {
        told_apart(&holed(0.0), &holed(HUMP));
        told_apart(&holed(0.0), &holed(-HUMP));
    }

    /// The same on a solid, where the tab's end is a wall.
    #[test]
    fn an_excursion_of_a_wall_is_not_the_same() {
        let solid = |h| crate::prism::extrude_planar_regions(&Plane::XY, &[Region2 { outer: tabbed(h), holes: vec![] }], 0.0, 5.0).unwrap();
        told_apart(&solid(0.0), &solid(HUMP));
        told_apart(&solid(0.0), &solid(-HUMP));
    }

    /// A body whose every face is written on another surface record, its exact NURBS image
    /// (`scx_bodyq::nurbs_twin`), is the same solid, proved by scx's certified gap of each face as
    /// trimmed from the other's surface (PF6250).
    #[test]
    fn a_body_on_other_surface_records_is_proved_the_same() {
        let region = Region2 { outer: Loop2::circle(Vec2::ZERO, 10.0), holes: vec![Loop2::circle(Vec2::new(3.0, 0.0), 2.0)] };
        let body = crate::prism::extrude_planar_regions(&Plane::XY, &[region], 0.0, 5.0).unwrap();
        let twin = crate::Body::of_brep(scx_bodyq::nurbs_twin(body.scx().unwrap(), &[]).unwrap().body);
        for (x, y) in [(&body, &twin), (&twin, &body)] {
            let found = same_solid(x, y, 1e-6, work_for(x, y));
            assert!(matches!(found, SolidMatch::Same(_)), "{found:?}");
        }
    }

    /// The comparison's work is bounded as a whole: whatever it is given, it does no more (but for
    /// the charges of the query that ran out), and out of work it is undecided, never the same nor
    /// a difference it did not measure. The plates of the excursion tests, whose rims leave each
    /// other by degrees, end within a fraction of what they are given.
    #[test]
    fn the_whole_comparison_keeps_to_its_work() {
        let (a, b) = (holed(0.0), holed(HUMP));
        for (x, y) in [(&a, &b), (&b, &a), (&a, &a)] {
            let given = work_for(x, y);
            let (found, did) = same_solid_measured(x, y, 1e-6, given);
            assert!(did.work < given / 4, "{} of {given}: {found:?}", did.work);
            for part in [0, 1, did.work / 4, did.work / 2] {
                let (short, spent) = same_solid_measured(x, y, 1e-6, part);
                assert!(!matches!(short, SolidMatch::Same(_)), "{part} of {}: {short:?}", did.work);
                assert!(spent.work <= part + 4096, "given {part}, did {}", spent.work);
            }
        }
        let (short, _) = same_solid_measured(&a, &a, 1e-6, 1);
        assert!(matches!(short, SolidMatch::Unverified(_)), "{short:?}");
    }

    /// `body` with the image of face `f`'s use of edge `e` made by `to` from its line and interval, and
    /// `bound` mm recorded for it.
    fn with_trim(body: &Brep, f: FaceId, e: EdgeId, bound: f64, to: impl Fn(Line2, Extent1d) -> Curve2) -> Brep {
        let mut d = body.edit();
        let face = d.face_mut(f).unwrap();
        let u = face.loops.iter_mut().flat_map(|l| l.uses.iter_mut()).find(|u| u.edge == e).unwrap();
        let UseGeom::Pcurve { curve: Curve2::Line(l), interval } = &u.geom else { panic!("a line's image: {:?}", u.geom) };
        u.geom = UseGeom::Pcurve { curve: to(*l, *interval), interval: *interval };
        u.bound = Some(Arc::new(Recorded { acc: Accuracy::new(Length::from_mm(bound)).unwrap(), basis: Basis::Measured }));
        d.finish(&scx_brep::Document::with_resolution(body.resolution())).map_err(|e| format!("{e:?}")).unwrap().0
    }

    /// On which side of face `f`'s trims the segment from `a` to `b` (on the face's surface) is proved
    /// to lie, all of it, and where its points at these fractions of it do lie.
    fn segment_side(body: &Brep, f: FaceId, [a, b]: [Point3; 2], at: &[f64]) -> (Option<UvSide>, Vec<Option<UvSide>>) {
        let (spent, stop) = (Cell::new(0), scx_num::budget::Stop::new());
        let run = Run::new(1 << 22, &spent, &stop, 1e-6);
        let side = Side { brep: body, first: true, kinds: BTreeMap::new() };
        let face = body.face(f).unwrap();
        let length = a.distance(b);
        let curve = Curve::Line(Line::new(a, (b - a) * (1.0 / length)).unwrap());
        let over = Extent1d::new(0.0, length).unwrap();
        let within = run.reach(body, None);
        let image = image_on(&curve, face.surface(), over, body.resolution(), within).unwrap();
        let found = side_all_along(&run, &side, face, &image, &curve, over, within).map_err(|_| "stopped").unwrap();
        (found, at.iter().map(|t| face.contains_uv(image.point(over.evaluate(*t)))).collect())
    }

    /// An 8 x 4 plate slanted by the angle of a 3-4-5 triangle, so no box of a stretch along its edges
    /// lies clear of them; its face, the edge along its length from the origin, and the point `x` along
    /// that edge and `y` into the plate.
    fn slanted_plate() -> (Brep, FaceId, EdgeId, impl Fn(f64, f64) -> Point3) {
        let at = |x: f64, y: f64| Vec2::new(0.8 * x - 0.6 * y, 0.6 * x + 0.8 * y);
        let p = [at(0.0, 0.0), at(8.0, 0.0), at(8.0, 4.0), at(0.0, 4.0)];
        let segs = (0..4).map(|i| Seg2::Line { a: p[i], b: p[(i + 1) % 4] }).collect();
        let sheet = crate::patch_region(&Plane::XY, &Region2 { outer: Loop2 { segs }, holes: vec![] }).unwrap();
        let body = sheet.scx().unwrap().clone();
        let point = move |x: f64, y: f64| {
            let q = at(x, y);
            Point3::new(q.x, q.y, 0.0)
        };
        let f = body.faces().next().unwrap().id();
        let on = |p: Point3| p.distance(point(0.0, 0.0)) < 1e-9 || p.distance(point(8.0, 0.0)) < 1e-9;
        let e = body.edges().find(|e| on(e.start().point()) && on(e.end().point())).unwrap().id();
        (body, f, e, point)
    }

    /// Decision 97, t2's third review of PF6091: a use's trim may lie farther off its edge than the edge's
    /// own record. The edge records nothing (its reach is `z`); the trim bows `3 z` into the plate a
    /// quarter along it and is back before the middle, inside the `4 z` its use records. A segment
    /// `2 z` inside the edge is clear of the edge by more than its reach, and its middle is in the face,
    /// yet it crosses the trim twice: it is not proved on one side. e525b1a8ff proved it inside.
    #[test]
    fn a_trim_bowed_off_its_edge_is_not_passed_over() {
        let (body, f, e, point) = slanted_plate();
        let (spent, stop) = (Cell::new(0), scx_num::budget::Stop::new());
        let z = Run::new(0, &spent, &stop, 1e-6).reach(&body, None).mm();
        let bowed = with_trim(&body, f, e, 4.0 * z, |l, i| {
            let (a, h) = (i.min(), i.length() / 8.0);
            let quarter = if point(0.0, 0.0).distance(body.edge(e).unwrap().start().point()) < 1.0 { 2.0 } else { 6.0 };
            // Square to the edge, into the plate, by its 3-4-5 slant: the uv is the model's plane.
            let inward = Uv::new(-0.6, 0.8);
            assert_eq!(body.face(f).unwrap().contains_uv(l.point(i.mid()) + inward * 0.1), Some(UvSide::Inside));
            let at = [a, a + (quarter - 1.0) * h, a + quarter * h, a + (quarter + 1.0) * h, i.max()];
            let points = (0..5).map(|k| l.point(at[k]) + inward * if k == 2 { 3.0 * z } else { 0.0 }).map(|p| [p.x, p.y]).collect();
            let knots = [a].into_iter().chain(at).chain([i.max()]).collect();
            Curve2::Nurbs(Arc::new(NurbsCurve::<2>::new(KnotVector::new(1, knots).unwrap(), points, None).unwrap()))
        });
        let along = |y: f64| [point(0.5, y), point(7.5, y)];
        let quarter = (2.0 - 0.5) / 7.0;
        let (proved, points) = segment_side(&bowed, f, along(2.0 * z), &[0.0, quarter, 0.5, 1.0]);
        assert_eq!(points, [UvSide::Inside, UvSide::Outside, UvSide::Inside, UvSide::Inside].map(Some), "the segment crosses the trim twice");
        assert_eq!(proved, None, "not on one side");
        // Clear of the trim as well as of the edge, it is proved; so is the first segment beside the straight trim.
        assert_eq!(segment_side(&bowed, f, along(10.0 * z), &[]).0, Some(UvSide::Inside));
        assert_eq!(segment_side(&body, f, along(2.0 * z), &[]).0, Some(UvSide::Inside));
    }

    /// The same of a use with no curve edge: a cone's apex, its image drawn `30 z` short of the point.
    /// A ruling that stops `10 z` short of the apex passes that image, though no edge with a curve is
    /// within its reach: not proved on one side. One that stops `100 z` short of the apex is.
    #[test]
    fn a_collapsed_use_off_its_point_is_not_passed_over() {
        let profile = Loop2::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(4.0, 0.0), Vec2::new(0.0, 3.0)]);
        let cone = crate::revolve(&Plane::XZ, &[Region2 { outer: profile, holes: vec![] }], Vec2::ZERO, Vec2::Y, std::f64::consts::TAU).unwrap();
        let cone = cone.first().unwrap();
        let body = cone.scx().unwrap().clone();
        let (f, e) = body
            .faces()
            .filter(|f| matches!(f.surface(), scx_surface::Surface::Cone(_)))
            .flat_map(|f| f.uses().map(move |u| (f.id(), u.edge())))
            .find_map(|(f, e)| matches!(e.shape(), EdgeShape::Collapsed).then(|| (f, e.id())))
            .unwrap();
        let (spent, stop) = (Cell::new(0), scx_num::budget::Stop::new());
        let z = Run::new(0, &spent, &stop, 1e-6).reach(&body, None).mm();
        let apex = body.edge(e).unwrap().start().point();
        let surface = body.face(f).unwrap().surface().clone();
        let middle = body.face(f).unwrap().uv_extent().unwrap().mid();
        let short = with_trim(&body, f, e, 40.0 * z, |l, i| {
            // Toward the face's middle until the image is 30 z from the apex.
            let from = l.point(i.mid());
            let lift = |s: f64| surface.point(from + Uv::new(0.0, (middle.y - from.y) * s)).distance(apex);
            let (mut lo, mut hi) = (0.0, 1.0);
            for _ in 0..80 {
                let m = 0.5 * (lo + hi);
                if lift(m) > 30.0 * z { hi = m } else { lo = m }
            }
            Curve2::Line(Line2::new(l.origin() + Uv::new(0.0, (middle.y - from.y) * lo), l.direction()).unwrap())
        });
        // The ruling through the face's middle, opposite the seam.
        let foot = surface.point(middle);
        let down = (foot - apex) * (1.0 / foot.distance(apex));
        let ruling = |stop: f64| [foot, apex + down * (stop * z)];
        let (proved, points) = segment_side(&short, f, ruling(10.0), &[0.0, 0.5, 1.0]);
        assert_eq!(points, [UvSide::Inside, UvSide::Inside, UvSide::Outside].map(Some), "the ruling passes the apex's image");
        assert_eq!(proved, None, "not on one side");
        assert_eq!(segment_side(&short, f, ruling(100.0), &[]).0, Some(UvSide::Inside));
        assert_eq!(segment_side(&body, f, ruling(10.0), &[]).0, Some(UvSide::Inside));
    }

    /// The last query's charge counts too: a comparison that ends past the work it was given is
    /// undecided, though every query of it was answered. e525b1a8ff called it the same.
    #[test]
    fn a_comparison_that_ends_past_its_work_is_not_the_same() {
        let a = plate(0.0);
        let (found, did) = same_solid_measured(&a, &a.clone(), 1e-6, work_for(&a, &a));
        assert!(matches!(found, SolidMatch::Same(_)), "{found:?}");
        for short in [1, 2] {
            let (found, spent) = same_solid_measured(&a, &a.clone(), 1e-6, did.work - short);
            assert!(matches!(found, SolidMatch::Unverified(_)), "given {}, did {}: {found:?}", did.work - short, spent.work);
        }
        let (found, _) = same_solid_measured(&a, &a.clone(), 1e-6, did.work + 1);
        assert!(matches!(found, SolidMatch::Same(_)), "{found:?}");
    }

    /// The 8 x 4 plate from the origin, its lower side's image bowed into it by `h` over x = 0.49 .. 0.51
    /// (peak at 0.5), `bound` recorded for the use. The edge itself stays straight.
    fn bowed_plate(h: f64, bound: f64) -> (crate::Body, crate::Body) {
        let v = Vec2::new;
        let segs = vec![(v(0.0, 0.0), v(8.0, 0.0)), (v(8.0, 0.0), v(8.0, 4.0)), (v(8.0, 4.0), v(0.0, 4.0)), (v(0.0, 4.0), v(0.0, 0.0))];
        let outer = Loop2 { segs: segs.into_iter().map(|(a, b)| Seg2::Line { a, b }).collect() };
        let plain = crate::patch_region(&Plane::XY, &Region2 { outer, holes: vec![] }).unwrap();
        let body = plain.scx().unwrap().clone();
        let f = body.faces().next().unwrap().id();
        let e = body.edges().find(|e| e.start().point().y.abs() + e.end().point().y.abs() < 1e-9).unwrap().id();
        let surface = body.face(f).unwrap().surface().clone();
        let bowed = with_trim(&body, f, e, bound, |l, i| {
            // The image's parameter where the model's x is `x`: the edge is 8 long, whichever way it runs.
            let from = surface.point(l.point(i.min())).x;
            let to = surface.point(l.point(i.max())).x;
            let at = |x: f64| i.evaluate((x - from) / (to - from));
            let up = Uv::new(0.0, h);
            assert!((surface.point(l.point(at(0.5)) + up).y - h).abs() < 1e-12, "the plane's v is the model's y");
            let mut bow = [(at(0.49), 0.0), (at(0.5), 1.0), (at(0.51), 0.0)];
            bow.sort_by(|a, b| a.0.total_cmp(&b.0));
            let at: Vec<(f64, f64)> = [(i.min(), 0.0)].into_iter().chain(bow).chain([(i.max(), 0.0)]).collect();
            let points = at.iter().map(|(t, s)| l.point(*t) + up * *s).map(|p| [p.x, p.y]).collect();
            let knots = [i.min()].into_iter().chain(at.iter().map(|(t, _)| *t)).chain([i.max()]).collect();
            Curve2::Nurbs(Arc::new(NurbsCurve::<2>::new(KnotVector::new(1, knots).unwrap(), points, None).unwrap()))
        });
        (plain, crate::Body::of_brep(bowed))
    }

    /// Decision 97, t2's fourth review of PF6091 (1222sQ): the edges of two faces may be one while a trim
    /// leaves its own by more than it records. The bow, `20 z` high under a record of `z`, lies between
    /// the lines probed and moves the area by 2e-6 mm² alone: not the same, either way round, nor is the
    /// bowed plate proved the same as itself. fe51cb58b6 called them the same by their edges. A bow of
    /// `3 z` under a record of `4 z` is within what the plate says of itself: the same solid.
    #[test]
    fn a_trim_farther_off_its_edge_than_it_records_is_not_the_same() {
        let z = scx_num::units::Resolution::DEFAULT.zone().mm();
        let same = |x: &crate::Body, y: &crate::Body| same_solid(x, y, 1e-6, work_for(x, y));
        let (plain, bowed) = bowed_plate(20.0 * z, z);
        for (x, y) in [(&plain, &bowed), (&bowed, &plain), (&bowed, &bowed)] {
            let found = same(x, y);
            assert!(!matches!(found, SolidMatch::Same(_)), "{found:?}");
        }
        let (plain, sliver) = bowed_plate(3.0 * z, 4.0 * z);
        // Both trims moved, and apart: one into the plate and one out of it.
        let (_, other) = bowed_plate(-3.0 * z, 4.0 * z);
        for (x, y) in [(&plain, &sliver), (&sliver, &plain), (&sliver, &sliver), (&other, &sliver), (&sliver, &other)] {
            let found = same(x, y);
            assert!(matches!(found, SolidMatch::Same(_)), "{found:?}");
        }
    }

    /// The same 8 x 4 plate as one bilinear net whose corner at (8, 0) is a square of its uv, u 0.6 .. 1 and
    /// v 0 .. 0.4, all at that corner but for its middle, which stands `h` into the plate. The images of the
    /// lower and the right side end at the square's two far corners, both exactly on the vertex; the
    /// straight joint between them (from (0.6, 0) to (1, 0.4)) passes the middle, `h` from it.
    fn jointed_plate(h: f64) -> crate::Body {
        let (us, vs) = ([0.0, 0.6, 0.8, 1.0], [0.0, 0.2, 0.4, 1.0]);
        let corner = Vec3::new(8.0, 0.0, 0.0);
        let mut net = Vec::new();
        for (j, v) in vs.iter().enumerate() {
            for (i, u) in us.iter().enumerate() {
                net.push(match (i, j) {
                    (0, _) => Vec3::new(0.0, 4.0 * v, 0.0),
                    (_, 3) => Vec3::new(8.0 * u, 4.0, 0.0),
                    (2, 1) => corner + Vec3::new(-h, h, 0.0) * std::f64::consts::FRAC_1_SQRT_2,
                    _ => corner,
                });
            }
        }
        let knots = |k: [f64; 4]| [k[0]].into_iter().chain(k).chain([k[3]]).collect::<Vec<_>>();
        let surface = NurbsSurface::new([1, 1], [knots(us), knots(vs)], &net, &[1.0; 16]).unwrap();
        let net = crate::tspline::nurbs_sheet(&surface).unwrap();
        let net = net.scx().unwrap().faces().next().unwrap().surface().clone();
        let (plain, _) = bowed_plate(0.0, 1e-5);
        let body = plain.scx().unwrap();
        let mut d = body.edit();
        let f = body.faces().next().unwrap().id();
        let ends: BTreeMap<EdgeId, (Extent1d, [Point3; 2])> = body
            .edges()
            .filter_map(|e| match e.shape() {
                EdgeShape::Curve { interval, .. } => Some((e.id(), (*interval, [e.start().point(), e.end().point()]))),
                EdgeShape::Collapsed => None,
            })
            .collect();
        let face = d.face_mut(f).unwrap();
        face.surface = net;
        for u in face.loops.iter_mut().flat_map(|l| l.uses.iter_mut()) {
            let (over, at) = ends[&u.edge];
            let right = at.iter().all(|p| p.x > 7.0);
            let uv = at.map(|p| {
                let u = if p.x < 1.0 {
                    0.0
                } else if right || p.y > 1.0 {
                    1.0
                } else {
                    0.6
                };
                let v = if p.y > 1.0 {
                    1.0
                } else if right {
                    0.4
                } else {
                    0.0
                };
                [u, v]
            });
            let knots = KnotVector::new(1, vec![over.min(), over.min(), over.max(), over.max()]).unwrap();
            u.geom = UseGeom::Pcurve { curve: Curve2::Nurbs(Arc::new(NurbsCurve::<2>::new(knots, uv.to_vec(), None).unwrap())), interval: over };
            u.bound = None;
        }
        let made = d.finish(&scx_brep::Document::with_resolution(body.resolution())).map_err(|e| format!("{e:?}")).unwrap();
        crate::Body::of_brep(made.0)
    }

    /// The same of the piece of the boundary between two uses: every use lies on its edge and both ends of
    /// the joint on the vertex, yet it strays `20 z` between them. No record allows that, so what the face
    /// covers there is not known: not proved the same even as itself (its surface being the same record,
    /// nothing else is in the way; fe51cb58b6 called it the same), nor as the plain plate. Straying `2 z`,
    /// within what the two ends may be off the vertex, it is the same as itself.
    #[test]
    fn a_joint_farther_off_than_its_ends_is_not_the_same() {
        let z = scx_num::units::Resolution::DEFAULT.zone().mm();
        let same = |x: &crate::Body, y: &crate::Body| same_solid(x, y, 1e-6, work_for(x, y));
        let near = jointed_plate(2.0 * z);
        let found = same(&near, &near.clone());
        assert!(matches!(found, SolidMatch::Same(_)), "{found:?}");
        let (plain, _) = bowed_plate(0.0, z);
        let far = jointed_plate(20.0 * z);
        for (x, y) in [(&far, &far.clone()), (&plain, &far), (&far, &plain)] {
            let found = same(x, y);
            assert!(!matches!(found, SolidMatch::Same(_)), "{found:?}");
        }
    }

    /// A T of 10 x 10 sheets sewn along the x axis, the floor's halves at z = 0 and the rib up from them; `two`,
    /// as 0.67.0 kept it: the half at +y on an edge of its own, lying on the other two's between the same
    /// two vertices.
    fn tee(two: bool) -> crate::Body {
        let square = |plane: &Plane, y0: f64, y1: f64| {
            let p = [(0.0, y0), (10.0, y0), (10.0, y1), (0.0, y1)].map(|(x, y)| Vec2::new(x, y));
            let segs = (0..4).map(|i| Seg2::Line { a: p[i], b: p[(i + 1) % 4] }).collect();
            crate::patch_region(plane, &Region2 { outer: Loop2 { segs }, holes: vec![] }).unwrap()
        };
        let upright = Plane { origin: Vec3::ZERO, x: Vec3::new(1.0, 0.0, 0.0), y: Vec3::new(0.0, 0.0, 1.0) };
        let (left, right, rib) = (square(&Plane::XY, -10.0, 0.0), square(&Plane::XY, 0.0, 10.0), square(&upright, 0.0, 10.0));
        let sewn = crate::stitch(&[&left, &right, &rib], 0.0).unwrap();
        if !two {
            return sewn;
        }
        let body = sewn.scx().unwrap();
        let line = body.edges().find(|e| e.fins().count() == 3).unwrap();
        let right = body.faces().find(|f| f.bounding_box().unwrap().max().y > 5.0).unwrap().id();
        let mut d = body.edit();
        let own = d.add_edge(scx_brep::EdgeGeom::new(line.shape().clone(), [line.start().id(), line.end().id()])).unwrap();
        let mut face = d.remove_face(right).unwrap();
        for u in face.loops.iter_mut().flat_map(|l| l.uses.iter_mut()).filter(|u| u.edge == line.id()) {
            u.edge = own;
        }
        d.add_face(face).unwrap();
        let made = d.finish(&scx_brep::Document::with_resolution(body.resolution())).map_err(|e| format!("{e:?}")).unwrap().0;
        crate::Body::of_brep(made)
    }

    /// Decision 97 (APP-22, scx PF6623): 0.67.0 kept two edges on the line where a T's three sheets meet, one
    /// with two of them and one with the third, 11 in all; scx keeps one, 10 in all. They are the same
    /// sheets, both ways round.
    #[test]
    fn a_tee_with_two_edges_on_its_line_is_the_tee_with_one() {
        let (one, two) = (tee(false), tee(true));
        assert_eq!([one.edge_count(), two.edge_count()], [10, 11]);
        for (x, y) in [(&one, &two), (&two, &one), (&two, &two)] {
            let found = same_solid(x, y, 1e-6, work_for(x, y));
            assert!(matches!(found, SolidMatch::Same(_)), "{found:?}");
        }
    }

    /// Two edges of the covering faces' rim are one the union goes on across only when they run within the
    /// reach of each other with their insides on opposite sides: the long sides, at y = 2 and 2.001, of a
    /// slot through a 10 x 4 plate, asked within 0.002 and within 0.0005; and with one's inside turned.
    #[test]
    fn a_rim_is_carried_on_only_by_one_as_near_facing_it() {
        let round = |p: [(f64, f64); 4]| Loop2 {
            segs: (0..4).map(|i| Seg2::Line { a: Vec2::new(p[i].0, p[i].1), b: Vec2::new(p[(i + 1) % 4].0, p[(i + 1) % 4].1) }).collect(),
        };
        let region = Region2 {
            outer: round([(0.0, 0.0), (10.0, 0.0), (10.0, 4.0), (0.0, 4.0)]),
            holes: vec![round([(3.0, 2.0), (3.0, 2.001), (7.0, 2.001), (7.0, 2.0)])],
        };
        let plate = crate::patch_region(&Plane::XY, &region).unwrap();
        let body = plate.scx().unwrap();
        let (spent, stop) = (Cell::new(0), scx_num::budget::Stop::new());
        let run = Run::new(1 << 22, &spent, &stop, 1e-6);
        let side = Side { brep: body, first: false, kinds: BTreeMap::new() };
        let face = body.faces().next().unwrap();
        let mut cover = Cover { faces: BTreeMap::from([(face.id(), 1)]), rim: BTreeMap::new(), against: BTreeSet::new(), off: Vec::new() };
        add_uses(&mut cover.rim, face, 1);
        let at = |y: f64| body.edges().find(|e| [e.start(), e.end()].iter().all(|v| (v.point().y - y).abs() < 1e-9)).unwrap();
        let (low, high) = (at(2.0), at(2.001));
        let EdgeShape::Curve { curve, interval } = low.shape() else { panic!("a line") };
        let uses = cover.rim[&low.id()];
        let asked = |cover: &Cover, reach: f64| {
            carried_on(&run, cover, &side, low.id(), uses, curve, *interval, Length::from_mm(reach)).map_err(|_| "stopped").unwrap()
        };
        assert!(matches!(asked(&cover, 0.002), Lap::Whole));
        assert!(matches!(asked(&cover, 0.0005), Lap::No));
        let turned = -cover.rim[&high.id()];
        cover.rim.insert(high.id(), turned);
        assert!(matches!(asked(&cover, 0.002), Lap::No));
    }

    /// 2^40 mm, where neighbouring coordinates are 2^-12 apart.
    const FAR: f64 = 1_099_511_627_776.0;
    /// The side of [`far_plates`]'s face the trims are drawn off to, and how far past it (t2's numbers).
    const OFF: f64 = 1.0 / 16384.0;
    const LITTLE: f64 = 1.0 / 65536.0;

    /// The 4 x 4 plate from (1, 0) to (5, 4) of a plane's uv, the image of its side at u = 1 drawn at
    /// `1 + OFF` (recorded), on the plane of t2's fifth review, whose origin is 2^40 off, and as controls
    /// on the same plane at the origin and on one moved and slanted: the body, its face and that side.
    fn far_plates() -> Vec<(Brep, FaceId, EdgeId)> {
        let slanted = |k: f64| Plane { origin: Vec3::new(k, -k, k), x: Vec3::new(0.8, 0.0, -0.6), y: Vec3::new(0.36, 0.8, 0.48) };
        [Plane { origin: Vec3::new(FAR, 0.0, 0.0), ..Plane::XY }, Plane::XY, slanted(1048576.0)]
            .map(|plane| {
                let p = [(1.0, 0.0), (5.0, 0.0), (5.0, 4.0), (1.0, 4.0)].map(|(x, y)| Vec2::new(x, y));
                let segs = (0..4).map(|i| Seg2::Line { a: p[i], b: p[(i + 1) % 4] }).collect();
                let sheet = crate::patch_region(&plane, &Region2 { outer: Loop2 { segs }, holes: vec![] }).unwrap();
                let body = sheet.scx().unwrap().clone();
                let face = body.faces().next().unwrap();
                let at_one = |c: &Curve2, t: f64| (c.point(t).x - 1.0).abs() < 1e-3;
                let on_side = |g: &UseGeom| match g {
                    UseGeom::Pcurve { curve, interval } => at_one(curve, interval.min()) && at_one(curve, interval.max()),
                    UseGeom::Point(_) => false,
                };
                let (f, e) = (face.id(), face.uses().find(|u| on_side(u.geom())).unwrap().edge().id());
                let moved = with_trim(&body, f, e, 1e-3, |l, _| Curve2::Line(Line2::new(l.origin() + Uv::new(OFF, 0.0), l.direction()).unwrap()));
                (moved, f, e)
            })
            .into()
    }

    /// The part of face `f` in `cell` of its plane turned so that u runs along its (1, 1), or of its own uv.
    fn part_in<'a>(side: &'a Side<'a>, f: FaceId, rim: &'a BTreeMap<EdgeId, i32>, turned: bool, cell: Extent2d) -> Part<'a> {
        let face = side.brep.face(f).unwrap();
        let Surface::Plane(own) = face.surface() else { panic!("a plane") };
        let frame = own.frame();
        let along = frame.x().as_vec() + frame.y().as_vec();
        let surface = if turned {
            Surface::Plane(scx_surface::Plane::new(Frame::new(frame.origin(), frame.z().as_vec(), along).unwrap()))
        } else {
            face.surface().clone()
        };
        let space = surface.box_over(cell).unwrap();
        Part { from: side, face, surface, turned, lift: 0.0, cell, whole: false, space, rim, reach: Length::from_mm(1e-5), trims: 4 }
    }

    /// Decision 97, t2's fifth review of PF6091 (1222vY): a plane's uv and its turned plane's go to each
    /// other without the size of their common origin. The trim stands at x = 1 + 2^-14; the piece of it at
    /// y in [1, 1 + 2^-16] has turned v = (y - x) / √2 in [-4.31584e-5, -3.23688e-5], so it is in the cell
    /// of v in [-5e-5, -3e-5] and off that of [1e-5, 3e-5]. Through the points of a plane 2^40 off it was
    /// put at v from 0, off the first cell: a trim passed over (d7c1d0b7af).
    #[test]
    fn a_trim_is_placed_on_a_turned_plane_however_far_off_its_origin_is() {
        for (body, f, e) in far_plates() {
            let (side, rim) = (Side { brep: &body, first: true, kinds: BTreeMap::new() }, BTreeMap::new());
            let u = body.face(f).unwrap().uses().find(|u| u.edge().id() == e).unwrap();
            let UseGeom::Pcurve { curve, interval } = u.geom() else { panic!("an image") };
            let (from, to) = (curve.point(interval.min()).y, curve.point(interval.max()).y);
            let mut ends = [1.0, 1.0 + LITTLE].map(|y| interval.evaluate((y - from) / (to - from)));
            ends.sort_by(f64::total_cmp);
            let over = Extent1d::new(ends[0], ends[1]).unwrap();
            let passed =
                |lo: f64, hi: f64| trim_off_part(&part_in(&side, f, &rim, true, Extent2d::from_bounds(1.414, lo, 1.415, hi).unwrap()), e, over);
            assert!(!passed(-5e-5, -3e-5), "the trim is in the cell");
            assert!(passed(1e-5, 3e-5), "the trim is off the cell");
        }
    }

    /// The other way, from a turned cell to the face's own uv: one of 2^-19 about the point 2^-16 inside the
    /// trim is inside the face, and one as far outside it outside. Through points 2^40 off (whose
    /// coordinates are 2^-12 apart) both were outside, and a part of the face was skipped.
    #[test]
    fn a_turned_cell_is_on_its_side_of_the_trims_however_far_off_its_origin_is() {
        for (body, f, _) in far_plates() {
            let (side, rim) = (Side { brep: &body, first: true, kinds: BTreeMap::new() }, BTreeMap::new());
            for (past, want) in [(LITTLE, UvSide::Inside), (-LITTLE, UvSide::Outside)] {
                let (x, y) = (1.0 + OFF + past, 2.0);
                let (u, v, h) = ((x + y) * FRAC_1_SQRT_2, (y - x) * FRAC_1_SQRT_2, LITTLE / 16.0);
                let cell = Extent2d::from_bounds(u - h, v - h, u + h, v + h).unwrap();
                assert_eq!(part_in(&side, f, &rim, true, cell).side(), Some(want));
            }
        }
    }

    /// The part of a face in a cell of its own uv, turned along a cylinder's ruling, is in the turned
    /// cell, and that is no wider than the cell's corners make it: x in 1 + 2^-14 + [0, 2^-16] and y in
    /// 1 + [0, 2^-16] have (x + y, y - x) / √2 for the plates whose ruling (1, 1, 0) is in their plane.
    #[test]
    fn a_part_turned_is_in_its_cell_however_far_off_its_origin_is() {
        let c = FRAC_1_SQRT_2;
        let across = Plane { origin: Vec3::ZERO, x: Vec3::new(0.0, 0.0, 1.0), y: Vec3::new(c, -c, 0.0) };
        let rod =
            crate::prism::extrude_planar_regions(&across, &[Region2 { outer: Loop2::circle(Vec2::ZERO, 1.0), holes: vec![] }], 0.0, 5.0).unwrap();
        let rod = rod.scx().unwrap();
        let wall = rod.faces().find(|f| matches!(f.surface(), Surface::Cylinder(_))).unwrap().id();
        let to = Side { brep: rod, first: false, kinds: BTreeMap::new() };
        for (body, f, _) in far_plates().into_iter().take(2) {
            let (side, rim) = (Side { brep: &body, first: true, kinds: BTreeMap::new() }, BTreeMap::new());
            let (x, y) = (1.0 + OFF, 1.0);
            let part = part_in(&side, f, &rim, false, Extent2d::from_bounds(x, y, x + LITTLE, y + LITTLE).unwrap());
            let cell = turned_plane(&part, &[wall], &to, Point3::ORIGIN).unwrap().1;
            // The ruling may be read either way along: u and v then both change sign.
            let same_way = if cell.mid().x > 0.0 { 1.0 } else { -1.0 };
            let true_u = [(x + y) * c, (x + y + 2.0 * LITTLE) * c].map(|u| u * same_way);
            let true_v = [(y - x - LITTLE) * c, (y - x + LITTLE) * c].map(|v| v * same_way);
            for (at, [a, b]) in [(cell.x_interval(), true_u), (cell.y_interval(), true_v)] {
                let (lo, hi) = (a.min(b), a.max(b));
                assert!(at.min() <= lo + 1e-15 && hi - 1e-15 <= at.max(), "{at:?} holds {lo} .. {hi}");
                assert!(at.min() >= lo - 1e-13 && at.max() <= hi + 1e-13, "{at:?} is no wider than {lo} .. {hi}");
            }
        }
    }

    /// The map itself, there and back, on planes at the origin, far off, and far off and slanted: each box
    /// holds the point's place on the other plane ((x + y, y - x) / √2 there) and is no wider than
    /// rounding, whatever the origin. Two planes that do not share it have no map.
    #[test]
    fn two_planes_uv_are_mapped_without_their_origin() {
        let slant = (V3::new(0.48, -0.6, 0.64), V3::new(0.8, 0.0, -0.6));
        let flat = (V3::new(0.0, 0.0, 1.0), V3::new(1.0, 0.0, 0.0));
        for (origin, (z, x)) in
            [(Point3::ORIGIN, flat), (Point3::new(FAR, 0.0, 0.0), flat), (Point3::ORIGIN, slant), (Point3::new(FAR, -FAR, 0.5 * FAR), slant)]
        {
            let own = Frame::new(origin, z, x).unwrap();
            let turned = Frame::new(origin, z, own.x().as_vec() + own.y().as_vec()).unwrap();
            let [own, turned] = [own, turned].map(|f| Surface::Plane(scx_surface::Plane::new(f)));
            for (x, y) in [(1.0 + OFF, 1.0), (3.0, -2.0)] {
                let (p, q) = (Point2::new(x, y), Point2::new((x + y) * FRAC_1_SQRT_2, (y - x) * FRAC_1_SQRT_2));
                for (from, to, at, want) in [(&own, &turned, p, q), (&turned, &own, q, p)] {
                    let (uv, off) = PlaneMap::between(from, to).unwrap().enclose(&[at]).unwrap();
                    assert!(uv.contains_point(want, 2e-15), "{uv:?} holds {want:?}");
                    assert!(uv.size().length() < 1e-13 && off < 1e-13, "{uv:?} {off}");
                }
            }
            let elsewhere = Surface::Plane(scx_surface::Plane::new(Frame::new(origin + V3::new(0.0, 1.0, 0.0), z, x).unwrap()));
            assert!(PlaneMap::between(&own, &elsewhere).is_none());
        }
    }
}
