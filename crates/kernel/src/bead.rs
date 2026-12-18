//! Beads along a body's edges, one weld's as one body of its own ([`weld`]), and the reads a
//! weld feature places and sizes them by: the edges at picked points ([`edges_at`]), the inside
//! corners at an edge ([`corners`]) and the angle of one ([`angle`]). The part is only read.
//! Edges and faces are named by their indices in the body's order, as every other pick is.
//! Built by `scx_weld`.

use scx_brep::{EdgeId, FaceId};
use scx_num::error::ErrorKind;
use scx_num::units::Length;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::scx::gaps::{Gap, unported};
use crate::{KernelError, Result, guard};

const WHAT: &str = "a weld bead";

/// The largest leg or throat a bead takes (mm).
const MAX_SIZE: f64 = 1e6;

/// The size of a bead on one edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Size {
    /// The legs from the edge to the toes, the first along the first face.
    Legs([f64; 2]),
    /// The throat, from the root to the bead's face along the bisector, with equal legs:
    /// `throat / cos(angle / 2)` at the angle between the two faces at the middle of the edge
    /// ([`angle`]), plus the dip of a concave face.
    Throat(f64),
}

/// The shape of a span's end ([`weld`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum End {
    /// Cut off square to the edge.
    #[default]
    Square,
    /// A ramp down to the edge, as long as the bead is high.
    Taper,
    /// Rounded down to the edge within one bead reach.
    Round,
}

/// One edge of a [`weld`] call, by index.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Run {
    /// The edge's index in the body.
    pub edge: usize,
    /// The two faces the bead lies between (indices, the first leg's first), else the edge's
    /// two faces; an edge with more than two faces needs them ([`corners`]).
    pub faces: Option<[usize; 2]>,
    /// The bead's size on this edge.
    pub size: Size,
}

/// A bead's face between the feet: one arc over the whole chord, or two that meet on the
/// chord's middle point, each over its own half-chord at its own sagitta (`> 0` convex, `< 0`
/// concave, 0 a straight half). The first half runs from foot 1, the second to foot 2.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BeadFace {
    /// One arc at this sagitta over the chord.
    Arc(f64),
    /// Two arcs at these sagittas over the half-chords, foot 1's first.
    Halves([f64; 2]),
}

impl BeadFace {
    /// Every sagitta the face has (an arc's twice).
    #[must_use]
    pub fn sagittas(self) -> [f64; 2] {
        match self {
            Self::Arc(s) => [s, s],
            Self::Halves(s) => s,
        }
    }

    /// Whether every sagitta is 0: the face is the chord.
    #[must_use]
    pub fn is_flat(self) -> bool {
        self.sagittas().iter().all(|&s| s == 0.0)
    }

    /// Whether some part of the face is concave (a negative sagitta).
    #[must_use]
    pub fn any_concave(self) -> bool {
        self.sagittas().iter().any(|&s| s < 0.0)
    }

    /// Whether some part of the face is convex (a positive sagitta).
    #[must_use]
    pub fn any_convex(self) -> bool {
        self.sagittas().iter().any(|&s| s > 0.0)
    }
}

impl From<f64> for BeadFace {
    /// One arc at the sagitta (what a bead's lone `sagitta` has always been).
    fn from(sagitta: f64) -> Self {
        Self::Arc(sagitta)
    }
}

fn mesh_refused() -> KernelError {
    KernelError::Invalid(format!("{WHAT}: the part is a mesh body, not a solid or a sheet"))
}

fn brep_of(b: &Body) -> Result<&scx_brep::Brep> {
    if b.is_mesh() {
        return Err(mesh_refused());
    }
    b.scx()
}

fn edge_of(b: &Body, edge: usize) -> Result<EdgeId> {
    b.edge_id(edge).map_err(|_| KernelError::Invalid(format!("{WHAT}: the body has no edge {edge}")))
}

fn face_of(b: &Body, face: usize) -> Result<FaceId> {
    b.face_id(face).map_err(|_| KernelError::Invalid(format!("{WHAT}: the body has no face {face}")))
}

fn joint_error(e: &scx_weld::JointError) -> KernelError {
    KernelError::Invalid(format!("{WHAT}: {e}"))
}

/// The edges of `body` through `points` (indices, one per point), picked as blends pick them.
///
/// # Errors
/// A point on no edge, or a mesh body.
pub fn edges_at(body: &Body, points: &[[f64; 3]]) -> Result<Vec<usize>> {
    let picks: Vec<Vec3> = points.iter().map(|&p| Vec3::from(p)).collect();
    guard(WHAT, || crate::scx::ops::blend::picked_edges(body, &picks).map(|(edges, _)| edges))
}

/// The inside corners a bead can lie in at edge `edge` of `body`, as pairs of face indices
/// (`scx_weld::inside_corners`): one on an edge between two faces in an inside corner, none on
/// an outside or tangent edge, one each side of the stem on a T of sheets.
///
/// # Errors
/// An edge past the body's, a mesh body, scx's errors.
pub fn corners(body: &Body, edge: usize) -> Result<Vec<[usize; 2]>> {
    let brep = brep_of(body)?;
    let e = edge_of(body, edge)?;
    let ids = body.scx_held()?.ids();
    let found = crate::scx::with_cx(|cx| scx_weld::inside_corners(brep, e, cx)).map_err(|e| joint_error(&e))?;
    found
        .into_iter()
        .map(|[f, g]| match (ids.face_index(f), ids.face_index(g)) {
            (Some(f), Some(g)) => Ok([f, g]),
            _ => Err(KernelError::Failed(format!("{WHAT}: a corner's face is not the body's"))),
        })
        .collect()
}

/// The angle (radians) between the two faces a bead on edge `edge` of `body` lies between
/// (`faces` when given, else the edge's two), at the middle of the edge (`scx_weld::pair_angle`).
///
/// # Errors
/// Faces that bound no inside corner of the edge, an index past the body's, a mesh body.
pub fn angle(body: &Body, edge: usize, faces: Option<[usize; 2]>) -> Result<f64> {
    let brep = brep_of(body)?;
    let e = edge_of(body, edge)?;
    let pair = match faces {
        Some([f, g]) => Some([face_of(body, f)?, face_of(body, g)?]),
        None => None,
    };
    crate::scx::with_cx(|cx| scx_weld::pair_angle(brep, e, pair, cx)).map_err(|e| joint_error(&e))
}

/// The error for scx's refusal of a `beads` call with the profile's signed `sagittas` (half 1's,
/// half 2's; an arc's twice), whose joint `j` (its index in the call) is sized by its throat
/// where `by_throat[j]`.
///
/// A half past its bound is read first, before any other cause's advice: it keeps
/// [`KernelError::TooLarge`], names the joint and the half, and keeps the other joints' causes
/// ([`halves_error`]).
fn beads_error(e: &scx_weld::BeadsError, by_throat: &[bool], sagittas: [f64; 2]) -> KernelError {
    use scx_weld::{BeadError, BeadRefusal, BeadsError};
    match e {
        BeadsError::Stopped => crate::watch::cancelled_error(WHAT),
        BeadsError::NoJoints | BeadsError::NoPart { .. } | BeadsError::TwiceListed { .. } => KernelError::Invalid(format!("{WHAT}: {e}")),
        BeadsError::Joints(all) => {
            let halves: Vec<Half> = all
                .iter()
                .filter_map(|f| match &f.error {
                    BeadError::Refused(BeadRefusal::HalfCutsFace { half, fit, .. }) => Some(Half { joint: f.joint, half: *half, fit: fit.mm() }),
                    _ => None,
                })
                .collect();
            if !halves.is_empty() {
                return halves_error(all, &halves, by_throat, sagittas);
            }
            let fit = all.iter().find_map(|f| match &f.error {
                BeadError::Refused(r) => r.largest_leg(Length::ZERO),
                _ => None,
            });
            if let Some(leg) = fit {
                return KernelError::TooLarge(format!("{WHAT}: {e}; {}", crate::blend::largest_fit_note("leg", leg.mm())));
            }
            if let Some(s) = e.largest_sagitta(Length::ZERO) {
                return KernelError::TooLarge(format!("{WHAT}: {e}; the largest sagitta that fits is {} mm", crate::blend::trimmed_mm(s.mm())));
            }
            match all.first().map(|f| f.error.kind()) {
                Some(ErrorKind::Refused) => KernelError::Invalid(format!("{WHAT}: {e}")),
                Some(ErrorKind::Unsupported) => KernelError::from(unported(Gap::ScxRefuses, format!("{WHAT}: {e}"))),
                Some(ErrorKind::Cancelled) => crate::watch::cancelled_error(WHAT),
                _ => KernelError::Failed(format!("{WHAT}: {e}")),
            }
        }
        _ => KernelError::Failed(format!("{WHAT}: {e}")),
    }
}

/// A half refused past its bound: the joint, the half (1 or 2) and its fit at the joint's legs
/// (mm), scx's `HalfCutsFace`.
#[derive(Clone, Copy)]
struct Half {
    joint: usize,
    half: u8,
    fit: f64,
}

/// [`beads_error`] where a half is past its bound on some joints (`halves`).
///
/// Every joint's cause is kept, a half's in its own words without scx's "... mm fits" (the
/// fit at the legs built). A size is named only where it builds when entered as shown with the
/// same sizing ([`shown_under`]):
/// - a throat given on a refused joint: none. The legs follow a concave half's dip there, so
///   the fit at the legs one dip gives is past the bound at a smaller dip's legs (the pin's
///   `throat_fit` and `half_fit_at_throats`, which search at the throat, are not ported yet).
/// - legs given, every refused joint refused only for a half, and each such joint's other half
///   known to fit: one size for the whole weld per half, the least fit over the joints refusing
///   it. scx checks half 1 before half 2 and names only the first that fails, so a joint
///   refusing half 2 passed half 1, and one refusing half 1 has half 2 unchecked unless half
///   2 is straight. Each half's bound is between the two planes at the joint's legs and does
///   not depend on the other half, and a joint not refused took both halves as asked.
/// - otherwise (a half unchecked, or another cause on some joint): each bound scoped to the
///   joint and half it was found on, named as that, never as the whole weld's.
fn halves_error(all: &[scx_weld::JointFailure], halves: &[Half], by_throat: &[bool], sagittas: [f64; 2]) -> KernelError {
    use scx_weld::{BeadError, BeadRefusal};
    use std::fmt::Write as _;
    let mut text = format!("{WHAT}: {} joint(s) have no bead:", all.len());
    for f in all {
        let _ = match &f.error {
            BeadError::Refused(BeadRefusal::HalfCutsFace { half, asked, .. }) => {
                write!(text, " joint {}: half {half}'s sagitta {} mm cuts a face;", f.joint, crate::blend::trimmed_mm(asked.mm()))
            }
            other => write!(text, " joint {}: {};", f.joint, without_fit(&other.to_string())),
        };
    }
    let kind = |half: u8| if half == 1 { "first half's sagitta" } else { "second half's sagitta" };
    let mut notes = Vec::new();
    if halves.iter().any(|h| by_throat.get(h.joint).copied().unwrap_or(true)) {
        for half in [1u8, 2] {
            if halves.iter().any(|h| h.half == half) {
                notes.push(format!("a smaller {} fits", kind(half)));
            }
        }
        notes.push("the legs a throat gives change with the sagitta, so no size is named".into());
        return KernelError::TooLarge(format!("{text} {}", notes.join("; ")));
    }
    let other_known = |h: &Half| h.half == 2 || sagittas[1] == 0.0;
    let whole = halves.len() == all.len() && halves.iter().all(other_known);
    if whole {
        for half in [1u8, 2] {
            let least = halves.iter().filter(|h| h.half == half).map(|h| h.fit).fold(f64::INFINITY, f64::min);
            if least.is_finite() {
                notes.push(match shown_under(least) {
                    Some(shown) => crate::blend::largest_fit_note(kind(half), shown),
                    None => format!("no {} fits", kind(half)),
                });
            }
        }
    } else {
        for h in halves {
            let unchecked = if other_known(h) { "" } else { ", its other half not checked yet" };
            notes.push(match shown_under(h.fit) {
                Some(shown) => format!("at joint {} the {} fits up to {} mm{unchecked}", h.joint, kind(h.half), crate::blend::trimmed_mm(shown)),
                None => format!("at joint {} no {} fits{unchecked}", h.joint, kind(h.half)),
            });
        }
        notes.push("no size is named for the whole weld".into());
    }
    KernelError::TooLarge(format!("{text} {}", notes.join("; ")))
}

/// A refusal's words without scx's closing "; X mm fits": the fit scx found at the sizes built,
/// which with a half past its bound on another joint, or legs a throat gives, need not build
/// when entered.
fn without_fit(cause: &str) -> &str {
    match cause.rfind("; ") {
        Some(i) if cause.ends_with(" mm fits") => &cause[..i],
        _ => cause,
    }
}

/// `fit` (mm, positive) as shown to the micrometre ([`crate::blend::trimmed_mm`]), rounded down
/// and strictly under `fit`, so the value shown builds when entered; `None` when nothing
/// positive is under it at that precision.
fn shown_under(fit: f64) -> Option<f64> {
    let mut micro = (fit * 1e6).floor();
    if micro / 1e6 >= fit {
        micro -= 1.0;
    }
    (micro >= 1.0).then_some(micro / 1e6)
}

/// One weld's beads along `runs` of `body`, as one body (`scx_weld::beads`): profile `face`
/// (a sagitta `> 0` convex, `< 0` concave, `0` flat; [`BeadFace`]), along `spans` of each edge (fractions of its length;
/// none: the whole edge) with `ends` at each span's ends. `body` is left as it was.
///
/// # Errors
/// [`KernelError::Invalid`] for runs, sizes or spans the bead cannot take;
/// [`KernelError::TooLarge`] for a size past its faces (naming the size that fits); scx's other
/// refusals.
pub fn weld(body: &Body, runs: &[Run], face: BeadFace, spans: &[[f64; 2]], ends: [End; 2]) -> Result<Body> {
    let brep = brep_of(body)?;
    let crown = crown_of(face);
    let ok = |l: f64| l.is_finite() && l > 0.0 && l <= MAX_SIZE;
    let sized = |r: &Run| match r.size {
        Size::Legs(legs) => legs.into_iter().all(ok),
        Size::Throat(a) => ok(a),
    };
    if runs.is_empty() || !face.sagittas().iter().all(|s| s.is_finite()) || !runs.iter().all(sized) || !spans.iter().flatten().all(|v| v.is_finite()) {
        return Err(KernelError::Invalid(format!("{WHAT}: runs, sizes and spans must be finite and positive")));
    }
    let mut joints = Vec::with_capacity(runs.len());
    for r in runs {
        let edge = edge_of(body, r.edge)?;
        let pair = match r.faces {
            Some([f, g]) => Some([face_of(body, f)?, face_of(body, g)?]),
            None => None,
        };
        let legs = match r.size {
            Size::Legs([a, b]) => [a, b],
            Size::Throat(a) => {
                let wedge = crate::scx::with_cx(|cx| scx_weld::pair_angle(brep, edge, pair, cx)).map_err(|e| joint_error(&e))?;
                let no_leg = || KernelError::Invalid(format!("{WHAT}: the throat gives no leg at that angle"));
                let leg = match scx_weld::Legs::for_throat(Length::from_mm(a), wedge, crown).map_err(|_| no_leg())? {
                    scx_weld::Legs::Distances([l, _]) => l.mm(),
                    _ => return Err(no_leg()),
                };
                if !ok(leg) {
                    return Err(no_leg());
                }
                [leg; 2]
            }
        };
        let joint = scx_weld::Joint {
            edge,
            legs: scx_weld::Legs::Distances(legs.map(Length::from_mm)),
            along: pair.map(|[f, _]| f),
            across: pair.map(|[_, g]| g),
        };
        joints.push(scx_weld::BeadJoint::Edge { part: 0, joint });
    }
    let end = |e: End| match e {
        End::Square => scx_weld::BeadEnd::Square,
        End::Taper => scx_weld::BeadEnd::Taper,
        End::Round => scx_weld::BeadEnd::Round,
    };
    let run = if spans.is_empty() && ends == [End::Square; 2] {
        scx_weld::BeadRun::whole()
    } else {
        let spans: Vec<(f64, f64)> = if spans.is_empty() { vec![(0.0, 1.0)] } else { spans.iter().map(|&[a, b]| (a, b)).collect() };
        scx_weld::BeadRun::new(&spans, ends.map(end)).map_err(|e| KernelError::Invalid(format!("{WHAT}: {e}")))?
    };
    let by_throat: Vec<bool> = runs.iter().map(|r| matches!(r.size, Size::Throat(_))).collect();
    let sagittas = face.sagittas();
    let welds = guard(WHAT, || {
        crate::scx::with_cx(|cx| scx_weld::beads(&[brep], &joints, crown, &run, cx)).map_err(|e| beads_error(&e, &by_throat, sagittas))
    })?;
    let mut out: Option<Body> = None;
    for w in welds {
        let made = match w {
            scx_weld::Weld::Alone { bead, .. } => bead.done.body,
            scx_weld::Weld::Corners { done, .. } => done.body,
        };
        let made = Body::of_scx(crate::scx::ScxBody::hold(made));
        out = Some(match out {
            None => made,
            Some(joined) => crate::boolean(&joined, &made, crate::BoolOp::Union)?
                .ok_or_else(|| KernelError::Failed(format!("{WHAT}: joining the weld's beads gave no body")))?,
        });
    }
    out.ok_or_else(|| KernelError::Failed(format!("{WHAT}: scx made no bead")))
}

/// The edge of `body` at `point`, picked as [`edges_at`] picks it, or `None` where no edge is
/// near the point: for a caller looking a point up on several parts.
///
/// # Errors
/// A mesh body, the kernel's other failures (only a pick near no edge is `None`).
pub fn edge_near(body: &Body, point: [f64; 3]) -> Result<Option<usize>> {
    brep_of(body)?;
    match edges_at(body, &[point]) {
        Ok(edges) => Ok(edges.first().copied()),
        Err(e) if matches!(e.peeled(), KernelError::Invalid(m) if m.starts_with(crate::scx::ops::blend::NO_EDGE_NEAR)) => Ok(None),
        Err(e) => Err(e),
    }
}

/// A joint between two parts found from the parts: face `faces[0]` of `parts[0]` and face
/// `faces[1]` of `parts[1]` (each by its part's face index) along each edge of one of the faces
/// that lies on the other in an inside corner, straight or curved (`scx_weld::joints_found_between`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Meet {
    /// The two parts' places in `parts`, the first leg's part first.
    pub parts: [usize; 2],
    /// The two faces, each by its part's face index, the first leg's first.
    pub faces: [usize; 2],
    /// The bead's size on each of the joints.
    pub size: Size,
}

/// One joint of [`weld_among`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Placed {
    /// An edge of one part, as [`weld`]'s runs.
    Run {
        /// The part's place in `parts`.
        part: usize,
        /// The edge, its faces and its size, by the part's indices.
        run: Run,
    },
    /// Two faces of two parts along every edge of one that lies on the other ([`Meet`]).
    Meet(Meet),
}

/// A joint of a [`Meet`] cut short where a part ends (`scx_weld::CutShort`).
pub use scx_weld::CutShort;

/// What [`meet_read`] reads of a [`Meet`].
#[derive(Clone, Debug, PartialEq)]
pub struct MeetRead {
    /// The angle (radians) between the two faces at the middle of the first joint found.
    pub angle: f64,
    /// The first joint's point at the middle of its interval, where [`MeetRead::angle`] is read.
    pub middle: [f64; 3],
    /// The joints found that are cut short where a part ends, in the joints' order.
    pub cut_short: Vec<CutShort>,
    /// The first joint's start and end, in the order its spans count from.
    pub ends: [[f64; 3]; 2],
    /// The first joint's length along its own curve, between [`MeetRead::ends`].
    pub length: f64,
    /// How many joints the faces meet along.
    pub joints: usize,
    /// Every joint found, in the joints' order: its ends and its length, as
    /// [`MeetRead::ends`] and [`MeetRead::length`] give the first's.
    pub each: Vec<JointRead>,
}

/// One joint of a [`Meet`] as [`meet_read`] reads it (`scx_weld::JointRead`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointRead {
    /// Its start and end, in the order its spans count from.
    pub ends: [[f64; 3]; 2],
    /// Its length along its own curve, between its ends.
    pub length: f64,
}

/// A toe of a joint's bead lying over a hole of its face ([`holes_under`]): the joint's index
/// in the joints asked, and the part the hole is in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HoleUnder {
    /// The joint's index.
    pub joint: usize,
    /// The part's index.
    pub part: usize,
}

/// How many stretches the joints `each` make and their length in all
/// (`scx_weld::stretches`): joints whose ends meet within `reach` (mm) are one stretch; a joint
/// in more than one stretch stops at a gap and restarts past it.
#[must_use]
pub fn stretches(each: &[JointRead], reach: f64) -> (usize, f64) {
    let each: Vec<scx_weld::JointRead> = each.iter().map(|j| scx_weld::JointRead { ends: j.ends.map(crate::scx::point), length: j.length }).collect();
    let s = scx_weld::stretches(&each, reach);
    (s.count, s.length)
}

/// The scx bodies of `parts`, each a B-rep.
fn breps_of<'a>(parts: &[&'a Body]) -> Result<Vec<&'a scx_brep::Brep>> {
    parts.iter().map(|b| brep_of(b)).collect()
}

/// The two parts and faces of a joint between two parts, checked against `parts`.
fn pair_of<'a>(parts: &[&'a Body], bodies: [usize; 2], faces: [usize; 2]) -> Result<([&'a scx_brep::Brep; 2], [FaceId; 2])> {
    let part = |i: usize| parts.get(i).copied().ok_or_else(|| KernelError::Invalid(format!("{WHAT}: there is no part {i}")));
    let (a, b) = (part(bodies[0])?, part(bodies[1])?);
    Ok(([brep_of(a)?, brep_of(b)?], [face_of(a, faces[0])?, face_of(b, faces[1])?]))
}

/// [`meet_read`]'s angle: the angle (radians) between the two faces of `meet` among `parts` at
/// the middle of the first joint found between them (`scx_weld::meet_angle`), or `None` where
/// they meet along no edge of either.
///
/// # Errors
/// An index past its list, a mesh part, scx's errors.
pub fn meet_angle(parts: &[&Body], meet: &Meet) -> Result<Option<f64>> {
    let (breps, faces) = pair_of(parts, meet.parts, meet.faces)?;
    crate::scx::with_cx(|cx| scx_weld::meet_angle(breps, faces, cx)).map_err(|e| joint_error(&e))
}

/// The angle of `meet` ([`meet_angle`]) and the joints of it cut short where a part ends, the
/// first joint's middle, ends and length, and how many joints there are (`scx_weld::meet_read`);
/// `None` where the faces meet along no edge of either.
///
/// # Errors
/// As [`meet_angle`]'s.
pub fn meet_read(parts: &[&Body], meet: &Meet) -> Result<Option<MeetRead>> {
    let (breps, faces) = pair_of(parts, meet.parts, meet.faces)?;
    let found = crate::scx::with_cx(|cx| {
        let read = scx_weld::meet_read(breps, faces, cx)?;
        let first = scx_weld::joints_between(breps, faces, cx)?.into_iter().next();
        Ok::<_, scx_weld::JointError>(read.zip(first))
    })
    .map_err(|e| joint_error(&e))?;
    let Some((read, first)) = found else { return Ok(None) };
    let m = first.curve.point(first.interval.mid());
    let p = |q: scx_num::vector3d::Point3| [q.x, q.y, q.z];
    Ok(Some(MeetRead {
        angle: read.angle,
        middle: [m.x, m.y, m.z],
        cut_short: read.cut_short,
        ends: read.ends.map(p),
        length: read.length,
        joints: read.joints,
        each: read.each.iter().map(|j| JointRead { ends: j.ends.map(p), length: j.length }).collect(),
    }))
}

/// Whether face `faces[0]` of `parts[bodies[0]]` and face `faces[1]` of `parts[bodies[1]]` (one
/// part twice for a joint of one body) meet at `at`, a point of both within `reach`, as a T
/// joint: one part's foot ends inside the other's face, either way round (`scx_weld::is_tee`).
/// Read on the parts' exact faces and material, no mesh.
///
/// # Errors
/// An index past its list, a mesh part, scx's errors.
pub fn is_tee(parts: &[&Body], bodies: [usize; 2], faces: [usize; 2], at: [f64; 3], reach: f64) -> Result<bool> {
    let (breps, faces) = pair_of(parts, bodies, faces)?;
    let at = crate::scx::point(at);
    crate::scx::with_cx(|cx| scx_weld::is_tee(breps, faces, at, Length::from_mm(reach), cx)).map_err(|e| joint_error(&e))
}

/// The legs and the throat of a bead of `size` in a corner of `angle` radians with the profile
/// face `face` (a sagitta `> 0` convex, `< 0` concave; [`BeadFace`]): equal legs for a throat
/// (`scx_weld::Legs::for_throat`), the throat of given legs (`scx_weld::Section::throat`). `None`
/// where the bead has none (a size not positive, a toe not acute, a sagitta past its bound, a
/// half past its bound between two planes at its legs, as the build bounds it there).
pub fn legs_and_throat(size: Size, angle: f64, face: impl Into<BeadFace>) -> Option<([f64; 2], f64)> {
    let positive = |l: f64| l.is_finite() && l > 0.0;
    let face = face.into();
    let crown = crown_of(face);
    // two halves each below its bound between two planes at the legs (the pin's `halves_fit`)
    let halves_fit = |l: Length| match face {
        BeadFace::Halves(_) => scx_weld::Section::new(scx_weld::Legs::Distances([l; 2]), angle, crown, Length::ZERO).is_ok(),
        BeadFace::Arc(_) => true,
    };
    match size {
        Size::Throat(a) => match scx_weld::Legs::for_throat(Length::from_mm(a), angle, crown).ok()? {
            scx_weld::Legs::Distances([l, _]) if positive(a) && positive(l.mm()) && halves_fit(l) => Some(([l.mm(); 2], a)),
            _ => None,
        },
        Size::Legs([a, b]) => {
            let legs = scx_weld::Legs::Distances([Length::from_mm(a), Length::from_mm(b)]);
            let throat = scx_weld::Section::new(legs, angle, crown, Length::ZERO).ok()?.throat();
            positive(throat).then_some(([a, b], throat))
        }
    }
}

/// The crown of the profile `face`: one arc's sagitta `> 0` convex, `< 0` concave, `0` flat;
/// two halves as they are (both 0 the flat crown).
fn crown_of(face: impl Into<BeadFace>) -> scx_weld::Crown {
    let sagitta = match face.into() {
        BeadFace::Arc(s) => s,
        BeadFace::Halves(h) => return scx_weld::Crown::Halves(h.map(Length::from_mm)),
    };
    if sagitta > 0.0 {
        scx_weld::Crown::Convex(Length::from_mm(sagitta))
    } else if sagitta < 0.0 {
        scx_weld::Crown::Concave(Length::from_mm(-sagitta))
    } else {
        scx_weld::Crown::Flat
    }
}

/// One weld's beads among the separate `parts`, as one body (`scx_weld::beads`): edges of one
/// part ([`Placed::Run`]) and joints between two parts' faces found from the parts
/// ([`Placed::Meet`], each joint `scx_weld::joints_between` finds), the parts named by their
/// places in `parts`; `face`, `spans` and `ends` as [`weld`]'s. Every part is left as it was.
///
/// # Errors
/// As [`weld`]'s, for each joint; a mesh part; a meet whose faces meet along no edge.
pub fn weld_among(parts: &[&Body], joints: &[Placed], face: BeadFace, spans: &[[f64; 2]], ends: [End; 2]) -> Result<Body> {
    let breps = breps_of(parts)?;
    let ok = |l: f64| l.is_finite() && l > 0.0 && l <= MAX_SIZE;
    let sized = |s: Size| match s {
        Size::Legs(legs) => legs.into_iter().all(ok),
        Size::Throat(a) => ok(a),
    };
    let size_of = |p: &Placed| match p {
        Placed::Run { run, .. } => run.size,
        Placed::Meet(m) => m.size,
    };
    if joints.is_empty() || !face.sagittas().iter().all(|s| s.is_finite()) || !joints.iter().all(|p| sized(size_of(p))) || !spans.iter().flatten().all(|v| v.is_finite()) {
        return Err(KernelError::Invalid(format!("{WHAT}: joints, sizes and spans must be finite and positive")));
    }
    let crown = crown_of(face);
    let (out, by_throat) = placed_joints(parts, joints, crown)?;
    let run = run_of(spans, ends)?;
    let sagittas = face.sagittas();
    let welds =
        guard(WHAT, || crate::scx::with_cx(|cx| scx_weld::beads(&breps, &out, crown, &run, cx)).map_err(|e| beads_error(&e, &by_throat, sagittas)))?;
    let mut made: Option<Body> = None;
    for w in welds {
        let body = match w {
            scx_weld::Weld::Alone { bead, .. } => bead.done.body,
            scx_weld::Weld::Corners { done, .. } => done.body,
        };
        let body = Body::of_scx(crate::scx::ScxBody::hold(body));
        made = Some(match made {
            None => body,
            Some(joined) => crate::boolean(&joined, &body, crate::BoolOp::Union)?
                .ok_or_else(|| KernelError::Failed(format!("{WHAT}: joining the weld's beads gave no body")))?,
        });
    }
    made.ok_or_else(|| KernelError::Failed(format!("{WHAT}: scx made no bead")))
}

/// The scx joints of `joints` among `parts` for beads of profile `crown` ([`weld_among`],
/// [`holes_under`]), and whether each is sized by its throat (for [`beads_error`]).
fn placed_joints(parts: &[&Body], joints: &[Placed], crown: scx_weld::Crown) -> Result<(Vec<scx_weld::BeadJoint>, Vec<bool>)> {
    let legs_at = |size: Size, wedge: f64| -> Result<scx_weld::Legs> {
        match size {
            Size::Legs([a, b]) => Ok(scx_weld::Legs::Distances([Length::from_mm(a), Length::from_mm(b)])),
            Size::Throat(a) => scx_weld::Legs::for_throat(Length::from_mm(a), wedge, crown)
                .map_err(|_| KernelError::Invalid(format!("{WHAT}: the throat gives no leg at that angle"))),
        }
    };
    let part = |i: usize| parts.get(i).copied().ok_or_else(|| KernelError::Invalid(format!("{WHAT}: there is no part {i}")));
    let mut out = Vec::with_capacity(joints.len());
    let mut by_throat = Vec::with_capacity(joints.len());
    for p in joints {
        match p {
            Placed::Run { part: at, run } => {
                let body = part(*at)?;
                let brep = brep_of(body)?;
                let edge = edge_of(body, run.edge)?;
                let pair = match run.faces {
                    Some([f, g]) => Some([face_of(body, f)?, face_of(body, g)?]),
                    None => None,
                };
                let legs = match run.size {
                    Size::Legs(_) => legs_at(run.size, 0.0)?,
                    Size::Throat(_) => {
                        let wedge = crate::scx::with_cx(|cx| scx_weld::pair_angle(brep, edge, pair, cx)).map_err(|e| joint_error(&e))?;
                        legs_at(run.size, wedge)?
                    }
                };
                let joint = scx_weld::Joint { edge, legs, along: pair.map(|[f, _]| f), across: pair.map(|[_, g]| g) };
                out.push(scx_weld::BeadJoint::Edge { part: *at, joint });
                by_throat.push(matches!(run.size, Size::Throat(_)));
            }
            Placed::Meet(m) => {
                let (pair, faces) = pair_of(parts, m.parts, m.faces)?;
                let found = crate::scx::with_cx(|cx| {
                    let found = scx_weld::joints_between(pair, faces, cx)?;
                    let mut sized = Vec::with_capacity(found.len());
                    for j in found {
                        let wedge = match m.size {
                            Size::Legs(_) => 0.0,
                            Size::Throat(_) => scx_weld::between_angle(pair, faces, &j, cx)?,
                        };
                        sized.push((j, wedge));
                    }
                    Ok::<_, scx_weld::JointError>(sized)
                })
                .map_err(|e| joint_error(&e))?;
                if found.is_empty() {
                    return Err(KernelError::Invalid(format!("{WHAT}: the two faces meet along no edge of either")));
                }
                for (j, wedge) in found {
                    out.push(scx_weld::BeadJoint::Faces { parts: m.parts, faces, legs: legs_at(m.size, wedge)?, curve: j.curve, interval: j.interval });
                    by_throat.push(matches!(m.size, Size::Throat(_)));
                }
            }
        }
    }
    Ok((out, by_throat))
}

/// The run of a bead over `spans` of each joint with `ends` at each span's ends.
fn run_of(spans: &[[f64; 2]], ends: [End; 2]) -> Result<scx_weld::BeadRun> {
    let end = |e: End| match e {
        End::Square => scx_weld::BeadEnd::Square,
        End::Taper => scx_weld::BeadEnd::Taper,
        End::Round => scx_weld::BeadEnd::Round,
    };
    if spans.is_empty() && ends == [End::Square; 2] {
        return Ok(scx_weld::BeadRun::whole());
    }
    let spans: Vec<(f64, f64)> = if spans.is_empty() { vec![(0.0, 1.0)] } else { spans.iter().map(|&[a, b]| (a, b)).collect() };
    scx_weld::BeadRun::new(&spans, ends.map(end)).map_err(|e| KernelError::Invalid(format!("{WHAT}: {e}")))
}

/// Which toes of the beads [`weld_among`] would build for `joints` among `parts` (profile
/// `face`, over `spans`) lie over a hole of their face (`scx_weld::holes_under`): one
/// [`HoleUnder`] for each joint and part, in joint order. The bead is built over such a hole;
/// the caller tells the user of it. The parts are only read.
///
/// # Errors
/// As [`weld_among`]'s reading of the joints.
pub fn holes_under(parts: &[&Body], joints: &[Placed], face: impl Into<BeadFace>, spans: &[[f64; 2]]) -> Result<Vec<HoleUnder>> {
    let breps = breps_of(parts)?;
    let face = face.into();
    let crown = crown_of(face);
    let (out, by_throat) = placed_joints(parts, joints, crown)?;
    let run = run_of(spans, [End::Square; 2])?;
    let found = crate::scx::with_cx(|cx| scx_weld::holes_under(&breps, &out, &run, cx)).map_err(|e| beads_error(&e, &by_throat, face.sagittas()))?;
    Ok(found.into_iter().map(|h| HoleUnder { joint: h.joint, part: h.part }).collect())
}

/// The arc a flush run turns along round a bend: from the run's first end round `axis`
/// (right-hand rule) by `sweep` to its second, on the circle about `centre` of `radius`
/// (`scx_bodyq::RunArc`, in plain coordinates).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RunArc {
    /// The circle's centre.
    pub centre: [f64; 3],
    /// The unit axis it turns about.
    pub axis: [f64; 3],
    /// The circle's radius.
    pub radius: f64,
    /// The angle it turns through, radians, more than 0 and less than a whole turn.
    pub sweep: f64,
}

impl From<scx_bodyq::RunArc> for RunArc {
    fn from(a: scx_bodyq::RunArc) -> Self {
        let (c, k) = (a.centre, a.axis.as_vec());
        RunArc { centre: [c.x, c.y, c.z], axis: [k.x, k.y, k.z], radius: a.radius, sweep: a.sweep }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An L of two blocks: a 20 x 10 x 10 foot and a 10 x 10 x 20 post on it, whose inside
    /// corner is the edge along y at x = 10, z = 10 (a right angle).
    fn ell() -> (Body, usize) {
        let foot = crate::build::box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 10.0, 10.0)).unwrap();
        let post = crate::build::box_solid(Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 20.0)).unwrap();
        let l = crate::boolean(&foot, &post, crate::BoolOp::Union).unwrap().unwrap();
        let edge = edges_at(&l, &[[10.0, 5.0, 10.0]]).unwrap()[0];
        (l, edge)
    }

    fn weld_ell(size: Size, face: BeadFace) -> Result<Body> {
        let (l, edge) = ell();
        weld(&l, &[Run { edge, faces: None, size }], face, &[], [End::Square; 2])
    }

    /// The sagitta a refusal names for `half` ("the largest first half's sagitta that fits is
    /// 0.878679 mm"), if any.
    fn named(why: &str, half: &str) -> Option<f64> {
        let at = format!("the largest {half} half's sagitta that fits is ");
        why.split(&at).nth(1)?.split(" mm").next()?.parse().ok()
    }

    /// Legs given (6 and 6 in the right angle): a concave first half past its bound is refused
    /// as too large, naming the first half and a sagitta under its bound at the micrometre
    /// shown; entered as shown, with the same legs, it builds (scx's bound at 6 mm legs is
    /// (6 / (2 sqrt 2)) tan(pi / 8) = 0.87867965..., which shown rounded to the micrometre
    /// would be 0.87868, past it).
    #[test]
    fn a_half_named_at_given_legs_builds_as_shown() {
        let legs = Size::Legs([6.0, 6.0]);
        let why = weld_ell(legs, BeadFace::Halves([-3.0, 0.0])).unwrap_err();
        assert!(matches!(why, KernelError::TooLarge(_)), "{why}");
        let why = why.to_string();
        assert!(why.contains("half 1's sagitta 3 mm cuts a face"), "{why}");
        assert!(!why.contains("mm fits"), "{why}");
        let shown = named(&why, "first").unwrap_or_else(|| panic!("no sagitta named: {why}"));
        assert!(shown > 0.0 && shown < 3.0, "{why}");
        weld_ell(legs, BeadFace::Halves([-shown, 0.0])).unwrap_or_else(|e| panic!("{shown} as shown: {e}"));
    }

    /// A throat given (3 in the right angle): the legs follow a concave half's dip, so a fit
    /// found at the legs one dip gives is past the bound at the legs a smaller dip gives
    /// (1 -> 0.759 -> 0.719 ... each refused again). The refusal keeps too large and the half,
    /// and names no size: neither its own nor scx's "mm fits".
    #[test]
    fn a_half_at_a_given_throat_names_no_size() {
        let why = weld_ell(Size::Throat(3.0), BeadFace::Halves([-1.0, 0.0])).unwrap_err();
        assert!(matches!(why, KernelError::TooLarge(_)), "{why}");
        let why = why.to_string();
        assert!(why.contains("half 1's sagitta 1 mm cuts a face") && why.contains("a smaller first half's sagitta fits"), "{why}");
        assert!(!why.contains("mm fits") && !why.contains("that fits is"), "{why}");
        // the fit at the legs 1 mm gave, entered at the same throat, is refused again
        let again = weld_ell(Size::Throat(3.0), BeadFace::Halves([-0.759_040, 0.0])).unwrap_err();
        assert!(matches!(again, KernelError::TooLarge(_)), "{again}");
    }

    /// A prism 20 tall (z) on a profile with two inside corners far apart: the post's right
    /// wall x = 50 on the base's top y = 20 (90 degrees, its vertical edge at (50, 20)), and its
    /// left wall x = 30 on a slope running down and left from (30, 20) at 30 degrees below -x
    /// for `slope` (120 degrees between them, the edge at (30, 20)); the slope's foot runs on
    /// along -x to x = 0. The corners' edges, 120 degrees first.
    fn stepped(slope: f64) -> (Body, [usize; 2]) {
        use solidcraft_values::{Loop2, Plane, Region2, Vec2};
        // cos and sin of 30 degrees
        let (c, s) = (0.866_025_403_784_438_6, 0.5);
        let foot = Vec2::new(30.0 - c * slope, 20.0 - s * slope);
        let outer = Loop2::polygon(&[
            Vec2::new(0.0, 0.0),
            Vec2::new(80.0, 0.0),
            Vec2::new(80.0, 20.0),
            Vec2::new(50.0, 20.0),
            Vec2::new(50.0, 40.0),
            Vec2::new(30.0, 40.0),
            Vec2::new(30.0, 20.0),
            foot,
            Vec2::new(0.0, foot.y),
        ]);
        let body = crate::extrude(&Plane::XY, &[Region2 { outer, holes: vec![] }], 0.0, 20.0).unwrap().pop().unwrap();
        let edges = edges_at(&body, &[[30.0, 20.0, 10.0], [50.0, 20.0, 10.0]]).unwrap();
        (body, [edges[0], edges[1]])
    }

    fn weld_on(body: &Body, edges: &[usize], size: Size, face: BeadFace) -> Result<Body> {
        let runs: Vec<Run> = edges.iter().map(|&edge| Run { edge, faces: None, size }).collect();
        weld(body, &runs, face, &[], [End::Square; 2])
    }

    /// Legs 6 and 6 at 120 then 90 degrees, both halves concave at [-0.75, -1]: the 120 joint
    /// refuses half 1 (its bound there is about 0.696) and the 90 joint half 2 (about 0.879).
    /// scx names one half per joint, half 1 first, so the 120 joint's half 2 is not checked:
    /// no size is named for the whole weld, only each bound at its joint and half, the 120
    /// joint's other half named as not checked. (Entering both bounds as shown refuses the 120
    /// joint's half 2, which a size for the whole weld would have hidden.) With the second half
    /// straight every refused joint's other half is known: one size for the whole weld, which
    /// builds as shown.
    #[test]
    fn halves_of_several_joints_name_a_whole_size_only_where_every_half_is_known() {
        let (body, edges) = stepped(20.0);
        let legs = Size::Legs([6.0, 6.0]);
        let why = weld_on(&body, &edges, legs, BeadFace::Halves([-0.75, -1.0])).unwrap_err();
        assert!(matches!(why, KernelError::TooLarge(_)), "{why}");
        let why = why.to_string();
        assert!(why.contains("joint 0: half 1's sagitta 0.75 mm cuts a face") && why.contains("joint 1: half 2's sagitta 1 mm cuts a face"), "{why}");
        assert!(!why.contains("that fits is") && !why.contains("mm fits"), "{why}");
        assert!(why.contains("at joint 0 the first half's sagitta fits up to 0.696152 mm, its other half not checked yet"), "{why}");
        assert!(why.contains("at joint 1 the second half's sagitta fits up to 0.878679 mm;"), "{why}");
        assert!(why.contains("no size is named for the whole weld"), "{why}");
        // the two bounds entered as shown: the 120 joint's half 2 refuses, as above
        let again = weld_on(&body, &edges, legs, BeadFace::Halves([-0.696_152, -0.878_679])).unwrap_err().to_string();
        assert!(again.contains("joint 0: half 2's sagitta"), "{again}");
        // the second half straight: one size for the whole weld, built as shown
        let why = weld_on(&body, &edges, legs, BeadFace::Halves([-1.0, 0.0])).unwrap_err().to_string();
        let shown = named(&why, "first").unwrap_or_else(|| panic!("no size named: {why}"));
        assert_eq!(shown, 0.696_152, "{why}");
        weld_on(&body, &edges, legs, BeadFace::Halves([-shown, 0.0])).unwrap_or_else(|e| panic!("{shown} as shown: {e}"));
    }

    /// A throat of 3 at 90 then 120 degrees, the 120 joint's slope only 3 long, first half
    /// concave 0.76: the 90 joint refuses half 1 and the 120 joint a leg past the slope (the
    /// throat's leg there is over 6). The half is read before the leg's advice: too large,
    /// both joints' causes kept, and no depth named for the half, neither ours nor scx's
    /// "mm fits" (the depth scx found at the legs 0.76 gave is refused again at the same
    /// throat).
    #[test]
    fn a_half_beside_a_leg_past_its_face_names_no_depth_at_a_throat() {
        let (body, [at120, at90]) = stepped(3.0);
        let throat = Size::Throat(3.0);
        let why = weld_on(&body, &[at90, at120], throat, BeadFace::Halves([-0.76, 0.0])).unwrap_err();
        assert!(matches!(why, KernelError::TooLarge(_)), "{why}");
        let why = why.to_string();
        assert!(why.contains("joint 0: half 1's sagitta 0.76 mm cuts a face") && why.contains("joint 1: the leg "), "{why}");
        assert!(!why.contains("mm fits") && !why.contains("that fits is"), "{why}");
        assert!(why.contains("no size is named"), "{why}");
    }

    #[test]
    fn a_cause_loses_only_its_closing_fit() {
        assert_eq!(without_fit("the leg 6.5 mm passes the trim of the face; 3 mm fits"), "the leg 6.5 mm passes the trim of the face");
        let no_fit = "the toe runs back against the joint at (1, 2; 3)";
        assert_eq!(without_fit(no_fit), no_fit);
    }

    /// Shown values sit strictly under the fit at the micrometre.
    #[test]
    fn a_fit_is_shown_under_itself() {
        assert_eq!(shown_under(0.878_679_656_440_357_2), Some(0.878_679));
        assert_eq!(shown_under(0.5), Some(0.499_999));
        assert_eq!(shown_under(0.000_000_5), None);
    }
}
