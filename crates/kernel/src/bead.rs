//! Beads along a body's edges, one weld's as one body of its own ([`weld`]), and the reads a
//! weld feature places and sizes them by: the edges at picked points ([`edges_at`]), the inside
//! corners at an edge ([`corners`]) and the angle of one ([`angle`]). The part is only read.
//! Edges and faces are named by their indices in the body's order, as every other pick is.
//! Built by `scx_weld`.

use scx_brep::{EdgeId, FaceId};
use scx_num::error::ErrorKind;
use scx_num::units::Length;
use solidcraft_math::det::DetMath as _;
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

    /// The one sagitta of a face scx builds: an arc's, or halves at one sagitta (one arc).
    ///
    /// # Errors
    /// Halves at two sagittas: scx's bead sections have one crown over the whole chord.
    fn one_sagitta(self) -> Result<f64> {
        let [a, b] = self.sagittas();
        if a == b {
            return Ok(a);
        }
        Err(KernelError::from(unported(
            Gap::ScxRefuses,
            format!("{WHAT}: a face of two half-chord arcs at different sagittas (scx_weld's sections have one crown over the chord)"),
        )))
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

/// The least and the greatest angle between the two faces a bead on edge `edge` of `body` lies
/// between, along the whole edge, each with where it is read; faces as [`angle`]'s (main: read
/// at stations along the edge, #24180 W20).
///
/// # Errors
/// Unported: scx's weld joints (`scx_weld::pair_angle`) read the angle at the edge's middle only.
pub fn angle_range(body: &Body, edge: usize, faces: Option<[usize; 2]>) -> Result<AngleRange> {
    let _ = (body, edge, faces);
    Err(unported(Gap::Helper, format!("{WHAT}: the least and greatest angle along a joint (scx_weld reads it at the middle only)")).into())
}

/// The stretches of `run`'s edge of `body` a bead of the run's size and profile `face` builds
/// along when it stops where the angle between its faces passes `max_angle` (radians) or a toe
/// runs off its face (main: a fillet weld round a tube on a tube stops there, #24180 W20).
///
/// # Errors
/// Unported: scx's weld has no stretches a bead stops at.
pub fn run_stretches(body: &Body, run: &Run, face: BeadFace, max_angle: f64) -> Result<Vec<BeadStretch>> {
    let _ = (body, run, face, max_angle);
    Err(unported(Gap::Helper, format!("{WHAT}: where a bead stops past an angle or where a toe leaves its face (scx_weld has no stops)")).into())
}

fn beads_error(e: &scx_weld::BeadsError) -> KernelError {
    use scx_weld::{BeadError, BeadsError};
    match e {
        BeadsError::Stopped => crate::watch::cancelled_error(WHAT),
        BeadsError::NoJoints | BeadsError::NoPart { .. } | BeadsError::TwiceListed { .. } => KernelError::Invalid(format!("{WHAT}: {e}")),
        BeadsError::Joints(all) => {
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

/// One weld's beads along `runs` of `body`, as one body (`scx_weld::beads`): profile `face`
/// (a sagitta `> 0` convex, `< 0` concave, `0` flat; [`BeadFace`]), along `spans` of each edge (fractions of its length;
/// none: the whole edge) with `ends` at each span's ends, each run's bead only within its
/// stretches in `within` (one per run, or none; `None`: the whole edge; main's #24180 W20).
/// `body` is left as it was.
///
/// # Errors
/// Unported for a run with stretches in `within` (scx_weld has no stops);
/// [`KernelError::Invalid`] for runs, sizes or spans the bead cannot take;
/// [`KernelError::TooLarge`] for a size past its faces (naming the size that fits); scx's other
/// refusals.
pub fn weld(body: &Body, runs: &[Run], face: BeadFace, spans: &[[f64; 2]], within: &[Option<Vec<[f64; 2]>>], ends: [End; 2]) -> Result<Body> {
    if within.iter().any(Option::is_some) {
        return Err(unported(Gap::Helper, format!("{WHAT}: a bead within stretches of its edge (scx_weld has no stops)")).into());
    }
    let brep = brep_of(body)?;
    let sagitta = face.one_sagitta()?;
    let ok = |l: f64| l.is_finite() && l > 0.0 && l <= MAX_SIZE;
    let sized = |r: &Run| match r.size {
        Size::Legs(legs) => legs.into_iter().all(ok),
        Size::Throat(a) => ok(a),
    };
    if runs.is_empty() || !sagitta.is_finite() || !runs.iter().all(sized) || !spans.iter().flatten().all(|v| v.is_finite()) {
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
                let dip = if sagitta < 0.0 { sagitta.abs() } else { 0.0 };
                let leg = (a + dip) / (wedge / 2.0).det_cos();
                if !ok(leg) {
                    return Err(KernelError::Invalid(format!("{WHAT}: the throat gives no leg at that angle")));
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
    let crown = if sagitta > 0.0 {
        scx_weld::Crown::Convex(Length::from_mm(sagitta))
    } else if sagitta < 0.0 {
        scx_weld::Crown::Concave(Length::from_mm(-sagitta))
    } else {
        scx_weld::Crown::Flat
    };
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
    let welds = guard(WHAT, || crate::scx::with_cx(|cx| scx_weld::beads(&[brep], &joints, crown, &run, cx)).map_err(|e| beads_error(&e)))?;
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
    /// The least and the greatest angle between the faces over all the joints (main: read at
    /// stations along each). A joint whose angle is not read at every station adds nothing; the
    /// first joint's middle angle is always within it. scx reads the angle at the middle only,
    /// so it is that angle, at the middle.
    pub range: AngleRange,
}

/// The least and the greatest angle (radians) between a joint's two faces along it, each with
/// the point it is read at (#24180 W20).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AngleRange {
    /// The least angle and where it is read.
    pub least: (f64, [f64; 3]),
    /// The greatest angle and where it is read.
    pub most: (f64, [f64; 3]),
}

/// Why a fillet weld's bead stops short of its edge's end (#24180 W20).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum StopCause {
    /// The faces open past the weld's limit (135 degrees round a tube on a tube).
    Angle,
    /// A toe at the weld's legs runs off its face, the faces still within the limit.
    LegOffFace,
}

/// Where a bead's stretch stops short of its edge's end, and why (#24180 W20).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeadStop {
    /// The angle (radians) between the faces at the stop, read on the stretch's side of it.
    pub angle: f64,
    /// Why the bead stops there.
    pub cause: StopCause,
}

/// A stretch of an edge a bead may run on ([`run_stretches`]), and its stops (#24180 W20).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeadStretch {
    /// `[from, to]` fractions of the edge's length from its start, as [`weld`]'s spans.
    pub span: [f64; 2],
    /// The stop at each end; none at an end of the edge itself.
    pub stops: [Option<BeadStop>; 2],
}

/// Where a bead of [`weld_among`] stops short on one of its joints (#24180 W20).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlacedStop {
    /// The placed joint's index in the call's `joints`.
    pub placed: usize,
    /// Where the bead stops, as a fraction of the length of the joint it stops on, from its
    /// start; `None` where the faces open past the limit all along that joint.
    pub at: Option<f64>,
    /// The angle there and why the bead stops.
    pub stop: BeadStop,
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
        range: AngleRange { least: (read.angle, [m.x, m.y, m.z]), most: (read.angle, [m.x, m.y, m.z]) },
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
/// face of two halves at different sagittas, which scx does not build).
pub fn legs_and_throat(size: Size, angle: f64, face: impl Into<BeadFace>) -> Option<([f64; 2], f64)> {
    let positive = |l: f64| l.is_finite() && l > 0.0;
    let sagitta = face.into().one_sagitta().ok()?;
    let crown = crown_of(sagitta);
    match size {
        Size::Throat(a) => match scx_weld::Legs::for_throat(Length::from_mm(a), angle, crown).ok()? {
            scx_weld::Legs::Distances([l, _]) if positive(a) && positive(l.mm()) => Some(([l.mm(); 2], a)),
            _ => None,
        },
        Size::Legs([a, b]) => {
            let legs = scx_weld::Legs::Distances([Length::from_mm(a), Length::from_mm(b)]);
            let throat = scx_weld::Section::new(legs, angle, crown, Length::ZERO).ok()?.throat();
            positive(throat).then_some(([a, b], throat))
        }
    }
}

/// The crown of the profile `sagitta`: `> 0` convex, `< 0` concave, `0` flat.
fn crown_of(sagitta: f64) -> scx_weld::Crown {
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
/// places in `parts`; `face`, `spans` and `ends` as [`weld`]'s. Main stops each joint with a
/// limit in `stops` (one per joint, or none) where its faces open past it, and gives where; scx's
/// weld has no stops, so none are given. Every part is left as it was.
///
/// # Errors
/// As [`weld`]'s, for each joint; a mesh part; a meet whose faces meet along no edge; unported
/// for a joint with a limit in `stops`.
pub fn weld_among(
    parts: &[&Body],
    joints: &[Placed],
    face: BeadFace,
    spans: &[[f64; 2]],
    ends: [End; 2],
    stops: &[Option<f64>],
) -> Result<(Body, Vec<PlacedStop>)> {
    if stops.iter().any(Option::is_some) {
        return Err(unported(Gap::Helper, format!("{WHAT}: joints that stop past an angle (scx_weld has no stops)")).into());
    }
    let breps = breps_of(parts)?;
    let sagitta = face.one_sagitta()?;
    let ok = |l: f64| l.is_finite() && l > 0.0 && l <= MAX_SIZE;
    let sized = |s: Size| match s {
        Size::Legs(legs) => legs.into_iter().all(ok),
        Size::Throat(a) => ok(a),
    };
    let size_of = |p: &Placed| match p {
        Placed::Run { run, .. } => run.size,
        Placed::Meet(m) => m.size,
    };
    if joints.is_empty() || !sagitta.is_finite() || !joints.iter().all(|p| sized(size_of(p))) || !spans.iter().flatten().all(|v| v.is_finite()) {
        return Err(KernelError::Invalid(format!("{WHAT}: joints, sizes and spans must be finite and positive")));
    }
    let crown = crown_of(sagitta);
    let out = placed_joints(parts, joints, crown)?;
    let run = run_of(spans, ends)?;
    let welds = guard(WHAT, || crate::scx::with_cx(|cx| scx_weld::beads(&breps, &out, crown, &run, cx)).map_err(|e| beads_error(&e)))?;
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
    made.map(|body| (body, Vec::new())).ok_or_else(|| KernelError::Failed(format!("{WHAT}: scx made no bead")))
}

/// The scx joints of `joints` among `parts` for beads of profile `crown` ([`weld_among`],
/// [`holes_under`]).
fn placed_joints(parts: &[&Body], joints: &[Placed], crown: scx_weld::Crown) -> Result<Vec<scx_weld::BeadJoint>> {
    let legs_at = |size: Size, wedge: f64| -> Result<scx_weld::Legs> {
        match size {
            Size::Legs([a, b]) => Ok(scx_weld::Legs::Distances([Length::from_mm(a), Length::from_mm(b)])),
            Size::Throat(a) => scx_weld::Legs::for_throat(Length::from_mm(a), wedge, crown)
                .map_err(|_| KernelError::Invalid(format!("{WHAT}: the throat gives no leg at that angle"))),
        }
    };
    let part = |i: usize| parts.get(i).copied().ok_or_else(|| KernelError::Invalid(format!("{WHAT}: there is no part {i}")));
    let mut out = Vec::with_capacity(joints.len());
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
                    out.push(scx_weld::BeadJoint::Faces {
                        parts: m.parts,
                        faces,
                        legs: legs_at(m.size, wedge)?,
                        curve: j.curve,
                        interval: j.interval,
                    });
                }
            }
        }
    }
    Ok(out)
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
    let crown = crown_of(face.into().one_sagitta()?);
    let out = placed_joints(parts, joints, crown)?;
    let run = run_of(spans, [End::Square; 2])?;
    let found = crate::scx::with_cx(|cx| scx_weld::holes_under(&breps, &out, &run, cx)).map_err(|e| beads_error(&e))?;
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
