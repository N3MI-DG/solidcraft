//! Beads along a body's edges, one weld's as one body of its own ([`weld`]), and the reads a
//! weld feature places and sizes them by: the edges at picked points ([`edges_at`]), the inside
//! corners at an edge ([`corners`]) and the angle of one ([`angle`]). The part is only read.
//! Edges and faces are named by their indices in the body's order, as every other pick is.
//! Built by `scx_weld`.

use scx_brep::op::Outcome as _;
use scx_brep::{EdgeId, FaceId};
use scx_num::error::ErrorKind;
use scx_num::units::Length;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::scx::gaps::{Gap, unported};
use crate::{BeadFit, KernelError, Oversize, Result, guard};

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

/// The error for scx's refusal of a `beads` call.
///
/// A half past its bound is read first, before any other cause's advice: the weld stays
/// [`KernelError::TooLarge`] with each joint's cause, the half and the sagitta asked, and names
/// no size ([`halves_error`]).
fn beads_error(e: &scx_weld::BeadsError) -> KernelError {
    use scx_weld::{BeadError, BeadRefusal, BeadsError};
    match e {
        BeadsError::Stopped => crate::watch::cancelled_error(WHAT),
        BeadsError::NoJoints | BeadsError::NoPart { .. } | BeadsError::TwiceListed { .. } => KernelError::Invalid(format!("{WHAT}: {e}")),
        BeadsError::Joints(all) => {
            if all.iter().any(|f| matches!(f.error, BeadError::Refused(BeadRefusal::HalfCutsFace { .. }))) {
                return halves_error(all);
            }
            let fit = all.iter().find_map(|f| match &f.error {
                BeadError::Refused(r) => r.largest_leg(Length::ZERO),
                _ => None,
            });
            if let Some(leg) = fit {
                let words = format!("{WHAT}: {e}; {}", crate::blend::largest_fit_note("leg", leg.mm()));
                return KernelError::TooLarge(Oversize::of_bead(words, BeadFit::Leg(leg.mm())));
            }
            if let Some(s) = e.largest_sagitta(Length::ZERO) {
                // As the pin words it, capital and all. A fillet weld's convex face is built a
                // little under the height, read from the refusal's own field.
                let words = format!("{WHAT}: {e}; {}", crate::blend::largest_fit_note("Sagitta", s.mm()));
                return KernelError::TooLarge(Oversize::of_bead(words, BeadFit::Crown(s.mm())));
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

/// [`beads_error`] where a half is past its bound on some joint: too large, every joint's cause
/// kept (a half's as the half and the sagitta asked), and no size named.
///
/// scx's fit for a half ("... mm fits") is the bound of that half's section check alone, at the
/// legs built: scx checks half 1 before half 2 and before the legs' room on the faces, and
/// names only the first cause per joint, so a sagitta under it may still be refused by the
/// other half, by a leg with too little room, or by the resolution floor, and at a given
/// throat the legs themselves follow the sagitta. Other causes lose their closing fit
/// ([`without_fit`]) for the same reason.
fn halves_error(all: &[scx_weld::JointFailure]) -> KernelError {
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
    if text.ends_with(';') {
        text.pop();
    }
    text.push_str(". No replacement size is suggested. The weld must clear both half checks and have room for both legs.");
    KernelError::TooLarge(text.into())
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

/// One weld's beads along `runs` of `body`, as one body (`scx_weld::beads`): profile `face`
/// (a sagitta `> 0` convex, `< 0` concave, `0` flat; [`BeadFace`]), along `spans` of each edge (fractions of its length;
/// none: the whole edge) with `ends` at each span's ends, each run's bead only within its
/// stretches in `within` (one per run, or none; `None`: the whole edge; main's #24180 W20), two
/// beads round an outside corner meeting as `corner` asks (`scx_weld::beads_with`). `body` is
/// left as it was. scx gives no read-back of the outside corners it built (PF6260): the list of
/// [`CornerRead`]s is empty, whatever [`OutsideCorners::read`] asks.
///
/// # Errors
/// Unported for a run with stretches in `within` (scx_weld has no stops), and for single
/// outside corners in `corner.at` (PF6260);
/// [`KernelError::Invalid`] for runs, sizes or spans the bead cannot take;
/// [`KernelError::TooLarge`] for a size past its faces, naming the size that fits only where no
/// half is past its bound (a half past its bound names no size: the weld must clear both half
/// checks and have room for both legs); scx's other refusals.
pub fn weld(
    body: &Body,
    runs: &[Run],
    face: BeadFace,
    spans: &[[f64; 2]],
    within: &[Option<Vec<[f64; 2]>>],
    ends: [End; 2],
    corner: &OutsideCorners,
) -> Result<(Body, Vec<CornerRead>)> {
    let outside = corner.every()?;
    if within.iter().any(Option::is_some) {
        return Err(unported(Gap::Helper, format!("{WHAT}: a bead within stretches of its edge (scx_weld has no stops)")).into());
    }
    let brep = brep_of(body)?;
    let crown = crown_of(face);
    let ok = |l: f64| l.is_finite() && l > 0.0 && l <= MAX_SIZE;
    let sized = |r: &Run| match r.size {
        Size::Legs(legs) => legs.into_iter().all(ok),
        Size::Throat(a) => ok(a),
    };
    if runs.is_empty() || !face.sagittas().iter().all(|s| s.is_finite()) || !runs.iter().all(sized) || !spans.iter().flatten().all(|v| v.is_finite())
    {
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
    let welds =
        guard(WHAT, || crate::scx::with_cx(|cx| scx_weld::beads_with(&[brep], &joints, crown, &run, outside, cx)).map_err(|e| beads_error(&e)))?;
    let mut out: Option<Body> = None;
    for w in welds {
        crate::scx::warned::say_all("weld", None, &w.warnings());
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
    out.map(|body| (body, Vec::new())).ok_or_else(|| KernelError::Failed(format!("{WHAT}: scx made no bead")))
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
    /// Two faces of two parts along a given straight line where they meet ([`Between`]).
    Between(Between),
}

/// A joint between two parts: face `faces[0]` of `parts[0]` and face `faces[1]` of `parts[1]`
/// (by the parts' face indices), along the straight line `line` (its two ends) where the two
/// faces meet. A joint found from the parts, curved ones included, is a [`Meet`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Between {
    /// The two parts' places in `parts`, the first leg's part first.
    pub parts: [usize; 2],
    /// The two faces, the first leg's first.
    pub faces: [usize; 2],
    /// The joint's two ends.
    pub line: [[f64; 3]; 2],
    /// The bead's size on this joint.
    pub size: Size,
}

/// A joint of a [`Meet`] cut short where a part ends (`scx_weld::CutShort`).
pub use scx_weld::CutShort;

/// How two beads round an outside corner meet (`scx_weld::OutsideCorner`): wrapped round it by
/// default, or mitred to a sharp point.
pub use scx_weld::OutsideCorner;

/// Joints meeting end to end as one path and places along it (main's `cad_geom::chain`, #24180
/// W10), plain maths in `joint_chain`.
pub use crate::joint_chain::{Chain, chain, chain_place, chain_point, chain_stretches};

/// How each outside corner of two beads meets: as asked for it in `at`, else as `all` asks
/// (main's #35311: the user picks single corners). Any [`OutsideCorner`] is one for every corner.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct OutsideCorners {
    /// The corners not in `at`.
    pub all: OutsideCorner,
    /// Single corners: a point at the corner's vertex (within the weld's fit tolerance) and how
    /// that corner meets.
    pub at: Vec<([f64; 3], OutsideCorner)>,
    /// Read every outside corner of two beads back ([`CornerRead`]).
    pub read: bool,
}

impl From<OutsideCorner> for OutsideCorners {
    fn from(all: OutsideCorner) -> Self {
        Self { all, ..Self::default() }
    }
}

impl OutsideCorners {
    /// How every corner meets, for scx's beads: `all`. Single corners picked in `at` are
    /// unported (scx_weld takes one choice for every corner, scx row PF6260).
    fn every(&self) -> Result<OutsideCorner> {
        if self.at.is_empty() {
            Ok(self.all)
        } else {
            Err(unported(Gap::Helper, format!("{WHAT}: single outside corners met their own way (scx_weld takes one choice for all, PF6260)")).into())
        }
    }
}

/// An outside corner of two beads as built, read when asked ([`OutsideCorners::read`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CornerRead {
    /// The corner's point.
    pub at: [f64; 3],
    /// Mitred; else wrapped.
    pub mitred: bool,
    /// A mitre builds here (a wrap builds wherever a mitre does).
    pub mitre_builds: bool,
}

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
    /// The first joint's points from its start to its end, at [`JOINT_STEPS`] equal steps of its
    /// parameter, for placing along it ([`chain_point`], [`chain_place`]).
    pub points: Vec<[f64; 3]>,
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
        points: joint_points(&first.curve, first.interval, read.ends),
        joints: read.joints,
        each: read.each.iter().map(|j| JointRead { ends: j.ends.map(p), length: j.length }).collect(),
        range: AngleRange { least: (read.angle, [m.x, m.y, m.z]), most: (read.angle, [m.x, m.y, m.z]) },
    }))
}

/// The steps [`MeetRead::points`] takes along a joint (main's `JOINT_STEPS`).
pub const JOINT_STEPS: usize = 64;

/// The points of `curve` from `ends[0]` to `ends[1]` (each found on it over `interval`, within
/// a thousandth of it; the whole interval for a closed joint, its ends one point) at
/// [`JOINT_STEPS`] equal steps of its parameter, the two ends themselves first and last.
fn joint_points(curve: &scx_curve::Curve, interval: scx_num::extent1d::Extent1d, ends: [scx_num::vector3d::Point3; 2]) -> Vec<[f64; 3]> {
    const SAMPLES: usize = 1024;
    let (a, b) = (interval.min(), interval.max());
    let at = |i: usize| a + (b - a) * i as f64 / SAMPLES as f64;
    let nearest = |p: scx_num::vector3d::Point3| {
        (0..=SAMPLES).map(|i| (i, (curve.point(at(i)) - p).length())).min_by(|x, y| x.1.total_cmp(&y.1)).map_or(a, |(i, _)| at(i))
    };
    let closed = (ends[1] - ends[0]).length() <= 1e-9 * (1.0 + (b - a).abs());
    let (from, to) = if closed { (a, b) } else { (nearest(ends[0]), nearest(ends[1])) };
    let arr = |q: scx_num::vector3d::Point3| [q.x, q.y, q.z];
    let mut out: Vec<[f64; 3]> = (0..=JOINT_STEPS).map(|k| arr(curve.point(from + (to - from) * k as f64 / JOINT_STEPS as f64))).collect();
    if let (Some(first), false) = (out.first_mut(), closed) {
        *first = arr(ends[0]);
    }
    if let (Some(last), false) = (out.last_mut(), closed) {
        *last = arr(ends[1]);
    }
    out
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
/// places in `parts`; `face`, `spans`, `ends` and `corner` as [`weld`]'s. Main stops each joint
/// with a limit in `stops` (one per joint, or none) where its faces open past it, and gives where,
/// and builds each joint with stretches in `along` only within them; scx's weld has neither, so
/// no stops are given. Every part is left as it was.
///
/// # Errors
/// As [`weld`]'s, for each joint; a mesh part; a meet whose faces meet along no edge; unported
/// for a joint with a limit in `stops` or stretches in `along` (PF6257).
pub fn weld_among(
    parts: &[&Body],
    joints: &[Placed],
    face: BeadFace,
    spans: &[[f64; 2]],
    ends: [End; 2],
    stops: &[Option<f64>],
    along: &[Option<Vec<[f64; 2]>>],
    corner: &OutsideCorners,
) -> Result<(Body, Vec<PlacedStop>, Vec<CornerRead>)> {
    if stops.iter().any(Option::is_some) {
        return Err(unported(Gap::Helper, format!("{WHAT}: joints that stop past an angle (scx_weld has no stops)")).into());
    }
    if along.iter().any(Option::is_some) {
        return Err(unported(Gap::Helper, format!("{WHAT}: joints built only within stretches (scx_weld has no weld_among_along, PF6257)")).into());
    }
    let outside = corner.every()?;
    let breps = breps_of(parts)?;
    let ok = |l: f64| l.is_finite() && l > 0.0 && l <= MAX_SIZE;
    let sized = |s: Size| match s {
        Size::Legs(legs) => legs.into_iter().all(ok),
        Size::Throat(a) => ok(a),
    };
    let size_of = |p: &Placed| match p {
        Placed::Run { run, .. } => run.size,
        Placed::Meet(m) => m.size,
        Placed::Between(b) => b.size,
    };
    if joints.is_empty()
        || !face.sagittas().iter().all(|s| s.is_finite())
        || !joints.iter().all(|p| sized(size_of(p)))
        || !joints.iter().all(|p| !matches!(p, Placed::Between(b) if !b.line.iter().flatten().all(|v| v.is_finite())))
        || !spans.iter().flatten().all(|v| v.is_finite())
    {
        return Err(KernelError::Invalid(format!("{WHAT}: joints, sizes and spans must be finite and positive")));
    }
    let crown = crown_of(face);
    let out = placed_joints(parts, joints, crown)?;
    let run = run_of(spans, ends)?;
    let welds = guard(WHAT, || crate::scx::with_cx(|cx| scx_weld::beads_with(&breps, &out, crown, &run, outside, cx)).map_err(|e| beads_error(&e)))?;
    let mut made: Option<Body> = None;
    for w in welds {
        crate::scx::warned::say_all("weld", None, &w.warnings());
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
    made.map(|body| (body, Vec::new(), Vec::new())).ok_or_else(|| KernelError::Failed(format!("{WHAT}: scx made no bead")))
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
            Placed::Between(b) => {
                let (pair, faces) = pair_of(parts, b.parts, b.faces)?;
                let [from, to] = b.line.map(crate::scx::point);
                let length = (to - from).length();
                let line = scx_curve::Line::through(from, to).map_err(|e| KernelError::Invalid(format!("{WHAT}: the joint's line: {e}")))?;
                let interval = scx_num::extent1d::Extent1d::new(0.0, length)
                    .ok_or_else(|| KernelError::Invalid(format!("{WHAT}: the joint's line has no length")))?;
                let joint = scx_weld::FaceJoint { curve: scx_curve::Curve::Line(line), interval };
                let wedge = match b.size {
                    Size::Legs(_) => 0.0,
                    Size::Throat(_) => crate::scx::with_cx(|cx| scx_weld::between_angle(pair, faces, &joint, cx)).map_err(|e| joint_error(&e))?,
                };
                out.push(scx_weld::BeadJoint::Faces {
                    parts: b.parts,
                    faces,
                    legs: legs_at(b.size, wedge)?,
                    curve: joint.curve,
                    interval: joint.interval,
                });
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
    let crown = crown_of(face);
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
        weld(body, &runs, face, &[], &[], [End::Square; 2], &OutsideCorners::default()).map(|(b, _)| b)
    }

    /// A refusal for a half past its bound: too large, naming `causes`, and no size at all
    /// (neither scx's "mm fits" nor a fit of ours, nor a smaller size said to fit).
    fn names_no_size(why: KernelError, causes: &[&str]) {
        assert!(matches!(why, KernelError::TooLarge(_)), "{why}");
        let why = why.to_string();
        for c in causes {
            assert!(why.contains(c), "{c}: {why}");
        }
        assert!(!why.contains("fits"), "{why}");
        assert!(why.contains("No replacement size is suggested."), "{why}");
    }

    /// Legs given (6 and 6 in the right angle), a concave first half past its bound (3 against
    /// scx's (6 / (2 sqrt 2)) tan(pi / 8) = 0.879): too large, the joint, the half and the
    /// sagitta asked.
    #[test]
    fn a_half_past_its_bound_at_given_legs_names_no_size() {
        let (l, edge) = ell();
        let why = weld_on(&l, &[edge], Size::Legs([6.0, 6.0]), BeadFace::Halves([-3.0, 0.0])).unwrap_err();
        names_no_size(why, &["joint 0: half 1's sagitta 3 mm cuts a face"]);
    }

    /// A throat given (3), a concave first half past its bound: no size, the legs a throat
    /// gives following the sagitta.
    #[test]
    fn a_half_past_its_bound_at_a_given_throat_names_no_size() {
        let (l, edge) = ell();
        let why = weld_on(&l, &[edge], Size::Throat(3.0), BeadFace::Halves([-1.0, 0.0])).unwrap_err();
        names_no_size(why, &["joint 0: half 1's sagitta 1 mm cuts a face"]);
    }

    /// Review 1218zk, legs 6 and 6 at 120 then 90 degrees, both halves concave [-0.75, -1]: the
    /// 120 joint refuses half 1 (bound about 0.696), the 90 joint half 2 (about 0.879). scx
    /// names one half per joint, half 1 first: the bounds entered ([-0.696152, -0.878679]) are
    /// refused at the 120 joint's half 2, which was never checked. No size is named.
    #[test]
    fn halves_of_several_joints_name_no_size() {
        let (body, edges) = stepped(20.0);
        let legs = Size::Legs([6.0, 6.0]);
        let why = weld_on(&body, &edges, legs, BeadFace::Halves([-0.75, -1.0])).unwrap_err();
        names_no_size(why, &["joint 0: half 1's sagitta 0.75 mm cuts a face", "joint 1: half 2's sagitta 1 mm cuts a face"]);
        let again = weld_on(&body, &edges, legs, BeadFace::Halves([-0.696_152, -0.878_679])).unwrap_err();
        names_no_size(again, &["joint 0: half 2's sagitta"]);
    }

    /// Review 1218zk, a throat of 3 at 90 then 120 degrees, the 120 joint's slope only 3 long,
    /// first half concave 0.76: the 90 joint refuses half 1 and the 120 joint a leg past the
    /// slope (the throat's leg there is over 6). The half is read before the leg's advice, and
    /// the leg's cause keeps no fit.
    #[test]
    fn a_half_beside_a_leg_past_its_face_names_no_size() {
        let (body, [at120, at90]) = stepped(3.0);
        let why = weld_on(&body, &[at90, at120], Size::Throat(3.0), BeadFace::Halves([-0.76, 0.0])).unwrap_err();
        names_no_size(why, &["joint 0: half 1's sagitta 0.76 mm cuts a face", "joint 1: the leg "]);
    }

    /// Review 1218zm, legs 6 at 120 then 90 degrees on a slope only 3 long, [-1, 0]: the 120
    /// joint refuses half 1 before its legs' room is checked, so the half's bound there
    /// (0.696) would be refused again for the 6 mm leg on the 3 mm slope. No size is named; at
    /// that bound the leg is what is refused.
    #[test]
    fn a_half_checked_before_a_leg_without_room_names_no_size() {
        let (body, edges) = stepped(3.0);
        let legs = Size::Legs([6.0, 6.0]);
        let why = weld_on(&body, &edges, legs, BeadFace::Halves([-1.0, 0.0])).unwrap_err();
        names_no_size(why, &["joint 0: half 1's sagitta 1 mm cuts a face"]);
        let again = weld_on(&body, &edges, legs, BeadFace::Halves([-0.696_152, 0.0])).unwrap_err();
        assert!(matches!(again, KernelError::TooLarge(_)), "{again}");
        assert!(again.to_string().contains("leg"), "{again}");
    }

    /// Review 1218zm, legs 0.00009 at 120 then 90 degrees, [-0.00002, 0]: the half's bound at
    /// such legs is at the resolution floor (1e-5), where any sagitta is refused as not above
    /// it. No size is named, so none at or under the floor.
    #[test]
    fn a_half_at_tiny_legs_names_no_size_at_the_floor() {
        let (body, edges) = stepped(20.0);
        let legs = Size::Legs([0.000_09, 0.000_09]);
        let why = weld_on(&body, &edges, legs, BeadFace::Halves([-0.000_02, 0.0])).unwrap_err();
        names_no_size(why, &["half 1's sagitta 0.00002 mm cuts a face"]);
    }

    #[test]
    fn a_cause_loses_only_its_closing_fit() {
        assert_eq!(without_fit("the leg 6.5 mm passes the trim of the face; 3 mm fits"), "the leg 6.5 mm passes the trim of the face");
        let no_fit = "the toe runs back against the joint at (1, 2; 3)";
        assert_eq!(without_fit(no_fit), no_fit);
    }
}
