//! A face's control net, read for a client to show ([`face_net`]): the control points of the
//! B-spline surface a face lies on, their weights, the knots and degrees that place the surface on
//! them, which points are one point (a closed surface's seam, a pole), whether the face is trimmed
//! on its surface, and whether an edit of the net would take it (`scx_local::surface_net`).
//!
//! The net is `count[0]` points along u by `count[1]` along v. `points[i * count[1] + j]` is the
//! point of the i-th u index and the j-th v index: row `i` holds the points of u index `i`.
//!
//! The findings on a net ([`check_net`]: near points, uneven crease runs, removable knots) are
//! scx's (`scx_local::face_net_check`).

use scx_local::{LocalError, LocalRefusal, NetRefusal, NetUnsupported};
use scx_nurbs_surface::ParamAxis;
use scx_nurbs_surface::offset_field::{FieldError, Lock, Locks, OffsetField};
use scx_surface::Surface;

/// The most control points [`face_net`] reads of one face: a net larger than this is
/// refused ([`NetRefused::TooLarge`]) rather than sent to a client to draw.
pub const MAX_NET_POINTS: usize = 1 << 16;

/// The control net of the B-spline surface a face lies on ([`face_net`]).
#[derive(Clone, Debug, PartialEq)]
pub struct FaceNet {
    /// Whether the surface is rational: then `weights` holds each point's weight.
    pub rational: bool,
    /// Whether the face is less than its surface's whole natural box. The net is the whole
    /// surface's all the same.
    pub trimmed: bool,
    /// Whether the face's normal in its shell is its surface's natural normal (`∂S/∂u × ∂S/∂v`);
    /// `None` for a face no shell uses.
    pub same_sense: Option<bool>,
    /// The degrees along u and v.
    pub degree: [usize; 2],
    /// The number of control points along u and v.
    pub count: [usize; 2],
    /// The knot vectors along u and v, each `count + degree + 1` long.
    pub knots: [Vec<f64>; 2],
    /// Whether each knot vector is clamped (its first and last `degree + 1` knots each one value).
    pub clamped: [bool; 2],
    /// Whether each knot vector is periodic (unclamped, its knots one period apart at both ends).
    pub periodic: [bool; 2],
    /// The surface's natural parameter box, `[[u0, u1], [v0, v1]]`.
    pub domain: [[f64; 2]; 2],
    /// The control points, Euclidean, row by row (u index major), in the body's frame.
    pub points: Vec<[f64; 3]>,
    /// Each point's weight, in the order of `points`, for a rational surface; `None` otherwise.
    pub weights: Option<Vec<f64>>,
    /// The groups of points that are one point, each `[u index, v index]`: a closed surface's
    /// seam twins, a pole's row. A point in no group stands alone.
    pub ties: Vec<Vec<[usize; 2]>>,
    /// `Ok` when a control-net edit takes this face as it is; else why it does not
    /// ([`NetRefused::Trimmed`], [`NetRefused::Periodic`], [`NetRefused::Unclamped`]).
    pub editable: Result<(), NetRefused>,
}

impl FaceNet {
    /// The point of u index `i` and v index `j`; `None` past the net.
    pub fn point(&self, i: usize, j: usize) -> Option<[f64; 3]> {
        let [rows, cols] = self.count;
        if i >= rows || j >= cols {
            return None;
        }
        i.checked_mul(cols).and_then(|row| row.checked_add(j)).and_then(|n| self.points.get(n)).copied()
    }
}

/// Why a kernel does not read a face's control net, or why an edit of it would not take the face
/// ([`FaceNet::editable`]).
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum NetRefused {
    /// The body has no face of that index. `face` is the index the caller gave (a command's
    /// `face.index`), so the message repeats it as given and is not counted from 1 (decision 98).
    #[error("the body has no face {face} (it has {faces})")]
    NoFace {
        /// The face asked for.
        face: usize,
        /// How many faces the body has.
        faces: usize,
    },
    /// The face is not on a B-spline surface of its own: a plane, an analytic surface, a blend or
    /// a sweep by its definition. `kind` names the surface (`plane`, `cylinder`, `blend`, ...).
    #[error("the face is a {kind} surface, not a B-spline surface, so it has no control net")]
    NotSpline {
        /// The kind of surface the face is on.
        kind: &'static str,
    },
    /// The face is trimmed on its surface: its net reads, but an edit of it takes untrimmed faces
    /// only.
    #[error("the face is trimmed on its surface")]
    Trimmed,
    /// The surface's knots are periodic (unclamped, wrapping round): its net reads, but an edit of
    /// it takes clamped nets only.
    #[error("the surface's knots are periodic")]
    Periodic,
    /// The surface's knots are not clamped at both ends, so the net's outer lines are not the
    /// surface's boundary curves: its net reads, but an edit of it takes clamped nets only.
    #[error("the surface's knots are not clamped")]
    Unclamped,
    /// The net has more control points than a client is sent.
    #[error("the control net has {count} control points, more than the {max} shown")]
    TooLarge {
        /// The net's control points.
        count: usize,
        /// The most that are read.
        max: usize,
    },
    /// The body has no exact faces (a mesh body).
    #[error("the body has no exact faces")]
    NoRecord,
    /// The surface's knots or points are not a surface the kernel reads.
    #[error("the face's surface could not be read")]
    Unreadable,
    /// The kernel cannot do this yet (a gap of the scx port, named in `why`).
    #[error("{why}")]
    Unported {
        /// The refusal, with the gap's tag.
        why: String,
    },
}

impl NetRefused {
    /// The refusal's stable code, for a reply a client reads (`not_spline`, `trimmed`, ...).
    pub const fn code(&self) -> &'static str {
        match self {
            NetRefused::NoFace { .. } => "no_face",
            NetRefused::NotSpline { .. } => "not_spline",
            NetRefused::Trimmed => "trimmed",
            NetRefused::Periodic => "periodic",
            NetRefused::Unclamped => "unclamped",
            NetRefused::TooLarge { .. } => "too_large",
            NetRefused::NoRecord => "no_record",
            NetRefused::Unreadable => "unreadable",
            NetRefused::Unported { .. } => "unported",
        }
    }
}

/// Two control points that nearly coincide ([`NetCheck::near`]).
#[derive(Clone, Debug, PartialEq)]
pub struct NearPair {
    /// The first point, `[u index, v index]` (the lower).
    pub a: [usize; 2],
    /// The second point.
    pub b: [usize; 2],
    /// How far apart they are.
    pub distance: f64,
    /// Their midpoint, in the body's frame.
    pub midpoint: [f64; 3],
    /// How far the surface moves at most when the two are joined at their midpoint (half their
    /// distance, for a polynomial surface); `None` for a rational surface.
    pub join_bound: Option<f64>,
}

/// Which way a crease run's gaps (slips left out) go along it ([`GapLaw`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GapTrend {
    /// No step that counts: an even crease.
    Steady,
    /// Never shrinking: the crease softens along the run.
    Rising,
    /// Never growing: the crease sharpens along the run.
    Falling,
    /// Shrinking and growing again: the crease comes and goes.
    Turning,
}

/// The monotonic law a crease run's gaps keep, slips left out (no fitted curve: a hard stretch
/// and then any smooth fade is a design).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GapLaw {
    pub trend: GapTrend,
    /// The first gap kept.
    pub start: f64,
    /// The last gap kept.
    pub end: f64,
    /// The first and last index along the run of the hard stretch (gaps about 0) at its start or
    /// end, if any.
    pub hard: Option<[usize; 2]>,
}

/// One gap of a crease run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RunGap {
    /// The index along the run.
    pub index: usize,
    /// The distance along the run from its start.
    pub position: f64,
    /// The distance between the two lines' points there.
    pub gap: f64,
}

/// A gap off its run's law.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GapOutlier {
    /// The index along the run.
    pub index: usize,
    /// The point of the two that is off its line's course, `[u index, v index]`.
    pub point: [usize; 2],
    pub gap: f64,
    /// The gap the law expects there (between its kept neighbours' gaps).
    pub law_gap: f64,
    /// `|gap - law_gap|`.
    pub off: f64,
    /// The part along the run of the gap's difference from its neighbours'.
    pub along: f64,
    /// The part across the run.
    pub across: f64,
    /// Whether the point slipped along the run rather than across it.
    pub along_run: bool,
}

/// Which index two neighbouring lines of a net differ in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NetDirection {
    /// Two u indices: the run goes along v.
    U,
    /// Two v indices: the run goes along u.
    V,
}

/// A stretch where two neighbouring lines of the net nearly meet, but unevenly ([`NetCheck::creases`]).
#[derive(Clone, Debug, PartialEq)]
pub struct CreaseRun {
    pub direction: NetDirection,
    /// The two lines' indices, `[k, k + 1]`.
    pub lines: [usize; 2],
    /// The first and last index along the run.
    pub run: [usize; 2],
    pub gaps: Vec<RunGap>,
    /// The monotonic law of the gaps that are not outliers.
    pub law: GapLaw,
    pub outliers: Vec<GapOutlier>,
    /// How often the gaps (outliers left out) turn from shrinking to growing or back.
    pub turns: usize,
    /// The knot value a crease would take there.
    pub parameter: f64,
    /// The multiplicity of a sharp crease there (the degree that way).
    pub multiplicity: usize,
    /// The midpoint of the run's middle gap, in the body's frame.
    pub midpoint: [f64; 3],
}

/// A knot value removed from a knot vector, and how many times.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RemovedKnot {
    pub value: f64,
    pub times: usize,
}

/// Why a net's knots were not checked for removal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KnotSkip {
    /// A rational surface: the kernel's certified bound takes polynomial surfaces only.
    Rational,
    /// A knot vector not clamped.
    Unclamped,
    /// The tolerance is not a positive number.
    Tolerance,
    /// The kernel's certified bound of the removal is past the tolerance.
    PastTolerance,
    /// The kernel refused the removal or its bound.
    Failed,
}

impl KnotSkip {
    /// The reason's stable code, for a reply a client reads.
    pub const fn code(self) -> &'static str {
        match self {
            KnotSkip::Rational => "rational",
            KnotSkip::Unclamped => "unclamped",
            KnotSkip::Tolerance => "tolerance",
            KnotSkip::PastTolerance => "past_tolerance",
            KnotSkip::Failed => "failed",
        }
    }
}

/// Which knots of a net can be removed within a tolerance ([`NetCheck::knots`]).
#[derive(Clone, Debug, PartialEq)]
pub enum KnotCheck {
    /// These knots (u, then v) can be removed together; the surface stays within `bound` of
    /// itself, the kernel's certified bound, within the tolerance.
    Removable {
        removed: [Vec<RemovedKnot>; 2],
        /// The control points along u and v after the removal.
        count: [usize; 2],
        bound: f64,
    },
    /// No knot can be removed within the tolerance.
    NoneRemovable,
    /// The knots were not checked.
    Skipped(KnotSkip),
}

/// The findings on a face's control net ([`check_net`]): what a client turns into
/// hints. Every number is from the control points and knots themselves (no mesh).
#[derive(Clone, Debug, PartialEq)]
pub struct NetCheck {
    /// The net checked.
    pub net: FaceNet,
    /// The net's typical spacing: the median distance between neighbouring points.
    pub spacing: f64,
    /// The largest distance of a nearly coincident pair.
    pub near_limit: f64,
    /// The largest gap of a crease run.
    pub crease_limit: f64,
    /// The nearly coincident pairs, by index (not those of a crease run, nor points that are one
    /// point).
    pub near: Vec<NearPair>,
    /// Whether more pairs nearly coincide than are listed.
    pub near_truncated: bool,
    /// The uneven crease runs.
    pub creases: Vec<CreaseRun>,
    pub knots: KnotCheck,
}

/// The interface's words for an edit refusal scx gives.
fn unsupported(u: NetUnsupported) -> NetRefused {
    match u {
        NetUnsupported::Holes(_) | NetUnsupported::Trimmed { .. } => NetRefused::Trimmed,
        NetUnsupported::NotNurbs(_) => NetRefused::NotSpline { kind: "analytic" },
        _ => NetRefused::Unclamped,
    }
}

/// The name of the kind of surface face `face` lies on, for [`NetRefused::NotSpline`].
fn kind(body: &scx_brep::Brep, face: scx_brep::FaceId) -> &'static str {
    match body.face(face).map(|f| f.surface()) {
        Some(Surface::Plane(_)) => "plane",
        Some(Surface::Cylinder(_)) => "cylinder",
        Some(Surface::Cone(_)) => "cone",
        Some(Surface::Sphere(_)) => "sphere",
        Some(Surface::Torus(_)) => "torus",
        Some(Surface::Nurbs(_)) => "spline",
        _ => "procedural",
    }
}

/// Face `face` of `body` (its index in the body's face order) read by scx (`read`), with scx's
/// refusals in the interface's words: [`face_net`] and [`check_net`] read alike.
fn read_face<T>(
    body: &crate::Body,
    face: usize,
    read: impl FnOnce(&scx_brep::Brep, scx_brep::FaceId) -> Result<T, LocalError>,
) -> Result<T, NetRefused> {
    if body.is_mesh() {
        return Err(NetRefused::NoRecord);
    }
    let held = body.scx_held().map_err(|_| NetRefused::NoRecord)?;
    let faces = held.ids().faces.len();
    let Some(&id) = held.ids().faces.get(face) else { return Err(NetRefused::NoFace { face, faces }) };
    let brep = held.brep();
    read(brep, id).map_err(|e| match e {
        LocalError::Refused(LocalRefusal::NoFace(_)) => NetRefused::NoFace { face, faces },
        LocalError::Refused(LocalRefusal::Net(NetRefusal::TooLarge { count, max })) => NetRefused::TooLarge { count, max },
        LocalError::Unsupported(scx_local::LocalCause::Net(NetUnsupported::NotNurbs(_))) => NetRefused::NotSpline { kind: kind(brep, id) },
        _ => NetRefused::Unreadable,
    })
}

/// The net scx read, as the interface gives it.
fn net_of(read: &scx_local::SurfaceNet) -> FaceNet {
    let s = &read.surface;
    let net = s.points();
    let (rows, cols) = (net.nrows(), net.ncols());
    let domain = s.domain();
    let (lo, hi) = (domain.min(), domain.max());
    FaceNet {
        rational: read.is_rational(),
        trimmed: read.trimmed.is_some(),
        same_sense: read.same_sense,
        degree: [s.degree(ParamAxis::U), s.degree(ParamAxis::V)],
        count: [rows, cols],
        knots: [s.knots(ParamAxis::U).to_vec(), s.knots(ParamAxis::V).to_vec()],
        clamped: read.clamped,
        periodic: read.periodic,
        domain: [[lo.x, hi.x], [lo.y, hi.y]],
        points: net.points().to_vec(),
        weights: s.weights().map(|w| w.points().to_vec()),
        ties: read.ties.iter().map(|g| g.iter().map(|&(i, j)| [i, j]).collect()).collect(),
        editable: read.edit_refusal().map_or(Ok(()), |u| Err(unsupported(u))),
    }
}

/// The control net of the B-spline surface face `face` of `body` lies on (its index in the body's
/// face order), at most `max_points` points ([`MAX_NET_POINTS`] for a client to draw):
/// `scx_local::surface_net`.
///
/// # Errors
/// [`NetRefused`]: no such face, a face not on a B-spline surface, a net of more than
/// `max_points` points, a mesh body, a surface the kernel does not read.
pub fn face_net(body: &crate::Body, face: usize, max_points: usize) -> Result<FaceNet, NetRefused> {
    read_face(body, face, |brep, id| scx_local::surface_net(brep, id, max_points)).map(|read| net_of(&read))
}

/// The control net an Edit Face moves on face `face` of `body`: a B-spline face's own, as
/// [`face_net`] reads it, or an analytic face's exact NURBS form over the face, which the edit
/// keeps (`same_sense` `None`): `scx_local::face_net`, the net scx's own net edits move (main's
/// `ControlNets::edit_net`).
///
/// # Errors
/// As [`face_net`]; an analytic face with no exact NURBS form over it, by its kind.
pub fn edit_net(body: &crate::Body, face: usize, max_points: usize) -> Result<FaceNet, NetRefused> {
    match face_net(body, face, max_points) {
        Err(NetRefused::NotSpline { .. }) => {}
        other => return other,
    }
    let read = read_face(body, face, |brep, id| crate::scx::with_cx(|cx| scx_local::face_net(brep, id, cx)))?;
    let s = &read.surface;
    let net = s.points();
    let (rows, cols) = (net.nrows(), net.ncols());
    let count = rows.saturating_mul(cols);
    if count > max_points {
        return Err(NetRefused::TooLarge { count, max: max_points });
    }
    let domain = s.domain();
    let (lo, hi) = (domain.min(), domain.max());
    let axes = [ParamAxis::U, ParamAxis::V];
    Ok(FaceNet {
        rational: s.weights().is_some(),
        trimmed: false,
        same_sense: None,
        degree: [s.degree(ParamAxis::U), s.degree(ParamAxis::V)],
        count: [rows, cols],
        knots: [s.knots(ParamAxis::U).to_vec(), s.knots(ParamAxis::V).to_vec()],
        clamped: axes.map(|a| s.knot_vector(a).is_clamped()),
        periodic: axes.map(|a| s.knot_vector(a).is_periodic()),
        domain: [[lo.x, hi.x], [lo.y, hi.y]],
        points: net.points().to_vec(),
        weights: s.weights().map(|w| w.points().to_vec()),
        ties: read.ties.iter().map(|g| g.iter().map(|&(i, j)| [i, j]).collect()).collect(),
        editable: Ok(()),
    })
}

/// The findings on the control net of the B-spline surface face `face` of `body` lies on: nearly
/// coincident control points, uneven crease runs, and the knots that can be removed within
/// `tolerance` (`scx_local::face_net_check`, the pin's `surface_cvs::face_net_check`). The net
/// reads as [`face_net`] reads it. scx certifies a removal as it makes it, so a kept removal is
/// always within the tolerance ([`KnotSkip::PastTolerance`] does not arise).
///
/// # Errors
/// As [`face_net`].
pub fn check_net(body: &crate::Body, face: usize, max_points: usize, tolerance: f64) -> Result<NetCheck, NetRefused> {
    let check = read_face(body, face, |brep, id| scx_local::face_net_check(brep, id, max_points, tolerance))?;
    let f = check.findings;
    Ok(NetCheck {
        net: net_of(&check.net),
        spacing: f.spacing,
        near_limit: f.near_limit,
        crease_limit: f.crease_limit,
        near: f
            .near
            .into_iter()
            .map(|p| NearPair { a: [p.a.0, p.a.1], b: [p.b.0, p.b.1], distance: p.distance, midpoint: p.midpoint, join_bound: p.join_bound })
            .collect(),
        near_truncated: f.near_truncated,
        creases: f.creases.into_iter().map(crease_run).collect(),
        knots: knot_check(check.knots),
    })
}

/// A crease run scx found, field for field.
fn crease_run(c: scx_nurbs_surface::net_check::CreaseRun) -> CreaseRun {
    use scx_nurbs_surface::net_check::GapTrend as T;
    CreaseRun {
        direction: if c.direction == ParamAxis::U { NetDirection::U } else { NetDirection::V },
        lines: c.lines,
        run: c.run,
        gaps: c.gaps.into_iter().map(|g| RunGap { index: g.index, position: g.position, gap: g.gap }).collect(),
        law: GapLaw {
            trend: match c.law.trend {
                T::Steady => GapTrend::Steady,
                T::Rising => GapTrend::Rising,
                T::Falling => GapTrend::Falling,
                T::Turning => GapTrend::Turning,
            },
            start: c.law.start,
            end: c.law.end,
            hard: c.law.hard,
        },
        outliers: c
            .outliers
            .into_iter()
            .map(|o| GapOutlier {
                index: o.index,
                point: [o.point.0, o.point.1],
                gap: o.gap,
                law_gap: o.law_gap,
                off: o.off,
                along: o.along,
                across: o.across,
                along_run: o.along_run,
            })
            .collect(),
        turns: c.turns,
        parameter: c.parameter,
        multiplicity: c.multiplicity,
        midpoint: c.midpoint,
    }
}

/// scx's knot findings in the interface's words.
fn knot_check(k: scx_local::KnotCheck) -> KnotCheck {
    let removed = |r: Vec<scx_local::RemovedKnot>| r.into_iter().map(|r| RemovedKnot { value: r.value, times: r.times }).collect();
    match k {
        scx_local::KnotCheck::Removable { removed: [u, v], count, bound } => KnotCheck::Removable { removed: [removed(u), removed(v)], count, bound },
        scx_local::KnotCheck::NoneRemovable => KnotCheck::NoneRemovable,
        scx_local::KnotCheck::Skipped(why) => KnotCheck::Skipped(match why {
            scx_local::KnotSkip::Rational => KnotSkip::Rational,
            scx_local::KnotSkip::Unclamped => KnotSkip::Unclamped,
            scx_local::KnotSkip::Tolerance => KnotSkip::Tolerance,
            _ => KnotSkip::Failed,
        }),
    }
}

/// How one face's control net is edited ([`edit_nets`]). Every edit keeps the body's
/// topology (its faces, edges, vertices and loops, in their order) and changes the surfaces of the
/// faces it names; only how a face's new surface is made differs from one edit to the next.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum NetEdit {
    /// The face's surface refitted to `degree` along u and v, with `spans` spans of one length
    /// each way over the face's own parameter box. The refit is kept only within
    /// [`EditLimits::tolerance`] of the surface, by the kernel's certified bound.
    Rebuild {
        /// The degrees along u and v, each 1 to the record's most.
        degree: [usize; 2],
        /// The spans along u and v, each at least 1.
        spans: [usize; 2],
    },
}

/// One face's edit: its index in the body's record and the edit.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FaceEdit {
    pub face: usize,
    pub edit: NetEdit,
}

/// What an edit keeps across the edges it touches beyond position ([`EditLimits::continuity`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Continuity {
    /// An edge that is tangent (G1) or curvature continuous (G2) before stays at least as
    /// smooth, as the kernel's continuity check reads it at its default tolerances; an edit
    /// that would lose that order is refused ([`NetEditRefused::ContinuityLost`]).
    #[default]
    Keep,
    /// Position only. Every edge stays shut: a held edge is exactly where it was; a free, seam
    /// or inner edge is one curve of its uses; a followed edge moves by at most its face's
    /// certified bound (the bound holds at every parameter of the face's box, its boundary
    /// included) and stays on the unpicked neighbour's surface within the body's tolerance.
    /// Tangency and curvature are not kept: an edge that loses them is not refused. They are
    /// still measured: each edge between two faces, and each closed face's seam, reports how far
    /// it moved and the largest angle between its faces' normals after the edit
    /// ([`EdgeEdited::angle_after_deg`]), as under [`Continuity::Keep`].
    G0,
}

/// The limits of an edit ([`edit_nets`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EditLimits {
    /// The farthest (in the body's units) an edited face may move from its surface at any
    /// parameter, by the kernel's certified bound: positive and finite.
    pub tolerance: f64,
    pub continuity: Continuity,
}

/// A net's degrees and control-point counts along u and v.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct NetShape {
    pub degree: [usize; 2],
    pub count: [usize; 2],
}

/// One edited face: its net before and after, and the kernel's certified bound of how far its
/// surface moved at any parameter.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FaceEdited {
    pub face: usize,
    pub before: NetShape,
    pub after: NetShape,
    pub bound: f64,
}

/// How an edge of an edited face went into the result ([`EdgeEdited::kind`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EdgeEdit {
    /// An open edge of a sheet, used by the edited face alone: it is the face's new boundary.
    Free,
    /// A closed face's own seam, used twice by it: its two boundary rows made one again.
    Seam,
    /// An edge between two edited faces: one curve, both faces' boundary rows set to it.
    Inner,
    /// An edge between an edited face and one that is not edited, which takes the edited face's
    /// new boundary on its own surface (within the body's tolerance): only its trim is made
    /// again.
    Followed,
    /// An edge between an edited face and one that is not edited, which the edited face's new
    /// net holds exactly where it was: the edge does not move.
    Held,
}

impl EdgeEdit {
    /// The kind's stable code, for a reply a client reads.
    pub const fn code(self) -> &'static str {
        match self {
            EdgeEdit::Free => "free",
            EdgeEdit::Seam => "seam",
            EdgeEdit::Inner => "inner",
            EdgeEdit::Followed => "followed",
            EdgeEdit::Held => "held",
        }
    }
}

/// One edge of an edited face: its index in the body's record and how it went into the result.
///
/// `moved_at_most` bounds how far the faces' boundary along it moved: the certified bound of the
/// edited faces it bounds, 0 where it was held. The edge's stored curve lay within its own
/// tolerance of that boundary before the edit, and is that boundary after (within the tolerance
/// the edge then carries), so the stored curve itself moved at most `moved_at_most` plus the
/// edge's tolerance before the edit.
///
/// `angle_after_deg` is the largest angle between the normals of its two uses after the edit, in
/// degrees, at the stations measured, under either [`Continuity`]: the two faces of an edge
/// between two faces, or the two sides of a closed face's own seam (one face, two uses). `None`
/// for a free edge (one use) and for an edge no station measured.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct EdgeEdited {
    pub edge: usize,
    pub kind: EdgeEdit,
    pub moved_at_most: f64,
    pub angle_after_deg: Option<f64>,
}

/// What an edit did: each edited face in the order the edit asked for them, and each edge of one
/// in record order. Kept with a saved model, so a reopened design keeps each rebuild's certified
/// bounds without proving them again.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NetEdited {
    pub faces: Vec<FaceEdited>,
    pub edges: Vec<EdgeEdited>,
}

/// The continuity an edge would reach, as [`NetEditRefused::ContinuityLost`] names it.
fn reached(after: Option<u8>) -> String {
    after.map_or_else(|| "not even G0 (apart)".to_owned(), |order| format!("G{order}"))
}

/// Why a kernel does not make a control-net edit ([`edit_nets`]). Nothing is changed
/// when an edit is refused.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
#[non_exhaustive]
pub enum NetEditRefused {
    /// The face's net is not one an edit takes: no such face, a face not on a B-spline surface of
    /// its own, a trimmed face, periodic or unclamped knots, a body with no exact faces.
    #[error("face {}: {why}", solidcraft_values::numbering::shown(*.face))]
    Net { face: usize, why: NetRefused },
    /// The face is on a rational B-spline surface: the kernel's certified bound takes polynomial
    /// surfaces only, so how far a refit moved could not be said.
    #[error("face {} is on a rational surface, whose refit has no certified bound yet", solidcraft_values::numbering::shown(*.face))]
    Rational { face: usize },
    /// The kernel could not certify the face's refit within the tolerance: `bound` is its
    /// certified bound of how far the face moved, an upper bound (the largest distance between
    /// matching Bézier control points, with rounding allowed), which can exceed the tolerance
    /// though every point of the refit lies within it. It is neither the distance the face moved
    /// nor the best a fit at these degrees and spans could do.
    #[error("face {}'s refit could not be certified within the tolerance: its certified bound is {bound:.3e}", solidcraft_values::numbering::shown(*.face))]
    PastTolerance { face: usize, bound: f64 },
    /// An edge between two edited faces has another degree or span count along it on each, or
    /// each face holds another of its edges exactly on knots spaced differently along it, so
    /// their boundary rows cannot be one curve.
    #[error("edge {} between faces {} and {} has another degree, span count or knot spacing along it on each face", solidcraft_values::numbering::shown(*.edge), solidcraft_values::numbering::shown(.faces[0]), solidcraft_values::numbering::shown(.faces[1]))]
    SpansDiffer { edge: usize, faces: [usize; 2] },
    /// An edge between an edited face and face `neighbour`, which is not edited: the refitted
    /// boundary leaves the neighbour's surface, and the new net cannot hold the old edge exactly.
    /// Edit the neighbour too (if it is a B-spline face), or pick spans that hold the edge.
    #[error("edge {} leaves face {}, which is not edited, and the new net cannot hold it where it is", solidcraft_values::numbering::shown(*.edge), solidcraft_values::numbering::shown(*.neighbour))]
    HeldEdge { edge: usize, neighbour: usize },
    /// An edge between two edited faces (or a closed face's seam, the face twice) one of whose ends
    /// two held edges put at different points (one face's two held edges: the face twice): the
    /// edge's row cannot be one curve of both faces with each held edge exactly where it was.
    /// Pick spans that move those held edges, or edit one face.
    #[error("edge {} between faces {} and {} ends where two held edges put its end at different points", solidcraft_values::numbering::shown(*.edge), solidcraft_values::numbering::shown(.faces[0]), solidcraft_values::numbering::shown(.faces[1]))]
    CornerHeld { edge: usize, faces: [usize; 2] },
    /// A side of the face holds more than one edge, and the new net cannot hold that side where it
    /// was, so a vertex in the middle of the side would move off the faces beside it.
    #[error("a side of face {} holds several edges (edge {} among them), and the new net cannot hold that side where it is", solidcraft_values::numbering::shown(*.face), solidcraft_values::numbering::shown(*.edge))]
    SideSplit { face: usize, edge: usize },
    /// An edge that was tangent or curvature continuous would come out less smooth
    /// ([`Continuity::Keep`]); orders are 0 (position), 1 (tangent) and 2 (curvature), angles the
    /// largest between the faces' normals at the stations measured, in degrees. `after` is `None`
    /// where not even G0 was met at a station: the faces would come apart there.
    #[error("edge {} would go from G{before} to {} (normals {angle_before_deg:.3}° apart before, {angle_after_deg:.3}° after)", solidcraft_values::numbering::shown(*.edge), reached(*.after))]
    ContinuityLost { edge: usize, before: u8, after: Option<u8>, angle_before_deg: f64, angle_after_deg: f64 },
    /// An offset field ([`field_face`]) moves a side of face `face`, whose control net is no
    /// longer the one the field was made on (its point counts differ), so the points of that side
    /// that move cannot be named. Make the edit again on the face as it is now.
    #[error("face {}'s control net changed since its edit was made, and the edit moves one of its sides", solidcraft_values::numbering::shown(*.face))]
    NetChanged { face: usize },
    /// The fit would sample more points, or its certified bound cut the surfaces into more patch
    /// points, than the kernel takes, for one face or for the whole edit.
    #[error("the fit or its certificate would take {samples} points, more than the {max} it takes")]
    TooManySamples { samples: usize, max: usize },
    /// An argument the kernel refuses: a degree, span count or tolerance out of range, no face, a
    /// face named twice.
    #[error("{0}")]
    Argument(&'static str),
    /// The kernel has no control-net edits.
    #[error("this kernel does not edit control nets")]
    Unsupported,
    /// The kernel failed: why.
    #[error("the edit failed: {0}")]
    Failed(String),
    /// The work stopped before it gave an answer (cancelled, or out of fuel): not a refusal of the
    /// faces, so a caller passes it on as the kernel's stopped work rather than as an answer.
    #[error("the edit was stopped: {0}")]
    Stopped(String),
}

impl NetEditRefused {
    /// The refusal's stable code, for a reply a client reads (`past_tolerance`, `held_edge`, ...);
    /// a face's net refusal by its own code ([`NetRefused::code`]).
    pub const fn code(&self) -> &'static str {
        match self {
            NetEditRefused::Net { why, .. } => why.code(),
            NetEditRefused::Rational { .. } => "rational",
            NetEditRefused::PastTolerance { .. } => "past_tolerance",
            NetEditRefused::SpansDiffer { .. } => "spans_differ",
            NetEditRefused::HeldEdge { .. } => "held_edge",
            NetEditRefused::CornerHeld { .. } => "corner_held",
            NetEditRefused::SideSplit { .. } => "side_split",
            NetEditRefused::ContinuityLost { .. } => "continuity_lost",
            NetEditRefused::NetChanged { .. } => "net_changed",
            NetEditRefused::TooManySamples { .. } => "too_many_samples",
            NetEditRefused::Argument(_) => "argument",
            NetEditRefused::Unsupported => "unsupported",
            NetEditRefused::Failed(_) => "failed",
            NetEditRefused::Stopped(_) => "stopped",
        }
    }
}

/// `body` with the control nets of the faces `edits` names edited (each by its index in the
/// body's face order), within `limits`: the same topology in the same order, every edited face
/// within `limits.tolerance` of its old surface by a certified bound, the faces not edited on their
/// own surfaces.
///
/// # Errors
/// Unported: scx moves and rebuilds one face's net (`scx_local::move_face_net`,
/// `scx_local::rebuild_face`) but the adapter does not yet make main's edit (spans refitted within
/// a certified bound, each edge taken, held or shared, continuity kept), so every edit is refused
/// as [`NetEditRefused::Failed`] naming the gap.
pub fn edit_nets(body: &crate::Body, edits: &[FaceEdit], limits: &EditLimits) -> Result<(crate::Body, NetEdited), NetEditRefused> {
    let _ = (body, edits, limits);
    Err(NetEditRefused::Failed(
        crate::scx::gaps::unported(crate::scx::gaps::Gap::Offsets, "control net edit: a face's net refitted within a certified bound").to_string(),
    ))
}

#[cfg(test)]
mod edit_tests {
    use super::*;

    /// Test change (port, behaviour decision 98, APP-1): a refusal names the face by its number
    /// counted from 1, so face index 4 reads "face 5" (main checked "face 4").
    #[test]
    fn edit_refusals_and_edge_kinds_have_their_own_codes() {
        let all = [
            NetEditRefused::Rational { face: 0 },
            NetEditRefused::PastTolerance { face: 0, bound: 0.5 },
            NetEditRefused::SpansDiffer { edge: 1, faces: [0, 2] },
            NetEditRefused::NetChanged { face: 4 },
            NetEditRefused::HeldEdge { edge: 1, neighbour: 3 },
            NetEditRefused::CornerHeld { edge: 1, faces: [0, 2] },
            NetEditRefused::SideSplit { face: 0, edge: 1 },
            NetEditRefused::ContinuityLost { edge: 1, before: 2, after: Some(0), angle_before_deg: 0.0, angle_after_deg: 3.0 },
            NetEditRefused::TooManySamples { samples: 10, max: 5 },
            NetEditRefused::Argument("no face"),
            NetEditRefused::Unsupported,
            NetEditRefused::Failed("why".into()),
            NetEditRefused::Stopped("cancelled".into()),
        ];
        let mut codes: Vec<&str> = all.iter().map(NetEditRefused::code).collect();
        codes.sort_unstable();
        codes.dedup();
        assert_eq!(codes.len(), all.len());
        // a face's net refusal keeps its own code, so a client reads one word for one cause
        assert_eq!(NetEditRefused::Net { face: 2, why: NetRefused::Trimmed }.code(), "trimmed");
        assert!(NetEditRefused::PastTolerance { face: 4, bound: 0.25 }.to_string().starts_with("face 5's refit"));
        let kinds = [EdgeEdit::Free, EdgeEdit::Seam, EdgeEdit::Inner, EdgeEdit::Followed, EdgeEdit::Held];
        let mut kind_codes: Vec<&str> = kinds.iter().map(|k| k.code()).collect();
        kind_codes.sort_unstable();
        kind_codes.dedup();
        assert_eq!(kind_codes.len(), kinds.len());
        assert_eq!(Continuity::default(), Continuity::Keep, "an edit keeps what smoothness it found unless told otherwise");
    }

    /// solidcraft#32946's review: an edge that would not even meet (G0) says so; it is not read
    /// as G0. The code is the same either way.
    #[test]
    fn continuity_lost_names_an_edge_that_would_come_apart() {
        let lost = |after| NetEditRefused::ContinuityLost { edge: 3, before: 1, after, angle_before_deg: 0.0, angle_after_deg: 2.0 };
        let apart = lost(None).to_string();
        assert!(apart.contains("from G1 to not even G0"), "{apart}");
        let g0 = lost(Some(0)).to_string();
        assert!(g0.contains("from G1 to G0 ("), "{g0}");
        assert_eq!(lost(None).code(), lost(Some(0)).code());
    }
}

/// An offset field over a face's normalised `[0, 1] x [0, 1]` parameter box (Edit Face,
/// [`field_face`]): a B-spline displacement kept apart from the surface it was made on, so it can
/// be added to that face again after the face changed upstream. `vectors` holds
/// `count[0] * count[1]` displacements, row by row (the u index first); `knots` are the u and v
/// knots on `[0, 1]`. A side whose rows are zero (one row for G0, two for G1, three for G2) keeps
/// its edge, and the continuity across it to that order. Main's kernel-api `FaceField`.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FaceField {
    pub degree: [usize; 2],
    pub count: [usize; 2],
    pub knots: [Vec<f64>; 2],
    pub vectors: Vec<[f64; 3]>,
}

impl FaceField {
    /// Whether the field moves nothing.
    #[must_use]
    pub fn is_zero(&self) -> bool {
        self.vectors.iter().all(|v| v.iter().all(|c| *c == 0.0))
    }

    /// The displacement of net point `(i, j)`, `None` past the net.
    #[must_use]
    pub fn vector(&self, i: usize, j: usize) -> Option<[f64; 3]> {
        if i >= self.count[0] || j >= self.count[1] {
            return None;
        }
        self.vectors.get(i.checked_mul(self.count[1])?.checked_add(j)?).copied()
    }
}

/// What an Edit Face keeps still along one side of a face's box ([`face_field`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FieldLock {
    /// The side moves with the edit.
    #[default]
    Free,
    /// The side's edge stays where it is (its row of points does not move).
    G0,
    /// The side's edge and the tangent across it stay (two rows do not move).
    G1,
    /// The side's edge, tangent and curvature across it stay (three rows do not move).
    G2,
}

/// The locks on a face's four sides: `u_min` the side at the first u knot (net row 0), `u_max`
/// the last row, `v_min` the first column, `v_max` the last column.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct FieldLocks {
    pub u_min: FieldLock,
    pub u_max: FieldLock,
    pub v_min: FieldLock,
    pub v_max: FieldLock,
}

/// One control point moved by an Edit Face: its `(u, v)` index in the face's net and the
/// displacement, in the body's units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointMove {
    pub at: [usize; 2],
    pub by: [f64; 3],
}

/// scx's offset field from the interface's ([`FaceField`]).
fn scx_field(field: &FaceField) -> Result<OffsetField, NetEditRefused> {
    OffsetField::new(field.degree, field.knots.clone(), field.count, &field.vectors).map_err(|e| field_refused(LocalError::from(e), 0))
}

/// scx's refusal of a field edit of face `face` as the interface's: a field made on another net
/// as [`NetEditRefused::NetChanged`], the face's own net refusals by their kind, a move held by a
/// lock, past the net, not finite or not a net, and a moved edge leaving a plane, in scx's words.
fn field_refused(e: LocalError, face: usize) -> NetEditRefused {
    use scx_local::LocalCause;
    match e {
        LocalError::Refused(LocalRefusal::Net(NetRefusal::Field(FieldError::OtherNet)))
        | LocalError::Unsupported(LocalCause::Net(NetUnsupported::NetChanged(_))) => NetEditRefused::NetChanged { face },
        LocalError::Refused(LocalRefusal::Net(NetRefusal::TooLarge { count, max })) => {
            NetEditRefused::Net { face, why: NetRefused::TooLarge { count, max } }
        }
        LocalError::Unsupported(LocalCause::Net(u @ (NetUnsupported::Holes(_) | NetUnsupported::Trimmed { .. }))) => {
            NetEditRefused::Net { face, why: unsupported(u) }
        }
        LocalError::Stopped => NetEditRefused::Stopped("the edit was cancelled".into()),
        e => NetEditRefused::Failed(e.to_string()),
    }
}

/// The interface's lock as scx's.
fn scx_lock(l: FieldLock) -> Lock {
    match l {
        FieldLock::Free => Lock::Free,
        FieldLock::G0 => Lock::G0,
        FieldLock::G1 => Lock::G1,
        FieldLock::G2 => Lock::G2,
    }
}

/// Face `face` of `body` as scx holds it, or the interface's refusal.
fn field_target(body: &crate::Body, face: usize) -> Result<(&crate::scx::ScxBody, scx_brep::FaceId), NetEditRefused> {
    if body.is_mesh() {
        return Err(NetEditRefused::Net { face, why: NetRefused::NoRecord });
    }
    let held = body.scx_held().map_err(|_| NetEditRefused::Net { face, why: NetRefused::NoRecord })?;
    let faces = held.ids().faces.len();
    let id = *held.ids().faces.get(face).ok_or(NetEditRefused::Net { face, why: NetRefused::NoFace { face, faces } })?;
    Ok((held, id))
}

/// `body` with face `face` displaced in place by the offset field `field` (Edit Face): the same
/// faces, edges and vertices, a face across a side the field moves following it
/// (`scx_local::field_face`, scx PF6090).
///
/// # Errors
/// [`NetEditRefused`]: a face the edit does not take (as [`edit_net`]), a field made on another
/// net ([`NetEditRefused::NetChanged`]), a moved side the faces across it cannot follow.
pub fn field_face(body: &crate::Body, face: usize, field: &FaceField) -> Result<crate::Body, NetEditRefused> {
    let kept = scx_field(field)?;
    let (held, id) = field_target(body, face)?;
    let done = crate::scx::with_cx(|cx| scx_local::field_face(held.brep(), id, &kept, cx)).map_err(|e| field_refused(e, face))?;
    let made = crate::scx::made(done.body, &done.changes, &[held]).map_err(|e| NetEditRefused::Failed(e.to_string()))?;
    Ok(crate::Body::held(made).with_kernel_history(&[body]).with_color(body.color()))
}

/// The offset field of face `face` of `body` with the control points `moves` names moved (Edit
/// Face), over the face's normalised parameter box at its net's degrees and knots, a point a
/// lock holds refused (`scx_local::field_of_moves`, scx PF6090).
///
/// # Errors
/// [`NetEditRefused`]: a face the edit does not take, a move outside the net, not finite, or held
/// by a lock.
pub fn face_field(body: &crate::Body, face: usize, moves: &[PointMove], locks: FieldLocks) -> Result<FaceField, NetEditRefused> {
    let (held, id) = field_target(body, face)?;
    let locks = Locks { u_min: scx_lock(locks.u_min), u_max: scx_lock(locks.u_max), v_min: scx_lock(locks.v_min), v_max: scx_lock(locks.v_max) };
    let asked: Vec<((usize, usize), [f64; 3])> = moves.iter().map(|m| ((m.at[0], m.at[1]), m.by)).collect();
    let field = crate::scx::with_cx(|cx| scx_local::field_of_moves(held.brep(), id, &asked, locks, cx)).map_err(|e| field_refused(e, face))?;
    let net = field.vectors();
    Ok(FaceField {
        degree: field.degrees(),
        count: [net.nrows(), net.ncols()],
        knots: [field.knots(ParamAxis::U).to_vec(), field.knots(ParamAxis::V).to_vec()],
        vectors: net.points().to_vec(),
    })
}
