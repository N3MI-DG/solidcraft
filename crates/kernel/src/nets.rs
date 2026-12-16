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
    /// The body has no face of that index.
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
