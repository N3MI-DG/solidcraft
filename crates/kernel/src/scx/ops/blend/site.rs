//! Where scx's refusal of a blend is: the point, edge and face it names, as the place the
//! application shows (decision 86, [`crate::failure::location`]). scx PF5415 gives every refusal
//! these as data; until then they are read here from the variants that hold them.

use scx_blend::{InsertError, PlanError, TraceError};
use scx_brep::{EdgeId, FaceId, VertexId};
use scx_num::vector3d::Point3;

use crate::body::Body;
use crate::failure::location::Site;

/// What a refusal names: a point, an edge, a face and a vertex (whose point stands in for a point
/// it does not name).
type Named = (Option<Point3>, Option<EdgeId>, Option<FaceId>, Option<VertexId>);

/// The place of a trace's refusal.
fn traced(cause: &TraceError) -> Named {
    match cause {
        TraceError::RoundFades { edge, at, .. } | TraceError::RollsPastEnd { edge, at, .. } => (Some(*at), Some(*edge), None, None),
        TraceError::NoFoot { edge, face, .. }
        | TraceError::StartsOutside { edge, face, .. }
        | TraceError::TooTight { edge, face, .. }
        | TraceError::OffsetCollapses { edge, face, .. }
        | TraceError::StandsStill { edge, face, .. }
        | TraceError::AtSeam { edge, face, .. }
        | TraceError::NoCrossing { edge, face, .. }
        | TraceError::RollOn { edge, face, .. }
        | TraceError::CreaseOnClosed { edge, face, .. } => (None, Some(*edge), Some(*face), None),
        TraceError::JoinUncrossed { edge, vertex, .. } => (None, Some(*edge), None, Some(*vertex)),
        TraceError::NotSmooth { vertex, .. } => (None, None, None, Some(*vertex)),
        TraceError::RegionUnproved { face, .. } | TraceError::Procedural { face, .. } => (None, None, Some(*face), None),
        TraceError::NoEdge { edge, .. }
        | TraceError::Repeated { edge, .. }
        | TraceError::Gap { edge, .. }
        | TraceError::Collapsed { edge, .. }
        | TraceError::NotTwoFaces { edge, .. }
        | TraceError::Smooth { edge, .. }
        | TraceError::Osculating { edge, .. }
        | TraceError::KnifeEdge { edge, .. }
        | TraceError::BallFolds { edge, .. }
        | TraceError::RailBelowResolution { edge, .. }
        | TraceError::RailPastAxis { edge, .. }
        | TraceError::Stalled { edge, .. }
        | TraceError::TangentEnd { edge, .. }
        | TraceError::Folds { edge, .. }
        | TraceError::LeavesWedge { edge, .. }
        | TraceError::WedgeUnbounded { edge, .. }
        | TraceError::Station { edge, .. }
        | TraceError::Rail { edge, .. }
        | TraceError::Size { edge, .. }
        | TraceError::Grazing { edge, .. }
        | TraceError::Undecided { edge, .. }
        | TraceError::ContinuesTangentially { edge, .. } => (None, Some(*edge), None, None),
        _ => (None, None, None, None),
    }
}

/// The place a refusal names.
fn named(e: &InsertError) -> Named {
    let vertex = |v: &VertexId| (None, None, None, Some(*v));
    let edge = |x: &EdgeId| (None, Some(*x), None, None);
    let face = |f: &FaceId| (None, None, Some(*f), None);
    match e {
        InsertError::Plan(PlanError::Trace { cause, .. }) => traced(cause),
        InsertError::Plan(PlanError::Read { edge, cause, .. }) => {
            let (p, x, f, v) = traced(cause);
            (p, x.or(Some(*edge)), f, v)
        }
        InsertError::Plan(PlanError::IntoThePart { edge, vertex, .. }) => (None, Some(*edge), None, Some(*vertex)),
        InsertError::Plan(PlanError::Twice { edge: x, .. } | PlanError::NoBend { edge: x, .. }) => edge(x),
        InsertError::Plan(PlanError::NoVertex { vertex: v, .. }) => vertex(v),
        InsertError::BreaksThrough(b) => (Some(b.at()), None, None, None),
        InsertError::TooLarge { edge, site, .. } => (site.and_then(|s| s.at), Some(*edge), site.map(|s| s.face), None),
        InsertError::BandsCross { edges, face, at, .. } => (Some(*at), Some(edges[0]), Some(*face), None),
        InsertError::LeavesFace { face, across, at, .. } => (Some(*at), Some(*across), Some(*face), None),
        InsertError::CornerSolve { vertex, at, .. } => (*at, None, None, Some(*vertex)),
        InsertError::Touching { vertex, at, .. } | InsertError::NoHeight { vertex, at, .. } => (Some(*at), None, None, Some(*vertex)),
        InsertError::EndFaces { vertex, cause, .. } => {
            let (p, x, f, v) = named(cause);
            (p, x, f, v.or(Some(*vertex)))
        }
        InsertError::RailsCross { vertex, edges, .. }
        | InsertError::MixedRounds { vertex, edges, .. }
        | InsertError::MixedOfFourEdges { vertex, edges, .. } => (None, Some(edges[0]), None, Some(*vertex)),
        InsertError::CliffTouch { vertex, cliff, .. } => (None, None, Some(*cliff), Some(*vertex)),
        InsertError::Trim { edge, vertex, .. } => (None, Some(*edge), None, Some(*vertex)),
        InsertError::Unbounded { edge, face, .. }
        | InsertError::PastFace { edge, face, .. }
        | InsertError::IntoMaterial { edge, face, .. }
        | InsertError::AtSeam { seam: edge, face, .. } => (None, Some(*edge), Some(*face), None),
        InsertError::NoRoom { edge: x, .. }
        | InsertError::ClosedTurn { edge: x, .. }
        | InsertError::RimCone { edge: x, .. }
        | InsertError::Swallowed { edge: x, .. }
        | InsertError::Joint { edge: x, .. }
        | InsertError::Side { edge: x, .. }
        | InsertError::TooSmall { edge: x, .. } => edge(x),
        InsertError::Corner { vertex: v, .. }
        | InsertError::FaceClosesToPoint { vertex: v, .. }
        | InsertError::TurnRefused { vertex: v, .. }
        | InsertError::Crowded { vertex: v, .. }
        | InsertError::ViaSetback { vertex: v, .. }
        | InsertError::WrapSeam { vertex: v, .. }
        | InsertError::Fill { vertex: v, .. }
        | InsertError::Mitre { vertex: v, .. }
        | InsertError::Rib { vertex: v, .. }
        | InsertError::NearStraight { vertex: v, .. }
        | InsertError::Flatten { vertex: v, .. }
        | InsertError::Fans { vertex: v, .. } => vertex(v),
        InsertError::Kept { face: f, .. }
        | InsertError::SplitBack { face: f, .. }
        | InsertError::SeamAcross { face: f, .. }
        | InsertError::BandSample { face: f, .. }
        | InsertError::BandCrossings { face: f, .. }
        | InsertError::Consumed { face: f, .. }
        | InsertError::Ring { face: f }
        | InsertError::Strip { face: f }
        | InsertError::OneCurve { face: f }
        | InsertError::Loop { face: f }
        | InsertError::LoopSense { face: f }
        | InsertError::FlatCorner { face: f, .. }
        | InsertError::FlatCornerNoEdge { face: f, .. } => face(f),
        _ => (None, None, None, None),
    }
}

/// The site of scx's refusal `e` of a blend on `body`: what of its place `body` holds (an edge or
/// face of an intermediate body scx made is left out; its point stays).
pub(super) fn of(e: &InsertError, body: &Body) -> Site {
    let (point, edge, face, vertex) = named(e);
    Site::of_scx(point, edge, face, vertex, body)
}
