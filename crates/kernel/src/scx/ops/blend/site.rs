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

/// A place scx's refusal names: the shape of `scx_brep::Locus` (scx PF5415), a point in model
/// space or an entity of the body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Locus {
    Point(Point3),
    Vertex(VertexId),
    Edge(EdgeId),
    Face(FaceId),
}

/// The places refusal `e` names, its own before its cause's. Interim, until scx's PF5415 reaches
/// this gate: read from the variants' own fields ([`named`]), never from the text. With PF5415
/// this is `e.loci()` mapped to [`Locus`], and [`named`] and [`traced`] go.
pub(super) fn loci(e: &InsertError) -> Vec<Locus> {
    let (point, edge, face, vertex) = named(e);
    [point.map(Locus::Point), vertex.map(Locus::Vertex), edge.map(Locus::Edge), face.map(Locus::Face)].into_iter().flatten().collect()
}

/// The site of scx's refusal `e` of a blend on `body`: the one place scx's places become a site
/// ([`loci`], [`site_of`]).
pub(super) fn of(e: &InsertError, body: &Body) -> Site {
    site_of(&loci(e), body)
}

/// The site `loci` make on `body`, the body the blend was asked on: the first point, else the
/// point of the first vertex `body` holds; the first edge and the first face `body` holds (a
/// refusal's cause can name an intermediate body's entity, which is left out).
pub(super) fn site_of(loci: &[Locus], body: &Body) -> Site {
    let brep = body.scx().ok();
    let vertex_point = || loci.iter().find_map(|l| match l {
        Locus::Vertex(v) => brep.and_then(|b| b.vertex(*v)).map(|v| v.point()),
        _ => None,
    });
    let point = loci.iter().find_map(|l| match l {
        Locus::Point(p) => Some(*p),
        _ => None,
    });
    let point = point.or_else(vertex_point).map(|p| solidcraft_values::Vec3::new(p.x, p.y, p.z)).filter(|p| p.is_finite());
    let edge = loci.iter().find_map(|l| match l {
        Locus::Edge(e) => body.edge_index(*e),
        _ => None,
    });
    let face = loci.iter().find_map(|l| match l {
        Locus::Face(f) => body.face_index(*f),
        _ => None,
    });
    Site { point, edge, face, parameter: None, body: (edge.is_some() || face.is_some()).then(|| body.clone()) }
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;
    use solidcraft_values::Vec3;

    /// The one mapping from scx's places to a site: a point named comes first, else the point of
    /// the first vertex the body holds; an edge and a face are kept where the body holds them,
    /// by their index in its order.
    #[test]
    fn places_become_one_site_on_the_blended_body() {
        let body = crate::box_solid(Vec3::ZERO, Vec3::new(10.0, 20.0, 30.0)).unwrap();
        let ids = body.ids().unwrap().clone();
        let (e, f, v) = (ids.edges[3], ids.faces[2], ids.vertices[5]);
        let at = Point3::new(1.0, 2.0, 3.0);
        let site = site_of(&[Locus::Vertex(v), Locus::Edge(e), Locus::Point(at), Locus::Face(f)], &body);
        assert_eq!((site.point, site.edge, site.face), (Some(Vec3::new(1.0, 2.0, 3.0)), Some(3), Some(2)));
        assert!(site.body.is_some());
        let corner = body.scx().unwrap().vertex(v).unwrap().point();
        let site = site_of(&[Locus::Vertex(v)], &body);
        assert_eq!((site.point, site.edge, site.face, site.body.is_some()), (Some(Vec3::new(corner.x, corner.y, corner.z)), None, None, false));
        assert!(site_of(&[], &body).is_empty());
    }
}
