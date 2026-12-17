//! Where scx's check found what fails a body: the face, edge, vertex point and parameter its
//! first failing finding names, from the finding's own fields: the place the check's refusal
//! carries (decision 86, [`crate::failure::location`], `crate::validation`).

use scx_brep::{EdgeId, EdgeShape, FaceId, VertexId};
use scx_check::Finding;
use solidcraft_values::Vec3;

use crate::failure::location::Site;
use crate::scx::ScxBody;

/// The face, edge, vertex and parameter (on the edge) finding `f` names, and a point it names.
fn named(f: &Finding) -> (Option<FaceId>, Option<EdgeId>, Option<VertexId>, Option<f64>, Option<scx_num::vector3d::Point3>) {
    match f {
        Finding::FacesCross { a, witness, .. } | Finding::ShellsTouch { a, witness, .. } => (Some(*a), None, None, None, Some(*witness)),
        Finding::LoopsCross { face, a, witness, .. } => (Some(*face), Some(*a), None, None, Some(*witness)),
        Finding::EdgesOverlap { face, a, ends, .. } => (Some(*face), Some(*a), None, None, Some(ends[0])),
        Finding::TrimShape { face, edge, at, .. } => (Some(*face), Some(*edge), None, Some(*at), None),
        Finding::CurveShape { edge, at, .. } => (None, Some(*edge), None, Some(*at), None),
        Finding::VertexOffEdge { vertex, edge, at, .. } => (None, Some(*edge), Some(*vertex), Some(*at), None),
        Finding::EdgeOffFace { edge, face, .. } | Finding::Slit { face, edge, .. } => (Some(*face), Some(*edge), None, None, None),
        Finding::PcurveOffEdge { edge, .. }
        | Finding::DegenerateEdge { edge, .. }
        | Finding::WideEdge { edge, .. }
        | Finding::LooseEdge { edge, .. }
        | Finding::EdgeAlongChain { edge, .. }
        | Finding::RadialOrder { edge, .. } => (None, Some(*edge), None, None, None),
        Finding::EdgesWithinCoincidence { a, .. } => (None, Some(*a), None, None, None),
        Finding::VertexNotManifold { vertex, .. } | Finding::WideVertex { vertex, .. } | Finding::VerticesWithinCoincidence { a: vertex, .. } => {
            (None, None, Some(*vertex), None, None)
        }
        Finding::OddEuler { face, .. }
        | Finding::LoopNotNested { face, .. }
        | Finding::FaceFolds { face, .. }
        | Finding::SurfaceFlaw { face, .. } => (Some(*face), None, None, None, None),
        _ => (None, None, None, None, None),
    }
}

/// The site of finding `f` of `b`, without the body (the check's caller holds it): its face and
/// edge by their index in `b`, and its point (a point it names, else the edge's point at the
/// parameter it names, else its vertex's).
pub(crate) fn site(b: &ScxBody, f: &Finding) -> Site {
    let (face, edge, vertex, parameter, point) = named(f);
    let ids = b.ids();
    let on_edge = edge.zip(parameter).and_then(|(e, t)| match b.body.edge(e)?.shape() {
        EdgeShape::Curve { curve, interval } if (interval.min()..=interval.max()).contains(&t) => Some(curve.point(t)),
        _ => None,
    });
    let at_vertex = vertex.and_then(|v| b.body.vertex(v)).map(|v| v.point());
    let point = point.or(on_edge).or(at_vertex).map(|p| Vec3::new(p.x, p.y, p.z)).filter(|p| p.is_finite());
    Site { point, edge: edge.and_then(|e| ids.edge_index(e)), face: face.and_then(|x| ids.face_index(x)), parameter, body: None }
}
