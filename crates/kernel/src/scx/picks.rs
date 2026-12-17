//! Points that pick a body's faces and edges, resolved as SolidCraft resolves them (the nearest
//! edge, [`crate::Body::nearest_edge`]), then named by scx's ids. Every operation that takes
//! picks uses these.

use scx_brep::EdgeId;
use solidcraft_kernel_api::{BackendError, Vec3};

use crate::scx::ScxBody;

/// How far a pick may lie from its edge (mm): any distance; the nearest edge is taken.
const EDGE_REACH: f64 = 1e6;

/// The edge index nearest each point.
pub(crate) fn edge_indices(b: &ScxBody, points: &[Vec3]) -> Result<Vec<usize>, BackendError> {
    let body = b.as_body();
    points
        .iter()
        .map(|&p| {
            let found = body.nearest_edge(p, EDGE_REACH).map_err(|e| BackendError::Failed(format!("scx picks: {e}")))?;
            found.map(|(e, _)| e).ok_or_else(|| {
                BackendError::Invalid(format!("no edge near ({}, {}, {})", p.x, p.y, p.z))
                    .at(crate::failure::location::Site::at([p.x, p.y, p.z]).into())
            })
        })
        .collect()
}

/// The scx edge nearest each point.
pub(crate) fn edges(b: &ScxBody, points: &[Vec3]) -> Result<Vec<EdgeId>, BackendError> {
    edge_indices(b, points)?
        .into_iter()
        .map(|i| b.ids().edges.get(i).copied().ok_or_else(|| BackendError::Failed(format!("scx picks: edge {i} is not the body's"))))
        .collect()
}
