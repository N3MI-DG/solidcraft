//! The mesh reconstruction and repair operations at the crate boundary: positions in, the
//! reconstructed solid (a kernel body) or the repaired mesh out.

pub use crate::mesh_reconstruction::{FACE_ORDER_VERSION, ReconstructionKind};
use crate::mesh_reconstruction::{MAX_TRIANGLES, ReconstructionError, reconstruct};
use scx_interchange::RepairRefusal;
pub use scx_interchange::repair::RepairReport;
use scx_num::vector3d::Point3;
use solidcraft_values::Vec3;

/// Why a mesh operation gave no result.
#[derive(Clone, Debug, thiserror::Error)]
pub enum Error {
    /// The mesh (or the tolerance) is refused, in words for the user.
    #[error("{0}")]
    Mesh(String),
    /// The caller stopped the work.
    #[error("cancelled")]
    Cancelled,
    /// The kernel failed while building the result.
    #[error("{0}")]
    Kernel(String),
}

/// A mesh operation's answer.
pub type Result<T> = std::result::Result<T, Error>;

/// A converted source mesh.
#[derive(Clone, Debug)]
pub struct MeshReconstruction {
    /// The reconstructed solid.
    pub body: solidcraft_kernel::Body,
    /// The representation certified by the kernel.
    pub kind: ReconstructionKind,
}

/// Convert a source triangle mesh within the length tolerance, retaining its facets when
/// analytic reconstruction is inapplicable. Source normals and display settings are unused.
///
/// # Errors
/// Malformed source meshes, invalid tolerances, cancellation and failures during construction.
pub fn reconstruct_mesh(positions: &[Vec3], triangles: &[[u32; 3]], tolerance: f64) -> Result<MeshReconstruction> {
    if triangles.len() > MAX_TRIANGLES {
        return Err(Error::Mesh(format!(
            "the mesh has {} triangles, more than the {MAX_TRIANGLES} conversion can take; reduce the mesh to {MAX_TRIANGLES} triangles or fewer before converting",
            triangles.len()
        )));
    }
    let max_vertices = MAX_TRIANGLES * 3;
    if positions.len() > max_vertices {
        return Err(Error::Mesh(format!("the mesh has {} vertices, more than the {max_vertices} conversion can take", positions.len())));
    }
    let made = solidcraft_kernel::guard("reconstruct mesh", || Ok(reconstruct(positions, triangles, tolerance)))
        .map_err(|e| Error::Kernel(e.to_string()))?;
    match made {
        Ok(made) => Ok(MeshReconstruction { body: made.body, kind: made.kind }),
        Err(ReconstructionError::Invalid(reason)) => Err(Error::Mesh(reason)),
        Err(ReconstructionError::Cancelled) => Err(Error::Cancelled),
        // A mesh that does not close is refused as the pin's mesh conversion worded it
        // ("mesh conversion: …", its `Error::Mesh`), so the user reads which step refused it.
        Err(error @ ReconstructionError::MeshTopology { .. }) => Err(Error::Mesh(format!("mesh conversion: {error}"))),
        Err(error @ ReconstructionError::Kernel(_)) => Err(Error::Kernel(error.to_string())),
    }
}

/// A source mesh repaired toward the closed boundary of a solid, with what was done to it.
#[derive(Clone, Debug)]
pub struct MeshRepair {
    /// The repaired mesh's corners (mm).
    pub positions: Vec<Vec3>,
    /// Its triangles over them.
    pub triangles: Vec<[u32; 3]>,
    /// What the repair did, and the edges it left open or crowded.
    pub report: RepairReport,
    /// The repair could not close the mesh, and the mesh as given is closed, consistently wound
    /// shells that share edges ([`crate::ops::shells::shells_sharing_edges`]). No shell
    /// separation was attempted.
    pub shells_sharing_edges: bool,
}

/// Repair a damaged source mesh (holes, flipped, doubled and stray facets, corners a hair apart,
/// edges of more than two facets, slivers, folds) keeping its shape (no triangle uses a corner
/// more than 10 µm from where its own was), under the stop of the kernel work it runs under
/// (Cancel in the app) and within its work budget: `scx_interchange::repair`. A mesh it cannot close comes back as far as
/// it got; its report counts what is still open.
///
/// # Errors
/// A malformed or too large mesh, and cancellation.
pub fn repair_mesh(positions: &[Vec3], triangles: &[[u32; 3]]) -> Result<MeshRepair> {
    let points: Vec<Point3> = positions.iter().map(|p| Point3::new(p.x, p.y, p.z)).collect();
    let token = solidcraft_kernel::stop_token();
    let own = scx_num::budget::Stop::new();
    let stop = token.as_ref().map_or(&own, solidcraft_kernel::runtime::CancelToken::scx_stop);
    // The operation's own work budget (the token's work limit, scx PF4625): a repair past it is
    // refused `Exhausted`, and the doc layer reads the spent token as cancelled.
    let mut budget = solidcraft_kernel::scx::budget();
    let repaired = scx_interchange::repair::repair(&points, triangles, &mut budget, stop).map_err(|error| match error {
        RepairRefusal::Cancelled => Error::Cancelled,
        other => Error::Mesh(other.to_string()),
    })?;
    let report = repaired.report;
    let shells_sharing_edges = if !report.closed() && (report.facets_unhooked > 0 || report.crowded_edges > 0) {
        let given: Vec<[f64; 3]> = positions.iter().map(|p| [p.x, p.y, p.z]).collect();
        let cancelled = || token.as_ref().is_some_and(solidcraft_kernel::runtime::CancelToken::is_cancelled);
        crate::ops::shells::shells_sharing_edges(&given, triangles, &cancelled).ok_or(Error::Cancelled)?
    } else {
        false
    };
    let (points, triangles) = repaired.mesh.into_parts();
    Ok(MeshRepair { positions: points.into_iter().map(|p| Vec3::new(p.x, p.y, p.z)).collect(), triangles, report, shells_sharing_edges })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn source_meshes_export_analytic_and_faceted_records() {
        let positions = [[0., 0., 0.], [2., 0., 0.], [2., 3., 0.], [0., 3., 0.], [0., 0., 4.], [2., 0., 4.], [2., 3., 4.], [0., 3., 4.]]
            .map(|[x, y, z]| Vec3::new(x, y, z));
        let triangles =
            [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]];
        let analytic = reconstruct_mesh(&positions, &triangles, 0.05).unwrap();
        assert_eq!(analytic.kind, ReconstructionKind::Analytic);
        assert_eq!(analytic.body.face_count(), 6);
        let body = analytic.body;
        assert!(body.validity().is_empty(), "{:?}", body.validity());
        assert!((solidcraft_kernel::measure_mass(&body).unwrap().volume - 24.).abs() < 1e-7);
        let points = [[1., 0., 0.], [0., 1., 0.], [-1., 0., 0.], [0., -1., 0.], [0., 0., 1.], [0., 0., -1.]].map(|[x, y, z]| Vec3::new(x, y, z));
        let triangles = [[4, 0, 1], [4, 1, 2], [4, 2, 3], [4, 3, 0], [5, 1, 0], [5, 2, 1], [5, 3, 2], [5, 0, 3]];
        let faceted = reconstruct_mesh(&points, &triangles, 0.05).unwrap();
        assert_eq!(faceted.kind, ReconstructionKind::Faceted);
        assert_eq!(faceted.body.face_count(), 8);
        assert!((faceted.body.faceted_volume().unwrap() - 4. / 3.).abs() < 1e-10);
        let body = faceted.body;
        assert!(body.validity().is_empty(), "{:?}", body.validity());
        assert!((solidcraft_kernel::measure_mass(&body).unwrap().volume - 4. / 3.).abs() < 1e-7);
    }

    #[test]
    fn oversized_mesh_refusal_names_the_reduction_target() {
        let error = reconstruct_mesh(&[], &vec![[0, 0, 0]; MAX_TRIANGLES + 1], 0.05).unwrap_err().to_string();
        assert!(error.contains(&format!("{} triangles", MAX_TRIANGLES + 1)), "{error}");
        assert!(error.contains(&format!("reduce the mesh to {MAX_TRIANGLES} triangles or fewer before converting")), "{error}");
    }

    #[test]
    fn a_folded_sliver_refusal_names_the_failed_check() {
        // A closed pyramid with a base folded over a narrow triangle on the base plane.
        let positions = [[0., 0., 0.], [5., 8., 0.], [10., 0., 0.], [5., 1e-5, 0.], [5., 4., 6.]].map(|[x, y, z]| Vec3::new(x, y, z));
        let triangles = [[0, 2, 3], [0, 1, 2], [1, 0, 4], [2, 1, 4], [3, 2, 4], [0, 3, 4]];
        // Test change (round 25, scx sc-911 G14 [182], PF4610): the pin refused the sliver (its
        // check failed on the folded base). The two base triangles lie in one plane and face
        // opposite ways, so where they overlap they cancel: the base is the large triangle
        // (area 40) less the sliver (area 10 x 1e-5 / 2 = 5e-5), a concave quadrilateral, and
        // the solid is the pyramid on it, apex 6 above. scx cancels the fold exactly and builds
        // that valid body (best for users over the pin's refusal). Its volume is the base's
        // area times 6 / 3: 80 less at most the sliver's 1e-4 (the sliver's tip lies within the
        // model's resolution of the base edge, so it may be kept or merged).
        let fitted = reconstruct_mesh(&positions, &triangles, 0.05).unwrap();
        assert!(fitted.body.validity().is_empty(), "{:?}", fitted.body.validity());
        let volume = solidcraft_kernel::measure_mass(&fitted.body).unwrap().volume;
        assert!((80.0 - 1e-4 - 1e-9..=80.0 + 1e-9).contains(&volume), "{volume}");
    }

    #[test]
    fn public_mesh_conversion_preserves_malformed_and_original_budget_refusals() {
        let positions = [Vec3::ZERO, Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.)];
        assert!(matches!(reconstruct_mesh(&positions, &[[0, 1, 2]], 0.05), Err(Error::Mesh(_))));
        assert!(matches!(reconstruct_mesh(&positions, &[[0, 1, u32::MAX]], 0.05), Err(Error::Mesh(_))));
        let triangles = reconstruct_mesh(&[], &vec![[0, 0, 0]; MAX_TRIANGLES + 1], 0.05).unwrap_err().to_string();
        assert!(triangles.contains("50001 triangles") && triangles.contains("50000"), "{triangles}");
        let vertices = reconstruct_mesh(&vec![Vec3::ZERO; MAX_TRIANGLES * 3 + 1], &[], 0.05).unwrap_err().to_string();
        assert!(vertices.contains("150001 vertices") && vertices.contains("150000"), "{vertices}");
        for tolerance in [f64::NAN, f64::INFINITY, 0., -1., 2.] {
            assert!(matches!(reconstruct_mesh(&positions, &[[0, 1, 2]], tolerance), Err(Error::Mesh(_))));
        }
    }
}
