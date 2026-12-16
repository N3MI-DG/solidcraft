//! The router's evaluation of a surface at a parameter, as `solidcraft_kernel::evaluate`: a
//! feature that builds faces on a surface's form reads its points here ([`surface_at`]). A
//! curve's points are [`crate::curves::curve_at`]. A display plan's mesh is [`plan_mesh`].

use scx_num::vector2d::Point2;
pub use scx_surface::Surface;
pub use solidcraft_kernel_api::query::QueryRefused;
use solidcraft_values::Vec3;

use solidcraft_geom::Mesh;
use crate::scx::gaps::{Gap, unported};

/// `surface` at the parameter `uv` (scx's own evaluation); `None` where the point is not finite
/// (a parameter not finite, or one where the form has no value).
///
/// # Errors
/// None today: the `Result` keeps main's signature for a kernel that refuses a surface.
pub fn surface_at(surface: &Surface, uv: [f64; 2]) -> Result<Option<Vec3>, QueryRefused> {
    if !(uv[0].is_finite() && uv[1].is_finite()) {
        return Ok(None);
    }
    let p = surface.point(Point2::new(uv[0], uv[1]));
    Ok((p.x.is_finite() && p.y.is_finite() && p.z.is_finite()).then(|| Vec3::new(p.x, p.y, p.z)))
}

/// The mesh of a display plan (`TessPlan`, plain data a body's `mesh_plan` made), evaluated as the
/// plan it was made from.
///
/// # Errors
/// Unported: a plan alone does not carry the body's face order the mesh's face numbers are in;
/// [`crate::Body::mesh_of`] evaluates a plan with the body that made it.
pub fn plan_mesh(plan: &crate::services::tess::TessPlan) -> crate::Result<Mesh> {
    let _ = plan;
    Err(crate::KernelError::from(unported(Gap::Helper, "a display plan's mesh without the body that made it (use Body::mesh_of)")))
}
