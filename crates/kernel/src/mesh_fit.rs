//! A closed triangle mesh made a solid (`scx_mesh::reconstruct`): certified analytic faces
//! where its fit proof holds, else its own facets. The mesh comes as a soup of triangles whose
//! shared corners are exactly one point each (the caller's welding and repair come first).

use scx_brep::Document;
use scx_brep::op::PlainCx;
use scx_mesh::{Fit, Form, MeshError, Weld};
use scx_num::units::Length;
use scx_num::vector3d::Point3;
use solidcraft_values::Vec3;

use crate::Body;

/// Why a mesh was not made a solid.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MeshFitError {
    /// The work was stopped (Cancel, or the kernel work's stop).
    Stopped,
    /// The mesh was refused, or no fit holds within the deviation, in scx's words.
    Refused(String),
    /// scx failed (its own fault, a budget, a construction or a Boolean), in its words.
    Failed(String),
}

fn mesh_error(error: MeshError) -> MeshFitError {
    match error {
        MeshError::Stopped => MeshFitError::Stopped,
        MeshError::Refused(_) | MeshError::Defect(scx_mesh::MeshDefect::FitExceeded { .. }) => MeshFitError::Refused(error.to_string()),
        other => MeshFitError::Failed(other.to_string()),
    }
}

fn welded(soup: &[[Vec3; 3]], doc: &Document) -> Result<scx_mesh::TriMesh, MeshFitError> {
    let p = |v: Vec3| Point3::new(v.x, v.y, v.z);
    let soup: Vec<[Point3; 3]> = soup.iter().map(|t| t.map(p)).collect();
    // The corners are already one point each: scx joins exactly those.
    scx_mesh::weld(&soup, Weld::Exact, doc).map_err(mesh_error)
}

/// The solid of the closed mesh `soup` within `deviation` (mm), with `work` budget units, under
/// the stop of the kernel work over this thread; and whether it kept the mesh's facets (no
/// analytic fit was certified) rather than analytic faces.
///
/// # Errors
/// [`MeshFitError`]: stopped, refused or failed.
pub fn reconstruct(soup: &[[Vec3; 3]], deviation: f64, work: u64) -> Result<(Body, bool), MeshFitError> {
    let doc = Document::default();
    let tri = welded(soup, &doc)?;
    let token = crate::stop_token();
    let own = scx_num::budget::Stop::new();
    let stop = token.as_ref().map_or(&own, crate::runtime::CancelToken::scx_stop);
    let mut plain = PlainCx::with_budget(work);
    let mut cx = plain.cx_stopping(&doc, stop);
    let made = scx_mesh::reconstruct(&tri, Fit { deviation: Length::from_mm(deviation) }, &mut cx).map_err(mesh_error)?;
    crate::scx::warned::say_all("solid from the mesh", None, &made.warnings);
    let faceted = matches!(made.form, Form::Faceted { .. });
    Ok((Body::of_brep(made.body), faceted))
}

/// The closed mesh `soup` as a solid of its own facets (coplanar neighbours joined within
/// `deviation`, mm), with no analytic fit tried.
///
/// # Errors
/// [`MeshFitError`]: refused or failed.
pub fn faceted(soup: &[[Vec3; 3]], deviation: f64) -> Result<Body, MeshFitError> {
    let doc = Document::default();
    let tri = welded(soup, &doc)?;
    let mut plain = PlainCx::new();
    let mut cx = plain.cx(&doc);
    let made = scx_mesh::faceted(&tri, Fit { deviation: Length::from_mm(deviation) }, &mut cx).map_err(mesh_error)?;
    Ok(Body::of_brep(made.made.body))
}
