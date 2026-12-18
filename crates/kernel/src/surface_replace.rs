//! Shared-face replacement qualified by exact positive-weight support bounds
//! (`scx_forms::surface_replace`).
use scx_brep::{EdgeShape, Face};
use scx_forms::surface_replace::{self as form_surface_replace, HalfSpace, SupportFace};
use scx_surface::Surface;

use crate::{Body, KernelError, Result};

mod coincident;

/// Face `face` of `b` as the qualification reads it: its surface, uv box, and (for a plane, or
/// a wall of one loop of straight edges when `check_wall`) its trim's homogeneous controls.
fn support_face(b: &Body, face: usize, check_wall: bool) -> Result<SupportFace> {
    let brep = b.scx()?;
    let f: Face<'_> = brep.face(b.face_id(face)?).ok_or_else(|| KernelError::Invalid(format!("the body has no face {face}")))?;
    let domain = f.uv_box().ok_or_else(|| KernelError::Failed(format!("face {face} has no uv box")))?;
    let tol = brep.resolution().zone().mm().max(1e-9);
    let edges: Vec<(scx_curve::Curve, scx_num::extent1d::Extent1d)> = f
        .uses()
        .filter_map(|u| match u.edge().shape() {
            EdgeShape::Curve { curve, interval } => Some((curve.clone(), *interval)),
            EdgeShape::Collapsed => None,
        })
        .collect();
    let edge_count = f.uses().count();
    let controls = |(c, iv): &(scx_curve::Curve, scx_num::extent1d::Extent1d)| {
        c.nurbs_form(*iv).ok().map(|form| scx_nurbs_surface::parameter_line::homogeneous_points(&form.curve)).filter(|p| !p.is_empty())
    };
    let linear_loop = check_wall
        && f.loops().len() == 1
        && edges.len() == edge_count
        && edges.iter().all(|e| e.0.line_within(e.1, tol).is_some() && controls(e).is_some());
    let boundary = if matches!(f.surface(), Surface::Plane(_)) || linear_loop {
        edges.iter().map(controls).collect::<Option<Vec<_>>>().map(|curves| curves.concat())
    } else {
        None
    };
    Ok(SupportFace { surface: f.surface().clone(), domain, boundary, linear_loop, edge_count })
}

fn half_space(p: solidcraft_values::Plane) -> HalfSpace {
    let v = |v: solidcraft_values::Vec3| scx_num::vector3d::Vec3::new(v.x, v.y, v.z);
    HalfSpace::from_axes(scx_num::vector3d::Point3::new(p.origin.x, p.origin.y, p.origin.z), v(p.x), v(p.y))
}

/// Replace a complete planar face by a matched open skin.
/// Returns `None` unless positive-weight control hulls prove that the skin lies
/// on the opposite side of a separating plane (union), or inside every half-space of a convex polyhedron (cut).
/// The sewn result must be one valid closed shell. History is over `[base, skin]`.
/// This deliberately does not qualify intersecting or unsupported surfaces.
pub fn replace_matched_face(base: &Body, face: usize, skin: &Body, cut: bool, tolerance: f64) -> Result<Option<Body>> {
    if !tolerance.is_finite()
        || !(1e-9..=0.1).contains(&tolerance)
        || base.is_surface()
        || base.is_mesh()
        || !skin.is_surface()
        || base.face_count() > 256
        || skin.face_count() > 4096
        || base.shell_count() != 1
        || !base.validity().is_empty()
    {
        return Ok(None);
    }
    let Some(selected) = base.planar_face(face).map(half_space) else { return Ok(None) };
    let planes = if cut {
        let Some(planes) = (0..base.face_count()).map(|i| base.planar_face(i).map(half_space)).collect::<Option<Vec<_>>>() else { return Ok(None) };
        Some(planes)
    } else {
        None
    };
    let base_faces = (0..base.face_count()).map(|i| support_face(base, i, cut));
    let skin_faces = (0..skin.face_count()).map(|i| support_face(skin, i, false));
    let Some(coincident) =
        form_surface_replace::replacement_contacts(face, selected, planes.as_deref(), base.size(), tolerance, base_faces, skin_faces)?
    else {
        return Ok(None);
    };
    if !coincident.is_empty() {
        return coincident::cut(base, face, skin, &coincident, tolerance);
    }
    let open = crate::remove_faces(base, &[face])?;
    let result = crate::stitch_split(&[&open, skin], tolerance)?;
    if result.is_surface() || result.shell_count() != 1 || !result.validity().is_empty() {
        return Ok(None);
    }
    let history = crate::boolean_record::through(&result, 0, open.history());
    Ok(Some(
        result
            .with_checked_history(history, &[(base.face_count(), base.edge_count()), (skin.face_count(), skin.edge_count())])
            .inherit_regularization_protection(base)
            .inherit_regularization_protection(skin)
            .inherit_split_lines(&[base, skin]),
    ))
}
