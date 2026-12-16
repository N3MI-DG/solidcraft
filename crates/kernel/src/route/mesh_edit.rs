//! Edits of a mesh's points, as `solidcraft_kernel::mesh_edit`: a shape key's weighted move
//! ([`deform`]), whether a placement turns the mesh inside out ([`reverses_winding`]), a point
//! placed by it ([`placed_point`]), and a mirror's maths: a point snapped onto a coordinate plane
//! ([`snap_to_plane`]), where an edge crosses it ([`crossing`]), a point reflected across it
//! ([`mirror`]) and the plane distances a placed frame's tolerances map to ([`plane_snap_limit`],
//! [`mirror_seam_limit`]). Each is scx's (`scx_num::mesh_edit`), with the router's values; a
//! placement scx does not take as an affine map (a projective fourth column) answers `None`.

use scx_num::math::Affine;
use scx_num::mesh_edit as me;
use scx_num::vector3d::Point3;
use solidcraft_kernel_api::affine::Matrix;
use solidcraft_values::Vec3;

fn p(v: Vec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

fn v(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

fn affine(matrix: &Matrix) -> Option<Affine> {
    Affine::try_from(*matrix).ok()
}

/// `point` moved by `weight` times the shape key's offset `shape - reference`; `None` when the
/// result is not finite.
pub fn deform(point: Vec3, shape: Vec3, reference: Vec3, weight: f64) -> Option<Vec3> {
    me::deform(p(point), p(shape), p(reference), weight).map(v)
}

/// Whether the placement `matrix` mirrors, so a mesh placed by it must reverse its faces'
/// winding; `None` when its linear part's determinant is not finite or smaller than `minimum`
/// (a singular placement).
pub fn reverses_winding(matrix: &Matrix, minimum: f64) -> Option<bool> {
    me::reverses_winding(&affine(matrix)?, minimum)
}

/// `point` placed by `matrix`, then scaled by `unit`; `None` when the result is not finite.
pub fn placed_point(matrix: &Matrix, point: Vec3, unit: f64) -> Option<Vec3> {
    me::placed_point(&affine(matrix)?, p(point), unit).map(v)
}

/// `point` with its `axis` coordinate set to zero where it lies within `tolerance` of the plane.
pub fn snap_to_plane(point: [f64; 3], axis: usize, tolerance: f64) -> Option<[f64; 3]> {
    Some(me::snap_to_plane(point, axis, tolerance))
}

/// Where the segment from `a` to `b` crosses the `axis` coordinate plane; `None` for an axis past
/// the third.
pub fn crossing(a: [f64; 3], b: [f64; 3], axis: usize) -> Option<[f64; 3]> {
    me::crossing(a, b, axis)
}

/// `point` reflected across the `axis` coordinate plane, and whether it lies within `seam_limit`
/// of the plane (it is then put on the plane and merged with its reflection).
pub fn mirror(point: [f64; 3], axis: usize, seam_limit: f64) -> Option<([f64; 3], bool)> {
    Some(me::mirror(point, axis, seam_limit))
}

/// An object-space snap distance `tolerance` mapped into the placed frame's `axis` coordinate
/// plane; `None` for a frame that scale makes unusable.
pub fn plane_snap_limit(matrix: &Matrix, axis: usize, tolerance: f64) -> Option<f64> {
    me::plane_snap_limit(&affine(matrix)?, axis, tolerance)
}

/// An object-space merge distance `tolerance` of a mirrored point pair mapped to a distance from
/// the `axis` plane; `None` for a frame that scale makes unusable.
pub fn mirror_seam_limit(matrix: &Matrix, axis: usize, tolerance: f64) -> Option<f64> {
    me::mirror_seam_limit(&affine(matrix)?, axis, tolerance)
}

#[cfg(test)]
mod tests {
    use super::*;

    const MIRROR_X: Matrix = [[-1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [5.0, 0.0, 0.0, 1.0]];

    /// A mirror reverses the winding; a singular placement has no answer; a shape key moves by its
    /// weight; a point near the plane snaps onto it.
    #[test]
    fn the_mesh_edits_answer() {
        assert_eq!(reverses_winding(&MIRROR_X, 1e-18), Some(true));
        assert_eq!(reverses_winding(&[[0.0; 4]; 4], 1e-18), None);
        let moved = deform(Vec3::new(1.0, 2.0, 3.0), Vec3::new(2.0, 2.0, 5.0), Vec3::new(1.0, 0.0, 3.0), 0.5);
        assert_eq!(moved, Some(Vec3::new(1.5, 3.0, 4.0)));
        assert!(deform(Vec3::new(1.0, 2.0, 3.0), Vec3::new(2.0, 2.0, 5.0), Vec3::new(1.0, 0.0, 3.0), f64::INFINITY).is_none());
        assert_eq!(snap_to_plane([0.0005, 2.0, 3.0], 0, 0.001), Some([0.0, 2.0, 3.0]));
    }
}
