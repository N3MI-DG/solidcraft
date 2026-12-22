//! How far a torus reaches along a direction square to its axis (main's cad-geom
//! `torus_view::tangents_along`, for a drawing's overall dimension to a round).

use solidcraft_math::prelude::*;
use solidcraft_math::torus_view::NoTubeCircle;
use solidcraft_values::Vec3;

/// The four points of a torus (ring centre `center`, axis `axis`, ring radius `major`, tube radius
/// `minor`) whose tangent planes are square to `way`, a direction square to the axis (to a sine of
/// `lean`), each with how far it reaches along `way` from the centre, farthest first. They lie on
/// the plane through the axis and `way`, where each of the tube's two circles touches two lines
/// square to `way`: at `major + minor`, `major - minor`, `minor - major` and `-(major + minor)`.
/// The farthest of them on a face of the torus is where that face reaches farthest along `way`,
/// unless its edges reach farther; a tube wider than its ring (a turned barrel's side) reaches it
/// at `minor - major`. A negative `major` (a lemon's, its tube circles about the ring point across
/// the axis) gives the same four points.
///
/// # Errors
/// [`NoTubeCircle::Leans`] for a `way` not square to the axis; [`NoTubeCircle::NoDirection`] for an
/// axis or a `way` that is no direction.
pub fn tangents_along(center: Vec3, axis: Vec3, major: f64, minor: f64, way: Vec3, lean: f64) -> Result<[(f64, Vec3); 4], NoTubeCircle> {
    let axis = axis.normalized().ok_or(NoTubeCircle::NoDirection)?;
    let way = way.normalized().ok_or(NoTubeCircle::NoDirection)?;
    let off = way.dot(axis);
    if off.abs() > lean {
        return Err(NoTubeCircle::Leans);
    }
    // Square to the axis exactly, so the points lie on the torus.
    let way = (way - axis * off).normalized().ok_or(NoTubeCircle::Leans)?;
    let mut reach = [major + minor, major - minor, minor - major, -(major + minor)];
    reach.sort_by(|a, b| b.total_cmp(a));
    Ok(reach.map(|r| (r, center + way * r)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A barrel's side: a tube of radius 50 on a ring of radius 30 about Z. Along X its tangents
    /// square to X reach 80, 20, -20 and -80, farthest first; a way that leans off square to the
    /// axis is refused, and one a hair off is put square so the points stay on the torus.
    #[test]
    fn a_torus_touches_planes_square_to_a_way_across_its_axis_at_four_points() {
        let v = Vec3::new;
        let got = tangents_along(v(0.0, 0.0, 0.0), v(0.0, 0.0, 2.0), 30.0, 50.0, v(1.0, 0.0, 0.0), 1e-6).unwrap();
        let want = [80.0, 20.0, -20.0, -80.0];
        for ((reach, point), want) in got.into_iter().zip(want) {
            assert_eq!(reach, want);
            assert_eq!(point, v(want, 0.0, 0.0));
        }
        let ring = tangents_along(v(1.0, 2.0, 3.0), v(0.0, 0.0, 1.0), 17.5, 2.5, v(0.0, -1.0, 1e-9), 1e-6).unwrap();
        assert_eq!(ring.map(|p| p.0), [20.0, 15.0, -15.0, -20.0]);
        assert!(ring[1].1.dist(v(1.0, -13.0, 3.0)) < 1e-12, "{:?}", ring[1].1);
        assert_eq!(tangents_along(v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 30.0, 50.0, v(1.0, 0.0, 0.1), 1e-6), Err(NoTubeCircle::Leans));
        assert_eq!(tangents_along(v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 30.0, 50.0, v(0.0, 0.0, 0.0), 1e-6), Err(NoTubeCircle::NoDirection));
    }
}
