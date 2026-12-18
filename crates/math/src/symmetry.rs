//! The plane a symmetric shape is mirrored about.
//!
//! Main keeps this in `cad_geom::symmetry`; the port keeps its API for main's sketch canvas, and
//! every measure is scx's (`scx_num`): the mirror is [`Affine::reflection`], the foot of a point
//! [`Point3::project_point_to_plane`] and the height the distance along the unit normal
//! ([`Point3::distance_along`]), so the app computes no geometry of its own.
use scx_num::math::Affine;
use scx_num::vector3d::{Point3, Vec3 as ScxVec3};
use solidcraft_values::Vec3;

fn vector(v: Vec3) -> ScxVec3 {
    ScxVec3::new(v.x, v.y, v.z)
}

fn point(v: Vec3) -> Point3 {
    Point3::new(v.x, v.y, v.z)
}

fn from_vector(v: ScxVec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

fn from_point(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// The plane through `origin` square to the unit `normal`, and the mirror in it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MirrorPlane {
    origin: Point3,
    normal: ScxVec3,
    mirror: Affine,
}

impl MirrorPlane {
    /// The plane with the given normal, made unit here, `offset` along it from the origin. `None`
    /// for a normal [`Affine::reflection`] refuses (not finite, or of no length), or an offset
    /// that is not finite.
    #[must_use]
    pub fn new(normal: Vec3, offset: f64) -> Option<Self> {
        let (_, unit) = vector(normal).length_and_unit()?;
        offset.is_finite().then(|| Self::through(from_vector(*unit * offset), normal))?
    }
    /// The plane through `point` with the given normal, made unit as in [`Self::new`].
    #[must_use]
    pub fn through(point: Vec3, normal: Vec3) -> Option<Self> {
        let origin = self::point(point);
        let mirror = Affine::reflection(origin, vector(normal)).ok()?;
        let (_, unit) = vector(normal).length_and_unit()?;
        Some(Self { origin, normal: *unit, mirror })
    }
    /// The unit normal.
    #[must_use]
    pub fn normal(&self) -> Vec3 {
        from_vector(self.normal)
    }
    /// How far the plane lies from the origin along its normal.
    #[must_use]
    pub fn offset(&self) -> f64 {
        self.origin.distance_along(Point3::ORIGIN, self.normal)
    }
    /// The signed distance of `p` from the plane, positive on the normal's side.
    #[must_use]
    pub fn height(&self, p: Vec3) -> f64 {
        point(p).distance_along(self.origin, self.normal)
    }
    /// The mirror image of a point.
    #[must_use]
    pub fn reflect(&self, p: Vec3) -> Vec3 {
        from_point(self.mirror.apply(point(p)))
    }
    /// The mirror image of a direction or displacement.
    #[must_use]
    pub fn reflect_vector(&self, v: Vec3) -> Vec3 {
        from_vector(self.mirror.apply_vec(vector(v)))
    }
    /// The foot of a point on the plane.
    #[must_use]
    pub fn project(&self, p: Vec3) -> Vec3 {
        from_point(point(p).project_point_to_plane(self.origin, self.normal))
    }
    /// The part of a displacement along the plane. `None` when nothing is left of it, or it is not
    /// finite.
    #[must_use]
    pub fn along(&self, v: Vec3) -> Option<Vec3> {
        let along = vector(v).project_to_plane(self.normal);
        (along.is_finite() && along.length() >= 1e-9).then(|| from_vector(along))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vec::Vec3Geom;

    /// About z = 2, looked at from below: heights change sides, images do not.
    #[test]
    fn a_mirror_reflects_and_projects() {
        let plane = MirrorPlane::through(Vec3::new(7.0, 0.0, 2.0), Vec3::new(0.0, 0.0, -3.0)).unwrap();
        assert_eq!((plane.normal(), plane.offset()), (-Vec3::Z, -2.0));
        let p = Vec3::new(1.0, 2.0, 5.0);
        assert_eq!((plane.height(p), plane.reflect(p), plane.project(p)), (-3.0, Vec3::new(1.0, 2.0, -1.0), Vec3::new(1.0, 2.0, 2.0)));
        assert_eq!((plane.reflect_vector(p), plane.along(p)), (Vec3::new(1.0, 2.0, -5.0), Some(Vec3::new(1.0, 2.0, 0.0))));
        for v in [Vec3::Z, Vec3::new(1e-10, 0.0, 4.0), Vec3::X * f64::NAN] {
            assert_eq!(plane.along(v), None);
        }
        assert_eq!(MirrorPlane::new(Vec3::ZERO, 0.0), None);
        assert_eq!(MirrorPlane::new(Vec3::X, f64::NAN), None);
        assert_eq!(MirrorPlane::through(Vec3::new(f64::INFINITY, 0.0, 0.0), Vec3::X), None);
    }

    /// Every answer is scx_num's to the bit, on the three axis planes (where each is also exact)
    /// and on an oblique one: a point and a vector reflected, a point projected, its height.
    #[test]
    fn a_mirror_answers_as_scx_num_does() {
        let p = Vec3::new(1.25, -3.5, 7.75);
        let oblique = Vec3::new(1.0, 2.0, -2.0);
        for (origin, normal) in [
            (Vec3::new(3.0, 0.0, 0.0), Vec3::X),
            (Vec3::new(0.0, -2.0, 5.0), Vec3::Y * 4.0),
            (Vec3::new(1.0, 1.0, 1.5), -Vec3::Z),
            (Vec3::new(0.5, -1.0, 2.0), oblique),
        ] {
            let plane = MirrorPlane::through(origin, normal).unwrap();
            let mirror = Affine::reflection(point(origin), vector(normal)).unwrap();
            let unit = *vector(normal).normalized().unwrap();
            assert_eq!(plane.reflect(p), from_point(mirror.apply(point(p))));
            assert_eq!(plane.reflect_vector(p), from_vector(mirror.apply_vec(vector(p))));
            assert_eq!(plane.project(p), from_point(point(p).project_point_to_plane(point(origin), unit)));
            assert_eq!(plane.height(p), point(p).distance_along(point(origin), unit));
            // Twice is back where it started: exactly on an axis plane, to rounding on the oblique.
            let twice = plane.reflect(plane.reflect(p));
            if normal == oblique {
                assert!(twice.dist(p) < 1e-14 && plane.height(plane.project(p)).abs() < 1e-14);
            } else {
                assert_eq!((twice, plane.height(plane.project(p))), (p, 0.0));
            }
        }
        // The oblique plane by hand: unit normal (1, 2, -2)/3 through (0.5, -1, 2), where p stands
        // ((0.75, -2.5, 5.75) . (1, 2, -2))/3 = (0.75 - 5 - 11.5)/3 = -5.25 from it.
        let plane = MirrorPlane::through(Vec3::new(0.5, -1.0, 2.0), oblique).unwrap();
        let h = -5.25;
        assert!((plane.height(p) - h).abs() < 1e-14);
        assert!(plane.reflect(p).dist(p - oblique / 3.0 * (2.0 * h)) < 1e-13);
        assert!(plane.project(p).dist(p - oblique / 3.0 * h) < 1e-13);
    }
}
