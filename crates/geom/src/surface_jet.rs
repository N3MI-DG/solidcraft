//! A surface's point and first and second partial derivatives at a parameter, in SolidCraft's
//! vectors: what a match, a fill or a test reads off an scx surface jet.

use crate::Vec3Geom as _;
use solidcraft_values::Vec3;

/// A surface differential: the point and its partials `S_u`, `S_v`, `S_uu`, `S_uv`, `S_vv`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceJet {
    pub point: Vec3,
    pub du: Vec3,
    pub dv: Vec3,
    pub duu: Vec3,
    pub duv: Vec3,
    pub dvv: Vec3,
}

impl SurfaceJet {
    /// The jet from scx's (`scx_num::jet::SurfaceJet` of order 2 or more, on 3D points), `None`
    /// where it holds a value that is not finite.
    pub fn from_scx<const D: usize>(jet: &scx_num::jet::SurfaceJet<[f64; 3], D>) -> Option<SurfaceJet> {
        let at = |i: usize, j: usize| jet.get(i, j).map(|[x, y, z]| Vec3::new(x, y, z));
        let out = SurfaceJet { point: at(0, 0)?, du: at(1, 0)?, dv: at(0, 1)?, duu: at(2, 0)?, duv: at(1, 1)?, dvv: at(0, 2)? };
        [out.point, out.du, out.dv, out.duu, out.duv, out.dvv].iter().all(|v| v.x.is_finite() && v.y.is_finite() && v.z.is_finite()).then_some(out)
    }

    /// The jet from scx's on scx vectors (`scx_surface::Surface::jet`).
    pub fn from_scx_vectors<const D: usize>(jet: &scx_num::jet::SurfaceJet<scx_num::vector3d::Vec3, D>) -> Option<SurfaceJet> {
        SurfaceJet::from_scx(&jet.map(|v| [v.x, v.y, v.z]))
    }

    /// The jet as scx's (`scx_num::jet::SurfaceJet` of order 2, the point as a vector), as
    /// scx-forms' match reads it.
    pub fn to_scx(&self) -> scx_num::jet::SurfaceJet<scx_num::vector3d::Vec3, 2> {
        let v = |v: Vec3| scx_num::vector3d::Vec3::new(v.x, v.y, v.z);
        scx_num::jet::SurfaceJet::from_fn(|i, j| match (i, j) {
            (0, 0) => v(self.point),
            (1, 0) => v(self.du),
            (0, 1) => v(self.dv),
            (2, 0) => v(self.duu),
            (1, 1) => v(self.duv),
            _ => v(self.dvv),
        })
    }

    /// The unit normal `S_u × S_v`, `None` where the partials are parallel.
    pub fn normal(&self) -> Option<Vec3> {
        self.du.cross(self.dv).normalized()
    }

    /// The second fundamental form on two tangent directions given in space. Unit orthogonal
    /// directions give entries of the curvature tensor; `a = b` a unit vector gives the normal
    /// curvature along it. `None` where the surface has no tangent plane.
    pub fn curvature(&self, a: Vec3, b: Vec3) -> Option<f64> {
        let finite = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
        if !finite(a) || !finite(b) {
            return None;
        }
        let (e, f, g) = (self.du.dot(self.du), self.du.dot(self.dv), self.dv.dot(self.dv));
        let determinant = e * g - f * f;
        if determinant <= 1e-16 * e * g || !determinant.is_finite() {
            return None;
        }
        // The parameter-space components of a tangent vector (its least-squares coordinates).
        let coefficients =
            |v: Vec3| [(v.dot(self.du) * g - v.dot(self.dv) * f) / determinant, (v.dot(self.dv) * e - v.dot(self.du) * f) / determinant];
        let ([au, av], [bu, bv]) = (coefficients(a), coefficients(b));
        let value = self.normal()?.dot(self.duu * (au * bu) + self.duv * (au * bv + av * bu) + self.dvv * (av * bv));
        value.is_finite().then_some(value)
    }
}
