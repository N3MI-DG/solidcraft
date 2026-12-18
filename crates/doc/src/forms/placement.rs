//! Rigid Form placement is independent of its local subdivision controls.
use crate::{DocError, Mat, Result};
use serde::{Deserialize, Serialize};
use solidcraft_geom::prelude::*;
use solidcraft_kernel::services::form_affine as affine;
use solidcraft_values::Vec3;
use solidcraft_values::wire::Arr;

#[serde_with::serde_as]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Placement {
    #[serde_as(as = "Arr")]
    pub origin: Vec3,
    #[serde_as(as = "[Arr; 3]")]
    pub axes: [Vec3; 3],
}
impl Default for Placement {
    fn default() -> Self {
        Self { origin: Vec3::ZERO, axes: [Vec3::X, Vec3::Y, Vec3::Z] }
    }
}
impl Placement {
    pub fn is_identity(&self) -> bool {
        *self == Self::default()
    }
    pub fn matrix(&self) -> Mat {
        let [x, y, z] = self.axes;
        let o = self.origin;
        [[x.x, x.y, x.z, 0.0], [y.x, y.y, y.z, 0.0], [z.x, z.y, z.z, 0.0], [o.x, o.y, o.z, 1.0]]
    }
    pub fn from_matrix(m: &Mat) -> Result<Self> {
        if m.iter().flatten().any(|v| !v.is_finite()) || m[..3].iter().any(|c| c[3].abs() > 1e-10) || (m[3][3] - 1.0).abs() > 1e-10 {
            return Err(DocError::Invalid("Form placement must be a finite rigid transform".into()));
        }
        let column = |i: usize| Vec3::new(m[i][0], m[i][1], m[i][2]);
        let p = Self { origin: column(3), axes: [column(0), column(1), column(2)] };
        p.validate()?;
        Ok(p)
    }
    pub fn validate(&self) -> Result<()> {
        if !self.origin.is_finite()
            || self.origin.x.abs().max(self.origin.y.abs()).max(self.origin.z.abs()) > 100_000.0
            || !affine::proper_axes(self.axes.map(|v| scx_num::vector3d::Vec3::new(v.x, v.y, v.z)), 1e-8)
        {
            return Err(DocError::Invalid("Form placement requires a proper orthonormal frame and bounded origin".into()));
        }
        Ok(())
    }
    pub fn point(&self, p: Vec3) -> Vec3 {
        solidcraft_kernel::affine::apply_point(&self.matrix(), p.into()).into()
    }
    pub fn vector(&self, v: Vec3) -> Vec3 {
        let [x, y, z] = self.axes;
        x * v.x + y * v.y + z * v.z
    }
    pub fn local_point(&self, p: Vec3) -> Vec3 {
        self.local_vector(p - self.origin)
    }
    pub fn local_vector(&self, v: Vec3) -> Vec3 {
        let [x, y, z] = self.axes;
        Vec3::new(v.dot(x), v.dot(y), v.dot(z))
    }
}
