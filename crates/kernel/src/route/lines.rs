//! The router's line solves, as `solidcraft_kernel::lines`: where two lines come closest and where
//! a line crosses a plane, each scx's own solve (`scx_algo::geom::line`).

use scx_algo::geom::line;
use scx_num::vector3d::{Point3, Vec3};

fn p([x, y, z]: [f64; 3]) -> Point3 {
    Point3::new(x, y, z)
}

fn v([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}

/// The parameters `(t, s)` of the closest points of the lines `p + t·u` and `q + s·v`. `None` for
/// a direction of no length, or lines that run parallel, each within the kernel's tolerance.
#[must_use]
pub fn line_line_closest(p0: [f64; 3], u: [f64; 3], q: [f64; 3], w: [f64; 3]) -> Option<(f64, f64)> {
    line::line_line_closest_point(p(p0), v(u), p(q), v(w))
}

/// The parameter `t` at which the line `p + t·u` crosses the plane through `o` with normal `n`
/// (of any length but none). `None` for a direction or normal of no length, or a line that runs
/// along the plane, each within the kernel's tolerance.
#[must_use]
pub fn line_plane_crossing(p0: [f64; 3], u: [f64; 3], o: [f64; 3], n: [f64; 3]) -> Option<f64> {
    line::line_plane_intersect(p(p0), v(u), p(o), v(n))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A ray straight down at x = 7 passes the X axis 7 along it; a ray along the axis has no
    /// closest point; a ray down from z = 50 crosses the XY plane 50 along.
    #[test]
    fn the_router_answers_the_kernels_line_solves() {
        let closest = line_line_closest([7.0, 0.0, 50.0], [0.0, 0.0, -1.0], [0.0; 3], [1.0, 0.0, 0.0]);
        assert!(closest.is_some_and(|(_, s)| (s - 7.0).abs() < 1e-9), "{closest:?}");
        assert_eq!(line_line_closest([0.0; 3], [1.0, 0.0, 0.0], [0.0; 3], [1.0, 0.0, 0.0]), None);
        let crossing = line_plane_crossing([0.0, 0.0, 50.0], [0.0, 0.0, -1.0], [0.0; 3], [0.0, 0.0, 1.0]);
        assert!(crossing.is_some_and(|t| (t - 50.0).abs() < 1e-9), "{crossing:?}");
    }
}
