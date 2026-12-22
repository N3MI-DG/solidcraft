//! A body's bounding box against a plane and in its canonical pose: what the agent tools read of a
//! body without its geometry (#33332).

use solidcraft_values::Vec3;

/// Whether the axis-aligned bounding box `min..=max` straddles or touches the plane through
/// `origin` with normal `normal` (within `tol` along `normal`).
#[must_use]
pub fn aabb_straddles_plane(min: [f64; 3], max: [f64; 3], origin: [f64; 3], normal: [f64; 3], tol: f64) -> bool {
    let (from, normal) = (Vec3::from(origin), Vec3::from(normal));
    let ([x0, y0, z0], [x1, y1, z1]) = (min, max);
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for x in [x0, x1] {
        for y in [y0, y1] {
            for z in [z0, z1] {
                let d = (Vec3::new(x, y, z) - from).dot(normal);
                lo = lo.min(d);
                hi = hi.max(d);
            }
        }
    }
    lo <= tol && hi >= -tol
}

/// Proper rigid-body 3×4 transform (`[[f64; 4]; 3]`, row-major `[R | t]` for `solid.move`) that
/// translates the center of `min..=max` to `[0, 0, 0]` and permutes/signs axes so extents satisfy
/// `Lx >= Ly >= Lz` with `det(R) = +1` (never a reflection). When `flip_z` is `true`, applies an
/// additional 180° rotation about the new X axis (`Y -> -Y`, `Z -> -Z`).
#[must_use]
pub fn canonical_pose_matrix(min: [f64; 3], max: [f64; 3], flip_z: bool) -> [[f64; 4]; 3] {
    let (min, max) = (Vec3::from(min), Vec3::from(max));
    let extent = max - min;
    let centre = (min + max) * 0.5;
    let mut axes = [(0usize, extent.x, Vec3::X), (1, extent.y, Vec3::Y), (2, extent.z, Vec3::Z)];
    axes.sort_by(|a, b| b.1.total_cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
    let [(_, _, r0), (_, _, mut r1), (_, _, mut r2)] = axes;
    if r0.cross(r1).dot(r2) < 0.0 {
        r2 = r2 * -1.0;
    }
    if flip_z {
        r1 = r1 * -1.0;
        r2 = r2 * -1.0;
    }
    [r0, r1, r2].map(|r| [r.x, r.y, r.z, -r.dot(centre)])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The box 0..10 by 0..20 by 0..5 meets the plane z = 2.5, touches z = 5 and misses z = 6.
    #[test]
    fn a_box_straddles_a_plane_through_it_or_on_its_side() {
        let (min, max, up) = ([0.0; 3], [10.0, 20.0, 5.0], [0.0, 0.0, 1.0]);
        assert!(aabb_straddles_plane(min, max, [0.0, 0.0, 2.5], up, 1e-4));
        assert!(aabb_straddles_plane(min, max, [0.0, 0.0, 5.0], up, 1e-4));
        assert!(!aabb_straddles_plane(min, max, [0.0, 0.0, 6.0], up, 1e-4));
    }

    /// A box's canonical pose has its longest side along x and its shortest along z, centred at
    /// the origin, by a turn and never a mirror, flipped or not.
    #[test]
    fn a_boxs_canonical_pose_is_a_turn_with_its_longest_side_first() {
        let (min, max) = ([1.0, 2.0, 3.0], [6.0, 22.0, 13.0]);
        for flip in [false, true] {
            let rows = canonical_pose_matrix(min, max, flip);
            let axis = rows.map(|[x, y, z, _]| Vec3::new(x, y, z));
            assert_eq!(axis[0].cross(axis[1]).dot(axis[2]), 1.0, "a turn: {rows:?}");
            let extent = Vec3::new(5.0, 20.0, 10.0);
            assert_eq!(axis.map(|a| a.dot(extent).abs()), [20.0, 10.0, 5.0]);
            let centre = Vec3::new(3.5, 12.0, 8.0);
            for (a, [_, _, _, t]) in axis.iter().zip(rows) {
                assert_eq!(a.dot(centre) + t, 0.0, "centred: {rows:?}");
            }
        }
    }
}
