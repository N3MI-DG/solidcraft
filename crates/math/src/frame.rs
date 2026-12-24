//! The proper frame of something placed with its +z along a direction ([`z_frame`]): main's
//! cad-geom `frame::z_frame` (#33934, Insert Part at many poses), carried here on plain
//! `[x, y, z]` numbers. With a given x the frame is scx's (`Frame::new`: x the hint's part across
//! z); scx has no shortest turn from +Z, so that part is copied (scx PF6092 decides how scx gives
//! it).

use crate::vector::{cross, length_and_unit};
use scx_num::frame::Frame;
use scx_num::vector3d::{Point3, Vec3};

/// Why [`z_frame`] has no frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZFrameRefused {
    /// `z` is zero or not finite.
    NoZ,
    /// The `x` given is zero or not finite.
    NoX,
    /// The `x` given lies along `z` (its part across `z` has no direction, as scx's
    /// `Frame::new` finds it).
    XAlongZ,
}

/// The proper frame `[x, y, z]` of something placed with its +z along `z` (any finite non-zero
/// length). With `x`, it is turned about `z` so that its x is `x`'s part across `z`. With none,
/// it is the shortest turn taking +Z to `z` (`k = Z × z`, `R = I + [k]× + [k]×² / (1 + Z · z)`),
/// and a half turn about +X when `z` is within `1e-12` of -Z.
///
/// # Errors
///
/// [`ZFrameRefused`] for a `z` or `x` with no direction, or an `x` along `z`.
pub fn z_frame(z: [f64; 3], x: Option<[f64; 3]>) -> Result<[[f64; 3]; 3], ZFrameRefused> {
    let (_, z) = length_and_unit(z).ok_or(ZFrameRefused::NoZ)?;
    if let Some(x) = x {
        let (_, x) = length_and_unit(x).ok_or(ZFrameRefused::NoX)?;
        // scx's frame from a hint: x the hint's part across z, made unit.
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let frame = Frame::new(Point3::new(0.0, 0.0, 0.0), v(z), v(x)).ok_or(ZFrameRefused::XAlongZ)?;
        let x = frame.x().as_vec();
        let x = [x.x, x.y, x.z];
        return Ok([x, cross(z, x), z]);
    }
    let [a, b, c] = z;
    // 1 + c, written as (a² + b²) / (1 - c) on the lower half (equal for a unit z), so a z just
    // off -Z does not lose k to cancellation and the frame stays orthonormal to rounding.
    let k = if c < 0.0 { (a * a + b * b) / (1.0 - c) } else { 1.0 + c };
    if k <= 1e-12 {
        return Ok([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]);
    }
    Ok([[1.0 - a * a / k, -a * b / k, -a], [-a * b / k, 1.0 - b * b / k, -b], z])
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;
    use crate::vector::dot;

    /// Unit, square and right-handed to `tolerance`.
    fn proper_axes([x, y, z]: [[f64; 3]; 3], tolerance: f64) -> bool {
        let unit = |v: [f64; 3]| (dot(v, v) - 1.0).abs() <= tolerance;
        unit(x)
            && unit(y)
            && unit(z)
            && dot(x, y).abs() <= tolerance
            && dot(y, z).abs() <= tolerance
            && dot(z, x).abs() <= tolerance
            && dot(cross(x, y), z) >= 1.0 - tolerance
    }

    /// Main's test of `z_frame` (#33934).
    #[test]
    fn a_z_frame_is_proper_takes_the_shortest_turn_and_keeps_a_given_x() {
        let s = std::f64::consts::FRAC_1_SQRT_2;
        // Already +Z, a quarter turn onto +X, a half turn onto -Z, and an oblique axis.
        assert_eq!(z_frame([0.0, 0.0, 2.0], None).unwrap(), [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        assert_eq!(z_frame([3.0, 0.0, 0.0], None).unwrap(), [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]]);
        assert_eq!(z_frame([0.0, 0.0, -1.0], None).unwrap(), [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]);
        let oblique = z_frame([1.0, 1.0, 1.0], None).unwrap();
        assert!(proper_axes(oblique, 1e-12));
        // The shortest turn leaves Z × z where it is.
        let (_, k) = length_and_unit(cross([0.0, 0.0, 1.0], oblique[2])).unwrap();
        let turned = [0, 1, 2].map(|i| oblique[0][i] * k[0] + oblique[1][i] * k[1] + oblique[2][i] * k[2]);
        assert!((0..3).all(|i| (turned[i] - k[i]).abs() < 1e-12), "{turned:?}");
        // Just off -Z (2e-6 rad on x, 3e-6 rad on y), where 1 + c would cancel: still proper,
        // and its z is the z given.
        for z in [[2e-6, 0.0, -1.0], [0.0, 3e-6, -1.0]] {
            let near = z_frame(z, None).unwrap();
            assert!(proper_axes(near, 1e-12), "{z:?}: {near:?}");
            let (_, unit_z) = length_and_unit(z).unwrap();
            assert!((0..3).all(|i| (near[2][i] - unit_z[i]).abs() < 1e-15), "{z:?}: {near:?}");
        }
        // A given x: its part across z.
        let given = z_frame([0.0, 0.0, 1.0], Some([1.0, 1.0, 5.0])).unwrap();
        assert!(proper_axes(given, 1e-12));
        assert!((given[0][0] - s).abs() < 1e-12 && (given[0][1] - s).abs() < 1e-12 && given[0][2] == 0.0);
        assert_eq!(z_frame([0.0; 3], None), Err(ZFrameRefused::NoZ));
        assert_eq!(z_frame([f64::NAN, 0.0, 1.0], None), Err(ZFrameRefused::NoZ));
        assert_eq!(z_frame([0.0, 0.0, 1.0], Some([0.0; 3])), Err(ZFrameRefused::NoX));
        assert_eq!(z_frame([0.0, 0.0, 1.0], Some([0.0, 0.0, -3.0])), Err(ZFrameRefused::XAlongZ));
    }
}

/// Two z axes nearer than this (the sine of the angle between them) count as parallel in
/// [`tilt_turns`].
///
/// A part that leans by more tilts towards its lean, the one nearest way. So two parts that lean by
/// a little less and a little more than this can tilt about different lines: no choice of line for
/// parallel axes agrees with every direction of lean.
pub const PARALLEL_Z: f64 = 1e-6;

/// The turns `[turn, spin]` that take the axes `[x, y, z]` of a part, in the coordinates of a
/// base, to the nearest axes whose z is tilted by `tilt` from the base's z (from its opposite when
/// `against`). `turn` is about the base's z and `spin` about the part's own; the tilted axes are
/// the rows of `Rz(spin) · Rx(tilt) · F · Rz(turn)` for row vectors, where `F` is a half turn
/// about x when `against` and nothing otherwise.
///
/// The part tilts about the line square to both z axes, which is the least it can turn. When the
/// two z axes are parallel (to [`PARALLEL_Z`]), every line square to them is as near as the others.
/// Then it is always the line halfway between the two x axes, which does not depend on `tilt`, so
/// a small change of the tilt is a small change of the axes. `None` for numbers that are not finite.
#[must_use]
pub fn tilt_turns([x, y, z]: [[f64; 3]; 3], against: bool, tilt: f64) -> Option<[f64; 2]> {
    let ([xx, xy, _], [yx, yy, _], [zx, zy, _]) = (x, y, z);
    let turn = if crate::det::hypot(zx, zy) > PARALLEL_Z {
        // Towards the side the part leans to. A tilt past a half turn leans the other way.
        let side = if against == (crate::det::sin(tilt) < 0.0) { 1.0 } else { -1.0 };
        crate::det::atan2(side * zx, -side * zy)
    } else {
        // Opposite x axes, a hair either way, count as a half turn one way.
        let apart = crate::det::atan2(xy, xx);
        let opposite = apart < PARALLEL_Z - std::f64::consts::PI;
        0.5 * if opposite { apart + std::f64::consts::TAU } else { apart }
    };
    // The line the part tilts about keeps its place in the part.
    let (s, c) = (crate::det::sin(turn), crate::det::cos(turn));
    let spin = crate::det::atan2(-(yx * c + yy * s), xx * c + xy * s);
    let finite = |v: [f64; 3]| v.iter().all(|x| x.is_finite());
    (finite(x) && finite(y) && finite(z) && turn.is_finite() && spin.is_finite() && tilt.is_finite()).then_some([turn, spin])
}
