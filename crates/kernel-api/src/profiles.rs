//! Bodies from profiles of curves in space ([`Profiles`]): a profile revolved or extruded, a sheet
//! of planar faces, a ball, the pieces a record curve gives a profile, and a planar segment's
//! Bézier spans. What the weld bodies (`crates/feature-weld/src/weld_spot.rs`, `weld_seam.rs`) are built
//! from.

/// A curve of a profile, in space.
#[derive(Clone, Debug, PartialEq)]
pub enum ProfileCurve {
    /// From `start` to `end`.
    Line {
        /// Its start.
        start: [f64; 3],
        /// Its end.
        end: [f64; 3],
    },
    /// Counter-clockwise about the unit `axis` from angle `start` to `end` (radians,
    /// 0 < end - start <= 2 pi), angle 0 along the unit `reference` (square to `axis`).
    Arc {
        /// The centre.
        center: [f64; 3],
        /// The axis.
        axis: [f64; 3],
        /// The direction of angle 0.
        reference: [f64; 3],
        /// The radius.
        radius: f64,
        /// The start angle, radians.
        start: f64,
        /// The end angle, radians.
        end: f64,
    },
    /// Control points (x, y, z, weight > 0) and the clamped knot vector (points + degree + 1
    /// knots).
    Nurbs {
        /// The degree.
        degree: usize,
        /// The control points and weights.
        points: Vec<[f64; 4]>,
        /// The knots.
        knots: Vec<f64>,
    },
}

/// A profile call the kernel refused, in the kernel's words.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct ProfileRefused(pub String);
