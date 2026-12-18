//! Curves and fitting: what a curve query or fit the kernel refuses says, and a sampled point
//! of a curve. Every value is plain numbers, so the application holds no kernel type.

/// A curve query or fit the kernel refuses, in its words: input not finite or past the
/// coordinate bound, a curve the kernel's constructors refuse, a spline it cannot fit.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct CurveRefused(pub String);

/// Point and unit tangent sampled along a free curve at a given arc length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveSample {
    /// Parameter on the curve (radians on a circle or ellipse).
    pub parameter: f64,
    /// Point on the curve.
    pub point: [f64; 3],
    /// Unit tangent along the curve when the derivative is non-zero and finite.
    pub tangent: Option<[f64; 3]>,
    /// `true` when the requested distance reached past the interval's end.
    pub past_end: bool,
}
