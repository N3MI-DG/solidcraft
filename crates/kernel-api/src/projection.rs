//! Planar projection: what a projection the kernel refuses says.

/// A projection the kernel refuses, in its words: input not finite or out of range, a spline it
/// cannot carry, an image past the coordinate limit.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct ProjectionRefused(pub String);
