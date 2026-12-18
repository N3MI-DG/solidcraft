//! Planar fills: closed planar loops, or the union of planar regions, filled with triangles.
//! Points in, points and triangles out.

/// A planar fill: its vertices, in the input's coordinates, and its counter-clockwise triangles.
pub type PlanarFill = (Vec<[f64; 2]>, Vec<[u32; 3]>);

/// A fill the kernel refuses, in its words: a boundary with fewer than three finite points, more
/// points than the limit, a region without an outline, or loops it cannot fill.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct TessRefused(pub String);
