//! T-splines: a sheet shaped by a cage of control points on a T-mesh, whose squares
//! split and merge one at a time. The interface owns the T-spline's plain form ([`TSplineDef`]: the
//! knot values of its grid lines, the runs of grid edges on them, one control point and weight per
//! grid vertex), so the application saves and edits a T-spline without naming a kernel's T-spline
//! type. The cage maths and the sheet are the kernel's (`solidcraft_kernel::tspline` on the port,
//! which has no kernel trait: main's `TSplines` trait is not carried).

use solidcraft_values::Vec3;

/// A run of grid edges on one grid line, by line indices ([`TSplineDef::runs`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TRun {
    /// Edges on column `i` (constant s) from row `j0` to row `j1`.
    Column {
        /// The column.
        i: usize,
        /// The first row.
        j0: usize,
        /// The last row.
        j1: usize,
    },
    /// Edges on row `j` (constant t) from column `i0` to column `i1`.
    Row {
        /// The row.
        j: usize,
        /// The first column.
        i0: usize,
        /// The last column.
        i1: usize,
    },
}

/// A T-spline in plain values: what a kernel builds one from, and what it gives back after an edit.
#[derive(Clone, Debug, PartialEq)]
pub struct TSplineDef {
    /// The degrees along s and t (odd).
    pub degree: [usize; 2],
    /// The knot values of the columns, ascending.
    pub s: Vec<f64>,
    /// The knot values of the rows, ascending.
    pub t: Vec<f64>,
    /// The grid edges present, as runs along lines (the outer rectangle among them). A kernel gives
    /// back the maximal runs, columns first (each column from s's first line, its runs in order),
    /// then rows.
    pub runs: Vec<TRun>,
    /// One control point per grid vertex, in the T-mesh's vertex order (row by row).
    pub points: Vec<Vec3>,
    /// One positive weight per control point.
    pub weights: Vec<f64>,
}

/// A square of a T-spline's cage (`solidcraft_kernel::tspline::cage_squares`).
#[derive(Clone, Debug, PartialEq)]
pub struct CageSquare {
    /// The parameter point at its middle: what `solidcraft_kernel::tspline::split` and `merge`
    /// take.
    pub at: [f64; 2],
    /// The surface's point there.
    pub point: Vec3,
    /// Its outline as vertex indices, in order round it (its corners and any T-junction points on
    /// its sides).
    pub outline: Vec<usize>,
}

/// Why a kernel does not answer a T-spline call.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum TSplineError {
    /// A T-spline or an edit the kernel refuses, in the kernel's own words: a malformed mesh, a
    /// point or weight count that does not match it, squares that do not make a rectangle.
    #[error("{0}")]
    Invalid(Box<str>),
    /// The kernel has no T-splines (or the build has no kernel, `docs/design/kernel-layer.md` §3).
    #[error("T-splines are not supported: {0}")]
    Unsupported(Box<str>),
}
