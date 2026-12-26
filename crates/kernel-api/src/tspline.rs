//! T-splines: a sheet shaped by a cage of control points on a T-mesh, whose squares
//! split and merge one at a time. The interface owns the T-spline's plain form ([`TSplineDef`]: the
//! knot values of its grid lines, the runs of grid edges on them, one control point and weight per
//! grid vertex), so the application saves and edits a T-spline without naming a kernel's T-spline
//! type. A cage may be several charts, rectangles of grid lines glued side to side
//! ([`TSplineDef::charts`], [`TSplineDef::joins`]): the form is main's (#38282), the maths of such a
//! cage is scx's to come (`tspline/sheets.rs` of `solidcraft_kernel`).
//! The cage maths and the sheet are the kernel's (`solidcraft_kernel::tspline` on the port,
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
/// `s`, `t` and `runs` are chart 0's; a cage of one chart has no `charts` and no `joins`.
#[derive(Clone, Debug, PartialEq)]
pub struct TSplineDef {
    /// The degrees along s and t (odd).
    pub degree: [usize; 2],
    /// The knot values of chart 0's columns, ascending.
    pub s: Vec<f64>,
    /// The knot values of chart 0's rows, ascending.
    pub t: Vec<f64>,
    /// Chart 0's grid edges present, as runs along lines (the outer rectangle among them). A kernel
    /// gives back the maximal runs, columns first (each column from s's first line, its runs in
    /// order), then rows.
    pub runs: Vec<TRun>,
    /// One control point per point of the cage, in the order the points first appear: chart 0's
    /// grid vertices in its T-mesh's vertex order (row by row), then each further chart's not
    /// listed yet (a point on a join is one point, listed once). For one chart, one per grid vertex.
    pub points: Vec<Vec3>,
    /// One positive weight per control point.
    pub weights: Vec<f64>,
    /// The charts after the first: chart `k + 1` is `charts[k]`. Empty for a cage of one chart.
    pub charts: Vec<TChart>,
    /// The joins gluing the charts' sides. Empty for a cage of one chart.
    pub joins: Vec<TJoin>,
}

/// A chart of a T-spline's cage after the first ([`TSplineDef::charts`]): a rectangle of grid lines
/// of its own. A knot value is `None` where it is carried from a lower chart through a join (the
/// kernel derives it, and gives it back as `None`); each chart keeps its first line's value each
/// way.
#[derive(Clone, Debug, PartialEq)]
pub struct TChart {
    /// The knot values of its columns, ascending where given.
    pub s: Vec<Option<f64>>,
    /// The knot values of its rows, ascending where given.
    pub t: Vec<Option<f64>>,
    /// Its grid edges present, as [`TSplineDef::runs`] are.
    pub runs: Vec<TRun>,
}

/// A join ([`TSplineDef::joins`]): chart `a.0`'s whole side `a.1` glued to chart `b.0`'s whole side
/// `b.1`, chart 0 being the definition's own grid. The lines crossing one side are the lines
/// crossing the other, in order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct TJoin {
    /// One chart and its side.
    pub a: (usize, TSide),
    /// The other chart and its side.
    pub b: (usize, TSide),
}

/// A side of a T-spline's parameter rectangle: `S0` is s's first line, `S1` its last, `T0` and `T1`
/// the same for t.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum TSide {
    /// s = s's first line.
    S0,
    /// s = s's last line.
    S1,
    /// t = t's first line.
    T0,
    /// t = t's last line.
    T1,
}

/// A square of a T-spline's cage (`solidcraft_kernel::tspline::cage_squares`).
#[derive(Clone, Debug, PartialEq)]
pub struct CageSquare {
    /// The parameter point at its middle, in its chart's parameters: what `solidcraft_kernel::tspline::split`
    /// and `solidcraft_kernel::tspline::merge` take with [`CageSquare::chart`].
    pub at: [f64; 2],
    /// The surface's point there.
    pub point: Vec3,
    /// Its outline as control point indices, in order round it (its corners and any T-junction
    /// points on its sides).
    pub outline: Vec<usize>,
    /// The chart it is in: 0 for a cage of one chart.
    pub chart: usize,
    /// The star point in whose rings it lies (the lowest, when several), as a control point index:
    /// a square of a cluster, which splits and merges as its cluster's rings. `None` elsewhere.
    pub star: Option<usize>,
}

/// Why a kernel does not answer a T-spline call.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum TSplineError {
    /// A T-spline or an edit the kernel refuses, in the kernel's own words: a malformed mesh, a
    /// point or weight count that does not match it, squares that do not make a rectangle.
    #[error("{0}")]
    Invalid(Box<str>),
    /// A T-spline or an edit this kernel does not build yet: told by name, never built in part.
    #[error("not supported yet: {0}")]
    Unsupported(Box<str>),
}
