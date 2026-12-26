//! The part of main's T-spline sheets (#38282) that waits for scx: cages of several charts and
//! their star points, point weights, squares split in two, sides attached to edges or sketch
//! curves, an opening filled and a face replaced.
//!
//! Main's data model, commands, dialogs and saved format are in the application, and this module
//! has the calls they make, in main's words and types. Each one that needs maths scx does not have
//! yet (PF6035) answers with the one refusal [`NOT_BUILT`]: nothing is built in part, and a design
//! that main saved with such a sheet opens, keeps it as saved and says so on the feature. A plain
//! cage (one chart, nothing attached) keeps what `crate::tspline` builds, asked through the same
//! calls. When scx has the sheets, this module is the one to replace.

use scx_curve::Curve;
use solidcraft_values::Vec3;

use super::{cage_lines, cage_squares, check, frame_vertices, merge, sheet, spline};
use crate::body::Body;
use crate::continuity_order::Continuity;
use crate::{KernelError, Result};
use solidcraft_kernel_api::tspline::{CageSquare, TSide, TSplineDef, TSplineError};

/// What a call that needs PF6035 is told, after "not supported yet: ". The catalogs have the whole
/// sentence in every language (`diagnostic.tspline_sheets`).
pub const NOT_BUILT: &str =
    "T-splines with star points, changed point weights, squares split in two, attached sides, a filled opening or a replaced face";

/// The most charts a T-spline's cage may have (main's limit).
pub const MAX_CHARTS: usize = 64;
/// The most charts round one star point, its valence (main's limit).
pub const MAX_VALENCE: usize = 16;
/// The most control points a cage may have (main's limit).
pub const MAX_POINTS: usize = 1 << 14;
/// The least weight an edit may give a cage point, the hidden frame points included.
pub const MIN_WEIGHT: f64 = 0.125;
/// The greatest weight an edit may give a cage point, as [`MIN_WEIGHT`].
pub const MAX_WEIGHT: f64 = 8.0;
/// The least thin band's fraction of the first cell ([`TBand::Thin`]).
pub const BAND_LEAST: f64 = 0.1;
/// The most thin band's fraction of the first cell, as [`BAND_LEAST`].
pub const BAND_MOST: f64 = 0.5;
/// The spans per region side a fill takes ([`TFill::spans`]).
pub const FILL_SPANS: std::ops::RangeInclusive<usize> = 2..=16;

/// The refusal of a cage or an edit that waits for PF6035 ([`NOT_BUILT`]).
fn not_built<T>() -> std::result::Result<T, TSplineError> {
    Err(TSplineError::Unsupported(NOT_BUILT.into()))
}

/// [`not_built`] for the calls that give a body.
fn not_built_body<T>() -> Result<T> {
    Err(KernelError::Unsupported(NOT_BUILT.into()))
}

/// Refuse a cage of several charts, or one joined to itself: the T-spline maths here is of one
/// plain grid.
pub(super) fn one_chart(ts: &TSplineDef) -> std::result::Result<(), TSplineError> {
    if ts.charts.is_empty() && ts.joins.is_empty() { Ok(()) } else { not_built() }
}

/// Refuse a cage whose points have different weights: the frame points' share of a move
/// (`edge_shares`) is worked out here for equal weights only, and with others the sheet's edge
/// would leave its edge points.
pub(super) fn equal_weights(ts: &TSplineDef) -> std::result::Result<(), TSplineError> {
    let first = ts.weights.first().copied().unwrap_or(1.0);
    if ts.weights.iter().all(|w| *w == first) { Ok(()) } else { not_built() }
}

/// The parameter points of `squares`, all in chart 0 of a cage of one chart.
pub(super) fn plain_squares(squares: &[(usize, [f64; 2])]) -> std::result::Result<Vec<[f64; 2]>, TSplineError> {
    squares.iter().map(|&(chart, at)| in_chart_0(chart).map(|()| at)).collect()
}

fn in_chart_0(chart: usize) -> std::result::Result<(), TSplineError> {
    if chart == 0 { Ok(()) } else { Err(TSplineError::Invalid(format!("no chart {chart}").into())) }
}

/// How far an attached side's change of tangent (and curvature) reaches into the sheet
/// ([`TTie::band`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TBand {
    /// The cage's own reach: about two cells in from the side at G1, three at G2.
    Spread,
    /// A thin band of this fraction of the first cell, [`BAND_LEAST`] to [`BAND_MOST`]: outside it
    /// the sheet is the saved cage's shape. Its lines must pass outside every star point's rings;
    /// where the grid leaves them no room the side is built Spread ([`TSeam::band`] is then none).
    Thin(f64),
}

/// A side's thin band as built ([`TSeam::band`]): measured, never judged.
#[derive(Clone, Debug, PartialEq)]
pub struct TBandSeam {
    /// The band's fraction of the first cell.
    pub fraction: f64,
    /// The least and the most width of the band, from the side to its inner edge, measured along
    /// the side.
    pub width: [f64; 2],
    /// The least principal radius over the band's faces; `None` where the band is flat.
    pub radius: Option<f64>,
    /// The band's inner edge on the sheet, along the side: the strip to draw lies between it and the
    /// side.
    pub inner: Vec<Vec3>,
}

/// The rounded corners a fill bends tighter than along one side ([`TSeam::tight_corners`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TTightCorners {
    /// How many there are.
    pub count: usize,
    /// The middle of the one the sheet bends tightest beside.
    pub at: Vec3,
    /// That corner's own radius.
    pub radius: f64,
    /// The sheet's least principal radius beside it, measured at stations.
    pub bend: f64,
}

/// A star point of a cage ([`stars`]): an inner corner where 3, or 5 and more,
/// charts meet.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TStar {
    /// Its control point index.
    pub point: usize,
    /// The number of charts round it: the cage lines that leave it.
    pub valence: usize,
    /// What a result should say about it, in the kernel's words: set where the ring round it is
    /// degenerate, so its tangent plane is not certified.
    pub note: Option<String>,
}

/// A side of the sheet ([`sides`]): a chart side that is not joined to another,
/// with the control points on its edge row in order along it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TSheetSide {
    /// The chart.
    pub chart: usize,
    /// Its side.
    pub side: TSide,
    /// The side of the sheet it lies on, as an attachment names it ([`sheet_run`]):
    /// the run of chart sides between two corners of the sheet, named by its lowest chart's side.
    /// Chart sides with the same `run` are one side of the sheet; on a cage of one chart each side
    /// is its own, `(0, side)`. `None` for a side that cannot be attached (a loop round a ring of
    /// charts, which has no corner).
    pub run: Option<(usize, TSide)>,
    /// The control point indices along the side, its parameter rising.
    pub points: Vec<usize>,
}

/// A side of a T-spline tied to a chain of edges of another body, or to sketch curves
/// ([`attached_sheet`]).
#[derive(Clone, Debug)]
pub struct TTie<'a, F> {
    /// The side tied.
    pub side: TSide,
    /// The chart whose side it is: 0 for a cage of one chart. On a cage of several charts, any
    /// chart side of the sheet's side names the whole of it ([`sheet_run`]).
    pub chart: usize,
    /// How it meets the faces beside the chain: G0, G1 or G2 (G0 only for curves).
    pub order: Continuity,
    /// What the side runs along.
    pub chain: TChain<'a, F>,
    /// How far its change of tangent reaches ([`TBand`]). A thin band at Touch is none.
    pub band: TBand,
}

/// What a tied side runs along ([`TTie::chain`]): a chain of a body's edges, or sketch curves.
#[derive(Clone, Debug)]
pub enum TChain<'a, F> {
    /// A chain of edges of another body.
    Edges {
        /// The body whose edges the side meets.
        target: &'a F,
        /// Points on the chain's edges, one or more per edge, found as the nearest edges as Patch's
        /// are.
        edges: Vec<Vec3>,
        /// Edges with two faces whose continued face is pinned: a point on the edge and a point on
        /// the face to continue. Edges not listed continue the face the cage points away from.
        pins: Vec<(Vec3, Vec3)>,
        /// Edges of the chain with their own order (per-edge orders): an index into `edges`, the
        /// pick whose edge it is (found as the chain finds it), and how the side meets the faces
        /// beside that edge. Edges not listed take the tie's order; an index past `edges`, and two
        /// orders on one edge, are refused. The side is eased from one order to the next over
        /// about one cage square, ending on a cage line, so the two meet smoothly (C2).
        orders: Vec<(usize, Continuity)>,
    },
    /// Sketch curves, planar or 3D, in any order and either way round, put end to end by the
    /// kernel. A curve has no faces beside it, so the side meets them at G0 only.
    Curves(Vec<TCurve>),
}

/// A picked sketch curve a side runs along ([`TChain::Curves`]).
#[derive(Clone, Debug, PartialEq)]
pub struct TCurve {
    /// How a refusal names it, such as "curve `s2` of Sketch1".
    pub label: String,
    /// Its exact pieces in order along it, each a curve on its interval, each running on
    /// from where the one before ends.
    pub pieces: Vec<(Curve, [f64; 2])>,
}

/// `s` with its first letter in capitals: a [`TCurve::label`] (or a side's name) that starts a
/// sentence of a refusal, worded the same by the kernel and by the document.
#[must_use]
pub fn sentence(s: &str) -> String {
    let mut chars = s.chars();
    match chars.next() {
        Some(first) => first.to_uppercase().chain(chars).collect(),
        None => String::new(),
    }
}

/// A change of picked cage points' weights ([`weighted`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TWeightChange<'a> {
    /// Every picked point's weight times this factor (positive, finite).
    By(f64),
    /// Each picked point's new weight, one per pick in order (positive, finite).
    To(&'a [f64]),
}

/// A cage's weights after a change ([`weighted`]).
#[derive(Clone, Debug, PartialEq)]
pub struct TReweighted {
    /// Every control point's weight, in point order: the picked points' new ones, the hidden frame
    /// points' after their share, every other as it was.
    pub weights: Vec<f64>,
    /// The hidden frame points that took a share, each with its new place: a frame point's weight
    /// and place change together so the sheet's edge follows its edge points. Every other point
    /// keeps its place.
    pub moved: Vec<(usize, Vec3)>,
}

/// The factors picked cage points' weights may be scaled by ([`weight_range`]):
/// every factor from `min` to `max` keeps every weight the change gives within [`MIN_WEIGHT`] to
/// [`MAX_WEIGHT`] and the sheet's star faces well formed. `0 < min <= 1 <= max`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TWeightRange {
    /// The smallest safe factor.
    pub min: f64,
    /// The largest safe factor.
    pub max: f64,
}

/// How an attached side meets its chain, as measured at stations ([`TAttached::seams`]).
#[derive(Clone, Debug, PartialEq)]
pub struct TSeam {
    /// The chart of the side's name: the lowest chart of the sheet's side it ties
    /// ([`sheet_run`]), 0 on a cage of one chart.
    pub chart: usize,
    /// The side, of that chart.
    pub side: TSide,
    /// Whether every edge of the chain is met exactly at the order asked (the neighbour's own
    /// field); otherwise the order holds at the stations and the worst values below are measured.
    pub exact: bool,
    /// The largest gap measured between the sheet and the chain.
    pub gap: f64,
    /// The largest angle measured between the normals across the chain, radians, outside the
    /// eases where the order changes from one edge to the next (those are `ease_angle`).
    pub angle: f64,
    /// The largest jump measured of the normal curvature across the chain, outside the eases.
    pub curvature: f64,
    /// Where edges of the chain have their own orders ([`TChain::Edges`]'s `orders`), the
    /// largest angle between the normals measured inside the eases between them, radians: each
    /// edge's own order holds from its ease's far end on. 0 on a side of one order.
    pub ease_angle: f64,
    /// The largest jump of the normal curvature measured inside the eases, as `ease_angle`.
    pub ease_curvature: f64,
    /// Where the side runs across a join of two charts (a cage of several charts): the largest
    /// difference of the two charts' strips where they meet, before the kernel made them one, when
    /// it is past the sheet's tolerance (`exact` is then false); 0 within it, and on a side with no
    /// join.
    pub join_mismatch: f64,
    /// At how many lines of the grid the sheet's points beside the side lie back over the faces it is
    /// attached to, and at how many it was read: there the sheet leaves the faces as its order asks and
    /// turns back sharply, so it folds or nearly does. `[0, _]` where it leaves them everywhere.
    pub turned_back: [usize; 2],
    /// A fill's rounded corners along the side that lie inside one square of its grid and beside which
    /// the sheet bends tighter than the corner itself; `None` where there is none, and on an attached
    /// or replacing sheet, where it is not asked.
    pub tight_corners: Option<TTightCorners>,
    /// The side's thin band as built: its width and tightest radius, and its inner edge. `None` for
    /// a Spread side, one at Touch, and one whose thin band does not fit the grid (built Spread).
    pub band: Option<TBandSeam>,
}

/// The face an attached edge with two faces continues, for the cage editor's flip widget.
#[derive(Clone, Debug, PartialEq)]
pub struct TFlip {
    /// The chart of the name of the side whose chain holds the edge ([`TSeam::chart`]).
    pub chart: usize,
    /// The side whose chain holds the edge, of that chart.
    pub side: TSide,
    /// The middle of the edge: where the widget sits, and the edge point a pin names.
    pub at: Vec3,
    /// The unit direction from `at` into the face continued (in its tangent plane, across the edge).
    pub into: Vec3,
    /// A point on the face continued, and one on the other face: what a pin names.
    pub faces: [Vec3; 2],
    /// Whether the choice is pinned rather than automatic.
    pub pinned: bool,
}

/// A T-spline sheet with its attached sides ([`attached_sheet`]).
#[derive(Clone, Debug)]
pub struct TAttached<F> {
    /// The sheet.
    pub form: F,
    /// The cage as fitted: `ts` after the attachment rule, with its locked points moved onto the
    /// chains.
    pub cage: TSplineDef,
    /// Whether each of `cage`'s points is locked by an attachment: the frame and edge rows of every
    /// attached side, and the first inner row of a Spread side at G2 (a thin side's tangent handle).
    pub locked: Vec<bool>,
    /// The cage the sheet is built from: `cage` with the thin bands' lines and its locked rows fitted
    /// at every order (what Detach keeps, so the shape is kept); `cage` itself with no thin band.
    pub banded: TSplineDef,
    /// One per attached side, in the order of the ties.
    pub seams: Vec<TSeam>,
    /// One per attached edge with two faces, at G1 and up.
    pub flips: Vec<TFlip>,
}

/// A parameter direction: along s or along t.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TDir {
    /// Along s: a line of constant t (a row).
    S,
    /// Along t: a line of constant s (a column).
    T,
}

/// A grid line the kernel added to close a cage to analysis-suitability before the attachment rule
/// ([`TRuled::closed`]): in chart `chart`, running `along` at the value `at` of the other parameter,
/// over `range` along it. Its points are placed by the split rule, so the sheet moves slightly there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TAddedLine {
    /// The chart it is in.
    pub chart: usize,
    /// The parameter it runs along.
    pub along: TDir,
    /// The value of the other parameter on it.
    pub at: f64,
    /// Where it runs, along it.
    pub range: [f64; 2],
}

/// A cage's net as its editor reads it ([`net`]): everything about it from one
/// build of the T-spline.
#[derive(Clone, Debug, PartialEq)]
pub struct TNet {
    /// The cage's lines, as [`cage_lines`] gives them.
    pub lines: Vec<[usize; 2]>,
    /// The cage's squares, as [`cage_squares`] gives them.
    pub squares: Vec<CageSquare>,
    /// Whether each control point is a frame point, as [`frame_vertices`] says.
    pub frame: Vec<bool>,
    /// The star points, as [`stars`] gives them.
    pub stars: Vec<TStar>,
    /// The sheet's sides, as [`sides`] gives them.
    pub sides: Vec<TSheetSide>,
}

/// A cage refined for the attachment rule ([`attach_rule`]).
#[derive(Clone, Debug, PartialEq)]
pub struct TRuled {
    /// The cage refined.
    pub cage: TSplineDef,
    /// The lines added first to close the cage to analysis-suitability, in the order they were
    /// added: none when it was suitable already.
    pub closed: Vec<TAddedLine>,
    /// The star points whose rings the closure split first, where a line it carried would have
    /// crossed them: once per ring split, as control point indices of `cage`. None on a cage
    /// without star points.
    pub round_star: Vec<usize>,
}

/// A cage split in four where asked ([`split`]), with what the split did besides
/// its crosses.
#[derive(Clone, Debug, PartialEq)]
pub struct TSplit {
    /// The cage split.
    pub cage: TSplineDef,
    /// The star points whose rings were split, because a square asked for lay in them: once per
    /// ring split, as control point indices of `cage`. None when no square lay in a star point's
    /// rings.
    pub round_star: Vec<usize>,
    /// The lines added to close the cage to analysis-suitability after a ring split, in the order
    /// they were added: their points sit by the split rule. None without a ring split.
    pub closed: Vec<TAddedLine>,
}

/// Which way [`split_in_two`] cuts each picked square: along or across the row
/// the picked squares make. A square's row runs the way its picked neighbours lie (beside it in its
/// chart or across a join), and a square with none runs along its longer pair of sides, measured on
/// the cage. A block (two squares wide or more, an L) is cut one way throughout, by its longer
/// direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TRowCut {
    /// Along the row: a row of squares beside an edge gains one row of points parallel to it.
    Lengthwise,
    /// Across the row: each square cut from one of its long sides to the other.
    Crosswise,
}

/// An opening to fill ([`fill`]): the closed
/// loops of a body's edges round it, its rim and any holes in it, picked by points on them, laid
/// out as a cage, started smooth inside and met at its edges.
#[derive(Clone, Debug)]
pub struct TFill<'a, F> {
    /// The body the rim's edges are on.
    pub target: &'a F,
    /// Points on the opening's edges, one or more per edge, in any order: each picks the edge
    /// nearest it. The edges must make closed loops round one opening: its rim, and any holes in
    /// it, which the kernel tells apart by how the loops nest.
    pub edges: Vec<Vec3>,
    /// How the fill meets the faces beside every edge not in `orders`: G0, G1 or G2.
    pub order: Continuity,
    /// Edges with their own order: an index into `edges`, the pick whose edge it is, and the order.
    /// An index past `edges`, an edge given two orders, and an edge off the rim are refused.
    pub orders: Vec<(usize, Continuity)>,
    /// The spans per region side, in [`FILL_SPANS`].
    pub spans: usize,
    /// The cage's degree: 3, or 1 (G0 only).
    pub degree: usize,
    /// Sew the fill into `target` (true) or keep it as a body of its own.
    pub join: bool,
    /// A saved fill to build again: its cage and its offsets from the start. `None` for a new fill.
    pub saved: Option<TFillSaved<'a>>,
    /// Marks on the opening's edges, each made a vertex of the layout of its class: a corner (a
    /// turn of the grid where the rim runs on smoothly), or a corner made straight.
    pub marks: Vec<TRimMark>,
}

/// A mark on an edge of an opening to fill ([`TFill::marks`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TRimMark {
    /// A point on the edge: the edge nearest it, the mark at its point nearest it.
    pub at: Vec3,
    /// What the mark makes of its place.
    pub class: TMarkClass,
}

/// What a rim mark makes of its place ([`TRimMark::class`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TMarkClass {
    /// A corner of the layout where the rim turns; where it runs on smoothly, a turn of the grid (a
    /// split point there).
    Corner,
    /// A corner made straight.
    Straight,
}

/// A saved fill ([`TFill::saved`]): the cage as saved, in the targets' coordinates,
/// and one offset per free point of the start on its grid, in point order. Each free point is
/// rebuilt as the start plus its offset, every other point and every weight kept; the locked points
/// are fitted to the rim again.
#[derive(Clone, Copy, Debug)]
pub struct TFillSaved<'a> {
    /// The cage as saved: of the rim's layout (its charts and sides), its grid as the layout made
    /// it or as edits and their rebase ([`fill_rebase`]) left it.
    pub cage: &'a TSplineDef,
    /// One displacement per free point of the start ([`TFilled::free`]), in point order.
    pub offsets: &'a [Vec3],
}

/// The kind of layout a Fill made ([`TFillLayout::family`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TFillFamily {
    /// No corner: a square in the middle with four round it.
    OGrid,
    /// One corner.
    CornerRing,
    /// Two corners.
    Lens,
    /// So many corners round one star point.
    Fan(usize),
    /// Four corners: one chart.
    OneChart,
    /// Cut into so many pieces, each a fan.
    Cut(usize),
    /// One hole: a ring of regions round it.
    Ring,
    /// More holes: two pieces round them, laid out as so many fans.
    Pieces(usize),
}

/// How a Fill laid its cage out ([`TFilled::layout`]), for its reply and the canvas's markers.
/// Points are in the targets' coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct TFillLayout {
    /// The kind of layout.
    pub family: TFillFamily,
    /// The cage's charts, one per region.
    pub charts: usize,
    /// The star points: each control point's place and its valence.
    pub stars: Vec<(Vec3, usize)>,
    /// The rim's corners, in loop order.
    pub corners: Vec<Vec3>,
    /// The split points that lie on a vertex of the rim, in loop order. Split points inside an edge
    /// are counted in `splits` only: the kernel does not give their places.
    pub split_vertices: Vec<Vec3>,
    /// The number of split points.
    pub splits: usize,
    /// Every split point's place, a turn of the grid a mark made among them, in loop order: on a
    /// vertex of the rim its point, inside an edge the edge's point at the layout's place (for
    /// display: a converted conic's is near it).
    pub split_points: Vec<Vec3>,
    /// The reflex vertices of the rim passed inside a region's side.
    pub passed_reflex: Vec<Vec3>,
    /// The corners where the walls lean so the fill only touches right at the corner, with the
    /// order it holds there.
    pub degenerate_corners: Vec<(Vec3, Continuity)>,
    /// The sheet's sides, one per run of the layout, each with the edges it meets.
    pub sides: Vec<TFillSide>,
}

/// A side of a filled or replacing sheet ([`TFillLayout::sides`]): how it meets its edges.
#[derive(Clone, Debug, PartialEq)]
pub struct TFillSide {
    /// The chart of the side's name: its run's lowest chart.
    pub chart: usize,
    /// That chart's side.
    pub side: TSide,
    /// Every chart side it runs along, its own name among them.
    pub parts: Vec<(usize, TSide)>,
    /// The highest order among its edges.
    pub order: Continuity,
    /// The edges it meets, in order along it: each the edge's point at the middle of its interval
    /// and the order it is met at. An edge a mark cuts is listed once per piece.
    pub edges: Vec<(Vec3, Continuity)>,
}

/// A filled opening ([`fill`]).
#[derive(Clone, Debug)]
pub struct TFilled<F> {
    /// With [`TFill::join`], the target with the fill sewn in, its history over the target (the
    /// target's faces kept, the fill's generated, each split rim edge's pieces from it); else the
    /// fill alone, a body of its own.
    pub form: F,
    /// Whether the fill was sewn into the target.
    pub joined: bool,
    /// Whether `form` is a closed solid.
    pub closed: bool,
    /// The cage as fitted: the start (or the saved fill rebuilt) with its locked points on the rim.
    pub cage: TSplineDef,
    /// The start's point for each of `cage`'s points: what the offsets are taken from.
    pub start: Vec<Vec3>,
    /// Whether each of `cage`'s points is free: its offset is saved. The rest are locked by the rim
    /// or hidden frame points.
    pub free: Vec<bool>,
    /// One offset per free point, in point order: zero for a new fill.
    pub offsets: Vec<Vec3>,
    /// Whether each of `cage`'s points is locked by the rim.
    pub locked: Vec<bool>,
    /// How each side of the sheet meets the rim, one per run of the layout.
    pub seams: Vec<TSeam>,
    /// A place where the sheet turns over on itself; `None` where it does nowhere.
    pub turned_over: Option<Vec3>,
    /// With [`TFill::join`], each rim edge the fill split (the target's edge index) with its pieces'
    /// edge indices in `form`, in increasing parameter along the edge.
    pub pieces: Vec<(usize, Vec<usize>)>,
    /// The layout.
    pub layout: TFillLayout,
}

/// A face to replace with a T-spline sheet ([`replace`]): laid out on the face's
/// loops, fitted to the face, met at its edges and sewn back
/// into the body in the face's place.
#[derive(Clone, Debug)]
pub struct TReplace<'a, F> {
    /// The body.
    pub target: &'a F,
    /// The face, by its index among the body's faces.
    pub face: usize,
    /// How the sheet meets the faces beside every edge not in `orders`; `None` as the old face met
    /// them (G1 where it met its neighbour smoothly, G0 elsewhere).
    pub order: Option<Continuity>,
    /// Edges of the face with their own order: each by its index among the body's edges. An edge
    /// the face's loops do not hold, and two orders on one edge, are refused.
    pub orders: Vec<(usize, Continuity)>,
    /// The spans per region side, in [`FILL_SPANS`].
    pub spans: usize,
    /// The cage's degree: 3, or 1.
    pub degree: usize,
    /// A saved replacement to build again: its cage and its offsets from the start (the start and
    /// fit on that cage's grid). `None` for a new one.
    pub saved: Option<TFillSaved<'a>>,
}

/// How closely a replacing sheet follows the old face, in the targets' units (mm):
/// the distance from the sheet to its foot on the old face's surface, measured at stations.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TReplaceFit {
    /// The largest distance measured.
    pub worst: f64,
    /// The mean of the distances measured.
    pub mean: f64,
    /// The stations measured.
    pub stations: usize,
    /// The stations left out: where the face's parameters fold, or the foot is not settled or off
    /// the face.
    pub left_out: usize,
}

/// A face replaced ([`replace`]): the sheet sewn in as a fill joined
/// ([`TFilled`], its history the face gone and the sheet's faces generated), and the fit.
#[derive(Clone, Debug)]
pub struct TReplaced<F> {
    /// The body with the sheet sewn in, its cage, start, offsets and layout.
    pub filled: TFilled<F>,
    /// How closely the sheet follows the old face.
    pub fit: TReplaceFit,
}

/// A fill's cage after an edit of its grid, rebased ([`fill_rebase`]): the
/// absolute points kept, the start solved on the new grid, the offsets taken from it.
#[derive(Clone, Debug, PartialEq)]
pub struct TFillRebased {
    /// The edited cage closed under its sides' attach rule: the cage to save.
    pub cage: TSplineDef,
    /// The start's point for each of `cage`'s points.
    pub start: Vec<Vec3>,
    /// Whether each of `cage`'s points is free.
    pub free: Vec<bool>,
    /// One offset per free point, in point order: its absolute point less the start's.
    pub offsets: Vec<Vec3>,
    /// The lines the rule added first to close the cage to analysis-suitability.
    pub closed: Vec<TAddedLine>,
    /// The star points whose rings the closure split first.
    pub round_star: Vec<usize>,
}

/// A flat polygon of `n` sides, one star point of `n` charts: waits for PF6035.
///
/// # Errors
/// [`NOT_BUILT`].
pub fn polygon_cage(_n: usize, _size: [f64; 2], _spans: usize, _degree: usize) -> std::result::Result<TSplineDef, TSplineError> {
    not_built()
}

/// The star points of `ts`: a cage of one chart has none.
///
/// # Errors
/// As [`check`].
pub fn stars(ts: &TSplineDef) -> std::result::Result<Vec<TStar>, TSplineError> {
    check(ts).map(|_| Vec::new())
}

/// The sides of the sheet `ts` makes: the four of a cage of one chart, in the order S0, S1, T0, T1,
/// each with the control points on the cage's edge there.
///
/// # Errors
/// As [`check`].
pub fn sides(ts: &TSplineDef) -> std::result::Result<Vec<TSheetSide>, TSplineError> {
    let spline = spline(ts)?;
    let mesh = spline.mesh();
    // The hidden frame lines outside the cage's edge: one each side of a cubic, none of a linear.
    let [hs, ht] = spline.degree().map(|d| d.saturating_sub(1) / 2);
    let (i1, j1) = (mesh.s_knots().len().saturating_sub(1 + hs), mesh.t_knots().len().saturating_sub(1 + ht));
    let column = |i: usize| (ht..=j1).filter_map(|j| mesh.vertex_at(i, j)).collect::<Vec<usize>>();
    let row = |j: usize| (hs..=i1).filter_map(|i| mesh.vertex_at(i, j)).collect::<Vec<usize>>();
    Ok([(TSide::S0, column(hs)), (TSide::S1, column(i1)), (TSide::T0, row(ht)), (TSide::T1, row(j1))]
        .into_iter()
        .map(|(side, points)| TSheetSide { chart: 0, side, run: Some((0, side)), points })
        .collect())
}

/// The name of the side of the sheet that chart `chart`'s side `side` lies on: itself, on a cage of
/// one chart.
///
/// # Errors
/// As [`check`]; a chart the cage does not have.
pub fn sheet_run(ts: &TSplineDef, chart: usize, side: TSide) -> std::result::Result<(usize, TSide), TSplineError> {
    check(ts)?;
    in_chart_0(chart)?;
    Ok((0, side))
}

/// The net of `ts`: its lines, squares, frame points, star points and sheet sides, each as its own
/// call gives it.
///
/// # Errors
/// As [`check`].
pub fn net(ts: &TSplineDef) -> std::result::Result<TNet, TSplineError> {
    Ok(TNet { lines: cage_lines(ts)?, squares: cage_squares(ts)?, frame: frame_vertices(ts)?, stars: stars(ts)?, sides: sides(ts)? })
}

/// The picked control points' weights changed: waits for PF6035.
///
/// # Errors
/// [`NOT_BUILT`]; as [`check`].
pub fn weighted(ts: &TSplineDef, _picks: &[usize], _change: TWeightChange<'_>) -> std::result::Result<TReweighted, TSplineError> {
    check(ts)?;
    not_built()
}

/// The factors the picked control points' weights may be scaled by: waits for PF6035.
///
/// # Errors
/// [`NOT_BUILT`]; as [`check`].
pub fn weight_range(ts: &TSplineDef, _picks: &[usize]) -> std::result::Result<TWeightRange, TSplineError> {
    check(ts)?;
    not_built()
}

/// Squares cut in two instead of four: waits for PF6035.
///
/// # Errors
/// [`NOT_BUILT`]; as [`check`].
pub fn split_in_two(ts: &TSplineDef, _squares: &[(usize, [f64; 2])], _cut: TRowCut) -> std::result::Result<TSplit, TSplineError> {
    check(ts)?;
    not_built()
}

/// [`merge`], then the rule for the attached `sides`: with none attached, the merge alone.
///
/// # Errors
/// As [`merge`]; [`NOT_BUILT`] with a side attached.
pub fn merge_ruled(
    ts: &TSplineDef,
    squares: &[(usize, [f64; 2])],
    sides: &[(usize, TSide, Continuity)],
) -> std::result::Result<TRuled, TSplineError> {
    if !sides.is_empty() {
        return not_built();
    }
    Ok(TRuled { cage: merge(ts, squares)?, closed: Vec::new(), round_star: Vec::new() })
}

/// `ts` refined so each of `sides` can be attached at its order: with none, `ts` itself.
///
/// # Errors
/// As [`check`]; [`NOT_BUILT`] with a side to attach.
pub fn attach_rule(ts: &TSplineDef, sides: &[(usize, TSide, Continuity)]) -> std::result::Result<TRuled, TSplineError> {
    let cage = check(ts)?;
    if !sides.is_empty() {
        return not_built();
    }
    Ok(TRuled { cage, closed: Vec::new(), round_star: Vec::new() })
}

/// Whether each control point of `ts` is locked by the attached `sides`: with none, no point is.
///
/// # Errors
/// As [`check`]; [`NOT_BUILT`] with a side attached.
pub fn locked(ts: &TSplineDef, sides: &[(usize, TSide, Continuity)]) -> std::result::Result<Vec<bool>, TSplineError> {
    check(ts)?;
    if sides.is_empty() { Ok(vec![false; ts.points.len()]) } else { not_built() }
}

/// [`sheet`], with the notes on its star points: a cage of one chart has none.
///
/// # Errors
/// As [`sheet`].
pub fn sheet_noted(ts: &TSplineDef, one_face: bool) -> Result<(Body, Vec<String>)> {
    sheet(ts, one_face).map(|body| (body, Vec::new()))
}

/// `ts` with its sides tied to edge chains or sketch curves: waits for PF6035.
///
/// # Errors
/// [`NOT_BUILT`].
pub fn attached_sheet(_ts: &TSplineDef, _ties: &[TTie<'_, Body>]) -> Result<TAttached<Body>> {
    not_built_body()
}

/// An opening filled with a T-spline sheet: waits for PF6035.
///
/// # Errors
/// [`NOT_BUILT`].
pub fn fill(_fill: &TFill<'_, Body>) -> Result<TFilled<Body>> {
    not_built_body()
}

/// A fill's cage after an edit of its grid: waits for PF6035.
///
/// # Errors
/// [`NOT_BUILT`].
pub fn fill_rebase(_fill: &TFill<'_, Body>, _cage: &TSplineDef) -> Result<TFillRebased> {
    not_built_body()
}

/// A face replaced by a T-spline sheet: waits for PF6035.
///
/// # Errors
/// [`NOT_BUILT`].
pub fn replace(_replace: &TReplace<'_, Body>) -> Result<TReplaced<Body>> {
    not_built_body()
}

/// [`fill_rebase`] for a replacement: waits for PF6035.
///
/// # Errors
/// [`NOT_BUILT`].
pub fn replace_rebase(_replace: &TReplace<'_, Body>, _cage: &TSplineDef) -> Result<TFillRebased> {
    not_built_body()
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::super::{edge_shares, flat_cage, split};
    use super::*;
    use solidcraft_kernel_api::tspline::{TChart, TJoin};

    /// A cage of one chart answers main's calls from the plain maths: its four sides with the
    /// points on the cage's edge, no star point, itself under the rule of no attached side.
    #[test]
    fn a_plain_cage_answers_the_new_calls() {
        let ts = flat_cage([10.0, 10.0], [2, 3], 3).unwrap();
        let net = net(&ts).unwrap();
        assert_eq!(
            net.sides.iter().map(|s| (s.side, s.points.len())).collect::<Vec<_>>(),
            vec![(TSide::S0, 4), (TSide::S1, 4), (TSide::T0, 3), (TSide::T1, 3)]
        );
        let hidden = frame_vertices(&ts).unwrap();
        for (side, at) in [(0, 0.0), (1, 10.0)] {
            assert!(net.sides[side].points.iter().all(|&k| (ts.points[k].x - at).abs() < 1e-12 && !hidden[k]), "{:?}", net.sides[side]);
        }
        assert!(net.stars.is_empty());
        assert_eq!(sheet_run(&ts, 0, TSide::T1).unwrap(), (0, TSide::T1));
        assert!(sheet_run(&ts, 5, TSide::T1).unwrap_err().to_string().contains("no chart 5"));
        assert_eq!(attach_rule(&ts, &[]).unwrap().cage, check(&ts).unwrap());
        assert_eq!(locked(&ts, &[]).unwrap(), vec![false; ts.points.len()]);
    }

    /// Everything that waits for scx is refused with the one message, never built in part: a cage
    /// of two charts, a side attached, a weight changed, a square cut in two, a polygon, and a move
    /// on a cage of unequal weights (main's saved designs may hold one; its sheet itself is built).
    #[test]
    fn what_waits_for_scx_is_refused_by_name() {
        let ts = flat_cage([10.0, 10.0], [2, 2], 3).unwrap();
        let mut two = ts.clone();
        two.charts.push(TChart { s: vec![None; ts.s.len()], t: ts.t.iter().copied().map(Some).collect(), runs: ts.runs.clone() });
        two.joins.push(TJoin { a: (0, TSide::S1), b: (1, TSide::S0) });
        let mut heavy = ts.clone();
        let inner = frame_vertices(&ts).unwrap().iter().position(|hidden| !hidden).unwrap();
        heavy.weights[inner] = 2.0;
        let square = (0, cage_squares(&ts).unwrap()[0].at);
        assert!(check(&heavy).is_ok() && split(&heavy, &[square]).is_ok(), "the cage itself is read and split");
        let mut moves = vec![Vec3::ZERO; heavy.points.len()];
        let side = [(0, TSide::S0, Continuity::G0)];
        let refused = [
            check(&two).err(),
            stars(&two).err(),
            split(&two, &[square]).err(),
            edge_shares(&heavy, &mut moves).err(),
            polygon_cage(5, [40.0, 30.0], 3, 3).err(),
            weighted(&ts, &[inner], TWeightChange::By(2.0)).err(),
            weight_range(&ts, &[inner]).err(),
            split_in_two(&ts, &[square], TRowCut::Lengthwise).err(),
            attach_rule(&ts, &side).err(),
            locked(&ts, &side).err(),
        ];
        for (k, e) in refused.into_iter().enumerate() {
            assert_eq!(e, Some(TSplineError::Unsupported(NOT_BUILT.into())), "call {k}");
        }
        assert_eq!(moves, vec![Vec3::ZERO; heavy.points.len()], "a refused move moves nothing");
        assert!(matches!(sheet(&two, true), Err(KernelError::Unsupported(why)) if why == NOT_BUILT));
    }
}
