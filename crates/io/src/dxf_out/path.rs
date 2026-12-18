//! Bounded conversion of borrowed planar paths to DXF geometry.
//!
//! Admission precedes recognition and fitting. A failed conversion returns no partial path;
//! piece errors always refer to the original input, including after arc splitting or fitting.

use solidcraft_geom::MAX_FIT_PIECES;
use solidcraft_geom::prelude::*;
use solidcraft_kernel::dxf::export as geometry;
use solidcraft_values::{Loop2, Seg2, Vec2};

use super::DxfShape;
use crate::{IoError, Result};

/// A borrowed sequence of planar pieces, optionally carrying the caller's closed-loop intent.
/// This is not a certificate of continuity or topology. Whole-circle recognition uses geom's
/// bounded angular rounding cells, not bitwise endpoint identity. Polyline joins require
/// equal stored endpoints and otherwise emit separate open runs without filling or snapping.
#[derive(Clone, Copy, Debug)]
pub enum DxfPath<'a> {
    Open(&'a [Seg2]),
    /// Permit whole-loop recognition and an explicit closing flag when demonstrated.
    /// This does not certify or repair the input topology; recognition has the policies above.
    Closed(&'a Loop2),
}

/// How a path's curves are represented in the DXF file.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DxfPathStyle {
    /// Keep analytic curves and the original polynomial or rational spline controls.
    Exact,
    /// Collect consecutive lines and circular arcs into polylines with signed bulges.
    Polyline,
    /// Fit free-form pieces with lines and arcs within `tolerance_mm` first.
    Arcs { tolerance_mm: f64 },
}

impl DxfPathStyle {
    /// The kernel's style; an arc tolerance that is not finite and positive is refused.
    fn kernel(self) -> Result<geometry::PathStyle> {
        Ok(match self {
            DxfPathStyle::Exact => geometry::PathStyle::Exact,
            DxfPathStyle::Polyline => geometry::PathStyle::Polyline,
            DxfPathStyle::Arcs { tolerance_mm } => {
                // The writer's precision is 1e-9 mm: a finer tolerance cannot be written.
                if !(tolerance_mm.is_finite() && tolerance_mm >= 1e-9) {
                    return Err(invalid("arc fitting tolerance must be finite and at least 1e-9 mm"));
                }
                let tolerance = scx_num::units::Resolution::new(scx_num::units::Length::from_mm(tolerance_mm))
                    .ok_or_else(|| invalid("arc fitting tolerance must be finite and positive"))?;
                geometry::PathStyle::Arcs { tolerance }
            }
        })
    }
}

/// A point as scx's.
pub(super) fn xp(v: Vec2) -> scx_num::vector2d::Point2 {
    scx_num::vector2d::Point2::new(v.x, v.y)
}

/// A vector as scx's.
pub(super) fn xv(v: Vec2) -> scx_num::vector2d::Vec2 {
    scx_num::vector2d::Vec2::new(v.x, v.y)
}

/// scx's point as SolidCraft's.
pub(super) fn vp(p: scx_num::vector2d::Point2) -> Vec2 {
    Vec2::new(p.x, p.y)
}

/// scx's vector as SolidCraft's.
pub(super) fn vv(p: scx_num::vector2d::Vec2) -> Vec2 {
    Vec2::new(p.x, p.y)
}

/// A piece as scx's loose segment; a Bézier of a degree scx does not hold is refused, naming it.
fn scx_seg(seg: &Seg2, piece: Piece) -> Result<geometry::Seg2> {
    use geometry::Seg2 as X;
    Ok(match *seg {
        Seg2::Line { a, b } => X::Line { a: xp(a), b: xp(b) },
        Seg2::Arc { center, radius, start, sweep } => X::Arc { centre: xp(center), radius, start, sweep },
        Seg2::Cubic { p0, p1, p2, p3 } => X::Cubic { p0: xp(p0), p1: xp(p1), p2: xp(p2), p3: xp(p3) },
        Seg2::Conic { a, apex, b, w } => X::Conic { a: xp(a), apex: xp(apex), b: xp(b), w },
        Seg2::Bezier { n, p } => {
            // The stored degree is checked before the points are read: lower degrees have their
            // own pieces, and one past the storage would be clamped to the points there are.
            if !(4..=solidcraft_values::MAX_BEZIER_CTRL - 1).contains(&usize::from(n)) {
                return Err(piece.invalid(format_args!("unsupported Bezier degree {n}")));
            }
            let controls: Vec<_> = p.iter().take(usize::from(n) + 1).map(|q| xp(*q)).collect();
            X::Bezier(geometry::Bezier::new(&controls).map_err(|e| piece.invalid(e))?)
        }
    })
}

/// The pieces as scx's, each refusal naming its piece.
fn scx_segs(segs: &[Seg2]) -> Result<Vec<geometry::Seg2>> {
    if segs.len() > MAX_PATH_ITEMS {
        return Err(invalid("input piece budget exceeded"));
    }
    segs.iter().enumerate().map(|(index, s)| scx_seg(s, Piece { index, total: segs.len() })).collect()
}

/// A polyline vertex. `bulge` describes the edge leaving `at`: `tan(sweep / 4)`.
/// The terminal vertex of an open polyline has zero bulge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DxfVertex {
    pub at: Vec2,
    pub bulge: f64,
}

// Separate per-path budgets: one entity may contain many vertices. These do not bound an
// entire drawing made from many calls. Check before allocating from or expanding input.
pub(super) const MAX_PATH_ITEMS: usize = 200_000;
const MAX_FITTED_PATH_PIECES: usize = MAX_FIT_PIECES * 8;

#[derive(Clone, Copy)]
struct Piece {
    index: usize,
    total: usize,
}

impl Piece {
    fn invalid(self, reason: impl std::fmt::Display) -> IoError {
        IoError::Invalid(format!("DXF path: piece {} of {}: {reason}", self.index + 1, self.total))
    }
}

fn invalid(reason: &str) -> IoError {
    IoError::Invalid(format!("DXF path: {reason}"))
}

fn refusal(error: geometry::PathRefusal) -> IoError {
    let reason =
        error.cause.to_string().replace("writer precision", "DXF writer precision").replace("angular representation", "DXF angular representation");
    match error.piece {
        Some(p) => Piece { index: p.index, total: p.total }.invalid(reason),
        None => invalid(&reason),
    }
}
// Admission certifies what the writer writes: its own length and number rules, not a copy.
const ENCODING: geometry::ScalarEncoding = geometry::ScalarEncoding {
    length: |value| super::written_length(value).ok(),
    dimensionless: |value| super::written_number(value).ok(),
    min_ellipse_ratio: 1e-12,
    turn_snap_radians: 1e-12,
};
fn parts(path: DxfPath<'_>) -> (&[Seg2], bool) {
    match path {
        DxfPath::Open(segs) => (segs, false),
        DxfPath::Closed(lp) => (&lp.segs, true),
    }
}

/// Check original source geometry, style and budget before recognition or wire rounding.
pub fn admit_path(path: DxfPath<'_>, style: DxfPathStyle) -> Result<()> {
    style.kernel()?;
    let segs = scx_segs(parts(path).0)?;
    geometry::admit_path(geometry::PlanarPath::Open(&segs)).map_err(refusal)
}

/// Convert a bounded path without dropping, reordering or modifying its pieces, except that the
/// polyline style merges a piece written as one point on the 1e-9 grid into its neighbours.
/// The kernel owns exact geometry; the existing bounded fitter is the one arc fitter.
pub fn path_shapes(path: DxfPath<'_>, style: DxfPathStyle) -> Result<Vec<DxfShape>> {
    admit_path(path, style)?;
    let kernel_style = style.kernel()?;
    let (segs, closed) = parts(path);
    let scx = geometry::Loop2 { segs: scx_segs(segs)? };
    let planar = if closed { geometry::PlanarPath::Closed(&scx) } else { geometry::PlanarPath::Open(&scx.segs) };
    if let Some(shape) = geometry::recognized_path(planar, kernel_style, ENCODING).map_err(refusal)? {
        return Ok(vec![shape_record(shape)?]);
    }
    match style {
        DxfPathStyle::Arcs { tolerance_mm } if segs.iter().any(|s| !s.is_line_or_arc()) => fitted(segs, tolerance_mm),
        _ => geometry::path_shapes(planar, kernel_style, ENCODING).map_err(refusal)?.into_iter().map(shape_record).collect(),
    }
}
fn exact(seg: &Seg2, piece: Piece) -> Result<DxfShape> {
    shape_record(geometry::exact_piece(&scx_seg(seg, piece)?, piece.index, piece.total, ENCODING).map_err(refusal)?)
}
fn shape_record(shape: geometry::Shape) -> Result<DxfShape> {
    use geometry::PathShape as S;
    Ok(match shape {
        S::Line(a, b) => DxfShape::Line(vp(a), vp(b)),
        S::Circle { c, r } => DxfShape::Circle { c: vp(c), r },
        S::Arc { c, r, a0, a1 } => DxfShape::Arc { c: vp(c), r, a0, a1 },
        S::Ellipse { c, major, ratio, t0, t1 } => DxfShape::Ellipse { c: vp(c), major: vv(major), ratio, t0, t1 },
        S::Spline { degree, knots, ctrl, weights } => DxfShape::Spline { degree, knots, ctrl: ctrl.into_iter().map(vp).collect(), weights },
        S::BulgedPolyline { vertices, closed } => {
            DxfShape::BulgedPolyline { vertices: vertices.into_iter().map(|v| DxfVertex { at: vp(v.at), bulge: v.bulge }).collect(), closed }
        }
        _ => return Err(invalid("the kernel gave a shape kind this writer does not write")),
    })
}

fn fitted(segs: &[Seg2], tolerance: f64) -> Result<Vec<DxfShape>> {
    let mut shapes = Vec::new();
    let mut count = 0usize;
    for (index, seg) in segs.iter().enumerate() {
        let piece = Piece { index, total: segs.len() };
        if seg.is_line_or_arc() {
            count_fit(&mut count, 1, piece)?;
            push_shape(&mut shapes, exact(seg, piece)?)?;
            continue;
        }
        // proved when the work runs certified (Certify Geometry), sampled when it runs fast
        let certify = solidcraft_kernel::rigor::rigor() == solidcraft_kernel::rigor::Rigor::Certified;
        let adjusted = seg
            .fit_arcs_within(tolerance, Some(MAX_FIT_PIECES), certify)
            .ok_or_else(|| piece.invalid("curve could not be fitted within the arc fitting budget"))?;
        if adjusted.is_empty() {
            return Err(piece.invalid("fitting produced no pieces"));
        }
        if adjusted.len() > MAX_FIT_PIECES {
            return Err(piece.invalid("per-piece arc fitting budget exceeded"));
        }
        count_fit(&mut count, adjusted.len(), piece)?;
        for fitted in adjusted {
            if !fitted.is_line_or_arc() {
                return Err(piece.invalid("arc fitting produced a non-line/arc piece"));
            }
            geometry::admit_piece(&scx_seg(&fitted, piece)?, piece.index, piece.total).map_err(refusal)?;
            push_shape(&mut shapes, exact(&fitted, piece)?)?;
        }
    }
    Ok(shapes)
}

fn count_fit(count: &mut usize, additional: usize, piece: Piece) -> Result<()> {
    let total = count.checked_add(additional).ok_or_else(|| piece.invalid("path arc fitting budget exceeded"))?;
    if total > MAX_FITTED_PATH_PIECES {
        return Err(piece.invalid("path arc fitting budget exceeded"));
    }
    *count = total;
    Ok(())
}

fn push_shape(shapes: &mut Vec<DxfShape>, shape: DxfShape) -> Result<()> {
    if shapes.len() >= MAX_PATH_ITEMS {
        return Err(invalid("output entity budget exceeded"));
    }
    shapes.try_reserve(1).map_err(|_| invalid("cannot allocate output entities"))?;
    shapes.push(shape);
    Ok(())
}
