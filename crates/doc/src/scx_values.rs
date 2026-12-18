//! SolidCraft's vectors as scx's and back, and the small reads of an exact body the document
//! makes where it walks one.

use solidcraft_geom::prelude::*;
use solidcraft_kernel::view::View;
use solidcraft_values::Vec3;

/// The kernel's converters, by the short names the document uses: scx's point and vector as
/// SolidCraft's (`sp`, `sv`), SolidCraft's as scx's (`xp`, `xv`).
pub(crate) use solidcraft_kernel::scx_values::{of_point3 as sp, of_vector3 as sv, point3 as xp, vector3 as xv};

/// A body's faces and edges by SolidCraft's indices (the kernel's [`View`]), read as the document
/// walks them.
pub(crate) struct Walk<'a> {
    v: View<'a>,
}

impl<'a> Walk<'a> {
    /// `body`'s exact body; `None` for a body with none (a mesh body).
    pub(crate) fn of(body: &'a solidcraft_kernel::Body) -> Option<Walk<'a>> {
        body.view().ok().map(|v| Walk { v })
    }

    /// The exact body a kernel query reads.
    pub(crate) fn of_query(q: &'a solidcraft_kernel::query::Query<'_>) -> Option<Walk<'a>> {
        q.view().map(|v| Walk { v })
    }

    pub(crate) fn face_count(&self) -> usize {
        self.v.face_count()
    }

    /// Face `f`'s surface.
    pub(crate) fn surface(&self, f: usize) -> Option<&'a scx_surface::Surface> {
        self.v.surface(f)
    }

    /// Edge `e`'s curve and the interval it runs over; `None` for a collapsed edge.
    pub(crate) fn edge_curve(&self, e: usize) -> Option<(&'a scx_curve::Curve, [f64; 2])> {
        self.v.edge_curve(e)
    }

    /// Face `f`'s loops, outer first, each its uses in order as (edge index, whether the loop runs
    /// with the edge). Uses of collapsed edges are left out, and a loop of nothing else (a pole)
    /// is left out whole. `None` past the faces.
    pub(crate) fn loops(&self, f: usize) -> Option<Vec<Vec<(usize, bool)>>> {
        let loops = self.v.loops(f)?;
        Some(
            loops
                .into_iter()
                .map(|l| l.into_iter().filter(|u| !u.collapsed).map(|u| (u.edge, u.forward)).collect::<Vec<_>>())
                .filter(|uses| !uses.is_empty())
                .collect(),
        )
    }

    /// Which way face `f` faces: `true` when its surface's natural normal points out of the
    /// material (as `Body::face_sense`). `None` past the faces.
    pub(crate) fn face_sense(&self, f: usize) -> Option<bool> {
        self.v.face_sense(f)
    }

    /// Face `f`'s loops as [`Walk::loops`] reads them, or [`crate::DocError::Missing`] past the
    /// faces.
    pub(crate) fn face_loops(&self, f: usize) -> crate::Result<Vec<Vec<(usize, bool)>>> {
        self.loops(f).ok_or(crate::DocError::Missing { what: "face", index: f, count: self.face_count() })
    }
}

/// The line from `start` at `t = 0` to `end` at `t = 1`; `None` for ends that make no line.
pub(crate) fn line_through(start: Vec3, end: Vec3) -> Option<scx_curve::Curve> {
    scx_curve::Line::through(xp(start), xp(end)).ok().map(scx_curve::Curve::Line)
}

/// The circle `centre + radius (cos t x + sin t y)` for square unit `x` and `y`; `None` for axes
/// or a radius that make no circle.
pub(crate) fn circle(centre: Vec3, x: Vec3, y: Vec3, radius: f64) -> Option<scx_curve::Curve> {
    use scx_num::frame::{Frame, Sense};
    let frame = Frame::new(xp(centre), xv(x.cross(y)), xv(x))?;
    let circle = scx_curve::Circle::new(frame, scx_num::units::Length::from_mm(radius), Sense::Forward).ok()?;
    Some(scx_curve::Curve::Circle(circle))
}

/// scx's curves of saved sketch pieces, each over its interval; `None` when one has no scx form
/// (an older design's intersection curve, or numbers that make no curve).
pub(crate) fn scx_pieces(pieces: &[solidcraft_sketch::WireCurve]) -> Option<Vec<(scx_curve::Curve, [f64; 2])>> {
    pieces.iter().map(|w| Some((w.curve.to_scx()?, w.interval))).collect()
}

/// The saved form of scx pieces; `None` when one has none (a parabola or a hyperbola).
pub(crate) fn wire_pieces(pieces: &[(scx_curve::Curve, [f64; 2])]) -> Option<Vec<solidcraft_sketch::WireCurve>> {
    pieces
        .iter()
        .map(|(c, interval)| Some(solidcraft_sketch::WireCurve { curve: solidcraft_sketch::ExactCurve::of_scx(c)?, interval: *interval }))
        .collect()
}

/// The rigid matrix `t` (by columns, translation in `t[3]`, as [`crate::Mat`]) as scx's affine map.
pub(crate) fn affine_of(t: &[[f64; 4]; 4]) -> scx_num::math::Affine {
    let col = |j: usize| scx_num::vector3d::Vec3::new(t[j][0], t[j][1], t[j][2]);
    scx_num::math::Affine::from_axes(col(0), col(1), col(2), scx_num::vector3d::Point3::new(t[3][0], t[3][1], t[3][2]))
}
