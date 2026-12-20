//! Sweep and loft inputs between this crate's types and the kernel interface's plain data
//! ([`solidcraft_kernel_api::sweep`]): copies field for field, for a kernel that takes them.

use solidcraft_kernel_api::{PathSpan, PointPiece, SpaceSpan, SweepOptions};

use crate::point_path::{PathPiece, PointPath};
use crate::{PathSeg, SweepControl};

pub(crate) fn span(s: &PathSeg) -> PathSpan {
    match *s {
        PathSeg::Line { a, b } => PathSpan::Line { a, b },
        PathSeg::Arc { a, center, axis, angle } => PathSpan::Arc { a, center, axis, angle },
        PathSeg::Curve { plane, seg } => PathSpan::Curve { plane, seg },
        PathSeg::Bezier(b) => PathSpan::Bezier(SpaceSpan { ctrl: b.ctrl().iter().map(|q| [q.x, q.y, q.z, q.w]).collect() }),
        PathSeg::Helix { a, center, axis, angle, rise } => PathSpan::Helix { a, center, axis, angle, rise },
    }
}

pub(crate) fn spans(path: &[PathSeg]) -> Vec<PathSpan> {
    path.iter().map(span).collect()
}

pub(crate) fn options(c: &SweepControl) -> SweepOptions {
    SweepOptions { orientation: c.orientation, twist: c.twist, scale: c.scale, rails: c.rails.clone(), rail_fit: c.rail_fit }
}

pub(crate) fn point_path(p: &PointPath) -> solidcraft_kernel_api::PointPath {
    let piece = |x: &PathPiece| match x {
        PathPiece::Polyline(pts) => PointPiece::Polyline(pts.clone()),
        PathPiece::Spline { fit, reversed } => PointPiece::Spline { fit: fit.clone(), reversed: *reversed },
        PathPiece::Segs(s) => PointPiece::Spans(spans(s)),
    };
    solidcraft_kernel_api::PointPath { pieces: p.pieces.iter().map(piece).collect() }
}
