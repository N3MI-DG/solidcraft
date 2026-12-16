//! The router's reads of bodies about an axis that main's router added beside the ones in
//! [`crate::surface_kind`]: the welded ends of a body's axial section pieces
//! ([`weld_section_ends`]) and the axis a whole solid of revolution turns about
//! ([`revolution_axis`]).

use scx_num::vector3d::{Point3, Vec3 as XVec};

use crate::surface_kind::{AxialPiece, CommonAxis, common_axis};
use crate::{Body, KernelError, Result};

/// How many model tolerances apart two ends of section pieces of one body may be and still be
/// one point: two crossings of one vertex, found from each of its edges, can differ by a few
/// tolerances.
const SECTION_WELD: f64 = 16.0;

/// Gives the ends of `pieces`, the [`crate::revolved_face_section`]s of `body`'s faces by one
/// plane, that lie within [`SECTION_WELD`] model tolerances of each other one shared point, in
/// place: an arc's end when there is one, else where the two exact lines meet, else the first
/// end. Two faces find the vertex they share each from its own edge, and where that edge is held
/// as an approximation of the curve the faces meet in the two ends land apart; a sketch would weld
/// them or not as a parameter moves them. A mesh body moves nothing.
pub fn weld_section_ends(body: &Body, pieces: &mut [AxialPiece]) {
    if body.is_mesh() {
        return;
    }
    weld_piece_ends(pieces, SECTION_WELD * body.tolerance());
}

fn weld_piece_ends(pieces: &mut [AxialPiece], gap: f64) {
    let finite = |p: &Point3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    let all_finite = pieces.iter().all(|piece| match piece {
        AxialPiece::Line { start, end } => finite(start) && finite(end),
        AxialPiece::Arc { centre, start, end } => finite(centre) && finite(start) && finite(end),
        AxialPiece::Circle { centre, radius } => finite(centre) && radius.is_finite(),
        _ => false,
    });
    if !(gap.is_finite() && gap > 0.0 && all_finite) {
        return;
    }
    // Every end: (piece, which end, where, on an arc).
    let mut ends: Vec<(usize, bool, Point3, bool)> = Vec::new();
    for (i, piece) in pieces.iter().enumerate() {
        match *piece {
            AxialPiece::Line { start, end } => ends.extend([(i, false, start, false), (i, true, end, false)]),
            AxialPiece::Arc { start, end, .. } => ends.extend([(i, false, start, true), (i, true, end, true)]),
            _ => {}
        }
    }
    let mut taken = vec![false; ends.len()];
    for first in 0..ends.len() {
        if taken.get(first).copied().unwrap_or(true) {
            continue;
        }
        let Some(&(_, _, seed, _)) = ends.get(first) else {
            continue;
        };
        let run: Vec<usize> = (first..ends.len())
            .filter(|&k| !taken.get(k).copied().unwrap_or(true) && ends.get(k).is_some_and(|e| (e.2 - seed).length() <= gap))
            .collect();
        for &k in &run {
            if let Some(t) = taken.get_mut(k) {
                *t = true;
            }
        }
        if run.len() < 2 {
            continue;
        }
        let arc_end = run.iter().filter_map(|&k| ends.get(k)).find(|e| e.3).map(|e| e.2);
        let lines: Vec<(Point3, XVec)> = run
            .iter()
            .filter_map(|&k| match ends.get(k).and_then(|e| pieces.get(e.0)) {
                Some(AxialPiece::Line { start, end }) => Some((*start, *end - *start)),
                _ => None,
            })
            .collect();
        let target = arc_end
            .or_else(|| {
                lines.iter().enumerate().find_map(|(n, &(p, d))| {
                    lines.iter().skip(n + 1).find_map(|&(q, e)| lines_meet(p, d, q, e)).filter(|m| (*m - seed).length() <= gap)
                })
            })
            .unwrap_or(seed);
        for &k in &run {
            let Some(&(i, at_end, _, false)) = ends.get(k) else {
                continue;
            };
            if let Some(AxialPiece::Line { start, end }) = pieces.get_mut(i) {
                let (moved, other) = if at_end { (end, *start) } else { (start, *end) };
                if other != target {
                    *moved = target;
                }
            }
        }
    }
}

/// Where the line through `p` along `d` meets the one through `q` along `e`: the middle of their
/// nearest points; `None` when they are parallel (or a direction has no length).
fn lines_meet(p: Point3, d: XVec, q: Point3, e: XVec) -> Option<Point3> {
    let (a, b, c) = (d.dot(d), d.dot(e), e.dot(e));
    let w = p - q;
    let (dw, ew) = (d.dot(w), e.dot(w));
    let denom = a * c - b * b;
    if !(denom.is_finite() && denom > 1e-12 * a * c) {
        return None;
    }
    let s = (b * ew - c * dw) / denom;
    let t = (a * ew - b * dw) / denom;
    let (m1, m2) = (p + d * s, q + e * t);
    let m = Point3::new((m1.x + m2.x) * 0.5, (m1.y + m2.y) * 0.5, (m1.z + m2.z) * 0.5);
    (m.x.is_finite() && m.y.is_finite() && m.z.is_finite()).then_some(m)
}

/// The axis `body` is a whole solid of revolution about, as a point on it and its unit direction:
/// every face turned about it or a plane square to it ([`common_axis`] over all its faces), and the
/// shell closed, so a turn about it leaves the space the body fills as it was. `Ok(None)` for any
/// other body, such as one turned only part of the way round (a half cylinder, whose cut plane
/// holds the axis), a sheet, or one of only planes and spheres.
///
/// # Errors
/// A mesh body, or scx's failure to read a face.
pub fn revolution_axis(body: &Body) -> Result<Option<([f64; 3], [f64; 3])>> {
    if body.is_mesh() {
        return Err(KernelError::Failed("revolution axis: a mesh body".into()));
    }
    if body.is_surface() {
        return Ok(None);
    }
    let faces: Vec<(&Body, usize)> = (0..body.face_count()).map(|f| (body, f)).collect();
    if faces.is_empty() {
        return Ok(None);
    }
    Ok(match common_axis(&faces)? {
        CommonAxis::About { origin, axis, .. } => Some(([origin.x, origin.y, origin.z], [axis.x, axis.y, axis.z])),
        CommonAxis::Undetermined | CommonAxis::NotAbout { .. } | CommonAxis::Unproved { .. } => None,
    })
}
