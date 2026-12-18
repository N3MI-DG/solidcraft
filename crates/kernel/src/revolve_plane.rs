//! Revolve-to-plane: how far to revolve a planar profile so it meets a plane, as
//! `solidcraft_kernel::revolve_plane`. The decision is main's ([`geom`]: a plane through the
//! axis is met within a half turn, any other plane at the first extremum of signed distance
//! along the orbit, each profile segment read exactly), over the outer loop of a region and not
//! its holes.

mod geom;

use geom::ProfileSeg;
pub use geom::{Extremum, Fallback, SweepToPlane};
use solidcraft_values::{Plane, Region2, Seg2, Vec2, Vec3};

use crate::Result;

fn v2(p: Vec2) -> [f64; 2] {
    [p.x, p.y]
}

fn v3(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn seg(s: Seg2) -> ProfileSeg {
    match s {
        Seg2::Line { a, b } => ProfileSeg::Line { a: v2(a), b: v2(b) },
        Seg2::Arc { center, radius, start, sweep } => ProfileSeg::Arc { center: v2(center), radius, start, sweep },
        Seg2::Cubic { p0, p1, p2, p3 } => ProfileSeg::Cubic { p0: v2(p0), p1: v2(p1), p2: v2(p2), p3: v2(p3) },
        Seg2::Conic { a, apex, b, w } => ProfileSeg::Conic { a: v2(a), apex: v2(apex), b: v2(b), w },
        Seg2::Bezier { n, p } => {
            let mut out = [[0.0; 2]; 10];
            for (slot, q) in out.iter_mut().zip(p) {
                *slot = v2(q);
            }
            ProfileSeg::Bezier { n, p: out }
        }
    }
}

/// Where the outer loop of `region` on `sketch`, revolved about the axis through
/// `axis_origin` along `axis_dir` (sketch coordinates), first meets the plane through
/// `target_origin` with unit normal `target_normal`.
///
/// # Errors
/// None: every input gives a decision ([`SweepToPlane::Invalid`] for an axis with no
/// direction). The `Result` keeps the signature the document calls.
pub fn sweep_to_plane(
    sketch: &Plane,
    axis_origin: Vec2,
    axis_dir: Vec2,
    region: &Region2,
    target_origin: Vec3,
    target_normal: Vec3,
) -> Result<SweepToPlane> {
    let segments: Vec<ProfileSeg> = region.outer.segs.iter().copied().map(seg).collect();
    Ok(geom::sweep_to_plane(
        geom::Frame { origin: v3(sketch.origin), axis_x: v3(sketch.x), axis_y: v3(sketch.y) },
        v2(axis_origin),
        v2(axis_dir),
        &segments,
        geom::StopPlane { origin: v3(target_origin), normal: v3(target_normal) },
    ))
}
