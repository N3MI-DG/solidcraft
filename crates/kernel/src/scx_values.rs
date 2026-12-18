//! SolidCraft's values as scx's and back: points, vectors, profile segments, loops and regions.
//! The other crates take these from here rather than keeping their own copies.

use scx_num::vector2d::{Point2, Vec2 as XVec2};
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_values::{Seg2, Vec2, Vec3};

pub use crate::route::planar::{
    checked_region, checked_segments, loose_loop, loose_region, loose_seg as to_loose_seg, p3 as point3, pt as point2, region2_of, seg2_of,
    v2 as of_point2, v3 as of_point3, x3 as vector3,
};

/// `v` as scx's 2D vector.
#[must_use]
pub fn vector2(v: Vec2) -> XVec2 {
    XVec2::new(v.x, v.y)
}

/// scx's 2D vector as SolidCraft's.
#[must_use]
pub fn of_vector2(v: XVec2) -> Vec2 {
    Vec2::new(v.x, v.y)
}

/// scx's 3D vector as SolidCraft's.
#[must_use]
pub fn of_vector3(v: XVec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

/// `[x, y, z]` as scx's 3D point.
#[must_use]
pub fn point3_of_array(a: [f64; 3]) -> Point3 {
    Point3::new(a[0], a[1], a[2])
}

/// scx's loose segment as SolidCraft's.
#[must_use]
pub fn of_loose_seg(s: &scx_planar::Seg2) -> Seg2 {
    let v = |p: Point2| Vec2::new(p.x, p.y);
    match s {
        scx_planar::Seg2::Line { a, b } => Seg2::Line { a: v(*a), b: v(*b) },
        scx_planar::Seg2::Arc { centre, radius, start, sweep } => Seg2::Arc { center: v(*centre), radius: *radius, start: *start, sweep: *sweep },
        scx_planar::Seg2::Cubic { p0, p1, p2, p3 } => Seg2::Cubic { p0: v(*p0), p1: v(*p1), p2: v(*p2), p3: v(*p3) },
        scx_planar::Seg2::Conic { a, apex, b, w } => Seg2::Conic { a: v(*a), apex: v(*apex), b: v(*b), w: *w },
        scx_planar::Seg2::Bezier(bz) => {
            let controls = bz.controls();
            let mut p = [Vec2::ZERO; solidcraft_values::MAX_BEZIER_CTRL];
            for (slot, c) in p.iter_mut().zip(controls) {
                *slot = v(*c);
            }
            Seg2::Bezier { n: u8::try_from(controls.len().saturating_sub(1)).unwrap_or(u8::MAX), p }
        }
    }
}
