//! Round offsets of planar regions, the buffer of a planar path and many openings cut from planar
//! material at once (a circuit board's solder mask, #33402): main's `solidcore_ops::prism`
//! functions over the port's planar boolean ([`crate::planar_regions_boolean`], scx's).

use std::collections::BTreeMap;

use solidcraft_geom::Aabb3;
use solidcraft_geom::prelude::*;
use solidcraft_math::Aabb2;
use solidcraft_values::{Loop2, Region2, Seg2, Vec3};

use crate::affine::{LoopPlacement, loop_placement};
use crate::face_boundary::groups_of_meeting;
use crate::{BoolOp, KernelError, Result, planar_regions_boolean};

/// How far apart a loop's segments may end and still close it, and how far a box is widened to
/// find what it touches (mm).
const TOLERANCE: f64 = 1e-7;
/// The most boundary segments one offset or buffer takes.
const MAX_SEGMENTS: usize = 8192;

/// All of `regions` joined.
fn joined(regions: &[Region2]) -> Result<Vec<Region2>> {
    match regions.split_first() {
        None => Ok(Vec::new()),
        Some((first, rest)) => planar_regions_boolean(std::slice::from_ref(first), rest, BoolOp::Union, TOLERANCE),
    }
}

/// Exact round offset of planar line-and-arc regions; positive grows material, negative shrinks
/// it. Holes offset with the material. An inward offset may remove a region completely.
///
/// # Errors
/// A distance that is not finite, a profile with other curves or too many segments, or a refusal
/// of the planar boolean.
pub fn offset_planar_regions(regions: &[Region2], distance: f64) -> Result<Vec<Region2>> {
    let refused = || KernelError::Invalid("planar round offset needs a finite distance and a bounded line-and-arc profile".into());
    if !distance.is_finite() {
        return Err(refused());
    }
    if distance == 0.0 || regions.is_empty() {
        return Ok(regions.to_vec());
    }
    let regions = joined(regions)?;
    let segments: Vec<Seg2> = regions.iter().flat_map(Region2::loops).flat_map(|l| l.segs.iter().copied()).take(MAX_SEGMENTS + 1).collect();
    let boundary = buffered(&segments, distance.abs(), refused)?;
    planar_regions_boolean(&regions, &boundary, if distance > 0.0 { BoolOp::Union } else { BoolOp::Cut }, TOLERANCE)
}

/// The closed region within `radius` of a planar path of lines and circular arcs, including
/// round ends and joins: exact circular buffers of its segments joined by the planar boolean.
///
/// # Errors
/// A radius that is not positive and finite, a path with other curves or too many segments, or a
/// refusal of the planar boolean.
pub fn buffer_planar_path(segments: &[Seg2], radius: f64) -> Result<Vec<Region2>> {
    buffered(segments, radius, || KernelError::Invalid("planar path buffer needs a positive finite radius and a bounded line-and-arc path".into()))
}

fn buffered(segments: &[Seg2], radius: f64, refused: impl Fn() -> KernelError) -> Result<Vec<Region2>> {
    if segments.len() > MAX_SEGMENTS || !radius.is_finite() || radius <= 0.0 {
        return Err(refused());
    }
    let mut pieces = Vec::new();
    for segment in segments {
        pieces.extend(solidcraft_math::buffer::segment(segment, radius).map_err(|_| refused())?);
    }
    joined(&pieces)
}

/// The box round a loop, from its segments' own bounds.
fn bounds(lp: &Loop2) -> Aabb2 {
    lp.segs.iter().fold(Aabb2::EMPTY, |b, s| b.union(&s.bounds()))
}

/// `lp` filled.
fn filled(lp: Loop2) -> Region2 {
    Region2 { outer: lp, holes: Vec::new() }
}

/// Subtract independent openings as holes and boolean only touching groups: boxes group the
/// openings that touch, with the base's own holes; only each group is united, a group clear
/// inside the material becomes holes directly, and one reaching an outer edge is cut. The count
/// reports the groups refused by the planar boolean, which are left closed; the base's own holes
/// in such a group are kept.
///
/// # Errors
/// A base loop that is refused, or work that was stopped.
pub fn subtract_planar_openings(base: &[Region2], openings: &[Region2]) -> Result<(Vec<Region2>, usize)> {
    let mut result = Vec::new();
    let mut skipped = 0usize;
    for region in base {
        // Each base region owns its holes: a material island inside another region's cutout gets
        // its own openings, whatever that cutout is joined with.
        let extent = bounds(&region.outer).inflated(TOLERANCE);
        let local: Vec<Region2> = openings.iter().filter(|opening| extent.meets(&bounds(&opening.outer))).cloned().collect();
        let (regions, count) = subtract_from(region, local)?;
        result.extend(regions);
        skipped = skipped.saturating_add(count);
    }
    Ok((result, skipped))
}

/// `openings` cut from the one region `base`.
fn subtract_from(base: &Region2, openings: Vec<Region2>) -> Result<(Vec<Region2>, usize)> {
    // Openings first, then the base's own holes.
    let given = openings.len();
    let mut tools = openings;
    tools.extend(base.holes.iter().map(|hole| filled(hole.ccw())));
    let mut material = vec![filled(base.outer.clone())];
    let boxes: Vec<Aabb3> = tools
        .iter()
        .map(|r| {
            let b = bounds(&r.outer).inflated(TOLERANCE);
            Aabb3 { min: Vec3::new(b.min.x, b.min.y, 0.0), max: Vec3::new(b.max.x, b.max.y, 0.0) }
        })
        .collect();
    let mut groups = BTreeMap::<usize, Vec<usize>>::new();
    for (i, label) in groups_of_meeting(&boxes).into_iter().enumerate() {
        groups.entry(label).or_default().push(i);
    }
    let mut deferred = Vec::new();
    let mut skipped = 0;
    for indices in groups.values() {
        let group: Vec<Region2> = indices.iter().filter_map(|i| tools.get(*i).cloned()).collect();
        match cut_group(&material, &group) {
            Ok((cut, holes)) => {
                material = cut;
                deferred.extend(holes);
            }
            Err(e @ KernelError::Stopped(_)) => return Err(e),
            Err(_) => {
                skipped += 1;
                deferred.extend(indices.iter().filter(|i| **i >= given).filter_map(|i| tools.get(*i).cloned()));
            }
        }
    }
    // An opening's inner loops keep islands of material. Those are placed first, so an opening
    // inside one attaches to that island and is no hole nested in the material round it.
    material.extend(deferred.iter().flat_map(|opening| opening.holes.iter()).map(|hole| filled(hole.ccw())));
    for opening in deferred {
        let owner = material
            .iter()
            .enumerate()
            .filter(|(_, region)| inside(&opening.outer, &region.outer))
            .min_by(|(_, a), (_, b)| a.outer.signed_area().abs().total_cmp(&b.outer.signed_area().abs()))
            .map(|(i, _)| i);
        if let Some(region) = owner.and_then(|i| material.get_mut(i)) {
            region.holes.push(opening.outer.ccw().reversed());
        }
    }
    Ok((material, skipped))
}

/// Whether loop `a` lies inside loop `b`.
fn inside(a: &Loop2, b: &Loop2) -> bool {
    loop_placement(a, b, TOLERANCE) == Some(LoopPlacement::Inside)
}

/// The openings `group` united: the material with them cut, or the material as it is and the
/// openings to attach as holes where they lie clear inside it.
fn cut_group(material: &[Region2], group: &[Region2]) -> Result<(Vec<Region2>, Vec<Region2>)> {
    let united = joined(group)?;
    if united.iter().all(|opening| material.iter().any(|r| inside(&opening.outer, &r.outer))) {
        return Ok((material.to_vec(), united));
    }
    let mut cut = Vec::new();
    for region in material {
        let extent = bounds(&region.outer);
        let touching: Vec<Region2> = united.iter().filter(|o| bounds(&o.outer).inflated(TOLERANCE).meets(&extent)).cloned().collect();
        if touching.is_empty() {
            cut.push(region.clone());
        } else {
            cut.extend(planar_regions_boolean(std::slice::from_ref(region), &touching, BoolOp::Cut, TOLERANCE)?);
        }
    }
    Ok((cut, Vec::new()))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]
mod tests {
    use super::*;
    use solidcraft_math::det::DetMath;
    use solidcraft_values::Vec2;

    #[test]
    fn solder_mask_ring_island_receives_its_own_opening() {
        let base = Region2 {
            outer: Loop2::polygon(&[Vec2::new(-5.0, -5.0), Vec2::new(5.0, -5.0), Vec2::new(5.0, 5.0), Vec2::new(-5.0, 5.0)]),
            holes: Vec::new(),
        };
        let ring = Region2 { outer: Loop2::circle(Vec2::ZERO, 2.0), holes: vec![Loop2::circle(Vec2::ZERO, 1.0).reversed()] };
        let disc = Region2 { outer: Loop2::circle(Vec2::ZERO, 0.25), holes: Vec::new() };
        let (regions, skipped) = subtract_planar_openings(&[base], &[ring, disc]).unwrap();
        assert_eq!(skipped, 0);
        assert_eq!(regions.len(), 2);
        assert!(regions.iter().all(|r| r.holes.len() == 1));
        // A 10 by 10 board loses a radius-2/radius-1 annulus and radius-0.25 disc.
        let expected = 100.0 - std::f64::consts::PI * (4.0 - 1.0 + 0.0625);
        let actual = regions.iter().map(Region2::area).sum::<f64>();
        assert!((actual - expected).abs() < 1e-7, "expected {expected}, measured {actual}");
    }

    #[test]
    fn solder_mask_base_island_keeps_its_opening_inside_another_regions_cutout() {
        let square = |half: f64| Loop2::polygon(&[Vec2::new(-half, -half), Vec2::new(half, -half), Vec2::new(half, half), Vec2::new(-half, half)]);
        let board = Region2 { outer: square(5.0), holes: vec![square(2.0).reversed()] };
        let island = Region2 { outer: square(1.0), holes: Vec::new() };
        let opening = Region2 { outer: Loop2::circle(Vec2::ZERO, 0.25), holes: Vec::new() };
        let (regions, skipped) = subtract_planar_openings(&[board, island], &[opening]).unwrap();
        assert_eq!(skipped, 0);
        assert_eq!(regions.len(), 2);
        assert!(regions.iter().all(|r| r.holes.len() == 1));
        // Outer 100 minus cutout 16 plus island 4 minus the radius-0.25 pad opening.
        let expected = 88.0 - std::f64::consts::PI * 0.0625;
        let actual = regions.iter().map(Region2::area).sum::<f64>();
        assert!((actual - expected).abs() < 1e-7, "expected {expected}, measured {actual}");
    }

    #[test]
    fn solder_mask_grouped_openings_keep_sparse_holes_and_edge_cuts() {
        let base = Region2 {
            outer: Loop2::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(62.0, 0.0), Vec2::new(62.0, 52.0), Vec2::new(0.0, 52.0)]),
            holes: vec![Loop2::circle(Vec2::new(61.0, 51.0), 0.2).reversed()],
        };
        let mut openings: Vec<Region2> = (0..3000)
            .map(|i| Region2 { outer: Loop2::circle(Vec2::new(1.0 + f64::from(i % 60), 1.0 + f64::from(i / 60)), 0.25), holes: Vec::new() })
            .collect();
        // A circle centred on the left edge removes half its area; the other 3000
        // circles and the original drill each lie wholly inside the board.
        openings.push(Region2 { outer: Loop2::circle(Vec2::new(0.0, 51.0), 0.25), holes: Vec::new() });
        let (regions, skipped) = subtract_planar_openings(&[base], &openings).unwrap();
        assert_eq!(skipped, 0);
        assert_eq!(regions.len(), 1);
        assert_eq!(regions[0].holes.len(), 3001);
        let actual = regions.iter().map(Region2::area).sum::<f64>();
        let expected = 62.0 * 52.0 - std::f64::consts::PI * (3000.5 * 0.25 * 0.25 + 0.2 * 0.2);
        assert!((actual - expected).abs() < 1e-6, "expected {expected}, measured {actual}");
    }

    #[test]
    fn solder_mask_one_oversized_group_keeps_other_openings() {
        let base = Region2 {
            outer: Loop2::polygon(&[Vec2::new(-2.0, -2.0), Vec2::new(5.0, -2.0), Vec2::new(5.0, 2.0), Vec2::new(-2.0, 2.0)]),
            holes: vec![Loop2::circle(Vec2::ZERO, 0.1).reversed()],
        };
        let points: Vec<Vec2> = (0..8193)
            .map(|i| {
                let angle = std::f64::consts::TAU * f64::from(i) / 8193.0;
                Vec2::new(0.5 * angle.det_cos(), 0.5 * angle.det_sin())
            })
            .collect();
        let bad = Region2 { outer: Loop2::polygon(&points), holes: Vec::new() };
        let mut openings = vec![bad];
        openings.push(Region2 { outer: Loop2::circle(Vec2::new(3.0, 0.0), 0.25), holes: Vec::new() });
        let (regions, skipped) = subtract_planar_openings(&[base], &openings).unwrap();
        assert_eq!(skipped, 1);
        assert_eq!(regions[0].holes.len(), 2);
        // Only the valid opening and original drill are removed from the 7 by 4 board.
        let expected = 28.0 - std::f64::consts::PI * (0.25 * 0.25 + 0.1 * 0.1);
        assert!((regions[0].area() - expected).abs() < 1e-8);
    }
}
