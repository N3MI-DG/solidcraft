//! The router's hatching, as `solidcraft_kernel::hatch`: line families clipped to a region into
//! marks, and a pen dot (`scx_drawing::line_family`). The families, marks and refusals are
//! scx's.

use scx_num::budget::Budget;
use scx_num::units::Resolution;
use solidcraft_values::{Region2, Vec2};

pub use scx_drawing::line_family::{Dash, HatchError, LineFamily, LineFamilyError, MAX_ANGLE, MAX_DASHES, MAX_FAMILIES, MAX_LENGTH, Mark};

/// Each family's lines clipped, in turn, to `region` under one work budget, or refused without
/// partial geometry.
///
/// # Errors
/// The kernel's refusal: too many families, a boundary it does not take, arithmetic it cannot
/// settle, or the work budget spent. A region scx cannot build reads as
/// [`HatchError::Undecided`].
pub fn clip_line_family(families: &[LineFamily], region: &Region2) -> Result<Vec<Mark>, HatchError> {
    let region = super::planar::checked_region(region).map_err(|_| HatchError::Undecided)?;
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(scx_drawing::line_family::PIN_WORK);
    scx_drawing::line_family::clip(families, &region, &scx_drawing::line_family::Caps::default(), &mut budget, &stop)
}

/// The filled disk of a dot drawn by a pen `width` across, centred at `at`; `None` for a width
/// that makes no disk there (not positive and finite, or too small to move `at`'s coordinates,
/// as the pin's `dot_region`).
///
/// A dot is ink on paper, not model geometry: a pen finer than the model's resolution (a dot of
/// 0.00001 mm for a writer's 1e6 steps/mm grid) is still a disk. So the disk is held at a
/// resolution of [`DOT_RESOLUTION_SHARE`] of its radius when that is finer than the default;
/// whether a paper writer's grid keeps it is the caller's check (the engine's `fill::dot_item`).
#[must_use]
pub fn dot_region(at: Vec2, width: f64) -> Option<Region2> {
    let radius = width * 0.5;
    let res = scx_num::units::Length::from_mm(radius * DOT_RESOLUTION_SHARE);
    let res = Resolution::new(res).filter(|r| r.zone() < Resolution::DEFAULT.zone()).unwrap_or(Resolution::DEFAULT);
    let disk = scx_drawing::line_family::dot_region(super::planar::pt(at), width, res)?;
    super::planar::region2_of(&disk)
}

/// The share of a dot's radius its disk is held at when the model's resolution is coarser: well
/// inside the radius, so the circle is not degenerate at it (scx's `Region::new` wants a radius
/// above the resolution).
const DOT_RESOLUTION_SHARE: f64 = 1.0 / 64.0;

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_values::Loop2;

    #[test]
    fn hatching_clips_and_dots() {
        let p = Vec2::new;
        let square = Region2 { outer: Loop2::polygon(&[p(0.0, 0.0), p(10.0, 0.0), p(10.0, 10.0), p(0.0, 10.0)]), holes: Vec::new() };
        let family = LineFamily::new(0.5, scx_num::vector2d::Point2::new(0.0, 0.0), 0.0, 1.5, &[]).unwrap();
        let marks = clip_line_family(&[family], &square).unwrap();
        assert!(!marks.is_empty());
        assert!(dot_region(p(1.0, 2.0), 0.5).is_some());
        assert!(dot_region(p(1.0, 2.0), 0.0).is_none());
        // A pen finer than the model's resolution still draws its disk, of its own radius.
        let fine = dot_region(p(1.0, 2.0), 1e-5).unwrap();
        assert!(fine.outer.segs.iter().all(|s| matches!(s, solidcraft_values::Seg2::Arc { radius, .. } if (*radius - 5e-6).abs() < 1e-18)));
        // Too small to move the centre's coordinates: no disk, as the pin.
        assert!(dot_region(p(99_900.0, 99_900.0), 1e-11).is_none());
    }
}
