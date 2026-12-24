//! A segment of an axis past what lies along it (main's `cad_geom::axis_geom`).

use solidcraft_values::Vec3;

use crate::vec_geom::{Vec3Geom, span_along};

/// The ends of a segment of the axis through `on_axis` along `axis` (any length but zero) that
/// runs past the box `min`..`max` at both ends by the box's diagonal (at least 1). The point of
/// the axis nearest any point of the box lies on it, so whatever is in the box is as near the
/// segment as it is to the whole axis. `None` for an `axis` with no direction.
#[must_use]
pub fn segment_past_box(on_axis: Vec3, axis: Vec3, min: Vec3, max: Vec3) -> Option<(Vec3, Vec3)> {
    let unit = axis.normalized()?;
    let [near, far] = span_along(min, max, on_axis, unit);
    let past = (max - min).len().max(1.0);
    Some((on_axis + unit * (near - past), on_axis + unit * (far + past)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The box (0, 0, 0)..(2, 3, 6), diagonal 7, spans 10..16 along +z from z = -10, so the
    /// segment runs from 3 to 23 along it: z = -7 to 13.
    #[test]
    fn a_segment_runs_past_a_box_by_its_diagonal() {
        let on_axis = Vec3::new(5.0, 5.0, -10.0);
        let max = Vec3::new(2.0, 3.0, 6.0);
        assert_eq!(
            segment_past_box(on_axis, Vec3::new(0.0, 0.0, 2.0), Vec3::ZERO, max),
            Some((Vec3::new(5.0, 5.0, -7.0), Vec3::new(5.0, 5.0, 13.0)))
        );
        assert_eq!(segment_past_box(on_axis, Vec3::ZERO, Vec3::ZERO, max), None);
    }
}
