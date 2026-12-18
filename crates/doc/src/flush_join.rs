//! Join of two solids that only touch along a face.
//!
//! The pin's kernel separated coincident faces by a body-scaled shift and refused the solid when
//! that result's volume was off, so this module retried a refusal (matched by its message) with
//! the tool's back-to-back faces overlapped a fraction of a millimetre into the target. scx's
//! Boolean joins a flush contact itself and never gives that refusal, so the retry was dead code
//! keyed to the pin's words and is gone (catch-up 22d4cd3e4c, scx retry inventory): the join is
//! the kernel's union. The tests keep the outcome: a flush rail joins a drilled wall unmoved.

use solidcraft_kernel::{self as kernel, Body, BoolOp};

use crate::{DocError, Result};

/// Join `tool` onto `target`. `empty` is the message when the kernel reports an empty union.
pub(crate) fn join_bodies(target: &Body, tool: &Body, empty: &str) -> Result<Body> {
    match kernel::boolean(target, tool, BoolOp::Union) {
        Ok(Some(body)) => Ok(body),
        Ok(None) => Err(DocError::Invalid(empty.into())),
        Err(error) => Err(error.into()),
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::panic)]
mod tests {
    use solidcraft_geom::Loop2Geom;
    use solidcraft_kernel::{self as kernel, BoolOp};
    use solidcraft_values::{Loop2, Plane, Region2, Vec2, Vec3};

    use super::*;

    /// The rail profile from the flush frame/rail join: a 4.8 mm plate on y = −0.2, with the
    /// angled ends of that rail. Its area times 4.8 mm is 16569.6 mm³.
    fn rail() -> Body {
        let pts = [Vec2::new(-0.2, -0.2), Vec2::new(9.8, 9.8), Vec2::new(345.0, 9.8), Vec2::new(350.0, 4.8), Vec2::new(355.0, -0.2)];
        let region = Region2 { outer: Loop2::polygon(&pts).ccw(), holes: Vec::new() };
        kernel::extrude(&Plane::XY, &[region], -5.0, -0.2).unwrap().remove(0)
    }

    /// A wall whose top is the rail's contact (y = −0.2) and whose bottom is the rail's cap
    /// (z = −5), with a hole through the wall. The hole is what makes the body-scaled
    /// coincident-face separation come out heavy; the same wall without it joins directly.
    fn drilled_wall() -> Body {
        let wall = kernel::box_solid(Vec3::new(-0.2, -10.0, -5.0), Vec3::new(365.0, -0.2, 30.0)).unwrap();
        let hole = kernel::cylinder(Vec3::new(340.0, -11.0, 5.0), Vec3::Y, 3.0, 12.0).unwrap();
        kernel::boolean(&wall, &hole, BoolOp::Cut).unwrap().unwrap()
    }

    #[test]
    fn a_flush_rail_joins_a_drilled_wall_without_moving_the_rail() {
        let wall = drilled_wall();
        let rail = rail();
        // The pin's kernel refused this pair after coincident-face separation; scx joins it
        // directly (the retry is gone). join_bodies must return the flush union, and must not
        // move the rail's outer face the way a whole-body offset would.
        let direct = kernel::boolean(&wall, &rail, BoolOp::Union);
        assert!(matches!(direct, Ok(Some(_))), "scx's union joins the flush pair itself: {direct:?}");
        let joined = join_bodies(&wall, &rail, "join produced nothing").expect("the union joins them");
        let want = kernel::measure(&wall).unwrap().volume + kernel::measure(&rail).unwrap().volume;
        let got = kernel::measure(&joined).unwrap().volume;
        let slack = 2e-4 * want.abs() + 1e-6;
        assert!((got - want).abs() <= slack, "volume {got} against the flush sum {want}");
        assert!(joined.validity().is_empty(), "{:?}", joined.validity());
        assert_eq!(joined.lumps().unwrap().len(), 1);
        // A move of the whole rail would drop its outer face (y = 9.8) by that move.
        let mesh = joined.mesh(&kernel::MeshTolerance::chord(0.2)).unwrap();
        let max_y = mesh.positions.iter().map(|p| p.y).fold(f64::MIN, f64::max);
        assert!((max_y - 9.8).abs() < 0.05, "outer face moved to y = {max_y}");
    }

    #[test]
    fn an_ordinary_overlap_is_joined_as_it_is() {
        let a = kernel::box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0)).unwrap();
        let b = kernel::box_solid(Vec3::new(5.0, 0.0, 0.0), Vec3::new(15.0, 10.0, 10.0)).unwrap();
        let joined = join_bodies(&a, &b, "join produced nothing").unwrap();
        let got = kernel::measure(&joined).unwrap().volume;
        assert!((got - 1500.0).abs() < 1e-6, "{got}");
    }
}
