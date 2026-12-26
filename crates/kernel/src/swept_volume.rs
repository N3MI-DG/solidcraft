//! The swept volume of a body (everything it passes through as a slide, a turn or a screw carries
//! it), built by scx (`scx_make::sweep_solid`): the interface's motion handed to it, its refusals
//! made the kernel's own error.

use scx_make::Motion;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_kernel_api::sweep::SolidMotion;

use crate::body::Body;
use crate::scx::ScxBody;
use crate::{KernelError, Result};

/// What a whole turn of a body with a face tilted to the axis is told, after "not supported yet: "
/// (scx row PF6722; `diagnostic.sweep_turn_tilted` has the whole sentence in every language).
pub const WHOLE_TURN_TILTED: &str = "a whole turn of a body with a face tilted to the axis. Turn it less than a whole turn.";
/// What a turn of a round body about an axis through it is told, after "not supported yet: "
/// (PF6722; `diagnostic.sweep_turn_axis_inside`).
pub const TURN_AXIS_INSIDE: &str = "turning a round body about an axis that runs through it. Move the axis clear of the body.";
/// What a turn that ends a hair short of a whole one is told (`diagnostic.sweep_turn_gap`).
pub const TURN_GAP: &str =
    "the turn ends so close to its start that the gap between them is too thin to build. Choose a whole turn or a smaller angle.";
/// What a turn of a body with a corner on the axis is told, in main's words
/// (`diagnostic.sweep_turn_corner`).
pub const TURN_CORNER: &str = "a tool with a corner on the axis is not turned about it yet; move the axis or the tool so that no corner lies on it";

/// scx's refusal of a turn by `angle` in words a user can act on; `None` for the others.
fn turn_refused(e: &scx_make::SweepSolidError, angle: f64) -> Option<KernelError> {
    use scx_make::SweepSolidError::{Refused, Unsupported};
    use scx_make::{SweepSolidRefusal, SweepSolidUnsupported};
    /// How near a whole turn, as a part of it, scx's own test (the resolution at the body's
    /// farthest point) may take a turn for a whole one.
    const NEAR_WHOLE: f64 = 1e-6;
    Some(match e {
        // Short of a whole turn the same refusal is of a face no turn takes.
        Unsupported(SweepSolidUnsupported::Turned { .. }) if angle.abs() >= std::f64::consts::TAU * (1.0 - NEAR_WHOLE) => {
            KernelError::Unsupported(WHOLE_TURN_TILTED.into())
        }
        Unsupported(SweepSolidUnsupported::AcrossAxis) => KernelError::Unsupported(TURN_AXIS_INSIDE.into()),
        Refused(SweepSolidRefusal::Pinch { .. }) => KernelError::Invalid(format!("swept volume: {TURN_GAP}")),
        Refused(SweepSolidRefusal::OnAxis { .. }) => KernelError::Invalid(format!("swept volume: {TURN_CORNER}")),
        _ => return None,
    })
}

/// The swept volume of `b` under `motion`. A turn of a whole turn or more, either way, sweeps what
/// one whole turn does.
///
/// # Errors
/// [`KernelError::Invalid`] for a motion or a face scx refuses by name (its reason kept);
/// [`KernelError::Unsupported`] for a turn it does not build yet ([`WHOLE_TURN_TILTED`],
/// [`TURN_AXIS_INSIDE`]);
/// [`KernelError::Failed`] when the build fails. A screw with a rise is unported: scx does not
/// build its helical walls yet.
pub fn swept_volume(b: &Body, motion: &SolidMotion) -> Result<Body> {
    let brep = b.scx()?;
    let p = |v: solidcraft_values::Vec3| Point3::new(v.x, v.y, v.z);
    let d = |v: solidcraft_values::Vec3| XVec3::new(v.x, v.y, v.z);
    let motion = match *motion {
        SolidMotion::Slide { by } => Motion::Translate(d(by)),
        SolidMotion::Turn { point, axis, angle } => Motion::Turn { origin: p(point), axis: d(axis), angle },
        SolidMotion::Screw { point, axis, angle, rise } => {
            if !(angle.is_finite() && angle != 0.0 && rise.is_finite()) {
                return Err(KernelError::Invalid("a screw needs a turn and a finite rise".into()));
            }
            Motion::Screw { origin: p(point), axis: d(axis), angle, pitch: rise * std::f64::consts::TAU / angle.abs() }
        }
    };
    let swept = crate::scx::with_cx(|cx| scx_make::sweep_solid(brep, &motion, cx));
    if let (Motion::Turn { angle, .. }, Err(e)) = (motion, &swept)
        && let Some(refused) = turn_refused(e, angle)
    {
        return Err(refused);
    }
    let swept = swept.map_err(|e| match e {
        scx_make::SweepSolidError::Refused(r) => KernelError::Invalid(format!("swept volume: {r:?}")),
        scx_make::SweepSolidError::Unsupported(
            u @ (scx_make::SweepSolidUnsupported::ScrewFace { .. } | scx_make::SweepSolidUnsupported::ScrewCrosses { .. }),
        ) => KernelError::from(crate::scx::gaps::unported(
            crate::scx::gaps::Gap::ScxRefuses,
            format!(
                "the swept volume of a screw that advances along its axis: scx_make::sweep_solid builds a screw of polygon bodies only, not this one ({u:?})"
            ),
        )),
        scx_make::SweepSolidError::Unsupported(u) => KernelError::from(crate::scx::gaps::unported(crate::scx::gaps::Gap::ScxRefuses, format!("scx_make::sweep_solid: {u:?}"))),
        e => KernelError::Failed(format!("swept volume: {e:?}")),
    })?;
    crate::scx::warned::say_all("swept volume", None, &swept.warnings);
    Ok(Body::of_scx(ScxBody::hold(swept.body)))
}

/// [`swept_volume`] where the kernel joins it directly, refused where only a slower way round
/// would: scx has one way, so this is it.
///
/// # Errors
/// As [`swept_volume`].
pub fn swept_volume_direct(b: &Body, motion: &SolidMotion) -> Result<Body> {
    swept_volume(b, motion)
}

/// The parts of [`swept_volume`], apart: `b` where it starts and what each of its leading faces
/// sweeps, whether or not they join into one solid. Unported: scx gives the joined volume only.
///
/// # Errors
/// A mesh body; else always.
pub fn swept_parts(b: &Body, _motion: &SolidMotion) -> Result<Vec<Body>> {
    b.require_brep("swept volume")?;
    Err(KernelError::from(crate::scx::gaps::unported(
        crate::scx::gaps::Gap::ScxRefuses,
        "the parts of a swept volume, apart: scx_make::sweep_solid gives the joined volume only",
    )))
}

/// The swept volume of `b` carried along `path` without turning (#33511, scx row PF6722). A path that runs on in
/// one straight line, one way, is a slide, built exactly ([`swept_volume`]). Any other path is
/// unported: main carries a ball or an upright solid of revolution along it only once the path is
/// certified to bend no tighter than the body and to come back nowhere within its size, and scx
/// has neither that certificate nor the sweep.
///
/// # Errors
/// [`KernelError::Invalid`] for an empty path, a path with no length or one that is not finite;
/// those of [`swept_volume`] for a straight path; unported for a bent or curved one.
pub fn swept_volume_along(b: &Body, path: &[crate::PathSeg]) -> Result<Body> {
    b.require_brep("swept volume")?;
    if path.is_empty() {
        return Err(KernelError::Invalid("swept volume along a path: an empty path, or one whose start gives no direction".into()));
    }
    if let Some(by) = straight_run(path)? {
        return swept_volume(b, &SolidMotion::Slide { by });
    }
    Err(KernelError::from(crate::scx::gaps::unported(
        crate::scx::gaps::Gap::ScxRefuses,
        "the swept volume of a body carried along a bent or curved path: scx has no sweep of a solid along a curve, nor the certificate that the path stays clear of itself",
    )))
}

/// The way from start to end of a path of lines that runs on in one straight line, one way;
/// `None` for a path that bends, turns back or holds a curve.
fn straight_run(path: &[crate::PathSeg]) -> Result<Option<solidcraft_values::Vec3>> {
    use solidcraft_math::vec_geom::Vec3Geom;
    /// How far apart two unit directions may be and still be one.
    const ONE_WAY: f64 = 1e-9;
    let (mut from, mut to) = (None, solidcraft_values::Vec3::ZERO);
    let mut along: Option<solidcraft_values::Vec3> = None;
    for seg in path {
        let crate::PathSeg::Line { a, b } = *seg else { return Ok(None) };
        let Some(way) = (b - a).normalized() else {
            return Err(KernelError::Invalid("swept volume along a path: a line with no length, or one that is not finite".into()));
        };
        if along.is_some_and(|first| (way - first).len() > ONE_WAY) {
            return Ok(None);
        }
        along = along.or(Some(way));
        from = from.or(Some(a));
        to = b;
    }
    Ok(from.map(|from| to - from))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A box slid aslant through the interface: brep-bench's swept/box-slid-aslant (MIT OR
    /// Apache-2.0), 812 exactly.
    #[test]
    fn a_box_slid_aslant_through_the_interface() {
        let v = solidcraft_values::Vec3::new;
        let b = crate::box_solid(v(0.0, 0.0, 0.0), v(10.0, 6.0, 4.0)).unwrap();
        let swept = crate::swept_volume(&b, &SolidMotion::Slide { by: v(8.0, 5.0, 3.0) }).unwrap();
        let volume = crate::measure(&swept).unwrap().volume;
        assert!((volume - 812.0).abs() < 1e-6, "{volume}");
    }

    /// Bodies beside the axis turned once, one and a half times and once backwards all sweep the
    /// same ring, with the volume of Pappus' law: the area of its section by a half-plane through
    /// the axis times the way of that section's centroid. The block reaches from 5 off the axis
    /// (its near side's middle) to its far corners' √(7² + 1²): a section `√50 - 5` wide and 3 high,
    /// centred at `(√50 + 5) / 2`, so 75 π. A ball of radius 2, 5 off: `4 π` round `2π 5`, 40 π².
    #[test]
    fn a_whole_turn_or_more_beside_the_axis_is_a_ring() {
        use std::f64::consts::{PI, TAU};
        let v = solidcraft_values::Vec3::new;
        let block = crate::box_solid(v(5.0, -1.0, 0.0), v(7.0, 1.0, 3.0)).unwrap();
        let ball = crate::sphere(v(5.0, 0.0, 0.0), 2.0).unwrap();
        let far = 50.0_f64.sqrt();
        let ring = (far - 5.0) * 3.0 * TAU * (far + 5.0) / 2.0;
        for (what, body, want) in [("block", &block, ring), ("ball", &ball, 4.0 * PI * TAU * 5.0)] {
            for turns in [1.0, 1.5, -1.0] {
                let motion = SolidMotion::Turn { point: v(0.0, 0.0, 0.0), axis: v(0.0, 0.0, 1.0), angle: turns * TAU };
                let swept = crate::swept_volume(body, &motion).unwrap_or_else(|e| panic!("{what}, {turns} turns: {e}"));
                crate::check_kept(&swept).unwrap_or_else(|e| panic!("{what}, {turns} turns: {e}"));
                let m = crate::measure(&swept).unwrap();
                assert!((m.volume - want).abs() <= solidcraft_geom::LINEAR_TOL * m.area, "{what}, {turns} turns: {} for {want}", m.volume);
            }
        }
    }

    /// The turns scx does not build are refused in words that say what to do, never built in part:
    /// a whole turn of a wedge (its slope is tilted to the axis), which builds at half a turn; a
    /// ball the axis runs through; and a block turned to 0.0001 radians short of a whole turn, whose
    /// gap is `5 (1 - cos 0.0001)` = 0.000000025 mm where it is thinnest.
    #[test]
    fn a_turn_that_is_not_built_says_why() {
        use solidcraft_values::{Loop2, Plane, Region2, Vec2};
        use std::f64::consts::{PI, TAU};
        let v = solidcraft_values::Vec3::new;
        let turn = |angle: f64| SolidMotion::Turn { point: v(0.0, 0.0, 0.0), axis: v(0.0, 0.0, 1.0), angle };
        let side = Loop2::polygon(&[Vec2::new(5.0, 0.0), Vec2::new(7.0, 0.0), Vec2::new(5.0, 3.0)]);
        let upright = Plane { origin: v(0.0, 0.0, 0.0), x: v(1.0, 0.0, 0.0), y: v(0.0, 0.0, 1.0) };
        let wedge = crate::extrude(&upright, &[Region2 { outer: side, holes: Vec::new() }], -1.0, 1.0).unwrap().remove(0);
        crate::swept_volume(&wedge, &turn(PI)).unwrap();
        let ball = crate::sphere(v(1.0, 0.0, 0.0), 2.0).unwrap();
        let block = crate::box_solid(v(5.0, -1.0, 0.0), v(7.0, 1.0, 3.0)).unwrap();
        for (body, angle, words) in [(&wedge, TAU, WHOLE_TURN_TILTED), (&ball, TAU, TURN_AXIS_INSIDE), (&block, TAU - 1e-4, TURN_GAP)] {
            let refused = crate::swept_volume(body, &turn(angle)).map(|b| crate::measure(&b).unwrap().volume);
            assert!(matches!(&refused, Err(e) if e.to_string().ends_with(words)), "{words}: {refused:?}");
        }
    }

    /// Main's test of the same name. A box from 5 to 6 off the axis and 1 wide, turned more than a
    /// whole turn: the ring of radii 5 and `√37`, 1 high. One 6 by 1 by 1 with an edge on the axis
    /// covers each radius up to `√37` over one arc, longer by the turn: `6 + 37 t / 2` for a turn of
    /// `t`, and the disc of that radius for a whole one. Turned about a line that meets it at a
    /// corner alone it is refused by name, the reason kept.
    #[test]
    fn a_whole_turn_and_a_corner_on_the_axis() {
        let v = solidcraft_values::Vec3::new;
        let turn = |angle: f64| SolidMotion::Turn { point: v(0.0, 0.0, 0.0), axis: v(0.0, 0.0, 1.0), angle };
        let b = crate::box_solid(v(5.0, 0.0, 0.0), v(6.0, 1.0, 1.0)).unwrap();
        let volume = crate::measure(&crate::swept_volume(&b, &turn(7.0)).unwrap()).unwrap().volume;
        let ring = 12.0 * std::f64::consts::PI;
        assert!((volume - ring).abs() < 1e-6 * ring, "{volume}, closed form {ring}");
        let b = crate::box_solid(v(0.0, 0.0, 0.0), v(6.0, 1.0, 1.0)).unwrap();
        for (angle, closed) in [(1.0, 24.5), (7.0, 37.0 * std::f64::consts::PI)] {
            let volume = crate::measure(&crate::swept_volume(&b, &turn(angle)).unwrap()).unwrap().volume;
            assert!((volume - closed).abs() < 1e-6 * closed, "{angle}: {volume}, closed form {closed}");
        }
        let across = SolidMotion::Turn { point: v(0.0, 0.0, 0.0), axis: v(1.0, -1.0, 0.0), angle: 1.0 };
        let r = crate::swept_volume(&b, &across);
        assert!(matches!(&r, Err(KernelError::Invalid(why)) if why.contains("corner on the axis")), "{r:?}");
    }

    /// A box carried along two lines that run on in one is the box slid from end to end: 10 by 6 by
    /// 4 slid 20 along x is 30 by 6 by 4, 720 exactly. A path that bends is unported, never built.
    #[test]
    fn a_straight_path_is_a_slide_and_a_bent_one_is_unported() {
        let v = solidcraft_values::Vec3::new;
        let b = crate::box_solid(v(0.0, 0.0, 0.0), v(10.0, 6.0, 4.0)).unwrap();
        let line = |a, b| crate::PathSeg::Line { a, b };
        let on = [line(v(1.0, 1.0, 0.0), v(8.0, 1.0, 0.0)), line(v(8.0, 1.0, 0.0), v(21.0, 1.0, 0.0))];
        let volume = crate::measure(&crate::swept_volume_along(&b, &on).unwrap()).unwrap().volume;
        assert!((volume - 720.0).abs() < 1e-6, "{volume}");
        let bent = [line(v(0.0, 0.0, 0.0), v(20.0, 0.0, 0.0)), line(v(20.0, 0.0, 0.0), v(20.0, 20.0, 0.0))];
        assert!(crate::swept_volume_along(&b, &bent).is_err());
        assert!(crate::swept_volume_along(&b, &[]).is_err());
    }

    /// A whole turn is refused by name, the reason kept.
    #[test]
    fn a_whole_turn_is_refused_by_name() {
        let v = solidcraft_values::Vec3::new;
        let b = crate::box_solid(v(5.0, 0.0, 0.0), v(6.0, 1.0, 1.0)).unwrap();
        let r = crate::swept_volume(&b, &SolidMotion::Turn { point: v(0.0, 0.0, 0.0), axis: v(0.0, 0.0, 1.0), angle: 7.0 });
        assert!(matches!(&r, Err(KernelError::Invalid(why)) if why.contains("whole")), "{r:?}");
    }
}
