//! The swept volume of a body (everything it passes through as a slide, a turn or a screw carries
//! it), built by scx (`scx_make::sweep_solid`): the interface's motion handed to it, its refusals
//! made the kernel's own error.

use scx_make::Motion;
use scx_num::vector3d::{Point3, Vec3 as XVec3};
use solidcraft_kernel_api::sweep::SolidMotion;

use crate::body::Body;
use crate::scx::ScxBody;
use crate::{KernelError, Result};

/// The swept volume of `b` under `motion`.
///
/// # Errors
/// [`KernelError::Invalid`] for a motion or a face scx refuses by name (its reason kept);
/// [`KernelError::Failed`] when the build fails. A screw with a rise is unported: scx does not
/// build its helical walls yet.
pub fn swept_volume(b: &Body, motion: &SolidMotion) -> Result<Body> {
    let brep = b.scx()?;
    let p = |v: solidcraft_values::Vec3| Point3::new(v.x, v.y, v.z);
    let d = |v: solidcraft_values::Vec3| XVec3::new(v.x, v.y, v.z);
    let motion = match *motion {
        SolidMotion::Slide { by } => Motion::Translate(d(by)),
        SolidMotion::Turn { angle, .. } if !(angle.abs() < std::f64::consts::TAU) => {
            return Err(KernelError::Invalid(format!("a turn of {angle} radians is a whole turn or more: a swept turn is short of a whole turn")));
        }
        SolidMotion::Turn { point, axis, angle } => Motion::Turn { origin: p(point), axis: d(axis), angle },
        SolidMotion::Screw { point, axis, angle, rise } => {
            if !(angle.is_finite() && angle != 0.0 && rise.is_finite()) {
                return Err(KernelError::Invalid("a screw needs a turn and a finite rise".into()));
            }
            Motion::Screw { origin: p(point), axis: d(axis), angle, pitch: rise * std::f64::consts::TAU / angle.abs() }
        }
    };
    let swept = crate::scx::with_cx(|cx| scx_make::sweep_solid(brep, &motion, cx)).map_err(|e| match e {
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
