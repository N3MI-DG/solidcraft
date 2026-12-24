//! A loft that follows a centerline (#20229): between its sections the loft is carried along a
//! chain of lines and arcs like a sweep along its path, each in-between section square to the
//! centerline where the drawn sections are, while it blends from one profile to the next. The
//! centerline only has to cross (or end on) the plane of every section; it need not pass
//! through the profiles.
//!
//! The geometry, the pairing included, is scx's ([`scx_make::loft::loft_centerline`]): along a
//! bent centerline the sections are paired as they would lie were it pulled straight. Here the
//! centerline's segments become its pieces and the sections scx's.

use solidcraft_values::{Loop2, Plane};

use crate::body::Body;
use crate::build::PathSeg;
use crate::loft_shape::{make_error, section_of, xp, xv};
use crate::{KernelError, Result};

/// A centerline segment as scx's path piece: a line, or an arc turning the positive way about its
/// axis. A spline centerline is unported (scx's centerline loft takes lines and arcs).
pub(crate) fn piece(seg: &PathSeg) -> Result<scx_make::Piece> {
    match *seg {
        PathSeg::Line { a, b } => Ok(scx_make::Piece::Line { from: xp(a), to: xp(b) }),
        // An arc, or a helix, which scx's centerline loft frames in closed form: a turn run
        // backwards is the same turn or screw about the reversed axis, a helix's rise along that
        // axis the same.
        PathSeg::Arc { a, center, axis, angle } | PathSeg::Helix { a, center, axis, angle, .. } => {
            let (axis, angle) = if angle < 0.0 { (axis * -1.0, -angle) } else { (axis, angle) };
            let axis = xv(axis).normalized().ok_or_else(|| KernelError::Invalid("a centerline arc's axis has no direction".into()))?;
            Ok(match *seg {
                PathSeg::Helix { rise, .. } => scx_make::Piece::Helix { centre: xp(center), axis, start: xp(a), angle, rise },
                _ => scx_make::Piece::Arc { centre: xp(center), axis, start: xp(a), angle },
            })
        }
        PathSeg::Curve { .. } | PathSeg::Bezier(_) => Err(crate::scx::gaps::unported(
            crate::scx::gaps::Gap::FreeFormPath,
            "a loft along a centerline takes lines and arcs: scx_make::loft::loft_centerline has no frame along a spline centerline",
        )
        .into()),
    }
}

/// A loft through `sections` (2…50 closed loops, in order) that follows `centerline`, a chain
/// of lines and arcs meeting tangent that crosses the plane of every section once, in the
/// sections' order.
///
/// `homogeneous_spacing` asks for the sections' spacing of before #33625
/// ([`crate::LoftShape::homogeneous_spacing`]); scx spaces them by points on them either way.
pub fn loft_along_centerline(sections: &[(Plane, Loop2)], centerline: &[PathSeg], homogeneous_spacing: bool) -> Result<Body> {
    let _ = homogeneous_spacing;
    let _span = solidcraft_profile::span("kernel", "loft_along_centerline");
    if centerline.is_empty() || centerline.len() > 1000 {
        return Err(KernelError::Invalid("a loft's centerline needs 1…1000 curves".into()));
    }
    if sections.len() < 2 || sections.len() > 50 {
        return Err(KernelError::Invalid("a loft needs 2…50 sections".into()));
    }
    let pieces = centerline.iter().map(piece).collect::<Result<Vec<_>>>()?;
    let given = sections.iter().map(|(p, l)| section_of(p, &l.segs)).collect::<Result<Vec<_>>>()?;
    let counts: Vec<usize> = sections.iter().map(|(_, l)| l.segs.len()).collect();
    let made = crate::scx::with_cx(|cx| {
        let path = scx_make::Path::new(&pieces, cx.doc.resolution()).map_err(|e| KernelError::Invalid(format!("a loft's centerline: {e}")))?;
        scx_make::loft::loft_centerline(&given, &path, cx).map_err(|e| match &e {
            scx_make::MakeError::Loft(scx_make::loft::LoftError::Refused(r)) => crate::loft_shape::refusal(r, sections.len(), false),
            _ => make_error("loft along a centerline", e),
        })
    })?;
    crate::loft_shape::loft_body(made, &counts)
}

/// [`loft_along_centerline`] as a surface (#7754): the walls of the loft along `centerline`
/// through `sections`, without its two ends. Each wall keeps the history the loft gives it (the
/// section segments it runs between), so a surface loft names its walls as a solid loft does, and
/// faces out of the region the sections bound, as the solid's walls do. `homogeneous_spacing` as
/// [`crate::LoftShape::homogeneous_spacing`].
///
/// # Errors
/// What [`loft_along_centerline`] refuses; a loft whose history does not say which faces are its
/// two ends.
pub fn loft_sheet_along_centerline(sections: &[(Plane, Loop2)], centerline: &[PathSeg], homogeneous_spacing: bool) -> Result<Body> {
    use solidcraft_kernel_api::history::FaceOrigin;
    let _span = solidcraft_profile::span("kernel", "loft_sheet_along_centerline");
    let solid = loft_along_centerline(sections, centerline, homogeneous_spacing)?;
    let ends: Vec<usize> = solid
        .history()
        .filter(|h| h.faces.len() == solid.face_count())
        .map(|h| h.faces.iter().enumerate().filter(|(_, f)| f.origins.iter().any(|o| matches!(o, FaceOrigin::Cap { .. }))).map(|(i, _)| i).collect())
        .unwrap_or_default();
    if ends.len() != 2 {
        return Err(KernelError::Failed("a surface loft along a centerline: the loft's two end faces could not be told from its walls".into()));
    }
    let sheet = crate::surfaces::remove_faces(&solid, &ends)?;
    // The walls' history over the loft's sections, not over the solid they were taken from.
    let history = crate::boolean_record::through(&sheet, 0, solid.history());
    Ok(sheet.with_checked_history(history, &[]))
}

/// Whether `rail` (a polyline) runs through the middle of every one of `sections` (closed loops
/// on their planes, in loft order) rather than along their outlines (T-5169): scx's
/// (`scx_make::loft::rail_through_middles`). Such a rail cannot guide the loft, as it touches no
/// section, but it is the loft's centerline. `false` for a section scx cannot take.
pub fn loft_rail_runs_through_middles(sections: &[(Plane, Loop2)], rail: &[solidcraft_values::Vec3]) -> bool {
    let Ok(given) = sections.iter().map(|(p, l)| section_of(p, &l.segs)).collect::<Result<Vec<_>>>() else { return false };
    let rail: Vec<_> = rail.iter().map(|p| xp(*p)).collect();
    scx_make::loft::rail_through_middles(&given, &rail)
}
