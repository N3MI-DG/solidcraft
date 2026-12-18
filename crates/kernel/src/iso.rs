//! Isoparametric curves of a face: the curves of its surface along which one parameter is held
//! (u = const or v = const), each exactly as an scx curve, cut to the face by its trims. scx
//! clips an iso line to a face (`scx_bodyq::iso_pieces`); the curve through a point
//! ([`iso_curves`], projected into sketches) and the analysis grid across a face ([`iso_grid`],
//! drawn by Isocurve Analysis) are scx's (`scx_bodyq::iso_through`, `scx_bodyq::iso_grid`).

use scx_bodyq::Running;
use scx_brep::{Brep, FaceId};
use scx_num::budget::Budget;
use scx_num::vector2d::Point2;
use scx_nurbs::Approach;
use solidcraft_geom::prelude::*;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::{KernelError, Result};

/// Most iso curves each way [`iso_grid`] draws across one face.
pub const MAX_ISO_COUNT: usize = scx_bodyq::MAX_ISO_COUNT;

/// The work one iso query may do (scx's budget units).
const WORK: u64 = 1 << 28;
/// The most points one iso line is drawn with.
const MAX_POINTS: usize = 1 << 14;

/// One piece of an isoparametric curve of a face, inside the face.
#[derive(Clone, Debug, PartialEq)]
pub struct IsoLine {
    /// The curve runs along the surface's first parameter (u runs, v is held), or its second.
    pub along_u: bool,
    /// The parameter held: v when `along_u`, else u.
    pub fixed: f64,
    /// The exact curve on `interval` of its own parameter.
    pub curve: scx_curve::Curve,
    pub interval: [f64; 2],
    /// The surface parameter that runs along the curve (u when `along_u`, else v), from the
    /// start of `interval` to its end.
    pub span: [f64; 2],
    /// Its points from the start of `interval` to its end, at the chord tolerance asked for.
    pub points: Vec<Vec3>,
}

fn failed(what: &str, e: impl std::fmt::Display) -> KernelError {
    KernelError::Failed(format!("{what}: {e}"))
}

fn running(along_u: bool) -> Running {
    if along_u { Running::U } else { Running::V }
}

/// Face `face` of `body`: its scx body and id.
fn face_of(body: &Body, face: usize) -> Result<(&Brep, FaceId)> {
    let brep = body.scx()?;
    let id = body.face_id(face).map_err(|_| KernelError::Invalid(format!("the body has no face {face}")))?;
    Ok((brep, id))
}

/// A face's surface and its extent in (u, v), read once for any number of iso lines.
pub(crate) struct FaceTrims<'a> {
    brep: &'a Brep,
    face: FaceId,
    surface: &'a scx_surface::Surface,
    pub(crate) domain: [[f64; 2]; 2],
}

impl<'a> FaceTrims<'a> {
    pub(crate) fn new(body: &'a Body, face: usize) -> Result<FaceTrims<'a>> {
        let (brep, id) = face_of(body, face)?;
        let f = brep.face(id).ok_or_else(|| KernelError::Invalid(format!("the body has no face {face}")))?;
        let extent = f.uv_extent().ok_or_else(|| KernelError::Failed("iso curve: the face has no extent in (u, v)".into()))?;
        let (lo, hi) = (extent.min(), extent.max());
        Ok(FaceTrims { brep, face: id, surface: f.surface(), domain: [[lo.x, hi.x], [lo.y, hi.y]] })
    }

    /// The (u, v) widths that move a point about `mm` on the surface at the middle of the face's
    /// box.
    pub(crate) fn widths(&self, mm: f64) -> [f64; 2] {
        let [[u0, u1], [v0, v1]] = self.domain;
        let j = self.surface.jet::<1>(Point2::new(0.5 * (u0 + u1), 0.5 * (v0 + v1)), [Approach::Above; 2]);
        match (j.get(1, 0), j.get(0, 1)) {
            (Some(su), Some(sv)) => [mm / su.length().max(1e-300), mm / sv.length().max(1e-300)],
            _ => [mm; 2],
        }
    }

    /// The (u, v) of `p` on the face's surface, when it lies within `accept` of it.
    pub(crate) fn uv_of(&self, p: Vec3, accept: f64) -> Option<[f64; 2]> {
        let [[u0, u1], [v0, v1]] = self.domain;
        let stop = crate::scx::call_stop();
        let mut budget = Budget::new(WORK);
        let near = Point2::new(0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let foot = self.surface.invert(crate::scx::point([p.x, p.y, p.z]), Some(near), None, &mut budget, &stop).ok()?.into_foot();
        (foot.distance <= accept).then_some([foot.at.x, foot.at.y])
    }

    /// `uv` moved into the face's box by whole periods of a closed surface.
    fn wrapped(&self, uv: [f64; 2]) -> [f64; 2] {
        let domain = self.surface.domain();
        let [du, dv] = self.domain;
        let [u, v] = uv;
        let wrap = |[lo, hi]: [f64; 2], x: f64, period: Option<f64>| match period.filter(|p| *p > 0.0) {
            Some(p) => {
                let x = lo + (x - lo).rem_euclid(p);
                if x > hi + 1e-12 { x - p } else { x }
            }
            None => x,
        };
        [wrap(du, u, domain.u.period()), wrap(dv, v, domain.v.period())]
    }

    /// Whether `uv` lies in the face, or within `eps` (in each parameter) of it: on the iso line
    /// along u through it, or along v, or on those lines `eps` to either side, inside one of the
    /// ranges [`FaceTrims::ranges`] gives (each widened by `eps`). A point on the face's
    /// boundary is in the face.
    pub(crate) fn contains(&self, uv: [f64; 2], eps: [f64; 2]) -> bool {
        let [u, v] = self.wrapped(uv);
        let [[u0, u1], [v0, v1]] = self.domain;
        if u < u0 - eps[0] || u > u1 + eps[0] || v < v0 - eps[1] || v > v1 + eps[1] {
            return false;
        }
        let lines = [(true, v, u, eps[0]), (true, v - eps[1], u, eps[0]), (true, v + eps[1], u, eps[0])].into_iter().chain([
            (false, u, v, eps[1]),
            (false, u - eps[0], v, eps[1]),
            (false, u + eps[0], v, eps[1]),
        ]);
        for (along_u, fixed, x, e) in lines {
            if let Ok(ranges) = self.ranges(along_u, fixed)
                && ranges.iter().any(|(a, b)| x >= a - e && x <= b + e)
            {
                return true;
            }
        }
        false
    }

    /// The ranges of the running parameter where the iso line at `fixed` is inside the face.
    fn ranges(&self, along_u: bool, fixed: f64) -> Result<Vec<(f64, f64)>> {
        let stop = crate::scx::call_stop();
        let mut budget = Budget::new(WORK);
        let pieces = scx_bodyq::iso_pieces(self.brep, self.face, running(along_u), fixed, &mut budget, &stop).map_err(|e| failed("iso curve", e))?;
        Ok(pieces
            .iter()
            .map(|p| {
                let (a, b) = (p.span.min(), p.span.max());
                (a.min(b), a.max(b))
            })
            .collect())
    }
}

/// The isoparametric curve of face `face` of `body` through the point `at` on it, the pieces of
/// it inside the face, each as its exact scx curve on its interval
/// (`scx_bodyq::iso_through`): along the surface's first parameter (`along_u`; around a
/// cylinder, cone, sphere or torus) or its second (along them).
pub fn iso_curves(body: &Body, face: usize, at: Vec3, along_u: bool) -> Result<Vec<(scx_curve::Curve, [f64; 2])>> {
    let (brep, id) = face_of(body, face)?;
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let pieces = scx_bodyq::iso_through(brep, id, crate::scx::point([at.x, at.y, at.z]), running(along_u), &mut budget, &stop)
        .map_err(|e| KernelError::Invalid(format!("iso curve: {e}")))?;
    Ok(pieces.into_iter().map(|p| (p.curve, [p.interval.min(), p.interval.max()])).collect())
}

/// The isoparametric curves of face `face` of `body` for Isocurve Analysis
/// (`scx_bodyq::iso_grid`): `count` (1…[`MAX_ISO_COUNT`]) curves each way, evenly spaced across
/// the face (faces on the very same surface spaced together), each cut to the face, its points
/// at chord tolerance `chord`. Along u first, then v.
pub fn iso_grid(body: &Body, face: usize, count: usize, chord: f64) -> Result<Vec<IsoLine>> {
    if !(1..=MAX_ISO_COUNT).contains(&count) {
        return Err(KernelError::Invalid(format!("iso curves: 1…{MAX_ISO_COUNT} each way")));
    }
    if !(chord.is_finite() && chord > 0.0) {
        return Err(KernelError::Invalid("iso curves: the chord tolerance must be positive".into()));
    }
    let (brep, id) = face_of(body, face)?;
    let stop = crate::scx::call_stop();
    let mut budget = Budget::new(WORK);
    let lines = scx_bodyq::iso_grid(brep, id, count, &mut budget, &stop).map_err(|e| failed("iso curves", e))?;
    Ok(lines
        .into_iter()
        .map(|l| {
            let interval = [l.piece.interval.min(), l.piece.interval.max()];
            let points = polyline(&l.piece.curve, interval, chord);
            IsoLine {
                along_u: l.running == Running::U,
                fixed: l.fixed,
                curve: l.piece.curve,
                interval,
                span: [l.piece.span.min(), l.piece.span.max()],
                points,
            }
        })
        .collect())
}

/// Points of `curve` over `[t0, t1]` for drawing: the ends, and the middle of a step wherever it
/// stands more than `chord` off the step's chord (a step halved at most 16 times).
fn polyline(curve: &scx_curve::Curve, [t0, t1]: [f64; 2], chord: f64) -> Vec<Vec3> {
    let at = |t: f64| {
        let p = curve.point(t);
        Vec3::new(p.x, p.y, p.z)
    };
    let mut out = vec![at(t0)];
    // A first split in eight, so a closed curve does not read as its chord.
    let mut stack: Vec<(f64, f64, u32)> = (0..8).rev().map(|k| (t0 + (t1 - t0) * k as f64 / 8.0, t0 + (t1 - t0) * (k + 1) as f64 / 8.0, 0)).collect();
    while let Some((a, b, depth)) = stack.pop() {
        let (pa, pb, m) = (at(a), at(b), 0.5 * (a + b));
        let pm = at(m);
        let off = (pm - (pa + pb) * 0.5).len();
        if depth < 16 && out.len() < MAX_POINTS && off.is_finite() && off > chord {
            stack.push((m, b, depth + 1));
            stack.push((a, m, depth + 1));
        } else {
            out.push(pb);
        }
    }
    out.retain(|p| p.is_finite());
    out
}
