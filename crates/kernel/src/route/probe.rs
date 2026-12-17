//! Queries on one body in one session ([`probe`]): where a ray meets the body's faces, a face's
//! outward normal at a point, whether a point lies on a face, and whether a point is in the body's
//! material, all on the scx body (`scx_bodyq`). With them: a surface evaluated by its parameters
//! (scx's own surface, [`SurfaceEval`]). Faces are named by their index in the body's id order.

use scx_brep::{Brep, Entity, EntityKind, FaceId};
use scx_num::budget::Budget;
use scx_num::vector2d::Point2;
use scx_num::vector3d::{Point3, Vec3};
use scx_nurbs::Approach;

pub use solidcraft_kernel_api::probe::{BodyProbe, PointMaterial, ProbeHit, SplineNet};

use crate::Result;
use crate::scx::Ids;

/// A surface evaluated by its parameters: scx's own.
pub type SurfaceEval = scx_surface::Surface;

/// The work one probe query may do (scx's budget units).
const WORK: u64 = 1 << 28;

fn p3(p: [f64; 3]) -> Point3 {
    Point3::new(p[0], p[1], p[2])
}

fn arr(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn varr(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// One scx body in one session.
struct Session<'a> {
    body: &'a Brep,
    ids: &'a Ids,
    stop: crate::scx::CallStop,
}

impl Session<'_> {
    fn budget() -> Budget {
        Budget::new(WORK)
    }

    fn face(&self, face: usize) -> Option<FaceId> {
        self.ids.faces.get(face).copied()
    }
}

impl BodyProbe for Session<'_> {
    fn zone_tolerance(&mut self) -> f64 {
        self.body.resolution().zone().mm()
    }

    fn ray_hits(&mut self, origin: [f64; 3], direction: [f64; 3]) -> Option<Vec<ProbeHit>> {
        let d = Vec3::new(direction[0], direction[1], direction[2]);
        let len = d.length();
        if !(len.is_finite() && len > 0.0) || !origin.iter().all(|v| v.is_finite()) {
            return None;
        }
        let zone = self.body.resolution().zone();
        let mut budget = Self::budget();
        let picked = scx_bodyq::pick(self.body, p3(origin), d / len, EntityKind::Face, zone, &mut budget, &self.stop).ok()?;
        let mut hits: Vec<ProbeHit> = picked
            .into_iter()
            .filter(|p| p.distance <= zone.mm())
            .filter_map(|p| match p.entity {
                Entity::Face(f) => Some(ProbeHit { face: self.ids.face_index(f), point: arr(p.at), distance: p.depth }),
                _ => None,
            })
            .collect();
        hits.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        Some(hits)
    }

    fn outward_normal(&mut self, face: usize, p: [f64; 3]) -> Option<[f64; 3]> {
        let f = self.face(face)?;
        let mut budget = Self::budget();
        let foot = scx_bodyq::face_uv(self.body, f, p3(p), &mut budget, &self.stop).ok()?;
        let zone = self.body.resolution().zone().mm();
        if foot.gap.mm() > zone {
            return None;
        }
        scx_bodyq::outward_normal(self.body, f, foot.uv).ok().flatten().map(varr)
    }

    fn lies_on_face(&mut self, face: usize, p: [f64; 3], tolerance: f64) -> bool {
        let Some(f) = self.face(face) else { return false };
        let mut budget = Self::budget();
        if scx_bodyq::face_contains(self.body, f, p3(p), &mut budget, &self.stop).unwrap_or(false) {
            return true;
        }
        // Within `tolerance` of the face, inside its loops or on one of its edges
        // (`scx_bodyq::point_on_face`, the pin's `point_on_face`; sc-911 G35a [130]).
        if !(tolerance.is_finite() && tolerance > 0.0) {
            return false;
        }
        let mut budget = Self::budget();
        scx_bodyq::point_on_face(self.body, f, p3(p), scx_num::units::Length::from_mm(tolerance), &mut budget, &self.stop)
            .is_ok_and(|foot| foot.is_some())
    }

    fn classifier(&mut self) -> Box<dyn PointMaterial + '_> {
        Box::new(Material { body: self.body, stop: &self.stop })
    }

    /// Main's wall scan (end-plate mating, `solidcore_ops::wall_scan`) on `scx_bodyq::wall_scan`: a
    /// face the record does not name, or any scan error, is the trait's refusal (`None`).
    fn wall_scan(&mut self, q: &solidcraft_kernel_api::WallQuery) -> Option<solidcraft_kernel_api::WallScan> {
        use solidcraft_kernel_api::{WallRun, WallScan, WallVerdict as V};
        let faces = q.faces.iter().map(|&i| self.face(i)).collect::<Option<Vec<_>>>()?;
        let v3 = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let p2 = |a: [f64; 2]| Point2::new(a[0], a[1]);
        let sq = scx_bodyq::WallQuery {
            faces,
            origin: p3(q.origin),
            x: v3(q.x),
            y: v3(q.y),
            section_axis: v3(q.section_axis),
            reach: scx_num::units::Length::from_mm(q.reach),
            front: scx_num::units::Length::from_mm(q.front),
            points: q.points.iter().map(|&p| p2(p)).collect(),
            lines: q.lines.iter().map(|&(a, b)| (p2(a), p2(b))).collect(),
        };
        // one budget for the whole scan
        let mut budget = Self::budget();
        let s = scx_bodyq::wall_scan(self.body, &sq, &mut budget, &self.stop).ok()?;
        let v = |w: scx_bodyq::WallVerdict| match w {
            scx_bodyq::WallVerdict::Flat => V::Flat,
            scx_bodyq::WallVerdict::RootRadius => V::RootRadius,
            scx_bodyq::WallVerdict::CornerRadius => V::CornerRadius,
            scx_bodyq::WallVerdict::Behind => V::Behind,
            scx_bodyq::WallVerdict::Off => V::Off,
            scx_bodyq::WallVerdict::Open => V::Open,
            scx_bodyq::WallVerdict::Proud => V::Proud,
        };
        Some(WallScan {
            thickness: s.thickness.mm(),
            tube: s.tube,
            taper: s.taper,
            points: s.points.into_iter().map(v).collect(),
            exits: s.exits.into_iter().map(|e| e.mm()).collect(),
            lines: s.lines.into_iter().map(|r| r.into_iter().map(|r| WallRun { from: r.from, verdict: v(r.verdict) }).collect()).collect(),
        })
    }
}

/// An scx body's point classifier.
struct Material<'a> {
    body: &'a Brep,
    stop: &'a scx_num::budget::Stop,
}

impl PointMaterial for Material<'_> {
    fn material_at(&mut self, p: [f64; 3], _tolerance: f64) -> Option<bool> {
        let mut budget = Budget::new(WORK);
        match scx_bodyq::classify_point(self.body, p3(p), &mut budget, self.stop).ok()? {
            scx_bodyq::PointClass::In(r) => Some(self.body.region(r).is_some_and(|r| r.is_solid())),
            _ => None,
        }
    }
}

/// `f` run with `body` probed in one session, `call` naming the work for errors.
///
/// # Errors
/// A body with no scx form (a mesh body).
pub fn probe<T>(body: &crate::Body, call: &'static str, f: impl FnOnce(&mut dyn BodyProbe) -> T) -> Result<T> {
    let brep = body.scx().map_err(|e| crate::KernelError::Invalid(format!("{call}: the body has no exact form to probe ({e})")))?;
    let ids = body.ids().ok_or_else(|| crate::KernelError::Invalid(format!("{call}: the body has no exact form to probe")))?;
    let mut session = Session { body: brep, ids, stop: crate::scx::call_stop() };
    Ok(f(&mut session))
}

/// `surface` ready to evaluate by its parameters.
#[must_use]
pub fn surface_eval(surface: &scx_surface::Surface) -> Option<SurfaceEval> {
    Some(surface.clone())
}

/// The surface's point and first partials at `(u, v)`.
#[must_use]
pub fn surface_derivs(surface: &SurfaceEval, u: f64, v: f64) -> Option<([f64; 3], [f64; 3], [f64; 3])> {
    if !(u.is_finite() && v.is_finite()) {
        return None;
    }
    let jet = surface.jet::<1>(Point2::new(u, v), [Approach::Above; 2]);
    Some((varr(jet.get(0, 0)?), varr(jet.get(1, 0)?), varr(jet.get(0, 1)?)))
}

/// The parameters of `p`, a point within `accept` of the surface.
#[must_use]
pub fn surface_project(surface: &SurfaceEval, p: [f64; 3], accept: f64) -> Option<[f64; 2]> {
    if !p.iter().all(|v| v.is_finite()) {
        return None;
    }
    let mut budget = Budget::new(WORK);
    let stop = crate::scx::call_stop();
    let foot = surface.invert(p3(p), None, None, &mut budget, &stop).ok()?.into_foot();
    (foot.distance <= accept).then_some([foot.at.x, foot.at.y])
}

/// The control net of a NURBS surface; `None` for any other kind.
#[must_use]
pub fn surface_net(surface: &SurfaceEval) -> Option<SplineNet> {
    use scx_nurbs_surface::ParamAxis;
    let scx_surface::Surface::Nurbs(n) = surface else { return None };
    let rows: Vec<&[[f64; 3]]> = n.points().rows().collect();
    let (nu, nv) = (rows.len(), rows.first().map_or(0, |r| r.len()));
    let weight = |i: usize, j: usize| n.weights().and_then(|w| w.get(i, j).copied()).unwrap_or(1.0);
    // u fastest: control (i, j) at j * nu + i.
    let mut ctrl = Vec::with_capacity(nu * nv);
    for j in 0..nv {
        for (i, row) in rows.iter().enumerate() {
            let p = row.get(j)?;
            let w = weight(i, j);
            ctrl.push([p[0] * w, p[1] * w, p[2] * w, w]);
        }
    }
    Some(SplineNet {
        degree: [n.degree(ParamAxis::U), n.degree(ParamAxis::V)],
        count: [nu, nv],
        knots: [n.knots(ParamAxis::U).to_vec(), n.knots(ParamAxis::V).to_vec()],
        ctrl,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use solidcraft_values::Vec3 as V;

    /// A ray along x through a 2 mm cube meets two faces, at x = 0 and x = 2, each facing out;
    /// the centre is in the material and a point past the cube is not.
    #[test]
    fn a_ray_through_a_cube_meets_two_faces_that_face_out() {
        let b = crate::box_solid(V::new(0.0, 0.0, 0.0), V::new(2.0, 2.0, 2.0)).unwrap();
        let (hits, normals, inside, outside) = probe(&b, "probe test", |p| {
            let hits = p.ray_hits([-1.0, 1.0, 1.0], [1.0, 0.0, 0.0]).unwrap();
            let normals: Vec<_> = hits.iter().map(|h| p.outward_normal(h.face.unwrap(), h.point)).collect();
            let tol = p.zone_tolerance();
            let mut c = p.classifier();
            (hits, normals, c.material_at([1.0, 1.0, 1.0], tol), c.material_at([5.0, 1.0, 1.0], tol))
        })
        .unwrap();
        assert_eq!(hits.len(), 2, "{hits:?}");
        for (h, n) in hits.iter().zip(&normals) {
            let n = n.unwrap();
            let want = if h.point[0] < 1.0 { -1.0 } else { 1.0 };
            assert!((n[0] - want).abs() < 1e-9, "{n:?}");
        }
        assert_eq!(inside, Some(true));
        assert_eq!(outside, Some(false));
    }
}
