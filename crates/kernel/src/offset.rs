//! What analytic surface a face of a body lies on, with its outward side, and the faces that
//! continue a chosen face on the same surface (a hole's wall stored in halves). Moving faces
//! along their normals (offset faces, shell, draft) is scx's (`crate::offset_backend`).

use scx_brep::{EdgeShape, Face, FaceSide};
use scx_surface::Surface as XSurface;
use solidcraft_geom::prelude::*;
use solidcraft_math::det::DetMath as _;
use solidcraft_values::Vec3;

use crate::body::Body;

#[derive(Clone, Copy, Debug)]
pub enum Surf {
    /// Outward normal and offset: n·x = d.
    Plane { n: Vec3, d: f64 },
    /// Axis point and direction, radius; `convex` when the outward normal points away from
    /// the axis.
    Cylinder { o: Vec3, a: Vec3, r: f64, convex: bool },
    /// Centre and radius; `convex` when the outward normal points away from the centre.
    Sphere { c: Vec3, r: f64, convex: bool },
    /// Apex, unit axis (into the cone, away from the apex) and half-angle; `convex` when the
    /// outward normal points away from the axis.
    Cone { v: Vec3, a: Vec3, half: f64, convex: bool },
    /// Axis point and unit axis, the tube's centre circle (radius `big` at height `h` along the
    /// axis) and the tube radius; `convex` when the outward normal points away from the tube's
    /// centre.
    Torus { o: Vec3, a: Vec3, big: f64, h: f64, r: f64, convex: bool },
}

fn v3(p: scx_num::vector3d::Vec3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

fn p3(p: scx_num::vector3d::Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// Whether scx face `face` faces the way its surface does: its normal out of the material is
/// the surface's own normal. A sheet face (outside on both sides) faces its surface's way.
pub(crate) fn scx_face_sense(face: Face<'_>) -> Option<bool> {
    let solid = |side| face.shell(side).region().is_solid();
    match (solid(FaceSide::Front), solid(FaceSide::Back)) {
        (false, true) => Some(true),
        (true, false) => Some(false),
        (false, false) => Some(true),
        (true, true) => None,
    }
}

/// What surface face `face` of `b` lies on (planes, cylinders, cones, spheres and tori; `None`
/// for a free-form face or a mesh body).
pub fn surf_of(b: &Body, face: usize) -> Option<Surf> {
    let brep = b.scx().ok()?;
    let f = brep.face(b.face_id(face).ok()?)?;
    surf_from(f.surface(), scx_face_sense(f)?)
}

/// What surface `surface` is, for a face whose normal out of the material is the surface's own
/// normal when `out` ([`surf_of`]; `None` for a free-form surface).
pub(crate) fn surf_from(surface: &XSurface, out: bool) -> Option<Surf> {
    let sign = if out { 1.0 } else { -1.0 };
    // The analytic kinds' own normals point away from their axis or centre, times their sense.
    let convex = |s: scx_num::frame::Sense| (s.sign() > 0.0) == out;
    Some(match surface {
        XSurface::Plane(p) => {
            let n = v3(*p.frame().z()).normalized()? * sign;
            Surf::Plane { n, d: n.dot(p3(p.frame().origin())) }
        }
        XSurface::Cylinder(c) => {
            Surf::Cylinder { o: p3(c.frame().origin()), a: v3(*c.frame().z()).normalized()?, r: c.radius().mm(), convex: convex(c.sense()) }
        }
        XSurface::Sphere(s) => Surf::Sphere { c: p3(s.frame().origin()), r: s.radius().mm(), convex: convex(s.sense()) },
        XSurface::Cone(c) => {
            let k = c.half_angle().det_tan();
            if !(k.is_finite() && k != 0.0) {
                return None;
            }
            let z = v3(*c.frame().z()).normalized()?;
            let apex = p3(c.frame().origin()) + z * (-c.radius().mm() / k);
            let a = if k > 0.0 { z } else { -z };
            Surf::Cone { v: apex, a, half: c.half_angle().abs(), convex: convex(c.sense()) }
        }
        XSurface::Torus(t) => Surf::Torus {
            o: p3(t.frame().origin()),
            a: v3(*t.frame().z()).normalized()?,
            big: t.major().mm(),
            h: 0.0,
            r: t.minor().mm(),
            convex: convex(t.sense()),
        },
        _ => return None,
    })
}

impl Surf {
    /// Whether `other` is this surface, with the same outward side, within `tol`.
    pub(crate) fn same(&self, other: &Surf, tol: f64) -> bool {
        match (*self, *other) {
            (Surf::Plane { n, d }, Surf::Plane { n: m, d: e }) => n.dot(m) > 1.0 - 1e-9 && (d - e).abs() < tol,
            (Surf::Cylinder { o, a, r, convex }, Surf::Cylinder { o: o2, a: a2, r: r2, convex: c2 }) => {
                a.dot(a2).abs() > 1.0 - 1e-9 && (r - r2).abs() < tol && convex == c2 && (o2 - o - a * (o2 - o).dot(a)).len() < tol
            }
            (Surf::Sphere { c, r, convex }, Surf::Sphere { c: c2, r: r2, convex: k2 }) => c.dist(c2) < tol && (r - r2).abs() < tol && convex == k2,
            (Surf::Cone { v, a, half, convex }, Surf::Cone { v: v2, a: a2, half: h2, convex: k2 }) => {
                v.dist(v2) < tol && a.dot(a2) > 1.0 - 1e-9 && (half - h2).abs() < 1e-9 && convex == k2
            }
            (Surf::Torus { o, a, big, h, r, convex }, Surf::Torus { o: o2, a: a2, big: b2, h: h2, r: r2, convex: k2 }) => {
                (o + a * h).dist(o2 + a2 * h2) < tol && a.dot(a2).abs() > 1.0 - 1e-9 && (big - b2).abs() < tol && (r - r2).abs() < tol && convex == k2
            }
            _ => false,
        }
    }
}

/// The edges (edge indices) face `face` of `b` uses, sorted.
pub fn face_edges(b: &Body, face: usize) -> Vec<u32> {
    let (Ok(brep), Ok(id), Some(ids)) = (b.scx(), b.face_id(face), b.ids()) else { return Vec::new() };
    let Some(f) = brep.face(id) else { return Vec::new() };
    let mut out: Vec<u32> = f.uses().filter_map(|u| ids.edge_index(u.edge().id())).filter_map(|e| u32::try_from(e).ok()).collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// Five points along edge `edge` (an edge index) of `b`, end to end.
fn edge_points(b: &Body, edge: u32) -> Vec<Vec3> {
    let (Ok(brep), Ok(id)) = (b.scx(), b.edge_id(edge as usize)) else { return Vec::new() };
    let Some(e) = brep.edge(id) else { return Vec::new() };
    let EdgeShape::Curve { curve, interval, .. } = e.shape() else { return Vec::new() };
    let (t0, t1) = (interval.min(), interval.max());
    (0..=4).map(|k| p3(curve.point(t0 + (t1 - t0) * k as f64 / 4.0))).collect()
}

/// The chosen faces and every face on the same surface joined to them (the halves of a hole's
/// wall), as face indices. Pieces of a face split on purpose (Split Face) stay apart.
pub fn with_same_surface(b: &Body, chosen: &[usize]) -> Vec<usize> {
    let Ok(brep) = b.scx() else { return chosen.to_vec() };
    let Some(ids) = b.ids() else { return chosen.to_vec() };
    let tol = (b.size() * 1e-7).max(1e-9) * 100.0;
    let faces: Vec<Face<'_>> = ids.faces.iter().filter_map(|&f| brep.face(f)).collect();
    let surfs: Vec<Option<Surf>> = faces.iter().map(|f| surf_from(f.surface(), scx_face_sense(*f)?)).collect();
    let edges: Vec<Vec<u32>> = (0..faces.len()).map(|i| face_edges(b, i)).collect();
    let keep = b.split_keep();
    let same_pair = |i: usize, j: usize| -> bool {
        if let (Some(Some(si)), Some(Some(sj))) = (surfs.get(i), surfs.get(j)) {
            return si.same(sj, tol);
        }
        // Free-form faces: on one surface when scx holds them on the same surface, the same way.
        match (faces.get(i), faces.get(j)) {
            (Some(a), Some(c)) => {
                matches!(a.surface(), XSurface::Nurbs(_) | XSurface::Procedural(_))
                    && a.surface() == c.surface()
                    && scx_face_sense(*a) == scx_face_sense(*c)
            }
            _ => false,
        }
    };
    let mut out: Vec<usize> = chosen.to_vec();
    let mut grew = true;
    while grew {
        grew = false;
        for i in 0..faces.len() {
            if out.contains(&i) {
                continue;
            }
            let mine = edges.get(i).map(Vec::as_slice).unwrap_or(&[]);
            let joins = out.iter().any(|j| {
                edges.get(*j).is_some_and(|theirs| {
                    theirs
                        .iter()
                        .any(|e| mine.binary_search(e).is_ok() && (keep.is_empty() || !crate::heal::on_split_line(&edge_points(b, *e), keep)))
                }) && same_pair(i, *j)
            });
            if joins {
                out.push(i);
                grew = true;
            }
        }
    }
    out
}
