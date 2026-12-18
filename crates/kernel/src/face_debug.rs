//! How scx holds each face of a body, for the Surface Types view ([`face_kinds`],
//! [`face_debug`]). Read from the body as scx stores it: its surface kinds, NURBS nets, loops and
//! accuracies. Nothing is measured on the face's shape, so a flat face held as a B-spline is a
//! [`FaceKind::Spline`].

use std::collections::{BTreeMap, BTreeSet};

use scx_brep::{EdgeShape, FaceSide};
use scx_curve::Curve as XCurve;
use scx_nurbs_surface::{NurbsSurface, ParamAxis};
use scx_surface::{Definition, Surface as XSurface};
pub use solidcraft_kernel_api::face_debug::{BlendKind, CurveKind, FaceDebug, FaceKind, SplineNet};

use crate::Body;

/// The kind of every face of `b`, in face order. A mesh body has one face, [`FaceKind::Mesh`].
#[must_use]
pub fn face_kinds(b: &Body) -> Vec<FaceKind> {
    if b.is_mesh() {
        return vec![FaceKind::Mesh; b.face_count()];
    }
    let Ok(brep) = b.scx() else { return vec![FaceKind::Other; b.face_count()] };
    (0..b.face_count()).map(|f| b.face_id(f).ok().and_then(|id| brep.face(id)).map_or(FaceKind::Other, |face| surface_kind(face.surface()))).collect()
}

/// What scx keeps about face `face` of `b`; `None` past its faces.
#[must_use]
pub fn face_debug(b: &Body, face: usize) -> Option<FaceDebug> {
    if face >= b.face_count() {
        return None;
    }
    if b.is_mesh() {
        return Some(FaceDebug::of_kind(FaceKind::Mesh));
    }
    let brep = b.scx().ok()?;
    let f = brep.face(b.face_id(face).ok()?)?;
    let surface = f.surface();
    let mut out = FaceDebug::of_kind(surface_kind(surface));
    match surface {
        XSurface::Nurbs(s) => out.net = Some(spline_net(s)),
        XSurface::Procedural(p) => {
            // scx keeps a procedural surface's exact net beside its definition.
            out.nurbs_form = true;
            out.net = Some(spline_net(p.net()));
            out.blend = matches!(p.definition(), Definition::Blend(_)).then_some(BlendKind::Procedural);
        }
        _ => {}
    }
    // Used forward: the face's normal points out of the material (its back is the solid side).
    let solid = |side| f.shell(side).region().is_solid();
    out.forward = match (solid(FaceSide::Front), solid(FaceSide::Back)) {
        (false, true) => Some(true),
        (true, false) => Some(false),
        _ => None,
    };
    out.loops = f.loops().len();
    out.domain = f.uv_box().map(|d| {
        let (lo, hi) = (d.min(), d.max());
        [[lo.x, hi.x], [lo.y, hi.y]]
    });
    // How often the face's loops run along each edge: twice is a seam.
    let mut uses: BTreeMap<scx_brep::EdgeId, usize> = BTreeMap::new();
    let mut vertices: BTreeSet<scx_brep::VertexId> = BTreeSet::new();
    let mut curves: BTreeMap<CurveKind, usize> = BTreeMap::new();
    let mut tolerance = b.tolerance();
    for u in f.uses() {
        let edge = u.edge();
        let n = uses.entry(edge.id()).or_default();
        *n += 1;
        if *n > 1 {
            continue;
        }
        if let EdgeShape::Curve { curve, .. } = edge.shape() {
            *curves.entry(curve_kind(curve)).or_default() += 1;
        }
        tolerance = tolerance.max(edge.accuracy().map_or(0.0, |r| r.acc.length().mm()));
        for v in [edge.start(), edge.end()] {
            if vertices.insert(v.id()) {
                tolerance = tolerance.max(v.accuracy().map_or(0.0, |r| r.acc.length().mm()));
            }
        }
    }
    out.seam_edges = uses.values().filter(|n| **n > 1).count();
    out.edges = uses.len();
    out.vertices = vertices.len();
    out.edge_curves = curves.into_iter().collect();
    out.tolerance = tolerance.is_finite().then_some(tolerance);
    Some(out)
}

/// The kind scx's surface is.
fn surface_kind(s: &XSurface) -> FaceKind {
    match s {
        XSurface::Plane(_) => FaceKind::Plane,
        XSurface::Cylinder(_) => FaceKind::Cylinder,
        XSurface::Cone(_) => FaceKind::Cone,
        XSurface::Sphere(_) => FaceKind::Sphere,
        XSurface::Torus(_) => FaceKind::Torus,
        XSurface::Nurbs(n) if n.weights().is_some() => FaceKind::Nurbs,
        XSurface::Nurbs(_) => FaceKind::Spline,
        XSurface::Procedural(p) => match p.definition() {
            Definition::Revolution(_) => FaceKind::Revolution,
            Definition::Extrusion(_) | Definition::Sweep(_) => FaceKind::Sweep,
            Definition::Blend(_) => FaceKind::Blend,
            _ => FaceKind::Other,
        },
        _ => FaceKind::Other,
    }
}

/// The kind scx's curve is. A parabola or a hyperbola, which have no kind of their own in the
/// view, count as splines.
fn curve_kind(c: &XCurve) -> CurveKind {
    match c {
        XCurve::Line(_) => CurveKind::Line,
        XCurve::Circle(_) => CurveKind::Circle,
        XCurve::Ellipse(_) => CurveKind::Ellipse,
        XCurve::Nurbs(n) if n.weights().is_some() => CurveKind::Nurbs,
        _ => CurveKind::Spline,
    }
}

/// The net of a spline surface, its knots given in full.
fn spline_net(s: &NurbsSurface<3>) -> SplineNet {
    let net = s.points();
    SplineNet {
        degree: [s.degree(ParamAxis::U), s.degree(ParamAxis::V)],
        points: [net.nrows(), net.ncols()],
        knots: [s.knots(ParamAxis::U).len(), s.knots(ParamAxis::V).len()],
        rational: s.weights().is_some(),
    }
}

#[cfg(test)]
#[path = "face_debug_tests.rs"]
mod tests;
