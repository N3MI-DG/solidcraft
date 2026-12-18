//! Bodies built face by face: an operation that rebuilds part of a body from its own topology
//! (an emboss on a cylinder, a raised band, a deleted face healed by its neighbours) takes the
//! body apart ([`Assembly::from_body`]), takes faces away, adds faces bounded by new or existing
//! edges, and finishes into a body through scx's shared finishing step
//! ([`scx_step::assemble::Assembler`]): exact pcurves for every use, shared edges, shells and
//! orientation.
//!
//! Faces keep the convention the operation gives them: each face's loops are seen from the side
//! the material is not on (the outward side), the outer loop counter-clockwise and holes
//! clockwise there; [`AFace::natural_out`] says whether the surface's natural normal points that
//! way.

use std::collections::BTreeMap;

use scx_brep::{EdgeId, EdgeShape, FaceId, FaceSide};
use scx_curve::{Curve, Line};
use scx_num::frame::Sense;
use scx_num::vector3d::Point3;
use scx_step::assemble::{Assembler, BoundSpec, EdgeSpec, FaceSpec, ShellSpec};
use scx_step::{ShellRole, SolidOrSheet, Uncertainty};
use scx_surface::Surface;
use solidcraft_geom::prelude::*;
use solidcraft_values::Vec3;

use crate::body::Body;
use crate::history::{EdgeOrigin, FaceProv};
use crate::{KernelError, Result};

fn invalid(m: impl std::fmt::Display) -> KernelError {
    KernelError::Failed(format!("rebuilding the B-rep: {m}"))
}

/// One edge of the assembly: its curve, run from `vertices[0]` to `vertices[1]`.
#[derive(Clone, Debug)]
pub struct AEdge {
    pub curve: Curve,
    /// Where the edge runs on its curve, as given; the finished edge runs between its
    /// vertices' feet on the curve.
    pub interval: [f64; 2],
    pub vertices: [u32; 2],
    pub tolerance: f64,
    /// The source body's edge (by index) this edge is, kept as it was.
    pub source: Option<usize>,
    /// The source body's edges this new edge is (a piece of, or the moved) edge of.
    pub of: Vec<usize>,
}

/// One use of an edge in a face's loop: the loop runs along it from its start (`forward`) or
/// from its end.
#[derive(Clone, Debug)]
pub struct AUse {
    pub edge: u32,
    pub forward: bool,
}

/// One face of the assembly: its surface, whether its natural normal points out of the
/// material, its loops (outer first) seen from outside, and the shell it belongs to (a shell of
/// the source body, by index).
#[derive(Clone, Debug)]
pub struct AFace {
    pub surface: Surface,
    pub natural_out: bool,
    pub loops: Vec<Vec<AUse>>,
    pub shell: usize,
}

/// A body taken apart: vertices, edges and faces that [`Assembly::finish`] builds into a body.
#[derive(Clone, Debug)]
pub struct Assembly {
    pub tolerance: f64,
    pub vertices: Vec<[f64; 3]>,
    pub edges: Vec<AEdge>,
    /// `None`: a face taken away.
    pub faces: Vec<Option<AFace>>,
    /// Point bounds (a loop at a pole) by face: their vertices.
    vertex_loops: BTreeMap<usize, Vec<u32>>,
    /// What each shell of the source is to its body.
    shells: Vec<ShellRole>,
}

/// A finished body, with where each face of the assembly went in it (`None`: taken away), by
/// the body's face index.
pub struct Finished {
    pub body: scx_brep::Brep,
    pub faces: Vec<Option<usize>>,
    /// For each edge of the body (by index), the assembly edge it is (`None`: an edge the
    /// finishing step added, such as a seam).
    pub edges: Vec<Option<usize>>,
}

impl Assembly {
    /// The body `b` taken apart, every face and edge as it is (face i and edge i of the
    /// assembly are the body's, by index). A face's point bounds (a loop at a pole of a sphere or
    /// a cone: one vertex, no edges) are kept as its vertex loops ([`Assembly::vertex_loops`]) and
    /// built again by [`Assembly::finish`] while the face is kept; the pole's collapsed edge is
    /// left for the finishing step to make again.
    pub fn from_body(b: &scx_brep::Brep) -> Result<Assembly> {
        let vertex_ids: Vec<scx_brep::VertexId> = b.vertices().map(|v| v.id()).collect();
        let edge_ids: Vec<EdgeId> = b.edges().map(|e| e.id()).collect();
        let shell_ids: Vec<scx_brep::ShellId> = b.shells().map(|s| s.id()).collect();
        let vertex = |v: scx_brep::VertexId| vertex_ids.binary_search(&v).ok().and_then(|i| u32::try_from(i).ok());
        // Each shell's role: a solid's shell is its outside when the region beyond it is the
        // outside, else it lines a void.
        let mut shells = vec![ShellRole::Sheet; shell_ids.len()];
        let mut faces = Vec::with_capacity(b.faces().len());
        let mut vertex_loops: BTreeMap<usize, Vec<u32>> = BTreeMap::new();
        for (fi, f) in b.faces().enumerate() {
            let (front, back) = (f.shell(FaceSide::Front), f.shell(FaceSide::Back));
            let natural_out = !front.region().is_solid();
            let (inner, outer) = if natural_out { (back, front) } else { (front, back) };
            let shell = shell_ids.binary_search(&inner.id()).map_err(|_| invalid("shell reference"))?;
            if inner.region().is_solid()
                && let Some(role) = shells.get_mut(shell)
            {
                *role = if outer.region().is_outside() { ShellRole::Outer } else { ShellRole::Void };
            }
            let mut loops = Vec::with_capacity(f.loops().len());
            for l in f.loops() {
                let mut lp = Vec::with_capacity(l.len());
                let mut point = None;
                for u in l.uses() {
                    let e = u.edge();
                    if matches!(e.shape(), EdgeShape::Collapsed) {
                        point = point.or_else(|| vertex(e.ends()[0]));
                        continue;
                    }
                    let edge = edge_ids.binary_search(&e.id()).map_err(|_| invalid("edge reference"))?;
                    lp.push(AUse { edge: index(edge)?, forward: u.sense() == Sense::Forward });
                }
                if lp.is_empty() {
                    if let Some(v) = point {
                        vertex_loops.entry(fi).or_default().push(v);
                    }
                    continue;
                }
                // Stored about the natural normal; the assembly sees loops from outside.
                if !natural_out {
                    reverse(&mut lp);
                }
                loops.push(lp);
            }
            faces.push(Some(AFace { surface: f.surface().clone(), natural_out, loops, shell }));
        }
        let tolerance = b.resolution().zone().mm();
        let mut edges = Vec::with_capacity(edge_ids.len());
        for (i, e) in b.edges().enumerate() {
            let [s, t] = e.ends();
            let vertices = [vertex(s).ok_or_else(|| invalid("vertex reference"))?, vertex(t).ok_or_else(|| invalid("vertex reference"))?];
            let (curve, interval) = match e.shape() {
                EdgeShape::Curve { curve, interval } => (curve.clone(), [interval.min(), interval.max()]),
                // A collapsed edge at a pole: the finishing step adds its own.
                _ => (Curve::Line(Line::through(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)).map_err(invalid)?), [0.0, 0.0]),
            };
            let tolerance = e.accuracy().map_or(tolerance, |a| a.acc.length().mm().max(tolerance));
            edges.push(AEdge { curve, interval, vertices, tolerance, source: Some(i), of: Vec::new() });
        }
        let vertices = b.vertices().map(|v| v.point()).map(|p| [p.x, p.y, p.z]).collect();
        Ok(Assembly { tolerance, vertices, edges, faces, vertex_loops, shells })
    }

    /// A new vertex at `p`.
    pub fn vertex(&mut self, p: Vec3) -> Result<u32> {
        if !p.is_finite() {
            return Err(invalid("a vertex off the finite range"));
        }
        self.vertices.push([p.x, p.y, p.z]);
        index(self.vertices.len() - 1)
    }

    /// A vertex's point.
    pub fn point(&self, v: u32) -> Option<Vec3> {
        self.vertices.get(v as usize).map(|p| Vec3::new(p[0], p[1], p[2]))
    }

    /// A new edge on `curve` over `interval`, from `a` to `b`.
    pub fn edge(&mut self, curve: Curve, interval: [f64; 2], a: u32, b: u32) -> Result<u32> {
        self.edges.push(AEdge { curve, interval, vertices: [a, b], tolerance: self.tolerance, source: None, of: Vec::new() });
        index(self.edges.len() - 1)
    }

    /// A new straight edge from vertex `a` to vertex `b`.
    pub fn line(&mut self, a: u32, b: u32) -> Result<u32> {
        let (Some(p), Some(q)) = (self.point(a), self.point(b)) else { return Err(invalid("vertex reference")) };
        if p.dist(q) <= self.tolerance {
            return Err(invalid("a line of no length"));
        }
        let line = Line::through(Point3::new(p.x, p.y, p.z), Point3::new(q.x, q.y, q.z)).map_err(invalid)?;
        self.edge(Curve::Line(line), [0.0, p.dist(q)], a, b)
    }

    /// Record that edge `e` is (a piece of, or the moved) edge `of` of the assembly: the source
    /// edges under `of` are under `e`.
    pub fn piece(&mut self, e: u32, of: u32) {
        let roots: Vec<usize> = match self.edges.get(of as usize) {
            Some(x) => x.source.map(|s| vec![s]).unwrap_or_else(|| x.of.clone()),
            None => Vec::new(),
        };
        if let Some(x) = self.edges.get_mut(e as usize) {
            for r in roots {
                if !x.of.contains(&r) {
                    x.of.push(r);
                }
            }
        }
    }

    /// A new face.
    pub fn face(&mut self, face: AFace) {
        self.faces.push(Some(face));
    }

    /// The point bounds of face `face` (by index in the assembly): each a vertex the face closes
    /// in, as at a pole.
    pub fn vertex_loops(&self, face: usize) -> &[u32] {
        self.vertex_loops.get(&face).map_or(&[], Vec::as_slice)
    }

    /// Give face `face` (by index in the assembly) a point bound at vertex `v`: a face added
    /// in place of one that closed in a pole keeps that pole so.
    pub fn add_vertex_loop(&mut self, face: usize, v: u32) -> Result<()> {
        if self.faces.get(face).is_none_or(Option::is_none) || self.vertices.get(v as usize).is_none() {
            return Err(invalid("a vertex loop on no face or no vertex"));
        }
        self.vertex_loops.entry(face).or_default().push(v);
        Ok(())
    }

    /// Where an edge use starts and ends (in the loop's direction).
    pub fn ends(&self, u: &AUse) -> Option<(u32, u32)> {
        let e = self.edges.get(u.edge as usize)?;
        let [a, b] = e.vertices;
        Some(if u.forward { (a, b) } else { (b, a) })
    }

    /// The body of the faces left and added, by scx's finishing step: shells as the source's
    /// (a shell left with no face is dropped), each use's exact pcurve, orientation by parity
    /// and each solid shell's volume sign.
    pub fn finish(&self) -> Result<Finished> {
        let kept: Vec<usize> = self.faces.iter().enumerate().filter(|(_, f)| f.is_some()).map(|(i, _)| i).collect();
        // The shells that keep a face, renumbered.
        let mut shell_at: BTreeMap<usize, usize> = BTreeMap::new();
        for &i in &kept {
            if let Some(Some(f)) = self.faces.get(i) {
                let next = shell_at.len();
                shell_at.entry(f.shell).or_insert(next);
            }
        }
        let mut roles = vec![ShellRole::Sheet; shell_at.len()];
        for (&s, &k) in &shell_at {
            if let Some(slot) = roles.get_mut(k) {
                *slot = self.shells.get(s).copied().unwrap_or(ShellRole::Sheet);
            }
        }
        let solid = roles.iter().any(|r| *r != ShellRole::Sheet);
        if solid && roles.contains(&ShellRole::Sheet) {
            return Err(crate::scx::gaps::unported(crate::scx::gaps::Gap::SheetsAndWires, "a body of solids and sheets rebuilt face by face").into());
        }
        // The edges a kept face uses.
        let mut used = vec![false; self.edges.len()];
        for u in kept.iter().filter_map(|&i| self.faces.get(i).and_then(Option::as_ref)).flat_map(|f| f.loops.iter().flatten()) {
            if let Some(slot) = used.get_mut(u.edge as usize) {
                *slot = true;
            }
        }
        // The vertices those edges end and the kept faces' point bounds: a vertex nothing uses
        // (left by a face taken away) is no part of the body.
        let mut used_vertex = vec![false; self.vertices.len()];
        let edge_ends = self.edges.iter().zip(&used).filter(|(_, u)| **u).flat_map(|(e, _)| e.vertices);
        let point_bounds = kept.iter().filter_map(|i| self.vertex_loops.get(i)).flatten().copied();
        for v in edge_ends.chain(point_bounds) {
            if let Some(slot) = used_vertex.get_mut(v as usize) {
                *slot = true;
            }
        }
        let failed = |e: &dyn std::fmt::Display| invalid(e);
        let (body, said) = crate::scx::with_cx(|cx| {
            let shells = roles.iter().enumerate().map(|(k, role)| ShellSpec { entity: k as u64, role: *role, reversed: false }).collect();
            let kind = if solid { SolidOrSheet::Solid } else { SolidOrSheet::Sheet };
            let mut asm = Assembler::new(cx.doc, kind, Uncertainty::Stated(self.tolerance), scx_step::ProvedTo::Document, shells, None);
            let mut budget = cx.budget();
            let mut corners = Vec::with_capacity(self.vertices.len());
            for (i, p) in self.vertices.iter().enumerate() {
                if !used_vertex.get(i).copied().unwrap_or(false) {
                    corners.push(None);
                    continue;
                }
                corners.push(Some(asm.add_vertex(i as u64, Point3::new(p[0], p[1], p[2])).map_err(|e| failed(&e))?));
            }
            let mut edges: Vec<Option<(EdgeId, Sense)>> = Vec::with_capacity(self.edges.len());
            for (i, e) in self.edges.iter().enumerate() {
                if !used.get(i).copied().unwrap_or(false) {
                    edges.push(None);
                    continue;
                }
                let [s, t] = e.vertices;
                let (Some(Some(start)), Some(Some(end))) = (corners.get(s as usize), corners.get(t as usize)) else {
                    return Err(invalid("vertex reference"));
                };
                let spec = EdgeSpec { entity: i as u64, curve_entity: i as u64, curve: e.curve.clone(), start: *start, end: *end, same_sense: true };
                edges.push(Some(asm.add_edge(spec, &mut budget, cx.stop).map_err(|e| failed(&e))?));
            }
            for &i in &kept {
                let Some(Some(f)) = self.faces.get(i) else { continue };
                let mut bounds = Vec::with_capacity(f.loops.len());
                for (li, l) in f.loops.iter().enumerate() {
                    let mut uses = Vec::with_capacity(l.len());
                    for u in l {
                        let Some(Some((id, sense))) = edges.get(u.edge as usize) else { return Err(invalid("edge reference")) };
                        let sense = if u.forward { *sense } else { sense.reversed() };
                        asm.copy_use(u64::from(u.edge), sense);
                        uses.push((*id, sense));
                    }
                    bounds.push(BoundSpec { uses, outer: li == 0, pcurves: Vec::new() });
                }
                let points = self
                    .vertex_loops
                    .get(&i)
                    .into_iter()
                    .flatten()
                    .filter_map(|v| corners.get(*v as usize).and_then(Option::as_ref))
                    .map(|c| c.id())
                    .collect();
                let shell = shell_at.get(&f.shell).copied().unwrap_or(0);
                asm.add_face(FaceSpec { entity: i as u64, shell, surface: f.surface.clone(), natural: f.natural_out, bounds, points });
            }
            asm.finish(cx).map_err(|e| failed(&e))
        })?;
        let face_ids: Vec<FaceId> = body.faces().map(|f| f.id()).collect();
        let edge_ids: Vec<EdgeId> = body.edges().map(|e| e.id()).collect();
        let mut faces = vec![None; self.faces.len()];
        for (key, id) in &said.faces {
            if let (Some(slot), Ok(j)) = (usize::try_from(*key).ok().and_then(|k| faces.get_mut(k)), face_ids.binary_search(id)) {
                *slot = Some(j);
            }
        }
        let mut edges = vec![None; edge_ids.len()];
        for (key, id) in &said.edges {
            if let (Ok(j), Ok(k)) = (edge_ids.binary_search(id), usize::try_from(*key))
                && let Some(slot) = edges.get_mut(j)
                && slot.is_none()
            {
                *slot = Some(k);
            }
        }
        Ok(Finished { body, faces, edges })
    }
}

/// Reverse a loop: the same edges, the other way round.
fn reverse(l: &mut [AUse]) {
    l.reverse();
    for u in l {
        u.forward = !u.forward;
    }
}

fn index(i: usize) -> Result<u32> {
    u32::try_from(i).map_err(|_| invalid("too many items"))
}

/// The body of `finished`, built from the one operand `from`, with the history whose faces are
/// `faces` (in the assembly's face order, taken-away faces skipped): each kept edge the operand
/// edge it is, each re-made one the operand edges it is a piece of, each new one where its two
/// faces meet (no source edge).
pub fn body_with_history(finished: Finished, assembly: &Assembly, from: &Body, faces: Vec<FaceProv>) -> Result<Body> {
    // The provenance of each body face, from the assembly's face order.
    let mut provs: Vec<Option<FaceProv>> = vec![None; finished.body.faces().len()];
    let mut given = faces.into_iter();
    for k in finished.faces.iter().flatten() {
        let p = given.next().ok_or_else(|| invalid("history: fewer faces than the body"))?;
        *provs.get_mut(*k).ok_or_else(|| invalid("history: face"))? = Some(p);
    }
    let faces: Option<Vec<FaceProv>> = provs.into_iter().collect();
    let edges: Vec<Vec<EdgeOrigin>> = finished
        .edges
        .iter()
        .map(|a| match a.and_then(|a| assembly.edges.get(a)) {
            Some(AEdge { source: Some(edge), .. }) => crate::record::pieces_of(0, [*edge]),
            Some(AEdge { of, .. }) => crate::record::pieces_of(0, of.iter().copied()),
            None => Vec::new(),
        })
        .collect();
    let body = Body::of_scx(crate::scx::ScxBody::hold(finished.body));
    Ok(crate::record::attach(body, &crate::record::counts(&[from]), faces, &edges))
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::*;

    /// A sphere's and a cone's poles are point bounds: taken apart they are vertex loops or the
    /// collapsed edges of their loops, and finished again the body is the one taken apart (its
    /// faces and its volume).
    #[test]
    fn bodies_with_poles_come_apart_and_back() {
        let v = Vec3::new;
        let sphere = crate::sphere(v(0.0, 0.0, 0.0), 5.0).unwrap();
        let cone = crate::loft_to_point(
            &solidcraft_values::Plane::XY,
            &solidcraft_values::Loop2::circle(solidcraft_values::Vec2::ZERO, 4.0),
            v(0.0, 0.0, 6.0),
        );
        for body in std::iter::once(sphere).chain(cone.ok()) {
            let asm = Assembly::from_body(body.scx().unwrap()).unwrap();
            // scx closes a loop at a pole with a collapsed edge (a loop of its own only where
            // nothing else bounds the face there): taken apart, the pole is a vertex loop or a
            // collapsed edge the assembly writes again.
            let collapsed = body.scx().unwrap().edges().any(|e| matches!(e.shape(), EdgeShape::Collapsed));
            assert!(collapsed || (0..asm.faces.len()).any(|f| !asm.vertex_loops(f).is_empty()), "a pole is a point bound");
            let done = asm.finish().unwrap();
            let again = Body::of_scx(crate::scx::ScxBody::hold(done.body));
            assert_eq!(again.face_count(), body.face_count());
            let (a, b) = (crate::measure(&body).unwrap().volume, crate::measure(&again).unwrap().volume);
            assert!((a - b).abs() <= 1e-9 * a.abs(), "{a} vs {b}");
        }
    }
}
