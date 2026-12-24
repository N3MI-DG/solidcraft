//! A body read by SolidCraft's indices (each face's, edge's and vertex's position in id order, as
//! [`crate::Body::face_id`] and [`crate::query::Query`] number them), for code outside the kernel
//! that walks a body's topology: its faces' loops and the edges they use, the faces each edge
//! bounds, which side of a face its material lies on, and the curves and surfaces underneath
//! (scx's base `Curve`, `Curve2` and `Surface`). scx's topology handles stay in here.

use scx_brep::{Brep, Edge, EdgeId, EdgeShape, Face, FaceId, FaceSide, UseGeom, Vertex, VertexId};
use scx_curve::{Curve, Curve2};
use scx_num::frame::Sense;
use scx_surface::Surface;
use solidcraft_values::Vec3;

use crate::scx::Ids;

/// One use of an edge by a face's loop, in loop order.
#[derive(Clone, Copy, Debug)]
pub struct LoopUse<'a> {
    /// The edge's index; `None` for a use of a collapsed edge (a pole: no curve), which the
    /// body's indices leave out ([`Ids`]).
    pub edge: Option<usize>,
    /// Whether the loop runs along the edge's direction.
    pub forward: bool,
    /// The vertex (index) the use starts at, in the loop's direction.
    pub start: usize,
    /// The vertex the use ends at, in the loop's direction.
    pub end: usize,
    /// The use's curve in the face's (u, v) and its interval `[min, max]` (the edge's);
    /// `None` for a collapsed edge's use.
    pub pcurve: Option<(&'a Curve2, [f64; 2])>,
    /// A collapsed edge's use: its one (u, v) point.
    pub uv_point: Option<[f64; 2]>,
}

/// A body read by index ([module docs](self)).
#[derive(Clone, Copy)]
pub struct View<'a> {
    brep: &'a Brep,
    ids: &'a Ids,
}

impl std::fmt::Debug for View<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("View").field("faces", &self.ids.faces.len()).field("edges", &self.ids.edges.len()).finish_non_exhaustive()
    }
}

impl<'a> View<'a> {
    /// `b` with its ids `ids` (in id order).
    pub(crate) fn with_ids(b: &'a Brep, ids: &'a Ids) -> View<'a> {
        View { brep: b, ids }
    }

    /// The router's exact queries of the same body, by the same indices.
    #[must_use]
    pub fn query(&self) -> crate::query::Query<'a> {
        crate::query::Query::new(self.brep)
    }

    pub(crate) fn face_handle(&self, f: usize) -> Option<Face<'a>> {
        self.brep.face(*self.ids.faces.get(f)?)
    }

    pub(crate) fn edge_handle(&self, e: usize) -> Option<Edge<'a>> {
        self.brep.edge(*self.ids.edges.get(e)?)
    }

    fn vertex_handle(&self, v: usize) -> Option<Vertex<'a>> {
        self.brep.vertex(*self.ids.vertices.get(v)?)
    }

    pub(crate) fn face_index(&self, id: FaceId) -> Option<usize> {
        self.ids.face_index(id)
    }

    pub(crate) fn edge_index(&self, id: EdgeId) -> Option<usize> {
        self.ids.edge_index(id)
    }

    pub(crate) fn vertex_index(&self, id: VertexId) -> Option<usize> {
        self.ids.vertex_index(id)
    }

    /// How many faces.
    pub fn face_count(&self) -> usize {
        self.ids.faces.len()
    }

    /// How many edges.
    pub fn edge_count(&self) -> usize {
        self.ids.edges.len()
    }

    /// How many vertices.
    pub fn vertex_count(&self) -> usize {
        self.ids.vertices.len()
    }

    /// How many shells, of every kind.
    pub fn shell_count(&self) -> usize {
        self.brep.shells().len()
    }

    /// How many regions, the infinite one and voids included.
    pub fn region_count(&self) -> usize {
        self.brep.regions().len()
    }

    /// Face `f`'s surface.
    pub fn surface(&self, f: usize) -> Option<&'a Surface> {
        Some(self.face_handle(f)?.surface())
    }

    /// Edge `e`'s curve and the interval it runs over, `[min, max]` (start vertex to end);
    /// `None` for a collapsed edge.
    pub fn edge_curve(&self, e: usize) -> Option<(&'a Curve, [f64; 2])> {
        match self.edge_handle(e)?.shape() {
            EdgeShape::Curve { curve, interval } => Some((curve, [interval.min(), interval.max()])),
            EdgeShape::Collapsed => None,
        }
    }

    /// Whether edge `e`'s curve is a straight line.
    pub fn is_line(&self, e: usize) -> bool {
        matches!(self.edge_curve(e), Some((Curve::Line(_), _)))
    }

    /// Edge `e`'s start and end vertices.
    pub fn ends(&self, e: usize) -> Option<[usize; 2]> {
        let [a, b] = self.edge_handle(e)?.ends();
        Some([self.vertex_index(a)?, self.vertex_index(b)?])
    }

    /// Vertex `v`'s point.
    pub fn point(&self, v: usize) -> Option<Vec3> {
        let p = self.vertex_handle(v)?.point();
        Some(Vec3::new(p.x, p.y, p.z))
    }

    /// Each use of an edge by face `f`'s loops, in loop order: the edge's index, and whether the
    /// loop runs with the edge's direction. Empty past the faces.
    pub fn uses(&self, f: usize) -> Vec<(usize, bool)> {
        let Some(face) = self.face_handle(f) else { return Vec::new() };
        face.uses().filter_map(|u| Some((self.edge_index(u.record().edge)?, u.sense() == Sense::Forward))).collect()
    }

    /// Face `f`'s loops, outer first, each its uses in order; `None` past the faces or for a use
    /// whose edge or vertex is not the body's.
    pub fn loops(&self, f: usize) -> Option<Vec<Vec<LoopUse<'a>>>> {
        let face = self.face_handle(f)?;
        let mut out = Vec::with_capacity(face.loops().len());
        for l in face.loops() {
            let mut uses = Vec::with_capacity(l.len());
            for u in l.uses() {
                let edge = u.edge();
                let forward = u.sense() == Sense::Forward;
                let [a, b] = edge.ends();
                let [start, end] = if forward { [a, b] } else { [b, a] };
                let (pcurve, uv_point) = match u.geom() {
                    UseGeom::Pcurve { curve, interval } => (Some((curve, [interval.min(), interval.max()])), None),
                    UseGeom::Point(p) => (None, Some([p.x, p.y])),
                };
                let index = self.edge_index(edge.id());
                if index.is_none() && !matches!(edge.shape(), EdgeShape::Collapsed) {
                    return None;
                }
                uses.push(LoopUse { edge: index, forward, start: self.vertex_index(start)?, end: self.vertex_index(end)?, pcurve, uv_point });
            }
            out.push(uses);
        }
        Some(out)
    }

    /// The faces edge `e` bounds, once per use, in radial order.
    pub fn edge_faces(&self, e: usize) -> Vec<usize> {
        self.edge_handle(e).map_or_else(Vec::new, |e| e.fins().filter_map(|fin| self.face_index(fin.face)).collect())
    }

    /// How many face uses edge `e` has (0 past the edges).
    pub fn fin_count(&self, e: usize) -> usize {
        self.edge_handle(e).map_or(0, |e| e.fins().len())
    }

    /// Whether face `f`'s outward normal is its surface's natural normal (the material on its
    /// back side alone); `false` for the material on its front alone; `None` with material on
    /// both sides or neither (an inner face or a sheet), or past the faces.
    pub fn shell_forward(&self, f: usize) -> Option<bool> {
        let face = self.face_handle(f)?;
        let solid = |side: FaceSide| face.shell(side).region().is_solid();
        match (solid(FaceSide::Front), solid(FaceSide::Back)) {
            (false, true) => Some(true),
            (true, false) => Some(false),
            _ => None,
        }
    }

    /// [`View::shell_forward`] read against the face's label: a cylinder's or cone's natural
    /// normal taken as pointing away from its axis whatever its sense (a reversed one's points
    /// towards it), a plane's along its frame's z.
    pub fn label_forward(&self, f: usize) -> Option<bool> {
        let forward = self.shell_forward(f)?;
        let reversed = match self.face_handle(f)?.surface() {
            Surface::Cylinder(c) => c.sense() == Sense::Reversed,
            Surface::Cone(c) => c.sense() == Sense::Reversed,
            _ => false,
        };
        Some(forward != reversed)
    }

    /// Whether material lies on face `f`'s front side (along its surface's natural normal) and
    /// on its back side, `[front, back]`.
    pub fn material_sides(&self, f: usize) -> Option<[bool; 2]> {
        let face = self.face_handle(f)?;
        Some([face.shell(FaceSide::Front).region().is_solid(), face.shell(FaceSide::Back).region().is_solid()])
    }

    /// Which way face `f` faces: `true` when its surface's natural normal points out of the
    /// material, or with no material behind it (as `Body::face_sense`). `None` past the faces.
    pub fn face_sense(&self, f: usize) -> Option<bool> {
        let [front, back] = self.material_sides(f)?;
        Some(!front || back)
    }

    /// Each use of edge `e` by a face, in radial order: the face's index, and whether the use runs
    /// along the edge's direction. Empty past the edges; a face the body's indices do not name is
    /// left out.
    pub fn edge_uses(&self, e: usize) -> Vec<(usize, bool)> {
        self.edge_handle(e)
            .map_or_else(Vec::new, |e| e.fins().filter_map(|fin| Some((self.face_index(fin.face)?, fin.sense == Sense::Forward))).collect())
    }

    /// The edges (indices, ascending) only one face uses: an open sheet's rim
    /// ([`crate::surfaces::open_edges`]).
    pub fn open_edges(&self) -> Vec<usize> {
        let mut open: Vec<usize> = crate::surfaces::open_edges(self.brep).into_iter().filter_map(|e| self.edge_index(e)).collect();
        open.sort_unstable();
        open
    }

    /// Whether no shell holds a wire edge or a lone vertex.
    fn bare(&self) -> bool {
        self.brep.shells().all(|s| s.record().wires.is_empty() && s.record().lone_vertices.is_empty())
    }

    /// Whether the body has exactly one shell of faces and no wire edge or lone vertex: an open
    /// sheet's one shell.
    pub fn one_sheet_shell(&self) -> bool {
        self.bare() && self.brep.shells().filter(|s| s.faces().next().is_some()).count() == 1
    }

    /// The faces (indices, in the shell's order) of the one shell bounding material (a closed
    /// solid's), with no wire edge or lone vertex anywhere; `None` otherwise, or for a face the
    /// body's indices do not name.
    pub fn one_solid_shell(&self) -> Option<Vec<usize>> {
        if !self.bare() {
            return None;
        }
        let mut solid = self.brep.shells().filter(|s| s.region().is_solid());
        let shell = solid.next()?;
        if solid.next().is_some() {
            return None;
        }
        shell.faces().map(|(f, _)| self.face_index(f.id())).collect()
    }

    /// Whether every edge is used by exactly two faces and every face bounds material on one
    /// side alone: a closed manifold solid's boundary.
    pub fn is_manifold_solid(&self) -> bool {
        (0..self.ids.edges.len()).all(|e| self.fin_count(e) == 2) && (0..self.ids.faces.len()).all(|f| self.shell_forward(f).is_some())
    }
}

impl crate::Body {
    /// The body read by index ([`View`]); refused for a mesh body, as [`crate::Body::scx`].
    pub fn view(&self) -> crate::Result<View<'_>> {
        let held = self.scx_held()?;
        Ok(View::with_ids(held.brep(), held.ids()))
    }

    /// Whether the two bodies hold the same topology and geometry, entity by entity (ids,
    /// records, surfaces and curves); a mesh body matches nothing.
    pub fn same_exact(&self, other: &crate::Body) -> bool {
        matches!((self.scx(), other.scx()), (Ok(a), Ok(b)) if same_brep(a, b))
    }

    /// Whether `other` has the same content, whatever its colour, paint or history: it is this
    /// very body ([`crate::Body::same_shape`], the quick yes), or [`Self::same_exact`].
    pub fn same_content(&self, other: &crate::Body) -> bool {
        self.same_shape(other) || self.same_exact(other)
    }
}

/// Whether two B-reps hold the same topology and geometry, entity by entity.
fn same_brep(a: &Brep, b: &Brep) -> bool {
    a.regions().len() == b.regions().len()
        && a.shells().len() == b.shells().len()
        && a.faces().len() == b.faces().len()
        && a.edges().len() == b.edges().len()
        && a.vertices().len() == b.vertices().len()
        && a.regions().zip(b.regions()).all(|(x, y)| x.id() == y.id() && x.record() == y.record())
        && a.shells().zip(b.shells()).all(|(x, y)| x.id() == y.id() && x.record() == y.record())
        && a.faces().zip(b.faces()).all(|(x, y)| {
            x.id() == y.id() && x.surface() == y.surface() && x.record().sides == y.record().sides && x.record().loops == y.record().loops
        })
        && a.edges().zip(b.edges()).all(|(x, y)| x.id() == y.id() && x.geometry() == y.geometry() && x.adjacency() == y.adjacency())
        && a.vertices().zip(b.vertices()).all(|(x, y)| x.id() == y.id() && x.record() == y.record())
}

impl crate::query::Query<'_> {
    /// The body the query reads, by index ([`View`]); `None` for a body with no B-rep.
    #[must_use]
    pub fn view(&self) -> Option<View<'_>> {
        Some(View::with_ids(self.brep()?, self.view_ids()))
    }
}
