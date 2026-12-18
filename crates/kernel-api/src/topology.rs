//! A body's topology ([`Topologies`]): how many faces, edges and vertices it has, each face's
//! loops (its edges in order round each, and which way the loop runs along each), and each
//! edge's vertices and faces. Indices are the body's canonical order (`docs/native-brep.md`,
//! "Canonical order"), the order names and picks use, whichever kernel holds the body. No
//! geometry: a feature reads a face's boundary here, then asks the kernel about each edge.

/// One loop of a face.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FaceLoop {
    /// Edges in order round the loop, each with whether the loop runs along it (from its start
    /// vertex to its end).
    Edges(Vec<(usize, bool)>),
    /// A loop of one vertex (the apex of a cone, the pole of a sphere).
    Vertex(usize),
}

impl FaceLoop {
    /// The loop's edges in order; none for a loop of one vertex.
    pub fn edges(&self) -> impl Iterator<Item = usize> + '_ {
        let edges: &[(usize, bool)] = match self {
            FaceLoop::Edges(e) => e,
            FaceLoop::Vertex(_) => &[],
        };
        edges.iter().map(|&(e, _)| e)
    }
}

/// How many faces, edges and vertices a body has.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TopologyCounts {
    /// Faces.
    pub faces: usize,
    /// Edges.
    pub edges: usize,
    /// Vertices.
    pub vertices: usize,
}
