//! Planar regions ([`Regions`]): booleans of regions of a plane and offsets of their loops,
//! general to any kernel. A region is its outer loop and its holes ([`Region2`]), each a chain
//! of lines, circular arcs and free-form segments in the plane's coordinates.

use crate::{Region2, Vec2, Vec3};

/// Where a point lies against a planar region ([`Regions::region_place`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RegionPlace {
    /// In the material: inside the outer loop and outside every hole.
    Inside,
    /// Outside the outer loop, or inside a hole.
    Outside,
    /// On a loop of the region, or within rounding of it.
    Boundary,
}

/// A direction in a region's plane ([`Regions::region_reach_lower`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlaneDirection {
    /// A direction given in the plane's coordinates, taken exactly.
    Plane(Vec2),
    /// The 3D direction `onto` as seen in the plane whose axes are `x` and `y`:
    /// `(x·onto, y·onto)`, each dot product enclosed with outward rounding.
    Projected {
        /// The plane's first axis.
        x: [f64; 3],
        /// The plane's second axis.
        y: [f64; 3],
        /// The 3D direction.
        onto: [f64; 3],
    },
}

/// A planar face of a body lying in a plane ([`Regions::planar_faces_on`]).
#[derive(Clone, Debug, PartialEq)]
pub struct PlanarFaceOn {
    /// The face's index in the body's record.
    pub face: usize,
    /// The face's outward unit normal.
    pub outward: Vec3,
    /// The face as regions in the plane's coordinates, holes included.
    pub regions: Vec<Region2>,
}

/// One planar face of a body parallel to a plane (the router's `parallel_faces`).
#[derive(Clone, Debug, PartialEq)]
pub struct ParallelFace {
    /// The face as regions in the plane's coordinates, holes included.
    pub regions: Vec<Region2>,
    /// The face's level along the plane's normal (0 in the plane).
    pub level: f64,
    /// Whether the face's outward normal is the plane's normal.
    pub up: bool,
}

/// A body's faces seen along a plane's normal (the router's `parallel_faces`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ParallelFaces {
    /// The planar faces parallel to the plane, in the body's face order.
    pub faces: Vec<ParallelFace>,
    /// Faces along the normal (walls).
    pub walls: usize,
    /// Faces neither parallel to the plane nor along its normal: counted, not read.
    pub other: usize,
    /// The tolerance the faces were read to (mm), the body's own.
    pub tolerance: f64,
}
