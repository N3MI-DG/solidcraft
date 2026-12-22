//! SolidCraft's plain value types: points and vectors ([`Vec2`], [`Vec3`]), sketch planes
//! ([`Plane`]) and planar profiles ([`Seg2`], [`Loop2`], [`Region2`]).
//!
//! Every SolidCraft crate takes them from here, never from `cad_values` or a kernel crate, so
//! moving to scx-num's types is a change to this crate and the code that uses them, not to
//! imports (docs/scx-value-types.md). Today they are `cad_values`'s.
#![forbid(unsafe_code)]

pub use cad_values::*;

/// The modules under their own paths, as `cad_values` names them.
pub mod plane {
    pub use cad_values::plane::*;
}
/// Planar profiles.
pub mod profile {
    pub use cad_values::profile::*;
}
/// Points and vectors.
pub mod vec {
    pub use cad_values::vec::*;
}

/// The display mesh: one type from the kernel's tessellation to the viewport.
pub mod mesh;
pub mod wire;

pub use mesh::{Mesh, MeshBufferLimits};

/// How a message numbers the faces, edges and vertices of a body (behaviour decision 98).
pub mod numbering {
    /// The number a message for the user gives the face, edge or vertex at `index` in its body's
    /// order: counted from 1, so the body's first face (index 0) is face 1. Typed data (feature
    /// notes, command parameters and results, failure locations) keeps the index from 0; only the
    /// words say this number.
    #[must_use]
    pub const fn shown(index: usize) -> usize {
        index.saturating_add(1)
    }
}
