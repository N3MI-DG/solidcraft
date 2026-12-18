//! Placement maths: affine maps as row-vector matrices ([`Matrix`]: rows 0-2 the images of x, y
//! and z, row 3 the translation, `p' = p·A + t`), and the results and refusals of placement
//! queries. Every value is plain numbers, so the application holds no kernel type.

/// An affine map in the row-vector convention: rows 0-2 the images of x, y and z, row 3 the
/// translation, the fourth column `(0, 0, 0, 1)`.
pub type Matrix = [[f64; 4]; 4];

/// A quad offset from its own plane on both sides: its unit normal, its corners moved along the
/// normal and its corners moved against it (the router's `affine::offset_quad`).
pub type OffsetQuad = ([f64; 3], [[f64; 3]; 4], [[f64; 3]; 4]);

/// Where a closed loop lies against another ([`Affine::loop_placement`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoopPlacement {
    /// Farther than the distance from the other loop everywhere, and held by it.
    Inside,
    /// Farther than the distance from the other loop everywhere, and not held by it.
    Outside,
    /// Along the other loop everywhere, within the distance.
    Coincident,
    /// Within the distance of the other loop in places, but not along it everywhere.
    Crossing,
}

/// A loop's signed area (positive counter-clockwise) and a proved bound on its rounding
/// ([`Affine::loop_signed_area`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SignedArea {
    /// The area as computed.
    pub value: f64,
    /// The bound on its error.
    pub bound: f64,
}

impl SignedArea {
    /// Its sign when the bound decides it: `Some(true)` positive (counter-clockwise),
    /// `Some(false)` negative, `None` when the area is within its bound of zero.
    #[must_use]
    pub fn sign(&self) -> Option<bool> {
        if self.value > self.bound {
            Some(true)
        } else if self.value < -self.bound {
            Some(false)
        } else {
            None
        }
    }
}

/// Numbers a placement call refuses, in the kernel's words: a number not finite, an axis of no
/// length, a map that is not regular.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct AffineRefused(pub String);

/// Why an axis query on a placed body ([`Affine::extent_along`], [`Affine::along_own_axes`],
/// [`Affine::square_plane_offset`]) is refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AxisRefusal {
    /// A number is not finite.
    NotFinite,
    /// The axis is zero.
    ZeroAxis,
    /// The placement flattens space.
    FlatMap,
    /// The build has no kernel to answer (the stub build, `docs/design/kernel-layer.md` §3).
    NoKernel,
}

/// A planar face square to a direction ([`crate::OpKind::Affine`]): its level and tolerance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SquareFaceLevel {
    /// The signed distance from the origin to the face's plane, along the direction.
    pub level: f64,
    /// The face's own tolerance: levels closer than this are the same level on the face.
    pub tolerance: f64,
}
