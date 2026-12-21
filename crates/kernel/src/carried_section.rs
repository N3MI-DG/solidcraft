//! A section swept along a long smooth path of many lines and arcs as a solid of few faces
//! ([`sweep_smooth`]): main's #35311 builds one B-spline face for each side of the section along
//! the whole path and a plane at each end, writing the record itself from cad-geom's carried rails.
//!
//! On scx there is no builder of a body from such rails yet, so [`sweep_smooth`] answers with the
//! port's typed unported error, and its callers sweep piece by piece as they do where it gives no
//! body.

use solidcraft_values::{Plane, Region2};

use crate::scx::gaps::{Gap, unported};
use crate::{Body, KernelError, PathSeg, Result};

/// How the section ends at one end of the path, over a length of it (mm): main's
/// `cad_geom::carried::PathEnd`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PathEnd {
    /// Cut square.
    Square,
    /// Shrunk toward the path at a steady rate.
    Taper(f64),
    /// Shrunk toward the path as a quarter of an ellipse rounds off.
    Round(f64),
}

/// `region`, on `plane` at the start of `path` and square to it, swept along `path` as one solid
/// of a face for each side of the region, within `tolerance` (mm) of the exact sweep, its `ends`
/// as [`PathEnd`] asks.
///
/// # Errors
/// Always on scx for now: the port's unported error (scx gives no body built from carried rails).
pub fn sweep_smooth(_plane: &Plane, _region: &Region2, _path: &[PathSeg], _tolerance: f64, _ends: [PathEnd; 2]) -> Result<Option<Body>> {
    Err(KernelError::from(unported(Gap::Sweeps, "a smooth sweep of few faces along a path (main's carried sections, #35311)")))
}
