//! Revolve-to-plane: how far to revolve a planar profile so it meets a plane, as
//! `solidcraft_kernel::revolve_plane`. The values are the decision's ([`SweepToPlane`],
//! [`Fallback`], [`Extremum`]); the decision itself ([`sweep_to_plane`]) is unported: scx has no
//! revolve-to-plane sweep angle yet.

use solidcraft_values::{Plane, Region2, Vec2, Vec3};

use crate::Result;

/// A sweep to the extremum of signed distance, and which side of the plane the profile starts on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Extremum {
    /// Radians, in `(0, 2π)`.
    pub radians: f64,
    /// The profile starts on the positive side of the plane.
    pub start_positive: bool,
}

/// What to build when neither half-turn through the axis lands its end cap on the plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fallback {
    /// Sweep to this extremum and trim.
    Extremum(Extremum),
    /// The plane is nearer the profile than a revolve can build.
    TooClose,
    /// The profile already lies in the plane.
    ProfileInPlane,
    /// The orbit never meets the plane.
    OutOfReach,
}

/// How to revolve one outer loop onto a plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SweepToPlane {
    /// The plane contains the axis. `attempts` are `(radians, end cap faces the positive
    /// normal)`, the shorter crossing of each radial side, in that order. `fallback` is used
    /// when neither end cap lands on the plane.
    ThroughAxis {
        /// The two candidate sweeps.
        attempts: [(f64, bool); 2],
        /// Used when neither attempt's end cap is on the plane.
        fallback: Fallback,
    },
    /// Sweep to this extremum of signed distance.
    Extremum(Extremum),
    /// Every point of the profile is on the axis.
    OnAxis,
    /// The profile already lies in the plane.
    ProfileInPlane,
    /// The plane is nearer the profile than a revolve can build.
    TooClose,
    /// The orbit never meets the plane.
    OutOfReach,
    /// The axis direction is zero or not finite.
    Invalid,
}

/// Where the outer loop of `region` on `sketch`, revolved about the axis through `axis_origin`
/// along `axis_dir`, first meets the plane through `target_origin` with unit normal
/// `target_normal`.
///
/// # Errors
/// Unported: scx has no revolve-to-plane sweep angle yet (main's is solidcore's
/// `geom::revolve_plane`, exact per profile segment), so no decision is made up.
pub fn sweep_to_plane(
    sketch: &Plane,
    axis_origin: Vec2,
    axis_dir: Vec2,
    region: &Region2,
    target_origin: Vec3,
    target_normal: Vec3,
) -> Result<SweepToPlane> {
    let _ = (sketch, axis_origin, axis_dir, region, target_origin, target_normal);
    Err(crate::route::unported(
        crate::scx::gaps::Gap::Helper,
        "revolve to a plane: the sweep angle at which a revolved profile first meets the plane",
    ))
}
