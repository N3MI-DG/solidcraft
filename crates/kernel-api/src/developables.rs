//! Developable surfaces laid flat ([`Developables`]): a plane's, a cylinder's or a cone's chart
//! (the map of its parameters onto the plane that keeps lengths) at a depth along its normal,
//! curves of its parameters carried through it, and the cubic pieces that follow a curve
//! carried into the flat, each proved within a tolerance of it. General to any kernel: what a
//! sheet is made of, and where its neutral surface lies through the thickness, is the
//! application's.

/// Why a kernel does not lay a surface's parameters flat ([`Developables`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DevelopRefused {
    /// A cylinder's radius, or its radius at the depth, is not above 0.
    Radius,
    /// A cone's half angle is not strictly between 0 and a quarter turn.
    HalfAngle,
    /// A point on a cone's apex, or past it at the depth, where the chart has no direction.
    Apex,
    /// A curve no spans within the kernel's budget are proved to follow within the target.
    NotCertified,
    /// A number of the surface, the depth or a point that is not finite.
    NotFinite,
    /// A surface or curve the chart does not read: not a plane, a cylinder or a cone, or a curve
    /// that is not a B-spline of its parameters.
    Unreadable,
    /// The build has no kernel to answer (the stub build, `docs/design/kernel-layer.md` §3).
    NoKernel,
}
