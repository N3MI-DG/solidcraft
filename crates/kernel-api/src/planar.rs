//! Planar helpers ([`Planar`]): the arcs a sketch tool draws from its picks, the circle a curve
//! drawn as short lines lies on, the side of a sketch curve a region lies on, the turn between two path directions, a frame section's corners, paper
//! strokes and the runs a round-joined line is stroked in, where a board's drilled hole reaches,
//! whether a path runs through a profile's inside, and a sketch plane's normal and points as a sketch solver holds them. Plain numbers and the
//! record's values in, plain numbers out.

/// A planar helper the kernel refuses, in its words: a direction not finite or of no length.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct PlanarRefused(pub String);
