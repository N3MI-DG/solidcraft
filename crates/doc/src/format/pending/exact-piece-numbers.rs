//! Number tied face pieces by their exact area centroids and same-named edges by the midpoints of
//! their end vertices (decisions 27 and 28); nothing new is saved. An older design's references
//! that hold a piece's or an edge's former number are rewritten to its number now as it opens, its
//! joints' and its drawings' too; one saved on scx may hold numbers that counted poles as edges
//! (decision 57) as well. A number that could mean several edges or pieces is told by the point
//! saved with it, must be picked again, or waits for what it is on (`crate::former_names`,
//! `pole-edge-numbers.rs`).
//! The last release warns about the newer format number and opens the design, its numbers as
//! this build saved them.
use crate::naming::Numbering;
use serde_json::Value;

pub fn step(v: &mut Value) -> crate::Result<()> {
    if crate::former_names::saved_on_scx(v) {
        crate::former_names::follow(v, &[Numbering::Sampled, Numbering::SampledWithPoles])
    } else {
        crate::former_names::follow(v, &[Numbering::Sampled])
    }
}
