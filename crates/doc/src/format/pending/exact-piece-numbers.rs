//! Number tied face pieces by their exact area centroids and same-named edges by the midpoints of
//! their end vertices (decisions 27 and 28); nothing new is saved. An older design's references
//! that hold a piece's or an edge's former number are rewritten to its number now as it opens, its
//! joints' and its drawings' too; one saved on scx may hold numbers that counted poles as edges
//! (decision 57) as well. A number that could mean several edges or pieces is told by the point
//! saved with it, must be picked again, or waits for what it is on (`crate::former_names`,
//! `pole-edge-numbers.rs`).
//! In a design last saved on solidcore, a face told by its place alone (`F2:face:4`) is the one
//! under the point saved with it, or must be picked again (decision 156).
//! The last release warns about the newer format number and opens the design, its numbers as
//! this build saved them.
use crate::naming::Numbering;

/// Every design: one whose own text holds no number may have a drawing that does, a part of its own
/// in a container.
pub const TEXT_WORDS: &[&str] = &["{"];

pub fn text_step(text: &str, _applied: Option<&[String]>) -> crate::Result<Option<String>> {
    if crate::former_names::saved_on_scx(text) {
        crate::former_names::follow(text, &[Numbering::Sampled, Numbering::SampledWithPoles])
    } else {
        crate::former_names::follow(text, &[Numbering::Sampled])
    }
}
