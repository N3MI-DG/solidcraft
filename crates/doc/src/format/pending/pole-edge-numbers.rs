//! A pole (a sphere's, a cone's apex) is no longer an edge (decision 57), so the edges sharing its
//! face's name are numbered without it: a ball's seam is `F1:side`, where builds on scx that
//! counted its two poles called it `F1:side~2`. Only the marks below are new. A design saved by such a
//! build (its kernel stamp names scx) has its references, its joints' and its drawings' brought
//! to the names their edges have now as it opens. It may have been made on solidcore, whose names
//! are today's, and only saved again there: a name the two read differently is told by the point
//! saved with it, or must be picked again (`crate::former_names`). One on a part that cannot be
//! read as the design opens keeps more marks (`?`) before it, finds nothing, and is looked for
//! again each time the design opens. A between-faces joint origin whose walls change their order
//! by name saves which one gives its z (`last`), so the joint does not turn around. A design saved
//! on solidcore never counted poles and is left as it is. The last release warns about the newer
//! format number and opens the design, its names as this build saved them. It does not know
//! `last`: it turns such a joint origin around, and a save there drops the mark, so the joint
//! stays turned when this build opens the design again. A design that gets the mark says so as it
//! opens.
use crate::naming::Numbering;

/// Every design: one whose own text holds no number may have a drawing that does, a part of its own
/// in a container.
pub const TEXT_WORDS: &[&str] = &["{"];

pub fn text_step(text: &str, _applied: Option<&[String]>) -> crate::Result<Option<String>> {
    // `exact-piece-numbers.rs`, where a design lacks it too, has read both and left today's names.
    if crate::former_names::followed() || !crate::former_names::saved_on_scx(text) {
        return Ok(None);
    }
    crate::former_names::follow(text, &[Numbering::Today, Numbering::ExactWithPoles])
}
