//! A pole (a sphere's, a cone's apex) is no longer an edge (decision 57), so the edges sharing its
//! face's name are numbered without it: a ball's seam is `F1:side`, where builds on scx that
//! counted its two poles called it `F1:side~2`. Nothing new is saved. A design saved by such a
//! build (its kernel stamp names scx) has its references, its joints' and its drawings' brought
//! to the names their edges have now as it opens. It may have been made on solidcore, whose names
//! are today's, and only saved again there: a name the two read differently is told by the point
//! saved with it, or must be picked again (`crate::former_names`). One saved on solidcore never
//! counted poles and is left as it is. The last release warns about the newer format number and
//! opens the design, its names as this build saved them.
use crate::naming::Numbering;
use serde_json::Value;

pub fn step(v: &mut Value) -> crate::Result<()> {
    // `exact-piece-numbers.rs`, where a design lacks it too, has read both and left today's names.
    if !crate::former_names::saved_on_scx(v) || crate::former_names::followed() {
        return Ok(());
    }
    crate::former_names::follow(v, &[Numbering::Today, Numbering::ExactWithPoles])
}
