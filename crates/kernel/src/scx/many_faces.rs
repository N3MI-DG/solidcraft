//! The words for an edge where three faces or more meet, as where sheets are stitched on one edge
//! (scx PF6623): what an operation for an edge of two faces, or of one, says of it.

use std::collections::BTreeSet;

/// How many faces meet on edge `e` of `brep`, in words, where more than two do.
pub(crate) fn on(brep: &scx_brep::Brep, e: scx_brep::EdgeId) -> Option<String> {
    let faces: BTreeSet<scx_brep::FaceId> = brep.edge(e)?.fins().map(|f| f.face).collect();
    match faces.len() {
        0..=2 => None,
        3 => Some("three faces".into()),
        4 => Some("four faces".into()),
        n => Some(format!("{n} faces")),
    }
}

/// The first edge of `brep` where three faces or more meet, and how many, in words.
pub(crate) fn first(brep: &scx_brep::Brep) -> Option<(scx_brep::EdgeId, String)> {
    brep.edges().find_map(|e| Some((e.id(), on(brep, e.id())?)))
}
