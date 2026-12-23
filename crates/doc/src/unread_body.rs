//! Saved shapes of bodies this version could not read, kept as the bytes they are.
//!
//! A design file keeps each body's shape beside its timeline. One in a form this version cannot
//! read is rebuilt from the timeline, which may come out differently or fail, so the bytes are not
//! thrown away when the design is saved again: a version that can read them still finds the shape.
//! They are no part of what the design is (no feature reads them, and keeping them is no edit).

use crate::blob::Blob;

/// One body's saved shape that could not be read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UnreadBody {
    pub name: String,
    /// The features that made and changed it, in order, as far as the file told.
    pub features: Vec<u64>,
    /// The version of SolidCraft that saved it, as the file says it.
    pub app: String,
    /// The kernel whose form it is in, as the file says it.
    pub kernel: String,
    pub bytes: Blob,
}

/// Add to `kept` those of `more` it does not hold yet.
pub fn add(kept: &mut Vec<UnreadBody>, more: &[UnreadBody]) {
    for body in more {
        if !kept.contains(body) {
            kept.push(body.clone());
        }
    }
}
