//! Decision 94, split-face attachment. A feature saves `whole_targets`: the targets that stand for
//! a body as a whole (the body its sketch is on, which a Join takes when it names none, and a body
//! picked while it was whole). A cut earlier in the timeline that splits such a body leaves pieces
//! split off it, and the feature takes every one of them. Older designs have none: each target is
//! the body of that name alone, as before. An attachment to a face a cut split now stands for every
//! piece, on every body split off its own, so a whole-face profile takes them all. The last release
//! opens such a design with a warning and keeps the field it can't read (`crates/doc/src/newer_file.rs`).
