//! A body frozen by Remove History, kept as scx's text record (`bodies[].scx` in an Import
//! feature's records), also keeps `bodies[].frozen`: which scx wrote that record (its record format
//! and the digest of its kernel source), and the body's volume, area and box as measured when it
//! was frozen, with the accuracy asked for and the errors stated. The first is shown when a record
//! can't be read; the measures are only stored. Neither decides whether a record is read.
//! Older designs have no such field and need no rewrite: their frozen bodies open as before and
//! are saved again without it. A build that doesn't know the field warns about the newer format
//! number and opens the rest of the design: it doesn't read the frozen body's feature, names it,
//! and keeps it as it is, with this field, when the design is saved.
