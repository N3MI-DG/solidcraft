//! A Midsurface's sheet faces the way the order of its saved face pair says (decision 121). Nothing
//! new is saved: this name in a design's `format_pending` says that the build that saved it built
//! its sheets by that rule, so their facing is the one its pairs name.
//!
//! An older design has no such name. Its Midsurfaces' pairs may name another facing than its saved
//! model shows: the kernel numbered the faces another way, or sewing the sheets turned one over.
//! Reading it sets `Document::midsurface_facing_unsaid` (never saved), and where the open compares
//! the rebuild with the saved model, a pair whose sheet faces the other way in the saved model has
//! its two points swapped, once. No step here: only the evaluated design can tell.
//!
//! The last release warns about the newer format number and opens the design; it takes a sheet's
//! facing from the faces' numbers, so a swapped pair makes no difference to it.
