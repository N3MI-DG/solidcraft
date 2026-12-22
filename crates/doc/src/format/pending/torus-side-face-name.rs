//! A torus joined to or cut from a body saves its curved face as `F<feature>:side`, as a sphere's
//! does, even after the boolean trims it; the `F<feature>:torus` synonym marks the face as a torus's.
//! A torus made as a body of its own still saves its face as `F<feature>:face:0`, with `side` and
//! `torus` as synonyms, so the names made from it are as before. An older design's name for a torus
//! face trimmed by a boolean (`F3:face:20`, its place among the result's faces in the kernel's order),
//! or for a piece of it (`F1:face:0#2`), finds the torus's face under the point the design saved with
//! it. The last release warns about the newer format and preserves names it cannot resolve.
