//! A torus's curved face saves as `F<feature>:side`, as a sphere's does, even after a boolean
//! trims it; nothing else is saved. A standalone torus still answers to its old numbered name
//! (`F<feature>:face:0`), and the `F<feature>:torus` synonym marks the face as a torus's. An older
//! design's name for a torus face trimmed by a boolean (`F3:face:20`, its place among the result's
//! faces in the kernel's order) finds the torus's side under the point the design saved with it.
//! The last release warns about the newer format and preserves names it cannot resolve.
