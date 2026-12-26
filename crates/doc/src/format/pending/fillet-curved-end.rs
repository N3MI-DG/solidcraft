//! A Fillet saves `curved_end`: how a round ends where the curved face under its end stops at the wall
//! (scx PF6136, behaviour decision 182). `tangent`, what a new fillet gets, ends it on that face's
//! tangent plane; `follow` on the face carried on. Both are always written. An older design has none, and its
//! fillets rebuild as they were: solidcore and every build on scx before the choice followed the face.
//! Such a fillet is saved without the field again, whatever else is edited, until someone picks one of the
//! two: a choice nobody made is never written, so an old round can be told from one asked to follow.
//! The last release warns about the newer format number, opens what it can read and keeps the rest: it
//! ignores `curved_end` and follows the face.
