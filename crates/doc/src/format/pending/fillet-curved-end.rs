//! A Fillet saves `curved_end`: how a round ends where the curved face under its end stops at the wall
//! (scx PF6136, behaviour decision 182). `tangent`, what a new fillet gets, ends it on that face's
//! tangent plane; `follow` on the face carried on. Every save writes it, whatever its value, so
//! each saved design states its own choice. An older design has none, and its fillets read as `follow`
//! and rebuild as they were: solidcore and every build on scx before the choice followed the face. The
//! last release warns about the newer format number, opens what it can read and keeps the rest: it
//! ignores `curved_end` and follows the face.
