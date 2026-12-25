//! A Loft or Surface Loft made since scx PF8131 holds the angle typed at an end at every point of
//! that end, and is saved with `angle_along_end`. A loft without the field, so every one the last
//! release saved, holds it at the section's control points only, as it was made: between them the
//! walls drift off it, by several degrees on sides that bend, and with the new rule its shape would
//! change. Every edit keeps the rule; a loft made again has the field. Where no end asks an angle
//! the two are the same loft. Older designs need no step: the field missing says it. The last
//! release opens a design with this change with a warning about the newer format, keeps the field it
//! cannot read when saving, and builds such a loft with the old rule.
