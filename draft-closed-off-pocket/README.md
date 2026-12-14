# draft-closed-off-pocket

Figure for the draft PR on tangency-labs/solidcraft#32349: a 60 x 40 x 25 block hollowed to walls
3 thick with its top open, then its four sides drafted about the base past the inner walls. A
section through one side wall, to scale, drawn for w = -1 (lean 0.16) so the crossing shows; the
issue's rows (w = 0 to -0.01) cross at the top. Left, main: the local operation trims the top of
the wall until its outer loop passes its inner one (inside out). Middle and right, the PR: the
pocket filled, the faces drafted, and the pocket cut again by its floor's prism from the floor up
past the top, leaving the wall to end in a knife edge at z* = t / s.

Values: the solidcore-ops test
`offset::tests::drafts::a_shelled_blocks_sides_drafted_past_its_walls_cut_them_down` and
`solidcraft-cli eval` on the issue's cases (w = 0: 12408; -0.0001: 12407.7700076664;
-1: 10683; -3: 8958, each against its closed form).

Drawn with VectorCraft 0.24.1 from `commands.json` (see `provenance.json`); the SVG keeps live
text in Helvetica, the PNG preview falls back to Source Sans 3.
