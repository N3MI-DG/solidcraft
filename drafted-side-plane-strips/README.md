# drafted-side-plane-strips

Figure for the boolean PR on tangency-labs/solidcraft#32349: a 60 x 40 x 25 block whose sides
are drafted to lean in by s = (3 + g) / 25, less the box over [3, 57] x [3, 37] from z = 3 to 28.
The top edges stop g inside the box's walls, and the drafted sides cross them g / s below. Left,
the section at one side to scale; right, the crossing enlarged (x five times more than z), for
g = 1e-5: the strip of the drafted side (inside the box) and the strip of the box's wall (outside
the block) between the crossing and the top edge, which main kept both of, and which this change
classifies by the side of the other plane each lies on.

Values: the solidcore-ops test `boolean.rs`
`a_drafted_block_less_a_box_whose_walls_its_top_stops_a_hair_inside` (144 rows: main fails 54,
this change 3, the union at g exactly 2e-5).

Drawn with VectorCraft 0.24.1 from `commands.json` (see `provenance.json`); the SVG keeps live
text in Helvetica, the PNG preview falls back to Source Sans 3.
