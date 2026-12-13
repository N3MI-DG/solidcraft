# draft-sliver-top

Figure for the draft PR fixing tangency-labs/solidcraft#31774: a 60 x 40 x 25 block whose four
sides are drafted about the base by atan 0.7999996, leaving a top face 20.00002 x 0.00002 (twice
the 1e-5 tolerance). Left, the plan to scale; right, the top face's left end scaled 10,000,000
times: the corners A and B are 2e-5 apart, their 1e-5 tolerances only touch, and main's doubled
2e-5 tolerances overlap, so its stitch glued the back side's copy of B onto A.

Values: the solidcore-ops test
`offset::tests::drafts::four_sides_drafted_until_the_top_is_two_tolerances_wide` and
`solidcraft-cli eval` on the block (volume 23333.345000003323; closed form
7000003500001/300000000).

Drawn with VectorCraft 0.24.1 from `commands.json` (see `provenance.json`); the SVG keeps live
text in Helvetica, the PNG preview falls back to Source Sans 3.
