# #26484: the new corner where a round's end face touches the cylinder

![Two panels. Left, a plan view looking down: a box joined to a cylinder of R 12.5, its sides at y = ±12.5 in the cylinder's tangent planes, and the round of radius 3 along the half circle where the box's top meets the cylinder, cut off by the sides carried on. At T the side touches the cylinder along a vertical line, the side's edge on the cylinder. Right, the side plane y = 12.5, the round's end face: the box's top at z = 18, the round's end edge rising from it to the old corner at z = 21 on the side edge, the round's end section under that edge, and the side edge, the vertical line where the side and the cylinder touch. The new corner (0, 12.5, 18) is where the side edge's line meets the box's top, at 90 degrees. On main the corner is solved as the point on the side, the top and the cylinder; the side and the cylinder are tangent there, so that three-surface Newton solve is singular, finds no corner, and Delete Face refuses the round. With the change, where a corner's side edge is a tangent edge, the corner is where that edge's curve crosses the other face the round touches.](26484-touching-end-corner.svg)

Look at the right panel: the three surfaces meet at the red corner, but two of them, the side and the cylinder, are tangent there. The corner is found instead where the side edge's line crosses the box's top.

The editable `.vectorcraft` document and the live-text SVG were made and exported by the official VectorCraft 0.24.1 headless CLI (Linux x86_64 release archive, SHA-256 checked against the release's digest). No SVG was written by hand. Every drawing step is in `commands.json`, and `provenance.json` records the commands, the release and file hashes, and the export.

The figure is to scale. Its values come from the solidcore-ops test `delete_fillet_chain_takes_a_round_off_where_its_end_is_tangent_to_the_cylinder` in tangency-labs/solidcraft#26486 (branch `fix-26484` on main `0f7a41f842`): a cylinder of R 12.5 about the z axis from z = -5 to 25, a box from x = -50 to the axis, 25 wide and 18 high, rounds of radius 3.

The source and the SVG ask for Helvetica (20 pt bold title, 14 pt headings, 12 pt labels) on a white artboard, in the palette of `solidcore/docs/agent-style.md`. The SVG has 32 live text nodes (`outlineText: false`), exported after the rendered PNG was inspected.

**Preview font:** Helvetica is not installed on the machine that drew this. VectorCraft drew the PNG preview in its bundled Source Sans 3; the editable source and the SVG keep Helvetica.
