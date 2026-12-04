# #26485: two separate rounds picked together

![Two panels, each the section y = 0 of a box 24 wide joined to a cylinder of R 12.5 about the z axis, with the box's top (z = 18) and bottom (z = 0) rounded 3 where they meet the cylinder. Left, main: round 1 (between the top and the cylinder) and round 2 (between the bottom and the cylinder) are both picked. They share no edge, and each round's ends lie on the box's sides, not on the other picked round, so the chain removal finds no chain through them and refuses the pick as not one tangent chain; SolidCraft says "select all the round faces". Right, with the change: the pick is split into groups of faces joined by edges. Group 1, round 1, is taken off by the single-face removal and its sharp edge comes back; then group 2, round 2, the same way. Both run under one rollback, so a refusal of either restores the body, and a pick that is one chain is one group as before. The result is the sharp body, 31 950.52 mm³, the closed form within 1e-9. The taken-off rounds are drawn dashed.](26485-separate-rounds.svg)

Look at the two panels' rounds: on main both picked rounds are refused together; with the change each is a group of its own and both come off.

The editable `.vectorcraft` document and the live-text SVG were made and exported by the official VectorCraft 0.24.1 headless CLI (Linux x86_64 release archive, SHA-256 checked against the release's digest). No SVG was written by hand. Every drawing step is in `commands.json`, and `provenance.json` records the commands, the release and file hashes, and the export.

The figure is to scale. Its values come from the solidcore-ops test `delete_fillet_chain_takes_separate_rounds_off_together` in tangency-labs/solidcraft#26487 (branch `fix-26485` on main `0f7a41f842`).

The source and the SVG ask for Helvetica (20 pt bold title, 14 pt headings, 12 pt labels) on a white artboard, in the palette of `solidcore/docs/agent-style.md`. The SVG has 22 live text nodes (`outlineText: false`), exported after the rendered PNG was inspected.

**Preview font:** Helvetica is not installed on the machine that drew this. VectorCraft drew the PNG preview in its bundled Source Sans 3; the editable source and the SVG keep Helvetica.
