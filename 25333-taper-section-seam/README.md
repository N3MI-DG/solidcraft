# #25333: the taper's top section where a closed spline profile closes

![Two panels in plan view, looking down a tapered extrusion near the profile's seam, inward up. Each shows the outline (the wall's bottom edge), the top section (the outline offset inward by 25 tan 3) and the shell's offset of the top section by the wall. Left, main: the top section is reduced to a quadratic within 1e-5 and is kinked at the seam and at its joints. The shell's offset of it parts at each kink, and at the seam the gap is 1.9 x 1.5e-4 = 2.9e-4, more than the 1e-4 the loop bridge allows, so the shell is refused. Right, this PR: the outline and the top section are refitted as cubics on one knot vector, each within 1e-6. Rulings join each point of the outline to its own offset, the top section's tangent continues across the seam and its pieces' joints, and the shell's offset is one closed curve. The shell builds in 13 s, within 2.5e-9 of the closed-form volume.](25333-taper-section-seam.svg)

Look at the top section at the seam: on main it is kinked, so the shell's offset of the wall parts there; with the change it continues smoothly and the offset closes.

The editable `.vectorcraft` document and the live-text SVG were made and exported by the official VectorCraft 0.24.1 headless CLI (Linux x86_64 release archive, SHA-256 checked against the release's digest). No SVG was written by hand. Every drawing step is in `commands.json`, and `provenance.json` records the commands, the release and file hashes, and the export.

The figure is a schematic of the mechanism, not to scale: the kinks are drawn about 1000 times larger. Its values come from the solidcore-ops test `a_tapered_spline_extrusion_shells_closed_to_its_offset_family` and the profiling in tangency-labs/solidcraft#25822 (branch `fix-25333` on main `f4823c987a`): the ellipse 30 x 20 extruded 25 with a 3 degree inward taper and shelled closed at 1.9.

The source and the SVG ask for Helvetica (20 pt bold title, 14 pt labels, 12 pt notes) on a white artboard, in the palette of `solidcore/docs/agent-style.md`. The SVG has 30 live text nodes (`outlineText: false`), exported after the rendered PNG was inspected.

**Preview font:** Helvetica is not installed on the machine that drew this. VectorCraft drew the PNG preview in its bundled Source Sans 3; the editable source and the SVG keep Helvetica.
