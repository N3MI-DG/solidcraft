# Figures for the rim-round PR (branch `fix-rim-fillet`)

Review media only; not part of the change.

- `rim-round-cap-cusp/`: schematic of one pocket corner, drawn with VectorCraft 0.24.1
  (`vectorcraft-cli --safe-mode run --commands commands.json`). `rim-round-cap-cusp.svg` keeps
  live Helvetica text; the PNG preview falls back to Source Sans 3. To scale, from the closed
  forms in the PR's tests: corner round axis at (-18, 18), ball centres 24 from it, the ball
  leaves the outer round at acos(22/24) = 23.6 degrees, the straight rim's ball centre at
  z = 10 + sqrt(60) = 17.746.
- `u-part.png`, `u-part-corner.png`: the open pocket with the 2 mm rim round, rendered by
  `solidcraft-cli snapshot` (quality ultra) from `u-part.sc`, which `solidcraft-cli run
  u-part.json --save u-part.sc` builds (box 100 x 100 x 20, every edge rounded 10, pocket
  80 x 80, the side at +x cut away, the two corners at -x rounded 22, the rim rounded 2 from
  one pick, its tangent chain taken). Built with the PR's kernel change on 45e5533996; the
  rounded part measures 45454.6305 mm^3 against 45454.6325 worked out independently.
