# SolidCraft on scx: behaviour decisions

This is a record of every case where SolidCraft on scx **deliberately behaves differently** from SolidCraft main on solidcore, or where a choice of behaviour was made during the port. Add an entry for each new decision when it is made, and update its status when it lands.

**The standing rule (Brett, 2026-12-10):** always do what is best for users and/or most correct. Matching solidcore ("the pin") is not a reason to keep a worse result. The scx team records each place scx departs from the pin in scx's `docs/12-solidcore-bugs.md` (the pin's answer, scx's, and the derivation). A SolidCraft test that encoded the pin's behaviour gets a `Test change:` comment with the derivation, and its entry here names the test.

**Changed tests are listed (2026-12-19).** Every test carrying a `Test change` comment is named in `xtask/port-test-changes.txt` (`<path>::<test> <D<n> or PF<n> or unknown> <short reason>`; tests whose note main wrote itself go in `xtask/main-test-changes.txt`), and `cargo xtask port-tests` (part of `cargo xtask ci`) fails when the comments and the lists disagree. When you record a decision, give it a line of area keywords in `xtask/port-test-areas.txt`; a merge from main runs `cargo xtask port-tests --since <old-main> <new-main>` to list the port's changed tests main edited (re-apply the port's change) and main's new tests in a decision's area (check them against it).

Each entry says:
- **Before:** SolidCraft main on solidcore.
- **Now:** SolidCraft on scx.
- **Decided:** by whom and when.
- **Why.**
- **Tracking:** scx rows (PF numbers), commits and the tests changed.
- **Status.**

## Modelling

### 1. Distance-and-angle chamfer builds the true angle
- **Before:** solidcore read the angle as a tangent-plane wedge, so on a curved face the built angle was not the angle asked for.
- **Now:** the chamfer's angle is the true angle between the faces. Its distance is the straight line from the edge.
- **Decided:** Brett, 2026-12-08.
- **Why:** it is what the user asked for. The old reading is recorded as a solidcore bug (`docs/scx-port-bugs.md`).
- **Status:** done. A saved chamfer beside a curved face can change shape slightly when its design is reopened.

### 2. Variable fillet is a rolling ball
- **Before:** solidcore's variable round.
- **Now:** `LawRound::RollingBall`, with no cross-section switch and no fallback. A radius running to zero at a corner is an scx gap to fill, not a reason to change the model.
- **Decided:** Brett, 2026-12-08.
- **Status:** done.

### 3. Variable round with its law minimum on a seam: the corner ball's sphere patch is a face
- **Before:** solidcore found law corners only at interior knots, so it built 5 faces for the cone-rim round in `a_variable_round_peaking_halfway_round_a_cone_rim_builds_at_every_height`.
- **Now:** 6 faces. A rolling ball's centre moves with its radius (c = e + r b, |b| > 1), so at a law minimum a strip of the corner ball facing the edge lies outside every neighbouring ball and must be a face.
- **Decided:** scx PF2614 and PF2670, checked independently by both sides, 2026-12-10.
- **Tracking:** commit afcf00ef9a; the derivation is in the test.
- **Status:** done.

### 4. A chamfer whose chain ends at a narrower corner chamfer runs out onto the end face's plane
- **Before:** solidcore carried the corner chamfer's plane on as the end cap, which cut a notch into a boss beside it.
- **Now:** the chamfer continues and ends flat on the end face's plane, as other CAD systems do.
- **Decided:** Brett, 2026-12-10 (hell_with_a_chamfer, Chamfer5).
- **Tracking:** scx PF2702 (`crates/scx-blend/src/narrow_end.rs`), docs/12 `chamfer-notch-past-narrow-end-face`; scx ruled PF4646 no gap (round 24).
- **Effect:** hell_with_a_chamfer after Chamfer5 is 99811.8006 mm3 on scx against the current pin's (v0.64) 99770.1340: the pin's carried-on cap notches the boss by `int_0^8 s (8 - s) ds = 256/3` at each end, `125/6` more than the chamfer's own section reaches, so scx keeps `2 x 125/6 = 41.667` mm3 more (99770.1340 + 41.6667 = 99811.8007, the last digit the two bodies' own rounding). Benchmarks expect this difference; no test asserts hwc's volume (checked round 24).
- **Status:** done (scx PF2702, best for users over the pin, as asked in our 12-08 repro-hell-chamfer README). Designs that relied on the notch rebuild differently.

### 5. A chamfer continuous across a support's seam is one face
- **Before:** solidcore split it into one face per picked edge piece at the seam.
- **Now:** one face across the seam.
- **Decided:** Brett's standing rule, 2026-12-10 (hell_with_a_chamfer, Chamfer4).
- **Tracking:** scx PF2703.
- **Status:** filed. Face and edge counts change; names follow history.

### 6. Rail loft tolerance
- **Now:** scx is asked to honour the size × 1e-4 tolerance SolidCraft passes to its rail-crossing check. Snapping happens in the adapter only if scx declines.
- **Decided:** Brett, 2026-12-08.
- **Status:** asked of scx.

### 26. Chamfers that meet build, their overlap taken once
- **Before:** two chamfers of one feature whose bands meet on a face between them (a plate's corner chamfer and a hole's beside it, #15984) were refused as too large, naming the size where they first touch (0.7781 mm).
- **Now:** scx builds them: the two 45° chamfers meet in a ridge, and the material both would take off is taken off once. The 0.8 mm case passes the check, and its volume is the chamfers' summed removals less their overlap, to 4e-13 mm³.
- **Decided:** the coordinator, on the standing rule (the pin's refusal is worse for users than the correct part), 2026-12-11.
- **Tests:** engine `tests::blend_fit::chamfering_a_plate_and_a_hole_past_where_their_chamfers_meet_takes_the_overlap_once` (Test change, renamed from `…too_far_names_the_largest_that_fits`; the overlap derived in its comment).
- **Status:** done.

### 29. A pick that cannot be honoured gives a valid body with a visible warning
- **Rule:** when a feature cannot honour one of its picks, scx still returns a valid body, with a PickNotHonoured warning naming the pick (PF3114). SolidCraft shows it as a visible notice on the feature, never silently. This refines decision 18 and scx's "a multi-pick feature never silently drops a pick".
- **Example:** an R20 round of both edges on a 50×50×20 block rounds both edges (PF2782).
- **Decided:** Brett, 2026-12-11, via scx (relayed with gate 756).
- **Status:** done at scx gate 764. scx's PickNotHonoured warnings (PF3114) and TakenByRound (PF3045) reach the feature: the kernel keeps them as feature notices (`take_feature_notices`), and the evaluation adds each to the feature's warning. An asked edge a larger round took away whole is named by the fillet's "removed by the larger round" note. A setback at a corner where no rounded edge ends, which SolidCraft refused, now builds the rounds without it, with a notice (test `a_setback_off_the_rounded_corner_is_refused_or_noted`, a Test change).

### 32. Geometry thinner than the document resolution does not exist
- **Rule:** anything thinner than the resolution is absent, everywhere. scx's `ThinnerThanResolution` refusal goes away (PF3173, every site).
- **Effects:**
  - An Intersect whose common part is thinner than the resolution returns an empty body with a warning, as the pin's "no body" did. Overlap checks such as `pair_intersects` work unchanged.
  - Earlier refusals by name for sub-resolution cases are superseded: the 9-turn thread foot (PF2954) and decision 17's "no whole lump removed" limit (b), as far as sub-resolution lumps go. Those cases now build without the sub-resolution part.
- **Decided:** Brett, 2026-12-12, via scx.
- **Status:** scx PF3173 is building. At the next gate bump, update the tests that expect ThinnerThanResolution, deriving each from this rule.

### 33. A blend pick whose name no longer exists is found by its saved point among that feature's faces
- **Why it's needed:** solidcore named every face of a chained chamfer or fillet after the chain's first edge (`F20:blend(<first edge>)#[…]#1`, `#2`). scx reports each face's own edge, so SolidCraft names each face after its own edge (history_names.rs ~632). Picks saved against the old names find nothing; hell.sc F21 was the example.
- **Rule:**
  - Per-edge blend names are kept.
  - When a stored edge or face name refers to a blend face `F{n}:blend(E)…#[…]` whose qualified group (base plus `#[…]` qualifiers, ignoring a trailing #k) has no members today, the lookup considers only the faces feature n made. It takes the entity, between the pick's other named face and one of those faces, nearest the stored point (exact distance), accepted only within half the blend band's width at the pick, and refusing ties. It is resolved on each evaluation, as the other fallbacks are; there is no rewrite pass at open.
  - The fallback applies only when that group is wholly absent. It never chooses between existing same-named siblings, so #15226 (a respaced pattern follows its number) and decision 27's revision stand.
- **Decided:** Brett, 2026-12-12: "A" (per-edge names plus the lookup fallback, over reverting to first-edge naming).
- **Status:** done on scx-prototype (9f1b5d9886): `name_lookup::lost_chain_blend_edge` and `lost_chain_blend_face`; test `a_round_named_after_its_chamfers_first_edge_is_found_by_its_saved_point`. hell.sc F21's picks resolve; scx then refuses the fillet (PF3165).

### 34. A piece named after its body follows the body's rename, whichever operation split it off
- **Rule:** when an operation splits a body into pieces named after it ("Body1 (1)"), renaming the body renames those pieces to match ("Board (1)"). This holds for a cut, a split or a join alike. A piece the user has renamed keeps their name.
- **Why:** under PF2957 ruling 3 a line-touch join no longer splits off a piece, which exposed that only join-split pieces followed the rename and cut pieces did not. One rule for all is clearer for users, and fits the "no legacy modes" principle.
- **Decided:** by Claude for the port, 2026-12-12, as the more consistent behaviour; open to the owner's review.
- **Status:** done on scx-prototype (6b2c5795b2): `body.rename` follows each piece through the same rename, one command that evaluates nothing (undo and redo too). Test changes: `split_pieces_are_renamed_on_their_own`, `a_canvas_on_a_split_off_piece_stays_on_it_through_a_body_rename`, `renaming_a_split_body_evaluates_nothing`.

### 39. Crossing rounds in one fillet request round one after the other, larger first
- **Rule:** where rounds in one fillet request cross, the result is the pin's body: the rounds are made one after the other, the larger first. Rounding them together (both rounds at once) is used only where no sequential body exists.
- **Decided:** Brett, 2026-12-13 (relayed by scx, via the coordinator).
- **Equal crossing blends past the face build their `A ∩ B`** (Brett's 12-14 ruling, "rule B", relayed by scx: row PF3326, scx RB3 80e0e45151, docs/12 `equal-crossing-rounds-built-a-and-b`; on origin since gate 831). Where two equal rounds on the two parallel edges of one plane face, whose other faces face apart, are wider together than the face, no one-after-the-other body exists, so the pair builds the two single rounds' intersection: a pointed arch, each round tangent to its own side, meeting at a crease along the face's middle, continuous with the full round at half the width. Before, SolidCraft (and the pin) refused it as too large, naming the half width. Equal chamfers do the same (row PF3953): a sharp ridge where the two chamfer planes meet, the overlap taken once, as decision 26 takes the overlap of chamfers that meet at an angle. No pick is dropped, so neither raises a PickNotHonoured notice. Where the bands' other faces are not parallel (a narrow flat across a corner, two rims of a tube's end), or the sizes differ and the smaller has room beside the larger, the rule above stands and a pair too large is still refused naming the size that fits.
- **Tests (rule B, Test changes at gate 840):** kernel `tests::{fillet_consuming_a_side_face_makes_a_full_round, fillet_max_finds_the_largest_radius_that_works, fillet_max_each_reduces_only_where_the_radius_does_not_fit}`, `scx::ops::blend::tests::a_fillet_too_large_for_its_faces_is_refused_as_too_large_not_unported`, `issue_1080_tests::chamfers_crossing_each_other_build_a_ridge` (renamed from `…are_refused`); engine `cmd::features::fillet_connected_rounds_tests::a_refused_fillet_carries_the_kernel_calls_code`, `tests::{a_pattern_of_a_reduced_fillet_rounds_each_copy_alike, fillet_fit_reduce_keeps_the_radius_where_it_fits}`, `tests::blend_fit::oversized_fillet_reports_the_fit_size_that_applies_cleanly`, `tests::nudge_slivers::rounds_that_overlap_are_still_refused`; ui `issue_report::tests::{a_failed_fillets_report_carries_its_kernel_code, issue_report_lists_the_last_messages_and_a_failing_feature_that_is_not_the_latest}`, `preselect_tests::fillet_radius_fit_reduces_and_shows_the_applied_radius`, `preview_placement_tests::a_fillet_reduced_in_a_component_reports_the_radius_it_used`, `timeline_marks_tests` (the failing sample, `test_support::failing_sample_steps`) and `icon_audit`. Each used a bar, wall or plate past half its width as its refused or reduced fillet; each now uses a round still too large under rule B (a slot or groove floor's concave rounds, whose balls do not fit past half the slot, or a tube's two rims), with its fit derived in the test.
- **Tests (rule B and the G1 builds, Test changes at gate 947):** scx's sc-911 G1 triage (sc911-blendfit-1, row PF4599; table at drop/solidcraft/sc911-G1/area-sc911-blendfit-1-handoff.md) found eleven more tests expecting the pin's refusal where scx builds a valid, Full-clean body at a closed-form volume (best for users over the pin). Each now asserts the build, scx's Full check (`solidcraft_kernel::validity`) and the volume derived in the test, with a Test change: engine `tests::blend_fit::{a_round_past_a_full_round_builds_the_pointed_arch_of_both_rounds, blends_crossing_each_other_build_their_ridge_and_crease}` (renamed from `…_is_refused_naming_the_largest_that_fits_and_its_edge` and `…_are_refused_naming_the_largest_that_fits`; rule B, `crossing_corners` / `crossing_chamfers`), `tests::fillet_fit_reduce_uses_the_largest_radius_that_fits` (its reduce now on a slot floor `w` wide, 3.5 reduced to 3, then fitting at w = 8), `tests::a_round_whose_contact_line_misses_the_seam_it_joins_across_builds_to_the_opening` (the #17224 loop at 2 and 6, Steiner's formula for the opening, within the trace tolerance times the round's area), `tests::robustness::rounds_wider_than_half_the_wall_meet_in_a_mitre_and_never_open_the_surface` (#871: the report's radius 1 builds, no crossed loop; mitred, the closed form), `tests::blend_fit::crease_round_too_large_for_a_narrow_round_rolls_onto_the_side_wall` (0.5 rolls past the strip onto the side, the section revolved at the corners by Pappus; 0.4 gives the pin's 2.709822591), `tests::blend_fit::shallow_circle_boss_round_above_its_height_is_the_edge_contact_round` (0.6 the edge-contact round revolved round the boss, exactly); ui `dialogs_dense::a_too_large_fillet_names_the_fit_size_and_asks_whether_to_use_it` (the dialog's flow on a slot floor, the bar at 3.5 now building its arch); doc `eval_cost_tests::feature_error_codes_do_not_describe_recovered_kernel_failures` (the wall at 1.5 builds 571.876557; the refused call now a slot floor's), `eval_cost_tests::eval_cut_join_and_certified_retry_stay_identical_without_quadratic_body_scans` (the sphere-trimmed block's four top edges at 5 build alike with Certify on and off at the pin's mitred closed form; the refused feature now a slot floor's), `eval::a_two_distance_chamfer_whose_line_meets_the_boss_before_its_foot_builds` (renamed from `…_failed_inside_the_blend_is_refused_with_the_scale_that_fits`; 5 and 16 adds 24 x (triangle less the boss's segment) = 159.183646). Where a test's subject was a refusal (a fit named, a dialog offering it, a code kept), that subject moved to a round still too large under rule B: a slot floor's two concave rounds past half its width.
- **Status:** decided; scx builds it.

### 41. A hole clears all start-face material inside its footprint, even past a slot
- **Rule:** a hole removes all the start face's material inside its footprint, including material lying beyond a slot the footprint crosses.
- **Decided:** Brett, 2026-12-13 (scx row PF3801, relayed by scx, via the coordinator).
- **Status:** decided; scx builds it.

### 43. Thicken folds adjacent coplanar rim walls into one face
- **Before:** solidcore gave a wall face per rim edge of a thickened sheet. A finished Forms open box (40 mm, its top deleted) thickened by -0.8 mm had four coplanar faces round its lip: 14 faces, 28 edges, 16 vertices.
- **Now:** where the walls of adjacent rim edges lie in one plane they are one planar face. The open box's lip is one flat ring face: 11 faces, 24 edges, 16 vertices, one shell. Walls that are not coplanar stay separate (scx's bent flange 10/24/16 and sculpted sheet 9/19/12, as on scx main).
- **Decided:** Brett, 2026-12-14, option A ("thicken rim walls, final"), via scx row PF3141(a).
- **Why:** one plane is one face; four coplanar strips add seams nobody drew.
- **Tracking:** scx PF3141(a) (14562f97e, gate 836). Test change: engine `forms_prototype::tests::a_finished_open_box_thickens_into_a_closed_wall` (14/28/16 to 11/24/16, derivation in the test). It stays ignored: at gate 836 the thicken is built but the check refuses 8 rim edges (EdgeOffFace about 6.8e-4 mm against 1e-5), filed by scx as PF4144 (the test's ignore cites it). No other SolidCraft test asserts the bent-flange or sculpted-sheet counts.
- **Status:** decided; the test's counts follow it at gate 836, and it runs again once scx's check passes the box.

### 44. Rounds of two radii across a narrow face round the corner once, at the larger radius
- **Rule:** where a fillet asks rounds of different radii on the two edges of a face too narrow for both (their bands overlap on it), the corner gets one round at the larger radius and the narrow face goes with it. The smaller pick is not honoured, and the feature says so: its notice names the smaller pick's edge (by its middle point), the radius asked, the other edge and the radius built.
- **Decided:** Brett, 2026-12-14 (scx row PF4027, `NotHonoured::CornerAtLarger`, gate 833). The notice follows decision 29: picks carry user intent, so the pick not honoured is named.
- **Tracking:** kernel `scx::ops::blend::unhonoured`; test `scx::ops::blend::tests::a_smaller_round_across_a_narrow_face_is_built_at_the_larger_and_named`.
- **Status:** done at gate 836.

### 46. A whole-turn sweep the self-clearance guard cannot prove clear is swept in halves and united
- **Before:** a sweep whose path turns a whole turn with its ends 0.02 mm apart in one plane (the triangle 0.2 across, round two half circles of different centres) was swept in one piece: 8 faces, the flat wall under the leg square to the axis one face along each half circle.
- **Now:** scx's self-clearance guard cannot part two sections in one plane, so the sweep is made in halves and united (as the pin's swept set, its volume the Pappus sum). The flat wall lies in one plane along both halves and meets itself at the joint, so it is one face (one plane is one face, as decision 43): 7 faces, both caps whole.
- **Decided:** scx PF4127 (1fabdad22, gate 875), which changed its own copy of the test the same way. SolidCraft follows; nothing new for the user to rule on: the body and its volume are unchanged, a seam nobody drew is gone.
- **Tracking:** Test change: kernel `sweeps_tests::a_sweep_whose_ends_lie_apart_in_one_plane_is_swept_in_one_piece` becomes `..._keeps_both_caps_whole` (7 faces: the leg square to the axis once, the other two legs twice, each cap once; the check passes; volume by Pappus and area by the walls round each half circle plus two whole triangles, 1e-7).
- **Status:** done at gate 875.

### 48. A lone round bigger than a face beside its edge keeps that face's far edge
- **Before:** a round of one convex edge bigger than a face beside it rolled past that face's far edge: it was built on the face continued past the edge and trimmed at its crease with the face beyond (scx row BL36c).
- **Now:** scx's default `BlendOptions::edge_overflow` is `EdgeOverflow::KeepEdges` (scx PF3892, gate 893, the pin's default for a new fillet): the ball touches the far edge and stays tangent to the other face, the edge is kept, and the round ends on the body's outline (an exact cylinder or torus). Only a request of one edge keeps the edge; a round of several edges rolls past, as before.
  - Where the kept-edge round's region or its Boolean does not finish, scx refuses it (`InsertError::KeptEdge`, `blend_kept_edge`). SolidCraft shows that as a refusal of the geometry in scx's words (decision 38), whatever kind scx files the cause as; a stop and a spent budget stay what they are.
  - (Until decision 51.) No SolidCraft path asks again with `EdgeOverflow::RollPast`: the only retry after a refused single-edge round, the concave carried-face round (`blend::or_carried_on`, `blend::fillet_removing`), applies only to concave edges, and scx keeps an edge only for a convex one.
- **Open:** main's Fillet has a per-feature overflow setting (#30466); the port has none, every lone round keeps the edge first. A kept-edge round scx refuses is now built again rolling past, with main's warning: decision 51 (round 20) closes the rest of this item.
- **Decided:** scx's default (the pin's); SolidCraft follows.
- **Tests:** kernel `scx::ops::blend::refusal::tests::a_kept_edge_that_does_not_finish_is_a_refusal`.
- **Status:** done at gate 893.
- **Amended 2026-12-18 (PF5093, with decisions 80 and 87):** this is scx's own default and a new Fillet's. A kernel blend made outside any fillet overflow scope now rolls past, as the pin's kernel does (smlib `ops.rs` starts each thread at RollPast). One rule: a plain Fillet takes its feature's `overflow` (new fillets `keep_edges`, decision 80); a Taper rolls past (decision 87); every other blend, scoped by no feature, rolls past.

## Checking and certainty

### 7. Check scope: per-feature checks are cheaper, and the full check warns at save and export
- **Before:** solidcore's check after each feature.
- **Now:**
  - After each feature: scx `Scope::Feature`, every test but the face pairs.
  - At save, STEP export, explicit validation and in the kernel rig: `Scope::Full`.
  - A failing full check at save or STEP export warns and the file is still written; it never refuses. The save reply lists the findings (`warnings`, `full_check`). The STEP export's report carries them.
  - The desktop shows a failing full check at save as a plain status, not the red error line: "Saved, with a warning: the full check found {findings} in {bodies}."
- **Decided:** Brett, 2026-12-09 (the scope and warn-not-refuse); the status-line wording was approved 2026-12-10.
- **Tracking:** commits 8376c4db58, 226389b7c3 and 425d481754.
- **Amended by decision 40 (2026-12-13):** the per-feature check is a Full check over the new feature's faces with the setting off, and the whole-body Full check with it on (PF3765).
- **Amended by decision 35 (2026-12-12):** with Certify Geometry off, a save runs no full check: it writes the model as built, its unchecked faces marked. With it on, save and STEP export keep the full check and the proof.
- **Status:** done.

### 35. "Certify geometry" off samples as the pin did, and a fast save writes the model as built
- **Rule:**
  - "Certify geometry" off runs each scx call under `Proofs::Sample`, not `Proofs::Defer`: the refinement-only proofs are deferred, and at scx's named sites a decision is taken on a sample, as the pin took it (research 104, PF3301), recorded `Basis::Decided`. Certified stays `Proofs::Prove`.
  - A face with a Decided record on it, or on one of its edges or vertices, is unchecked like a Sampled or Deferred one (`Body::unchecked_faces`): a check on request, or a save or export with the setting on, proves it (decision 8).
  - With the setting off, a save writes the model cache as built, still in fast mode, its unchecked faces marked, and runs no full check: the per-feature check already ran on each feature. This amends decision 7 for fast mode only. An export with the setting off still lists the faces it wrote unproved.
- **Open:** decision 16 (a fast failure is not run again certified) rests on fast mode deciding every branch as Prove does. Under Sample a decision taken on a sample can differ from the proved one, so a refusal in fast mode may not be the certified run's. Until scx's sites sample (PF3301), Sample is Defer and nothing changes; when they do, decision 16 needs revisiting.
- **Decided:** Brett, 2026-12-12 (via the coordinator).
- **Status:** done on scx-prototype (round 8).

### 36. A sweep mitre-trims its legs at a sharp path corner
- **Rule:** at a sharp corner of the path, a sweep trims each leg on the corner's bisecting plane, a mitre, as the pin does. It does not fill the corner with the union of the profile's swept positions (the SG1/PF3572 behaviour scx has had since gate 781).
- **Why:** it matches what users expect for tubes and frame members swept along a path, and keeps existing designs unchanged.
- **Decided:** Brett, 2026-12-13 (scx row PF3469, via the coordinator).
- **Effect:** `sweeps_tests::non_coplanar_arc_corner_trims_cleanly_along_corner_axis` (its analytic volume is the mitred corner's) needs no test change: it fails at gates 781-782 (59.26 against 57.13 mm³) and passes once scx's mitre change lands.
- **Status:** scx is changing the kernel to match; the test is left failing until that gate.

### 38. A refusal of the input's geometry reads as a refusal, with scx's own reason
- **Before:** a fillet or chamfer too large for its faces read "the operation failed: not supported yet: …", and every trace cause scx files as not built (a knife edge, faces that fold or osculate, a rail that grazes an edge) read "the operation failed: unported (adapter ScxRefuses): …", as if a feature were missing.
- **Rule:**
  - Each kind of kernel error begins with its own words, once: `too large: ` (a size too large for the geometry, or past a cap), `refused: ` (the input's geometry refuses the operation, in scx's words with its name for the cause, `KernelError::Refused`, `BackendError::Refused`), `not supported yet: ` and `unported (<gap>): ` (what scx truly lacks, their own kinds now, no longer wrapped in "the operation failed: "), `the operation failed: ` (any other failure).
  - A blend's refusal is sorted once (`crates/kernel/src/scx/ops/blend/refusal.rs`) for the kernel's blends and the held kernel's alike. scx's `Refused` kinds, and the trace causes KnifeEdge, Osculating, RoundFades, NoFoot, TangentEnd, AtSeam, Folds, LeavesWedge, NoCrossing and Grazing, are refusals; a ball that folds where scx names the radius that fits is too large. "Unported" stays for the rest (a roll-on piece, a crease on a closed chain, a procedural face, a station or rail span not certified, a march that stalls, …).
  - A carried-face chamfer refused for its geometry gives that refusal, not "no carried-face blend".
  - Callers that tried another way where the operation failed (a face carried on, a smaller size) read all four of failed, refused, not supported and unported alike (`KernelError::failed_or_refused`), as they read "failed" before, so no design that built stops building.
- **Why:** a radius too large or a knife edge is the user's geometry, not a missing feature; telling them it is unported sends them to wait for a fix that will not come, and hides the real reason.
- **Decided:** Brett, 2026-12-13 (via the coordinator). scx reclassifies the geometric trace causes as `Refused` and passes their names through `PlanError::name()` (asked of solidcorex); this works before and after that change.
- **Tests:** `scx::ops::blend::tests::{a_fillet_too_large_for_its_faces_is_refused_as_too_large_not_unported, a_round_beside_a_face_narrowing_to_a_point_is_refused_in_scxs_words, every_held_blend_path_classifies_refusals_as_the_kernel_does}`, `scx::ops::blend::refusal::tests`; the old wording changed in `route::tests::unsupported_reads_as_not_supported_yet`, the Fillet dialog's refusal tests and `a_two_distance_chamfer_failed_inside_the_blend_is_refused_with_the_scale_that_fits`.
- **Status:** done on branch `scx-fillet-errors`.

### 40. With "Certify geometry" off the per-feature check covers only the new feature's faces
- **Rule (scx row PF3765):**
  - Under `Proofs::Defer`/`Proofs::Sample` (Certify geometry off), the per-feature Full check covers only the new feature's faces. The face pairs it leaves alone are recorded on the body as owed (`CrossPairs`), like the other unchecked work (decision 35).
  - Under `Proofs::Prove` (Certify geometry on), the per-feature check stays the whole-body Full check.
  - This amends decision 7 (per-feature `Scope::Feature`, the full check warning at save and export) and decision 22.
- **Decided:** Brett, 2026-12-13 (relayed by scx, via the coordinator).
- **Follow-up:** scx is building its side and will document which call each mode makes. SolidCraft then switches its per-feature call by mode (`plans/scx-port/handoff-pending.md`).
- **Status:** decided; waiting on scx.

### 8. "Certify geometry" off runs scx's fast mode
- **Before:** on solidcore it skipped proofs, and blends were proved later.
- **Now:** each scx call runs under `Proofs::Defer` (`Proofs::Sample` since decision 35). Refinement-only proofs are deferred; every proof that decides a result still runs, so shapes are the same, except at scx's sampled decision sites under Sample. Faces built that way report as Unchecked.
  - Which faces: read from the body's records (`Body::unchecked_faces`): a face with a Sampled or Deferred record on it, on one of its edges or vertices, or its own skipped fit proof (`Owed::OffsetFit`, PF3341). No check runs to list them, and the model cache keeps them with the body's records.
  - Proving them (`Body::prove`: a check on request, `diagnostics.validation` with `prove`, and an export with the setting on): scx's full check under `Proofs::Prove`, which proves every bound it reads, Deferred records' too. Where it proves the body, each face looked at is Proved, else Unchecked and kept as built. The records are not rewritten, so the faces stay marked; a feature is never run again certified for them (decision 16).
  - An export with the setting off writes the bodies as built and proves nothing. From scx gate 776 the writers say which faces they wrote sampled or deferred (`Written` with its `Provenance`): the export's notes take that list then, in place of the check.
- **Decided:** Brett asked for fast mode wired in, 2026-12-09.
- **Tracking:** commit cc848c3a58; the marking and proof, branch scx-unchecked (2026-12-12). Until then `unchecked_faces` was a stub that marked no face, so PF3341 looked like scx's.
- **Status:** done. Export provenance follows at gate 776.

### 16. A feature refused with "Certify geometry" off is not run again certified
- **Before:** on solidcore, a feature that failed in fast mode ran again certified, except for a few error types measured to fail the same way, because solidcore's proofs could refine a failure away.
- **Now:** the fast run's failure is final. Under scx's `Proofs::Defer` only proofs whose answer is a recorded number are skipped. Every proof that picks a branch (split, cross, inside, refuse) runs in both modes, on the same input bodies, and the per-feature check ignores the rigor. So the certified run can only repeat the failure.
- **Decided:** the coordinator, on the scx proofs contract, 2026-12-10.
- **Why:** each refusal took twice as long. The sliver-rim round's two fillets refused after 39 s and 66 s, then again, the same way.
- **Tracking:** `proofs_cannot_change` in `crates/doc/src/eval.rs`.
- **Unchecked faces (2026-12-12):** a feature built off whose faces stay Unchecked is not run again certified either: `Body::prove` checks the body under `Proofs::Prove` and reports what held; the feature's result stands as built (decision 8).
- **Status:** done (the numbers are in the order decided, not by section).

### 19. App maths' transcendental functions are scx's correctly rounded ones
- **Before:** main routes every app crate's `sin`, `exp`, `powf` and the rest through `cad_geom::det` (#13866), which still calls `std`, so the platform's C maths library decides the last bits.
- **Now:** the same call sites go through `solidcraft_math::det`, which forwards to `scx_num::fmath`: correctly rounded, the same bits on every platform, and the functions scx's kernel computes with. scx has no `asinh`, `acosh`, `atanh`, `exp_m1`, `ln_1p` or `log(x, base)` yet; those still call `std`, as on main.
- **Decided:** the coordinator, on the owner's standing rule (most correct), during the main sync, 2026-12-10.
- **Why:** it is what #13866 asks for (one result on every machine), and scx already provides it.
- **Status:** done. A result can differ from main's in the last bit.

### 17. A region thinner than the resolution is absent from the result, within limits
- **Before:**
  - solidcore merged faces within its tolerance and dropped features smaller than it, with no limits.
  - scx coincides entities within max(resolution, the entities' accuracies). It refuses a sub-resolution wall or solid whose removal changes the topology (ThinnerThanResolution, PF506).
- **Now (asked of scx):**
  - Two entities within max(resolution, acc₁, acc₂) are the same place.
  - A region of the result thinner than the resolution at every point is absent: a wall between two voids is opened, a gap between two solids is closed.
  - The limits:
    - the result must be a manifold solid. No four-fin edge, no vertex-only touch: if neither opening nor closing is manifold, the refusal stays.
    - no whole lump, shell or body is removed, and no body is split; those stay refused by name.
    - every moved entity records an accuracy that covers the move. The result warns, naming the removed feature, with an area × resolution bound in the certificate and the mass report.
    - nothing at or above the resolution is removed.
    - merge components are computed once per operation, from the input positions; a spread above a small multiple of the resolution is refused, not chained.
    - a rebase to a coarser resolution lists what it would remove before it applies.
- **Decided:** Brett, 2026-12-10: "treating things closer than the document resolution as the same is a rule we should be broadly applying". The limits come from an adversarial review the same day: merging must not make a non-manifold or split body, chains of merges drift, and error grows over a history. The proofs and the mass report must carry the bound.
- **Effect:**
  - PF2682 (a hole 3e-10 mm short of a sheet wall's end) builds: the wall is opened.
  - PF2719's 1.4e-7 mm notch at resolution 1e-7 is above the resolution, so it stays (solidcore's drop of it is recorded as a solidcore bug in scx docs/12).
- **Tracking:** scx PF2682, PF2719, PF2740; scx docs/09-tolerances.md, crates/scx-boolean/src/guard.rs. The rows per limit:
  - PF2783: the removed-feature warning and the Measured record.
  - PF2784: the region connectivity guard.
  - PF2785: a sub-resolution overlap union stays one lump.
  - PF2786: open the pinched wall, which includes PF2682.
  - PF2787: the poke-through pocket.
  - PF2788: the lens threshold is the max, not the sum.
  - PF2789: the spread cap.
  - PF2790: the rebase preview.
  - PF2791: the mass bound.
- **Status:** already holds in scx: coincidence within max(res, acc), and lens and strip collapses that record their accuracy and warn. Not yet: four-fin edges still build for gaps below the zone, there is no area × resolution bound, no spread cap and no rebase listing. PF2783 and PF2784 are being built; PF2786 follows.

### 18. A round picked on an edge that a larger round in the same feature removes still rounds that corner
- **Before:** solidcore dropped the smaller round once the larger one consumed its edge's face. For example, a 50 × 50 × 20 block with its bottom front edge and its front-left upright rounded together at R21 or more. The feature warned "the edge … was removed by the larger round, so it is not rounded", and the shape jumped between R19 and R21.
- **Now:** scx rounds the corner the user picked: the new edge where the left face meets the large round, mitred into it as at R19 (44,263.33 mm³ at R21, against solidcore's 45,268.43).
- **Decided:** Brett, 2026-12-10, after comparing images of both: "the user has indicated the intent that they wish to round the left edge, so even though that particular edge disappears the users intent still indicated they wanted it rounded on the left."
- **Why:** an edge pick states what the user wants. When the operation itself replaces the picked edge, the intent carries to the edge that takes its place.
- **Tracking:** scx PF2689 (docs/12: the mitre stays); test `fillet_edge_removed_by_a_larger_overflowing_round_is_noted` (crates/engine/src/tests.rs) changes to the mitred outcome, renamed `a_round_whose_edge_a_larger_round_removes_mitres_into_it`, with a Test change derivation. Images: plans/scx-port/runs/pf2689-images.
- **Generalised (Brett, 2026-12-10, via scx):** a feature with several picks never silently drops a pick it destroys. It builds what honours the intent, or else refuses, naming the pick (scx docs/07 §12).
  - scx rows: PF2798, blend overflow (`Blended::removed` retires; asked edges a big round swallows get rounded or mitred); PF2799, defeature skipping consumed features.
  - SolidCraft tests that expect a dropped or removed edge list change when PF2798 lands.
- **Status:** decided. At gate 764 the carried picks' rounds are cut where they lie inside the larger round's body: `blend_corner::tests::corners_refuse_what_they_cannot_build` and `tests::a_corner_round_wider_than_its_faces_overflows_and_takes_the_corners_other_edges` are Test changes, each volume derived as the larger round's less the carried rounds' strips inside it.

### 22. The per-feature check asks the edge gaps only of the edges the feature changed
- **Before:** solidcore's check after each feature checked the whole body. On scx (entry 7), `Scope::Feature` asked every edge's gaps of the whole body after every feature.
- **Now:** a body a feature changed is checked against the body of the same name it started from: scx's `check_edit(after, before, cx, Scope::Feature)`. It asks plain `Scope::Feature`'s questions, but asks the edge gaps only of the edges changed since `before` (`Brep::edges_since`). A body the feature made new, a mesh body and a body another kernel holds are checked as before. Save, STEP export and explicit validation still run `Scope::Full`.
  - A gap the body already had on an edge the feature left alone is no longer reported again at each later feature. Its own feature reported it, and the full check at save still does.
- **Amended by decision 40 (2026-12-13).**
- **Decided:** the coordinator, with scx (PF2822), 2026-12-10. scx advised against `check_since`, which also asks the changed face pairs (about 26 times the plain check on a lofted body).
- **Why:** on the owner's aircraft design the per-feature check re-checked the whole fuselage about 71 times, at about 21 s each. 77% of that was edge gaps.
- **Tracking:** scx gate 734 (PF2822); `kernel::check_kept_since`, `crates/kernel/src/validation.rs`.
- **Status:** done.

### 23. A loft fits all its spline sections on one shared parameter list
- **Before:** each section spline was fitted to its own points with its own chord-length parameters. The loft then had to give every section the same knots, so it took the union of them all. The aircraft fuselage (28 sections × 120 points) got about 3,281 u knots, which every later step walks: Booleans, meshing, checks and saves.
- **Now:** a loft fits all its spline sections on one shared parameter list (for example, the mean of their chord fractions), so their knots coincide. Each section still passes exactly through every drawn point; only its shape between points changes slightly. The skin's u knots drop from about 3,281 to about 120.
- **Applies to all lofts,** existing designs included. They rebuild with the new fit, with no legacy option.
- **Decided:** Brett, 2026-12-10: "The main product is still developmental. If the new option is the best option, we should just use that for all lofts."
- **Why:** far fewer knot spans make every operation on a lofted body faster; on the aircraft design, the fairing join, the touch-check meshing and the save mesh. The shape still holds every drawn point.
- **Tracking:** scx found the cause (the loft's knot union). PF2889 fixes the C0 triple knots of its merge, which is separate.
- **How (revised 2026-12-11):** refitting each section at the sections' mean chord fractions folded the aircraft sections (33 control lines reversed by up to 179.96°), so it was dropped. scx's loft does the fit instead (PF2908). It builds one knot vector from every section's own chord parameters, so each span holds a point of every section. It fits each section at its own parameters, falling back to least squares within the resolution where conditioning is poor, and checks no section folds. Sections pair by chord fraction, as before.
- **Fit accuracy:** the resolution only (Brett, 2026-12-11). On the fuselage this gives about 2,165 u knots (from about 3,305), with a worst control-line turn of 10.4° and no folds. Getting to about 121 knots would need about 1 mm accuracy, a visibly different surface.
- **Status:** SolidCraft hands the loft its drawn points once PF2908 lands. The shared-fraction attempt is parked on `scx-loft-shared-fit`.

### 27. Same-named edges are numbered by the midpoint of their end vertices
- **Before:** edges sharing a face-pair name were numbered ~1, ~2, … along their spread by each edge's centre, which was the mean of its sampled polyline. That depended on the chord, and it made every save sample edges.
- **Now:** the ordering key has two levels in along_spread. The first is the midpoint of the edge's two end vertices: exact, cheap and independent of the chord. The tie-break is the curve point at the parameter middle, for closed edges or edges sharing both ends.
- **Also:**
  - The save stamp's name_digests use only group counts, no centres. Stamps stay byte-identical, and saving reads no edge geometry.
  - (Revised 2026-12-11.) There is no sibling-under-point fallback in locate_edge: it would break #15226 (a respaced pattern's reference follows its number, not the old place; `a_respaced_pattern_offset_follows_the_numbered_wall_not_the_old_place`). Instead, when a design saved before the change is opened, its former numbering is worked out once and kept as alias names, as `retired_skin_names` and `symmetric_thicken_former_names` do.
- **Effect:** a one-time renumbering of groups of curved edges in existing designs. Straight edges keep their numbers.
- **Decided:** Brett, 2026-12-11, via scx: "use (c) end-vertex midpoint, parameter-middle point as tie-break", with the two companions above.
- **Why:** exact and deterministic; the save no longer samples edges (PF2886).
- **Status:** done (from scx-rebuild-perf), with former-name aliases bringing older designs' numbers over as they open.

### 28. Same-named face pieces are numbered by their exact area centroid
- **Before:** tied face pieces (history_names::qualify_at, retired_skin_names) were ordered by centres taken from a display mesh of every face. This was a mesh-based naming decision, and it meshed every body version at save.
- **Now:**
  - Where a feature gives its pieces an order of its own (for example a pattern's instance number), that order comes first.
  - Otherwise along_spread orders them by each face's area centroid (`Body::face_centroid`, over scx_mass, no mesh). It is computed only for faces in tied groups.
  - The rounding grid is 1e-6 of the spread, coarser than the centroid's error of about 1e-8 relative, so near-equal centroids fall to the tie-breaks rather than to quadrature error.
  - The axis choice rounds the spreads and prefers x, then y, then z, on near-ties.
  - If scx_mass refuses any face of a group (VWrap or NetWinding), the whole group uses tight-box centres (scx_bodyq::tight_boxes), so one group never mixes keys.
  - Tie-breaks, in order: the mean of the face's vertices (sorted before summing), the surface point at the middle of uv_extent (vertexless faces go straight here), then loop count and edge count. Anything still tied stays unverified, as today.
  - There is no sibling-under-point fallback. Designs saved before the change get their former names worked out once on opening and kept as aliases (see decision 27).
- **Effect:** few renumberings in practice, since today's mesh centroid approximates the area centroid. The renumbering count on the test designs is measured before landing.
- **Decided:** Brett, 2026-12-11: "Follow the recommendation", after two adversarial reviews (ours and the scx coordinator's facekey-review-1). Both agreed on the area centroid, the 1e-6 grid, the axis near-tie fix and former-name aliases over sibling-under-point.
- **Why:** exact and continuous, it rotates with the body, and the save no longer meshes for names.
- **Status:** done (from scx-rebuild-perf); the renumbering count is measured before landing.

### 31. A body distance is bracketed to a 64th of the zone, and a gap within it is a contact
- **Before:** body_distance (clearance, contact sweeps) settled the distance by alternating projections between faces, seeded at the meshes' nearest points; where surfaces are tangent it stopped short (a rod on a plate 0.00053 mm off, marked exact).
- **Now:**
  - scx_bodyq::faces_contact over both bodies' faces, aimed at `Aim::Width` of a 64th of the larger of the two bodies' zones (1e-5 mm by default, so 1.6e-7 mm), as scx brackets its own searches.
  - A witness gap no wider than that bracket is reported as 0 (contact): points that close are one point to scx.
  - A search the budget cuts short gives the points it reached, not marked exact.
  - Touch verdicts are separate: `Aim::near(tol)` and `Contact::meets`, undecided when the gap straddles the tolerance.
- **Why:** 1e-13 of the bodies' size chased a continuum of equal gaps (a hinge's coaxial rims) for over 300 s across 51 angles; a 64th of the zone takes 16 s. The whole zone was too coarse: a contact sweep stopped a part 7.7e-6 mm off and touching parts measured 1e-5 mm apart.
- **Decided:** the rebuild-perf agent, 2026-12-11, within the coordinator's ruling that measured distances aim at a width; the width and the contact rule await review.
- **Tests:** engine `clearance::tests::a_hinge_gap_is_measured_on_the_trimmed_faces_at_every_angle`, `clearance::tests::linked_subassembly_with_rotated_part_detects_rib_overlap_and_touching_face`, `contact_sweep::tests::parts_not_flat_along_one_direction_stop_on_their_solids`; doc `eval::cost_tests::a_touch_tangent_along_a_line_is_found_on_the_faces_near_it_alone`, `a_nurbs_rod_lying_on_the_plate_touches_it_along_a_line`.
- **Status:** done (from scx-rebuild-perf).

## Files and import

### 9. STEP import reads each file to its own stated accuracy
- **Now:** `scx_step::ProvedTo::Source`, as solidcore's reader took its distance tolerance from the file.
- **Decided:** Brett, 2026-12-08.
- **Status:** done. The "repair part" import flow is kept (also decided 2026-12-08).

### 10. Kernel stamp keeps main's meaning
- **Now:** a design without a kernel stamp counts as built on solidcore and warns once when opened. An exported design carries no stamp, so it warns once when reopened.
- **Decided:** Brett, 2026-12-09.
- **Status:** done. Tests updated with `Test change:` derivations.

### 11. A STEP part whose gaps exceed the file's stated accuracy imports as a usable solid with raised accuracy, rather than as needing repair
- **Before:** solidcore took such a part, but its check failed the gaps: the import said the part needed repair, every join or round on it was refused, and Repair's bad-gap step had to cover the gap first.
- **Now:** scx proves each gap and raises the edge's or vertex's accuracy to it (a `Raise` record, said in the import's warning: "read with that as their tolerance"). The part passes the check and every operation takes it. Repair says there is nothing to repair. The repair-part flow stays for parts the kernel refuses or the check fails, and for STEP parts whose shell is open (13). A scan of every file in tests/step-regressions, heal on and off, found none that imports as a part scx's check faults (`plans/scx-port/runs/step-fixture-scan-720.txt`), so the tests below now prove the new outcome rather than a faked fixture.
- **Decided:** the coordinator, on the owner's standing rule (best for users and most correct), 2026-12-10.
- **Why.** The gap is proved and carried as accuracy, so the part is valid to that accuracy. Calling it broken would block work on a part every operation can model.
- **Tests changed** (each with a `Test change:` derivation):
  - doc: `eval_cost_tests::ok_refuses_its_previews_round_with_the_words_building_it_gives`, `tests::a_result_shown_before_its_check_refuses_it_is_not_kept`, and `eval::kept_refused_tests::a_refusal_names_only_the_results_own_inputs_that_failed_the_check` (no longer ignored).
  - engine browser: `a_step_part_the_check_fails_is_named_at_import_at_the_join_and_by_repair`, `body_repair_covers_bad_gap_and_unlocks_boolean_join`, `body_repair_partial_keeps_warning_and_needs_repair_until_resolved`, `a_command_that_reads_the_model_reads_it_checked_in_a_window`.
  - engine component_link: `linked_design_preserves_needs_repair_defects_on_insert_update_and_reload`, `linked_design_preserves_partial_repair_needs_repair_across_insert_update_and_reload`, `linked_design_preserves_unrepaired_step_defects_without_flagging_healthy_surfaces`.
  - engine edit: `remove_history_keeps_step_fallback_when_body_fails_the_check`.
  - ui: `apply_off_thread_tests::ok_refuses_the_previews_round_with_the_words_building_it_gives`, `context_menu::body_menu_keeps_repair_part_after_partial_repair_and_clears_when_fully_repaired`, `context_menu::body_menu_shows_no_repair_part_for_a_step_block_read_valid` (was `body_menu_shows_repair_part_when_import_warns_needs_repair`, ignored), `timeline_marks_tests::a_part_the_check_passes_after_the_import_shows_raises_no_chip_and_no_status` (was `a_part_the_check_fails_after_the_import_shows_raises_the_chip_and_the_status_once`, ignored).
  - cli: `apps/solidcraft-cli/src/lib.rs` measured-while-checking test; `tests/run_results.rs` `a_profile_names_the_feature_and_step_part_of_each_span`; `tests/run_strict.rs` `fail_on_import_warnings_stops_on_a_part_the_import_check_fails` (the strict gate stops on the reader's tolerance warning, PF5568); the stop on a check's finding alone is the CLI unit test `the_strict_load_stops_on_what_the_import_check_found` in `apps/solidcraft-cli/src/lib.rs`.
- **Status:** done.

### 12. The import's check and the per-feature check agree: a vertex that is not manifold, alone, passes
- **Before:** the import's background check counted every definite finding as a fault, while the check after each feature passes a lone `VertexNotManifold` with a warning (`crate::scx::queries`).
- **Now:** the import's check leaves `VertexNotManifold` findings out of its faults too (`crates/kernel/src/step_in/checks.rs`). A part every operation accepts is never called "needs repair".
- **Decided:** the coordinator, on the owner's standing rule, 2026-12-10.
- **Status:** done.

### 13. A STEP part imported as surfaces because its shell is open is offered Repair Part
- **Before:** solidcore refused such a part, so the menus offered Repair Part for it. On scx it imports as an open body (an `OpenBody` note) that the kernel holds, so nothing offered Repair Part.
- **Now:** `refused_part::needs_repair` also flags a non-mesh part whose import notes say `OpenBody` while it is still a surface body. Both menus offer Repair Part for it and for its other placements; Repair sews it, and once it is a solid the offer goes.
- **Decided:** the coordinator, on the owner's repair-part ruling and standing rule, 2026-12-10.
- **Why.** It keeps the owner's repair-part flow for exactly the parts that need it: Repair can sew an open body.
- **Tests:** ui `context_menu::body_menu_offers_repair_part_for_a_step_part_whose_shell_is_open` (a box with its top unstitched, written as STEP with its shell declared closed, and read back: since main's 95b241acce a shell the file declares open is a surface by definition and gets no `OpenBody` note).
- **Status:** done.

### 25. A saved hole's half-turn flanks rebuild continuous
- **Before:** a modelled tapped hole saved before continuous flanks (`half_turn_flanks`, set by the format note) kept its flank faces split at every half turn, through rebuilds and edits.
- **Now:** scx's screw sweep makes each flank one exact face whatever the flag: such a hole rebuilds, and is edited, with the new cut's faces and volume. The flag is still read and kept in the file.
- **Decided:** the main-sync agent, on the owner's standing rule (the product is developmental: a better behaviour applies to every design, with no legacy mode), 2026-12-11; the coordinator confirmed it the same day.
- **Why.** One face per flank is the better result (picks, blends and names along the whole thread); scx has no half-turn split to keep.
- **Tests:** engine `thread_tests::a_tapped_hole_saved_with_half_turn_flanks_keeps_them_through_an_edit` (Test change).
- **Status:** done.

### 21. A STEP part that imports as surfaces with faces left out is offered Repair Part
- **Before:** scx imports a sheet it can't fully build "as surfaces" (`keeping_refused_as_surfaces`), keeping the faces that build and listing the faces left out as notes (`IssueKind::ImportedAsSurfaces`). Repair Part was offered only for an `OpenBody` note (decision 13), so a sheet with faces left out had no repair offer.
- **Now:** `refused_part::needs_repair` also flags a non-mesh part whose import left faces out. Both menus offer Repair Part for it and for its other placements.
- **Decided:** Brett, 2026-12-10 ("Yes", to offering Repair Part here), on a converter's 302-face fish sheet that imports with 282 faces and 20 left out.
- **Why:** the user has a broken part either way, and Repair Part is the tool for it.
- **Tests:** a ui test in `context_menu` with a STEP sheet whose import leaves a face out.
- **Status:** done: `refused_part::needs_repair` flags a still-open part with a `FaceLeftOut` note; test `body_menu_offers_repair_part_for_a_step_part_imported_with_a_face_left_out` (crates/ui-egui/src/context_menu.rs), on `tests/step-regressions/box_top_plane_lifted.step`.

## Tests

### 14. Tests prove outcomes, not recorded values
- **Before:** many suites compared against values, bytes or digests recorded from solidcore.
- **Now:** a test derives the outcome it wants and checks it within a derived tolerance. Recorded solidcore values are removed, never re-blessed. The units recipes' recorded readings are already gone (commit 57c6be022c). action_matrix and the other golden suites are next.
- **Decided:** Brett, 2026-12-09.
- **Status:** in progress.

### 15. A test past 300 s fails
- **Now:** in the full run, a single test taking over 300 s is a failure, sent to the scx team with a 60 s call-graph profile. There are no long reruns or skip lists.
- **Decided:** Brett, 2026-12-09.
- **Status:** done (`plans/scx-port/tools/run-full.sh`).

## Display

### 20. Display draws the sampled mesh first, upgraded to the proved one in the background
- **Before:** an opened design showed each body only once its proved display was made: `scx_tess::display_plan` under `Proofs::Prove` (the reference mesh, and the GPU plan where the viewport draws plans). On a large freeform design that is minutes after the evaluation, body by body ("Loading parts n/N").
- **Now:** while an opened design is meshed, the background mesher first makes each body's sampled display: `scx_tess::display_plan` under `Proofs::Defer` (scx PF2835, gate 734), whose NURBS, procedural and (since PF4407, as the pin) analytic curved faces are held to the chord by the sag measured at sample points rather than by a proved bound, each named in `deferred_sag`. The viewport draws every body from it, on the GPU's plan path as a proved plan is drawn. The mesher then makes each body's proved display and swaps it in when it is made (`crates/ui-egui/src/open_meshing.rs`):
  - a body with a deferred face gets its proved display plan, which replaces the sampled one;
  - a body with none is proved throughout already: it keeps its sampled display for good, and only its reference mesh is made, which picks read;
  - a body whose proved display is made already (unchanged) is drawn proved at once;
  - a placed copy, a mesh body and a body another kernel holds have no sampled display and are drawn once proved, as before.
  When the design changes meanwhile, the meshing of the old world stops; what it made stays with the old bodies, which nothing draws.
- **Decisions never see it.** The sampled display is its own type, `kernel::SampledDisplay`, never a `Mesh` or plan handed out where one is asked for: its accessors are `drawing_plan()` and `drawing_mesh()`, which only the drawing paths call (`ModelBody::sampled_display_at` in `crates/doc/src/placed_mesh.rs`, `sampled_drawing` in the viewport). A body drawn from it before its reference mesh is made is in the drawn world only (`open_meshing::drawn_world`), not in the world picks, hover, framing, sections and the ground read (`shown_world`). Export, mass, the checks, `unrecorded_touches` and saved caches read `Body::mesh`, `ModelBody::mesh` and `scx_tess::plan`, which stay proved. `cargo xtask mesh-decisions` names any use of `sampled_display`, `sampled_display_at`, `drawing_plan` or `drawing_mesh` in the model crates outside the display modules as a decision site, so the check fails on one.
- **The proof and the drawing.** Nothing drawn depends on the proof: the GPU evaluates each face's form at its nodes, and the proof only bounds how far the triangles between nodes lie from the surface. Before PF2835 the only fast mesh was `scx_tess::display_mesh` (`DisplayMesh`), which has no node `uv`s or forms and so could only be drawn on the slower mesh path; the deferred plan replaced it.
- **Decided:** Brett (asked for it), 2026-12-10; the deferred plan the coordinator's choice once scx gate 734 brought it.
- **Why.** The first picture of the whole design comes much sooner, and is as good to the eye; the proved display, which picks and every decision need, follows without blocking the window, and is made only where the drawing needs it.
- **Tests:** kernel `display_plan_tests::the_sampled_display_draws_the_body_as_the_proved_one_does`; doc `placed_mesh::tests::a_bodys_sampled_display_mesh_is_never_its_proved_mesh`; ui `viewport::navigation_cache_tests::opening_draws_the_sampled_display_first_then_swaps_in_the_proved_one` and `an_upgrade_for_a_body_changed_meanwhile_is_dropped`; xtask `mesh_decisions::tests::a_use_of_the_sampled_display_mesh_is_a_site`.
- **Timings** (`solidcraft-cli bench-open`, scx gate 734, 3 runs each, median; the `sampled` step made every body's sampled display, before bodies with a proved mesh made already were skipped as the app skips them): pi-case 5.7 ms sampled, then 5.3 ms upgrade, against 6.6 ms proved before; battery-tpu-case-v2 65 ms then 72 ms, against 94 ms; coil-cap-rims 65 ms sampled where the proved mesh was made by the evaluation already (0.14 ms); fillet-rim-one-spline 418 ms sampled against 4.8 ms proved, its deferred plan far slower than the proved one, to look into. The large private design was not measured on this branch (the runs were stopped for memory); on gate 731 its proved meshing took 331 s for 160 bodies.
- **Thumbnails.** A design's saved picture draws each body from the mesh made already, else from a sampled display made for the picture and not kept, under a stop at the time left of its 5 s, so a large body no longer holds a save while it is meshed proved cold (`ModelBody::picture_mesh`; test `thumbnail::tests::a_picture_draws_unmeshed_bodies_from_their_sampled_display_within_the_time_left`).
- **Status:** done for a design opened (and reloaded). An edit still shows its changed bodies once their proved display is made (the edit's job makes it before the window takes the result).
- **Superseded by decision 42 (2026-12-13):** the proved display no longer replaces the sampled one; the display is the sampled one for good.
- **Amended 2026-12-15 (round 22, scx gate 928, PF4407):** analytic curved faces (sphere, torus, cylinder, cone) are sampled as the pin's display samples them: held to the chord by the sag measured at sample points (scx `curved::sampled_bound`) and named in `deferred_sag`, as NURBS and procedural faces are. Only planes are exact. This is the pin's behaviour, taken under the parity-first rule; it replaces "analytic faces keep their proved bounds, so a body of them defers nothing". The test's chord bound, edges and seams are unchanged; it now expects every curved face drawn to be deferred (Test change in `display_plan_tests::the_sampled_display_draws_the_body_as_the_proved_one_does`). Decided: the coordinator, 2026-12-15.

### 24. A body's edge joins are proved once, over each edge's exact length, and shared by all its meshes
- **Before:** each mesh of a body (the reference mesh, the display plan's mesh, the sampled display) proved how the faces meet along every edge again (`scx_bodyq::join`, for the smooth, sharp and tangent edge flags), with the curvature tolerance over the length of that mesh's polyline of the edge. On a body with costly joins this was paid once per mesh: about 300 ms each time for the rimmed spline blob of `fillet-rim-one-spline-0.51.2.sc` (scx PF2885, where it was first taken for the deferred plan's cost).
- **Now:** the joins of all the body's edges are proved once, on its first mesh, and kept with its scx body (`ScxBody::joins`, shared by its clones); every mesh reads them. The curvature tolerance is `BEND` over the edge's exact length (`scx_mass::edge_length`), so a verdict no longer depends on which mesh was made first. An edge whose length can't be measured gets no verdict (drawn as a plain edge). A run stopped part way keeps nothing, and the next mesh proves them again. Every edge is proved, including those on an authored split line, which read as sharp whatever their verdict.
- **Decided:** the coordinator, 2026-12-11 (AGENTS.md: model decisions read exact geometry).
- **Why.** The flags are the body's, not a mesh's: picks, drawings and the shaded view agree whichever mesh they read, and the sampled display (decision 20) adds no second proof to the first picture.
- **Tests:** kernel `smooth_edges::tests::edge_flags_are_the_same_whichever_mesh_is_made_first`, with the existing `smooth_edges` tests unchanged.
- **Status:** done.

### 30. A face the display leaves out is shown on the body's row, and is never exported or measured as a hole
- **Before:** `scx_tess::display_plan` can return a plan with faces it could not mesh, each named in `unmeshed` (scx PF2907). SolidCraft only logged a warning: the viewport drew the body with a hole, the GLB export (and the native CAD file's preview) wrote the holed mesh, and the mass properties of a body the kernel gave no exact integral for were taken from the display mesh, so a hole changed them, all without a word to the user.
- **Now:**
  - every display plan made of a body keeps a line for each face it left out with the body (`Body::display_holes`, shared by its clones; a placed copy's are its definition's). The sampled display's holes (decision 20) are shown only until a proved plan is made, whose own then are. The body's row in the browser carries a warning, as an import's flaws do ("Some faces of this part could not be drawn, so it shows holes."), listing each face with scx's cause (`browser_defects::body_tip`). No title-bar item and no new mode.
  - the GLB export and the preview mesh of the native CAD file refuse a mesh with a face of the body left out, an error naming each face, as the strict export mesh does (`solidcraft_io::whole_display_mesh`, `Body::mesh_holes`).
  - mass properties use the kernel's exact integral for a B-rep body, and a mesh body's own welded triangles; a B-rep body is never measured from its display mesh: if the integral gives nothing, it is an error.
- **Decided:** the coordinator, 2026-12-11 (scx PF2907: a hole must not be silent).
- **Why.** A hole the user cannot see named is a wrong picture or a wrong file passed on as right; a refusal that names the face can be acted on.
- **Tests:** kernel `display_plan_tests::a_face_a_display_plan_leaves_out_is_kept_with_the_body`; io `glb::tests::a_body_displayed_with_a_face_left_out_is_refused_not_written_with_a_hole`; ui `browser_defects::tests::a_body_drawn_with_a_face_left_out_says_so_on_its_row`. A refused face is made by `kernel::with_last_display_face_refused_for_test`, which returns scx's own plan with its last face moved to `unmeshed`, the shape scx returns a refusal in.
- **Status:** done.

### 37. A body whose sampled display takes past its budget is drawn from its proved display
- **Before:** an opened design's background mesher made every body's sampled display (decision 20) before any proved one, and counted only the proved ones ("Loading parts n/N"). One body whose sampled display scx never finished (a deferred plan stuck in `scx_tess` curved refinement, cdt `constrain`/`orient2d`, for over ten minutes on a large STEP import) held back the proved pass, so the row stayed at "1/5110" and the bodies after it were never drawn proved.
- **Now:**
  - each body's sampled display gets 5 s (`open_meshing::SAMPLED_BUDGET`), made on a worker thread of its own under a stop token (`ModelBody::sampled_display_within`). Past the budget the stop is set, the worker is left to end on its own, and what it makes late is never kept; the body is drawn once its proved display is made, which the mesher makes anyway. scx's `display_plan` takes a stop and a work budget, but a stuck call need not reach its next check, so the caller does not wait on it.
  - at most two such workers may still run (`MAX_ABANDONED`); past that no other sampled display is started, and those bodies too are drawn proved. Threads stuck in scx cannot grow without bound.
  - the mesher works through one list, every body's sampled display then every body's proved display; a thread done with the sampled ones goes on to the proved ones while others still make theirs.
  - the operations row counts both stages ("n of N shown, m finished", one bar over both), so it moves whatever one body takes.
  - a body past its budget is logged with its name, its part and the budget; its worker logs how long it took when it ends. `solidcraft-cli bench-open --sampled [--sampled-budget S]` reports each as a `sampled_over_budget` line.
- **Decided:** Brett (asked for the budget and the fallback), 2026-12-13.
- **Why.** The sampled display only makes the first picture sooner; the proved display is the one the body needs anyway. A defect in one body's sampled display must cost that body its early picture, never the rest of the design its picture and the count.
- **Tests:** doc `placed_mesh::tests::a_sampled_display_past_its_budget_is_left_and_the_left_ones_are_bounded`; ui `viewport::navigation_cache_tests::a_body_whose_sampled_display_takes_past_its_budget_is_drawn_proved`.
- **Status:** done. The stuck body is an scx defect, to be filed with its name.

### 42. The display mesh is always sampled; proved meshes are made only for export when Certify geometry is on
- **Before:**
  - The display was proved in the end (decision 20): an opened design was drawn from each body's sampled display first, then the background made its proved display (`scx_tess::display_plan` under `Proofs::Prove`) and swapped it in. The display plans at every quality, their meshes, the CPU-drawn mesh at Normal (the reference mesh) and every zoom refinement were proved, and "Loading parts" waited for all of it.
  - Exports meshed proved whatever the design's "Certify geometry" said (`scx_tess::plan`, and `Body::mesh` for GLB).
  - With scx's PF3866 fix, a body with thin fillet corner patches takes 31-146 s to build its proved display plan; its sampled plan takes about 0.5 s.
- **Rule:**
  - **What is drawn is always sampled**, whatever "Certify geometry" says: a body's display plan and plan mesh at every display quality (`ModelBody::display_plan_at`, `gpu_plan_at`, `plan_mesh_at`, also at Normal and whether or not the reference mesh is made), the mesh the CPU path draws, and every zoom refinement step are its sampled display (`scx_tess::display_plan` under `Proofs::Defer`) at that tolerance (`crates/doc/src/placed_mesh.rs`: `definition_plan`, `sampled_plan_mesh`, `sampled_once`; `ModelBody::refined_source`; `viewport::drawn_mesh`, `shared_mesh`). A placed copy draws its definition's, moved. Nothing drawn is made proved.
  - **The reference mesh stays proved** (`ModelBody::mesh`): it is what the model reads (a thread's end up to a point, a joint origin, a projection, a pick saved in a feature) and what picks, hover and framing read. It is never drawn. Made sampled, seven engine tests built differently (a thread's end at 8.00015 mm for 8, a joint origin on the opposite end, a shaft spline's picked side lost), so it is kept proved until Brett rules on it (Open, below).
  - **Fallback, per body:** a body whose sampled display fails or is refused (a mesh body, a body another kernel holds, a kernel refusal), or takes past its 5 s budget (`SAMPLED_BUDGET`, decision 37), is drawn from its proved plan, that body only, and logged (a warning past the budget, naming the body and part; an info line for a refusal). A zoom refinement is no longer refined proved: see decision 45. What came of the one try is kept: a body past its budget is drawn proved at once after, never waiting out another budget, and an ask while it is being made waits for that one.
  - **Opening:** the first pass makes each body's sampled display, and a body drawn from it is drawn for good. "Loading parts" ends once every body is drawn for good, after the sampled pass. The second pass makes each body's reference mesh, for picks; until it is made a body is drawn but not picked. A body without a sampled display is drawn from its proved display, made in the second pass, and the row waits for it.
  - **Holes:** `Body::display_holes` reports the sampled plans' holes once one is made (what is drawn), else the proved plans' (decision 30 keeps its row warning and export refusal).
  - **Exports:** proved only when the design certifies. Each mesh export command (`file.export`, `file.export_stl`, `file.export_3mf`, `file.export_obj`, `file.export_urdf`, `file.export_urdf_options`, `file.export_sdf`, `file.export_mjcf`, `file.save_mesh`) runs at the design's rigor (`at_export_rigor` in `crates/engine/src/cmd/file.rs`). With "Certify geometry" on, `Body::export_mesh` is `scx_tess::plan` (proved) and GLB takes `Body::mesh` (proved), as before. With it off, `Body::export_mesh` is the plan under `Proofs::Sample` (as the design was built, decision 35), still strict about holes, and GLB takes the sampled display.
- **Decided:** Brett, 2026-12-13: "When we are not certifying geometry for a document, we can use the sampled mesh generation. Especially considering it's display-only, it shouldn't have any practical impact on users and the sampled path is usually faster." Then, widening it the same day: "the display mesh should always be sampled, we only need proved meshes for export when certified is enabled."
- **Why:** the display needs no proof (decision 20: the GPU evaluates each face's form at its nodes; the proof only bounds how far the triangles between nodes lie from the surface), and the proved plan can cost minutes per body. scx treats proved meshing as rarely used. A certified export is the one place a proved mesh is owed.
- **Effect on decisions 20 and 37:** decision 20's upgrade is gone; its sampled-first open and the `SampledDisplay` type stay. Decision 37's budget and fallback stay, now also for the display plans; refinements keep the budget but not the fallback (decision 45).
- **Seen:** a silhouette drawn from the sampled mesh can step one node across a facet (within the display chord) where the proved mesh's ran straight: the sampled cylinder has rows of nodes joined by diagonals.
- **Tests:** kernel `display_plan_tests::an_export_mesh_is_proved_only_when_certified`, and `a_face_a_display_plan_leaves_out_is_kept_with_the_body` (Test change: the sampled display's hole stays named once a whole proved mesh is made); doc `placed_mesh::tests::a_bodys_display_is_its_sampled_display_and_nothing_is_proved_for_it` (replaces `a_bodys_sampled_display_mesh_is_never_its_proved_mesh`) and `a_sampled_display_past_its_budget_is_left_and_the_left_ones_are_bounded` (a body past its budget is drawn proved at once after); ui `viewport::navigation_cache_tests::opening_draws_every_body_from_its_sampled_display_and_proves_only_what_picks_read` (replaces `opening_draws_the_sampled_display_first_then_swaps_in_the_proved_one`) and `the_display_is_sampled_and_its_row_ends_without_proving_whether_or_not_geometry_is_certified`; engine `cmd::file::tests::mesh_exports_are_proved_only_with_certify_geometry_on`. Test changes: doc `display_quality::tests::each_level_has_its_own_plan_and_the_reference_mesh_stays` (the Normal plan is the sampled display's at the reference tolerance), `eval::cost_tests::plan_mesh_once_tests::{plan_meshes_are_the_old_ones_whichever_mesh_comes_first, bodies_keeping_their_plans_or_meshes_give_the_old_meshes, normal_evaluates_no_plan_once_the_reference_mesh_is_made}` (the plan mesh is the sampled display's own at every level, never the proved reference mesh, and no level evaluates one); ui `viewport::tests::{a_part_placed_many_times_is_drawn_from_one_copy_of_its_triangles, smooth_wall_display_preserves_wireframe_and_edge_selection, timeline_modifiers_highlight_on_hover_and_click}` (they compare what is drawn with the display plan's mesh, not the reference mesh), and `wireframe_silhouettes_follow_orbit_without_changing_rims_or_model_buffers` (each side's full height, every point within the display chord of the true silhouette, where it summed a 3D length of exactly 40 mm). Plans are counted per body by `Body::display_plans_made` (proved, sampled).
- **Open (for Brett):** the reference mesh is proved, so opening still makes one proved plan per body in the background, for picks and the model, after the row has ended (31-146 s for the fillet corner body, during which it is drawn but not picked). Making it sampled too would change what designs build where the model reads it (the seven engine tests above; the `xtask/mesh-decisions` sites).
- **Status:** done on branch `scx-sampled-display-mode`.
- **Validity check (round 26, sc-964 [68], scx PF4997):** the validity check plans sampled, as the pin: `Body::unmeshed_faces` counts the faces with no triangles on the sampled display plan (`Proofs::Defer`, the plan drawn), not a proved one, records no display holes (its plan is never drawn) and counts as a sampled plan; a placed copy is planned once as its original, and a body another kernel draws from its own triangles is refused as before.

### 45. A zoom refinement whose sampled display fails or runs past its budget keeps the coarser display drawn
- **Before (decision 42):** each zoom refinement step is the body's sampled display at the finer tolerance, within the 5 s budget (`SAMPLED_BUDGET`). Where it failed or ran past the budget, the step was made from the body's proved plan at that tolerance (`ModelBody::refined_source`), logged as an info line. On the PF3866 fillet-corner body at Ultra, refinement step 4's sampled plan used its whole budget, and the proved plan started in its place never returned: the refinement hung.
- **Now:**
  - a refinement is never made proved. Where its sampled display fails (an error or a kernel refusal) or runs past its budget, `refined_source` gives `None` and the viewport keeps what it draws: the coarser step (or the chosen level), as it does for a step the planner refused (`display_lod::Lod::update`).
  - it is logged once for the body and step, naming the body and its part (a warning past the budget, an info line for a failure).
  - that step and every finer one at that display quality are not tried again while the body is unchanged: asked again, `refined_source` answers `None` at once, starting nothing (`placed_mesh::refined_sampled`, kept per body as `ModelBody::refine_refused`, shared by its clones and by every placement of a part). A finer step would cost more than the one that failed. Coarser steps are still refined. A changed body (an edit makes a new one) is tried again.
  - while `MAX_ABANDONED` sampled displays past their budget still run, a refinement is not started and nothing is noted: a later ask tries it.
  - a mesh body is not refined (it had no plan to refine before either).
  - a body's **first** display is unchanged: its sampled display, else its proved plan, that body only (decisions 37 and 42). Display holes still report what is drawn (decision 30).
- **Decided:** Brett approved, 2026-12-14 (relayed by the coordinator with this change).
- **Why:** proved meshing at a very fine chord can take minutes or not return; a slightly coarser zoomed-in picture is better than a hang. Evidence: scx PF3866, the fillet-corner body at Ultra refinement step 4 (sampled plan over its 5 s budget, proved fallback never returned).
- **Tests:** doc `placed_mesh::tests::a_refinement_past_its_budget_keeps_the_coarser_display_and_proves_nothing` (no proved plan is made, counted by `Body::display_plans_made`; the step and a finer one are not tried again; a coarser step still is; a changed body is refined again; a first display past its budget is still drawn proved); ui `display_lod::tests::a_refinement_past_its_budget_keeps_the_step_drawn_and_proves_nothing`.
- **Status:** done on branch `scx-zoom-fallback`.

### 47. Model decisions read exact geometry, not the display mesh (first group)
- **Before:** these decisions read a tessellation of the body (the proved reference mesh, or a mesh at a chord): a blend pick's "has the body moved" box (`eval::blend_edges_on`) and the box `eval::edge_refs` saves with a blend pick; each face's area, centroid and flatness (`Body::faces`); the edge nearest a point (`Body::nearest_edge`, a polyline at the tolerance asked); a cylinder's face at a point, its end circle and its extent (`topo::cylinder_face_at`, `cylinder_end_at`, `cylinder_face`); the face a point picks for a surface trim (`surface_trim::nearest_faces`), for appearance and holes (`appearance::nearest_face`), for frames (`engine::frames::frame_at`) and for a sketch's minimum radius (`sketch_inspect::face_at`); the vertex a point snaps to (`features_more::snap_point`). Edge-name lookups (`name_lookup::locate_edge`, `BodyEdges`, the retied and renumbered lookups a blend's picks take) read the reference mesh's edge polylines and edge faces.
- **Now:** each reads the exact B-rep. Boxes: `Body::exact_bounds` (`ModelBody::tight_box`). Faces: `Body::face_centroid` (area and its centroid integrated over the surface and trim) and `face_plane_normal`. Nearest edge: `scx_bodyq::edge_distance` to each edge's own curve, nearest edge box first, pruned by the boxes; a curve scx can't invert falls back to its polyline at the tolerance; ties go to the lower index. Cylinders: the extent along the axis from the rim edges' exact curves (the axis distance is linear over the surface, so the rim holds its extremes), the side from the surface's convexity. Nearest face: `Body::nearest_face` / `face_and_dist_at` (exact distance per face, lower face on a tie). Vertex snap: the B-rep's vertices. Edge-name lookups: the B-rep's edges and their faces (`Body::edge_faces_and_lines`, kept as `ModelBody::edge_view`), the same edges in the same order; how names are made, matched and saved is unchanged. Mesh bodies keep their triangles (`appearance::nearest_mesh_body_face`, `frames::mesh_body_gap`, `Body::faces`' mesh-body branch).
- **Saved files:** a blend pick's saved box is now exact. A box saved from a display mesh is within its chord (1e-3 of the size) of the exact box, inside the 2e-3 "moved" margin, so old picks read as unmoved as before.
- **Why:** the brief (2026-12-14): SolidCraft must not depend on generated meshes for geometry generation or interaction; meshes are for display, export, previews and mesh bodies only. Exact answers are as good or better, and cost no proved mesh plan.
- **Not yet:** whether bodies meet (`Body::meets`, `meets_each`): scx's certified contact search (`bodies_touch`) ran past 300 s on a tilted coil (a NURBS sweep) against cylinders in a Join preview (`join_pieces::addition`; ui `coil_axis_field_passes_named_and_custom_directions_with_a_profile`), where the triangle test takes milliseconds; it stays on the mesh until scx's contact is fast there. Naming, provenance, helix and the medium sites are the next phase.
- **Tests:** kernel `tests::nearest_edge_is_exact_whatever_the_tolerance`, `tests::faces_are_measured_exactly`; engine `dogbone::tests::a_face_pick_beside_a_round_wall_relieves_the_face_it_is_exactly_nearest` (Test change: it found its mesh-mispicked point through `appearance::nearest_face`, which is exact now; it reads the display mesh's nearest triangle itself, and asserts the exact lookup gives that point to the floor).
- **Status:** branch `scx-exact-decisions`.

### 49. The reference mesh stays proved at gate 896: made sampled, 19 tests build differently (tried, reverted)
- **Asked (round 20):** make the reference mesh that model decisions still read (`ModelBody::mesh` -> `placed_mesh::reference_mesh` -> `Body::mesh` -> `mesh_cache::display_plan`) sampled (`Proofs::Defer`, as the display), with proved meshes only for a certified export (Brett: "the display mesh should always be sampled, we only need proved meshes for export when certified is enabled", decision 42; the parity-first direction, 2026-12-15). The remaining mesh-reading decisions (`xtask/mesh-decisions`, 96 entries) would then read the sampled mesh.
- **Tried at gate 896** (commit 572bc30105, reverted): the seven engine tests decision 42 named now pass under Defer (scx PF4335a, PF4372): the three thread tests, the joint round origin, both `sketch_project` tests, `shaft_spline`. But the full suite had 19 other tests fail, every one passing with the same commit and only the reference mesh proved (an A/B build of the 19):
  - faces the sampled plan leaves without triangles at the display tolerance, which `Body::validity` reports ("n face(s) don't mesh"): engine `blend_fit` sliver rim certified (2 faces) and certify-off (3), `a_chamfered_internal_thread_in_a_shallow_blind_hole_does_not_cut_the_bottom` (M30x1 fine, 1), kernel `blend_variable::taper_follows_the_room_along_the_edge` (1; also the engine `fillet_fit` copy), `issue_851_tests::arc_top_edge_sizes_never_panic` (r = 0.001, 1); engine integration `joined_loft_frames_reference_mesh_covers_each_face_once` (FrontTriangle face 1: 0 mm2 at the finer tolerance);
  - designs that build differently where the model reads the mesh: `modelled_external_threads_m3_to_m20` (M3 removes 7.5945 mm3 where the ISO profile is 2.6586), `a_hole_open_along_the_thread_is_not_filled_in` (chamfered: filled in), `unified_thread_takes_a_drilled_hole_and_refuses_the_wrong_side_class` (body not valid), `redefining_a_fillet_as_g2_on_sloped_ends_survives_undo_and_reopen` and kernel `g2_fillet_meets_sloped_planar_ends` (12636.80 vs 13788.36 mm3), `a_filleted_corner_virtual_sharp_recovers_original_size_updates_and_repairs` ("no edge at [20, 40, 30]"), `emboss_on_a_cylinder_wall_keeps_the_cap_attachable`, ui `cylinder_emboss_edit_retains_second_source_and_author_paths_and_all_profiles`, `hole_callout` `a_copy_that_only_notches_the_part_or_merges_with_the_hole_is_not_a_hole` ("a later feature moved or covered the face the hole starts on"), `sketch_create` `a_closed_contour_extrudes_to_its_body_within_the_tolerance` (523.41 mm3 for 1570.80), `control_point_spline_takes_the_degree_it_is_drawn_at` (degree 9: 2999.96), `profile_fallback` `a_curve_pick_with_sides_cut_into_pieces_builds_its_pieces` (255.2225 vs 255.2186), kernel `modify_history_tests::fillet_a_rolling_ball_chain` (face 5's origin edge under none of it).
- **Now:** unchanged from decision 42: the reference mesh is proved. Tests are not changed to fit (never loosened). The first group is for scx (the sampled plan's unmeshed faces); the second is SolidCraft reading the mesh where it should read exact geometry or a sampled mesh differs in what it decides, to work through site by site before the switch is tried again.
- **Also tried with the switch, reverted with it:** `Body::proved_mesh` for certified GLB, decision 37's fallback drawn from the body's own sampled plan, and a failed sampled plan kept per tolerance and not asked for again (the body drawn with no triangles and every face a hole). They return with the switch.
- **Status:** open.

### 50. An equal chamfer past its corner rounds builds, as the pin does
- **Before:** a chamfer round the top of a block whose upright corners are rounded, wider than the rounds' radius, was refused as too large, naming the rounds' radius as the largest distance that fits (#12128; kernel test `a_chamfer_too_wide_for_the_rounded_corners_is_refused_in_its_own_words`, 3 mm against 2.5 mm rounds).
- **Now:** scx builds it (PF3899, gate 896), as the pin does (#12127). Along the straight edges the chamfer is the usual 45 degree plane; at each corner its face is the cone from the corner's round on the side (radius r) to the corner of the top's setback, where the straight setbacks, d in from both sides, meet. Its section at offset s is the round shrunk towards that point, radius r (1 - s/d), still tangent to both straight sides. (For d <= r it is the right cone about the round's axis, radius r - s, as before.) The body is valid and the Full check is clean.
  - The volume taken away is the integral over s in [0, d] of A0 - A(s), A(s) = (L - 2s)(W - 2s) - (4 - pi) rho(s)^2: (L + W) d^2 - 4 d^3/3 - (4 - pi) r^2 d + (4 - pi) r^2 d/3 for d > r. On the 60 x 30 x 10 block with r = 2.5 and d = 3 the body holds 17183.0796 mm3 (measured to 1e-12).
  - This is not the inner parallel body of the rounded plan (whose corners turn sharp once s > r, rho(s) = (r - s)+): that would hold 17183.9738 mm3 at d = 3; the two differ by (4 - pi) r^2 (d - r)/3. The built one is the pin's.
  - A chamfer that reaches the bottom of the sides (d >= 10 here) is still too large and refused in a chamfer's words. scx names 2.5 mm (the rounds' radius) as the largest that fits there, though 9.5 builds: new for scx (the named fit should be just under 10). The pin names 2.5 mm there too; scx filed it as PF4477 (tier X, beyond the pin), and the refusal test is ignored citing it (round 21, gate 911).
- **Decided:** the coordinator, round 20, under Brett's parity-first direction (2026-12-15): take the pin's behaviour (#12127, scx PF3899).
- **Tests:** kernel `scx::ops::blend::tests::a_chamfer_wider_than_the_rounded_corners_builds_a_cone_to_the_setback_corner` (d = 2, 3, 9.5: valid, Full clean, 18 faces, the derived volume to 1e-9) and `a_chamfer_too_wide_for_the_rounded_corners_is_refused_in_its_own_words` (Test change: now at d = 10, still too large, in a chamfer's words, naming a fit in [9.5, 10); fails at 896 and 911, which name 2.5, as the pin does; ignored from round 21 for PF4477).
- **Status:** done on branch `scx-prototype` (round 20, gate 896).

### 51. A lone round that cannot keep the far edge rolls past it, with a warning
- **Before (decision 48):** a lone convex round scx refuses keeping a face's far edge (`InsertError::KeptEdge`: the kept-edge round's region or its Boolean does not finish) stayed refused, in scx's words, though rolling past the edge (the older crease trim) may build.
- **Now:** every scx blend SolidCraft asks for (`scx::ops::blend::blend_keeping_or_rolling_past`, used by `imp::run` and `held::blended`) asks again with `BlendOptions::edge_overflow = EdgeOverflow::RollPast` when the first answer is `InsertError::KeptEdge` other than a stop or a spent budget. Where rolling past builds, that is the result and the feature shows main's warning, "Couldn't keep the edge here, so the round rolls past it." (`KEEP_EDGES_ROLLED_PAST`, a feature notice, decision 29). Where it fails too, the refusal is the first one's (decision 48's words). A blend already rolling past is not asked again.
  - The wording is main's, as main shows it: a feature warning in English, as every other feature warning and notice is (they are not catalog messages), so no catalog entry is added.
  - Since the catch-up to main 22d4cd3e4c the port has main's per-feature overflow setting: see decision 80.
- **Decided:** the coordinator, round 20, under Brett's parity-first direction (2026-12-15): port main's #30466 retry (main 90626e61bd: "Valid input never becomes a refusal").
- **Why:** keeping the edge is the better round where it builds; where it does not, the round the design asked for still builds, as on main and the pin, and says why it differs.
- **Tests:** kernel `scx::ops::blend::tests::a_lone_round_that_cannot_keep_the_edge_rolls_past_it_with_a_notice` (the kept-edge refusal forced as scx gives it, `KEPT_EDGE_FAILS`, test builds only: the round builds rolling past with the closed-form volume and main's notice; unforced, no notice).
- **Status:** done on branch `scx-prototype` (round 20, gate 896).

### 52. A barrel shelled past its axis builds the lemon void the pin refused
- **Before:** shelling the circular-meridian barrel of #2421 (arc radius 24 about x = -10, 26.8 high) by 11 with its bottom cap open was refused, as the pin refuses it (`LoopGapUncertified`, a bug of the pin's; scx docs/12 `barrel-shell-11-loop-gap-refusal`). At scx gate 911 it is still refused ("the walls offset from this body do not close into a solid; a wall of 2.75 mm builds").
- **Now:** scx builds it (PF4466, "a barrel shelled past its axis seals a lemon void", first in gate 924). Offset 11 inwards the side is the arc of radius 13 about the same centre, off the axis only for |z - 13.4| < sqrt(69): a lemon whose lower tip (z = 5.09) stays clear of the opened bottom cap, closed above by the top cap's offset plane z = 15.8. The body is the barrel (13673.689217 mm3) less that lemon (194.407413 mm3): 13479.281804 mm3, valid and Full-check clean, matching the closed form to scx's integration accuracy. A shell of 24 (no side left) is still refused.
- **Decided:** the coordinator, round 21, under the best-for-users-over-the-pin rule: scx's answer is correct where the pin's refusal is its own bug.
- **Why:** the void is the shell the user asked for, exactly; refusing it reports a gap that is not there.
- **Tests:** kernel `tests/shell_barrel.rs::barrel_shell_opens_either_or_both_caps_keeps_a_lemon_void_at_11_and_refuses_a_vanished_cavity` (renamed from `..._and_refuses_a_vanished_cavity`; Test change: the 11 mm shell builds, valid, Full clean, the closed-form volume to (1e-9 + 1e-12) of it, the lemon's middle empty and material below its tip and round it; 24 still refused). Fails at gate 911 (refused); passes from the gate carrying PF4466 (924+).
- **Status:** test and record on branch `scx-prototype` (round 21, gate 911); behaviour arrives with the next gate move.

### 53. A refused inward shell says the pin's cause: crossing bosses' insets part, or opposite walls meet
- **Before:** a closed inward shell of two round bosses whose sides cross was refused by scx as a change of topology, and SolidCraft said "the walls offset from this body do not close into a solid", with a thinner wall tried at half and a quarter of the one asked.
- **Now:** scx PF4420 (gate 928) names the pin's causes. `OffsetError::BossInsetsPart { below }`: the wall parts the insets of two bosses whose sides cross, and every wall thinner than `below` keeps them crossing (#18284). `OffsetError::WallsMeetAcross { largest }`: two opposite faces of a boss are twice the wall apart (#18239). SolidCraft takes both as refusals of the input, as it takes a change of topology:
  - the message names the cause in the user's words ("the wall parts the insets of two bosses whose sides cross, so there is no offset where the sides meet", "the wall reaches half the width between two opposite faces of a boss");
  - the thinner walls tried are measured from the wall scx names (0.95, 0.75 and 0.5 of it), and the first that builds is named, as for a wall too thin;
  - the failure code names the cause (`scx_offset::shell::BossInsetsPart`, `...::WallsMeetAcross`).
- **Decided:** the coordinator's round-22 brief (fix SolidCraft-side issues), under the parity-first rule: the pin names these causes.
- **Why:** the message says what is wrong where it is, and the wall it offers is one that was tried and built.
- **Tests:** kernel `modify_history_tests::scx_offset_ops::a_closed_shell_of_crossing_bosses_says_their_insets_part` (renamed from `..._says_it_does_not_close_into_a_solid`. Test change: the refusal is `BossInsetsPart` with `below` = 1 mm, derived from insets of radius 10 - w on axes 18 apart, which cross while 2 (10 - w) > 18. The wall named is under 1 mm and builds) and `a_shell_hint_names_the_kernels_own_cause` (both causes added).
- **Status:** done on branch `scx-prototype` (round 22, gate 928).

### 54. An outline that crosses itself is refused, where the pin built its signed area
- **Scope (amended, svg-fill-rule branch):** this holds for a sketch's own outlines, and for any loop that reaches the kernel crossing itself. An SVG path that crosses itself no longer reaches the kernel as drawn: the import reads it by its fill rule (decision 58).
- **Before (the pin):** an imported or drawn outline whose curves cross each other (an SVG path whose second cubic loops over the closing line in a lobe about 22 px wide) extruded into a body whose volume was the outline's signed area: the lobe counted negative.
- **Now:** scx reads the outline as drawn (`Region::drawn`) and refuses it, naming the two segments that touch ("segment 1 touches segment 2"); SolidCraft passes the refusal on. Outlines that do not cross themselves build as before.
- **Decided:** round 23 (gate 938), under best-for-users-over-the-pin: a self-crossing outline is no solid, and its signed area is not what was drawn. scx's sc-911 G9 triage ([83]) rules scx's refusal correct.
- **Why:** a body whose volume quietly subtracts a lobe is wrong in a way the user cannot see; a refusal naming where the outline crosses itself can be fixed.
- **Tests:** io `svg::tests::imported_cubic_outlines_extrude_to_valid_solids` (Test change: path h, whose second cubic `C 900 1450, 1100 1600, 1000 1499.99` crossed the closing line at x 999.979 and 977.768, becomes `C 1050 1495, 1050 1490, 1000 1499.99`: x = 1000 + 150 t (1 - t) keeps it right of the closing line, its upper side first, so it crosses neither itself nor the first cubic; still two cubics ending 0.01 px short of the line; volume 330764.66595030384 from the exact (x dy - y dx) / 2 integral times (25.4 / 96)^2 x 2 mm, the same integration reproducing e, f and the old h to the last digit).
- **Status:** done on branch `scx-prototype` (round 23, gate 938).

### 55. The scx prototype runs alongside a normal SolidCraft install, is versioned `-scx` and does not update itself
- **Before:** the prototype used a normal SolidCraft's single-instance endpoint (`open.sock` / `open.token` in the settings folder; on Windows the pipe `solidcraft-open-<hash>`). With the same settings folder, launching one handed its files (or a raise) to the other and exited, so the two could not run at once. They also shared per-run state: the log (each start moves "the run before's" log aside), the recovery folder (autosaves, the open-designs record and the reopen marker a crash restart reads) and the crash reports folder.
- **Now:** one named flavour, `solidcraft_engine::recovery::FLAVOUR = "scx"`, separates the per-run state; preferences stay shared.
  - **Separated:** the single-instance endpoint (`open-scx.sock` / `open-scx.token`, pipe `solidcraft-scx-open-<hash>`): a normal SolidCraft and the prototype never hand over to each other; two prototypes still do. The log (`<data>/logs/scx/`, or `scx/` under an organization's `LogFolder`), so neither moves the other's log aside. The recovery folder (`<data>/SolidCraft/scx/recovery`), and with it the crash reports (`<data>/SolidCraft/scx/crashes`, the recovery folder's sibling): the prototype never offers a running SolidCraft's open designs as crashed or recovers them, nor the other way round.
  - **Left shared:** preferences and settings (as asked); the view-memory file, which already takes a file lock for each write; a design file's own lock (`.~<name>.lock` beside it), so both apps still see a design the other has open; `SOLIDCRAFT_RECOVERY_DIR` and `SOLIDCRAFT_CRASH_DIR`, which name a folder outright. `graphics.json` in the settings folder (the back-end trial a start that changes the back end writes, and the safe-graphics count of failed launches) stays shared: it is a setting of the machine's graphics, which both apps draw with.
  - A recovery from an earlier prototype build (in the shared folder) is not offered by this one.
  - **The version is the release's with `-scx`** (`0.64.0-scx`): `update::current_version()` (`SOLIDCRAFT_VERSION` or the package version, then `update::FLAVOUR_SUFFIX`) and `help::VERSION`, so every reader has it: the app bar's `v0.64.0-scx`, Help, the About box (the macOS menu's too), usage statistics, problem reports and tickets, crash reports and the log. It parses as semver (pre-release `scx`); the Workshop compares plugins against the release it is numbered from (the `scx` pre-release dropped).
  - **The prototype never updates itself** (`update::SCX_PREVIEW`, `update::self_updates()` false, as for the store build): `release_build()` is false whatever `SOLIDCRAFT_VERSION` says; the automatic check (`tick`), Check now (`check_now`), `available`, the offer (`offered`, the Update pill) and the install (`install_method`, so no download or replace) are all off; Help's and the macOS menu's Check for Updates and Preferences' Updates section are left out. New previews come from the fork's releases. The Workshop's plugin updates (`plugin_updates`) are plugins', not the app's, and stay.
- **Decided:** Brett (round 23, via the coordinator): "the scx prototype must not use the same single-instance lock as a normal SolidCraft, so the two can run side by side", with the audit of other per-instance state; and (amended the same round) "the version itself ends in `-scx`, and automatic updating is disabled completely on the prototype".
- **Why:** testers compare the prototype with their installed SolidCraft by running both.
- **Tests:** app `single_instance::tests::the_prototypes_endpoint_is_not_the_releases` (socket, token and pipe names differ from a normal SolidCraft's) and `a_hand_off_to_the_other_flavour_is_not_answered` (with the prototype listening, a hand-off or raise to the normal endpoint is not answered; to its own it is); engine `recovery::tests::recovery_dirs_are_named_per_platform` (the flavour's folder); ui-egui `update::tests::the_prototypes_version_ends_in_scx` and `the_prototype_does_not_update_itself` (with a newer stable release known: no release build, no check started, nothing offered, no install method, no update entry).
- **Status:** done on branch `scx-prototype` (round 23, gate 938).

### 56. A refused blend's message carries no kernel row code
- **Before:** a blend scx refuses showed scx's plan row in the user's words, twice: SolidCraft's own `, row {r}` after scx's name, and scx's trailing ` (row …)` in its message. A user's timeline error and Copy details read "unported (scx ScxRefuses): scx refuses the fillet (blend_unrolled, row BL16): … (row BL16)" (BL16 user report).
- **Now:** the user's words name what failed and scx's name for it, without the row: SolidCraft no longer writes the row, and takes scx's ` (row …)` out of every message a blend refusal shows (`refusal::without_row_codes`) until scx PF4690 moves the row out of `InsertError`'s Display. The row is kept for scx and support: in the log (`log::info`, with scx's whole message) and in the failure's code (`FailureCode::row`, `ErrorCode::row`, which a saved code leaves out when there is none, so codes saved before read the same).
- **Decided:** Brett (round 24, from the BL16 user report): user-visible text must not carry scx row codes; keep the row in logs and the error code.
- **Why:** a row is scx's internal plan reference; to a user it is noise that reads like an error number they should look up.
- **Tests:** kernel `scx::ops::blend::refusal::tests::the_timeline_error_of_a_refused_blend_has_no_row_code` (a refusal scx writes "(row BL14g)" into: no row in the words, `BL14g` in the code) and `row_codes_come_out_of_scxs_words`. Test changes: `a_kept_edge_that_does_not_finish_is_a_refusal` (scx's "(row PF3892)" is no longer in the words); the kernel blend tests' BL16 helper (`scx_overflow_gap`) reads the row from the failure's code.
- **Status:** done on branch `scx-prototype` (round 24, gate 948).

### 57. A sphere's pole is not an edge on screen
- **Before:** scx's sphere keeps a collapsed edge (no curve) at each pole. The display mesh gave it a polyline, so it was a pickable edge and, with vertex markers on, a marker was drawn at the pole.
- **Now:** a collapsed edge is flagged as a seam, not sharp, in the display mesh (`Body::flag_mesh_edges`): nothing of it is drawn, marked or picked. Its polyline (the pole's point) stays, so every edge keeps one; the B-rep keeps the edge.
- **Decided:** round 24 (gate 948), parity with the pin, whose sphere has no pole edge (only its seam reaches the pole); scx swap-time sc-911 G6 [104].
- **Why:** a pole has no length; to the user it is a point on a smooth face, not an edge to pick.
- **Tests:** ui-egui `viewport::appearance_tests::vertex_markers_leave_out_where_a_seam_splits_a_rim` (the slotted ball's four roof corners, no pole marker).
- **Status:** done on branch `scx-prototype` (round 24, gate 948).

### 58. A pick's point and depth come from the exact face, not the display mesh
- **Before:** a click chose the face or edge from the display mesh and kept the mesh hit as the pick's point and depth. On scx the display mesh is planned differently from the pin's (decision 42), so a pick on a curved face lay up to a chord below the surface: on the r10 bar a hole's start point was 0.054 deep, outside the curved-face band (scx PF4710/PF4723).
- **Now:** the display mesh still chooses the entity (what is under the cursor is what is drawn). The hit is then refined onto that exact face with scx's queries (`scx_bodyq`: the ray's intersection with the face, else the face's closest point, seeded from the mesh hit), so the pick's point and depth are on the true surface. A refinement that does not settle keeps the mesh hit (never a guessed point).
- **Decided:** Brett via the coordinator (2026-12-16, accepted; the exact-geometry direction of decision 47). scx PF4723 keeps display facet counts as the pin's but no longer matches triangles for pick depth.
- **Why:** where a pick lands is the user's intent; a hole, sketch plane or dimension taken from it should start on the face the user clicked, not on a facet a chord inside it.
- **Tests:** ui-egui `hole_direction_ui_tests::a_hole_picked_on_a_round_bar_drills_to_its_axis_as_its_arrow_shows` and `hole_place_ui_tests::several_holes_on_a_round_face_are_one_per_pick` (sc-911 G17 [207]/[209]): Test change: they assert the picked entity and that the pick point lies on the face within the kernel's stated tolerance, not the mesh depth within 0.025.
- **Status:** round 25 (gate 964), branch `scx-prototype`.

### 59. Rotate Member's edit works from the side facing the profile's x, not the first side in mesh order
- **Before:** a frame member's Rotate step saves no face, so its edit dialog took the first planar side face in display-mesh triangle order as the side Parallel To works from. That is the kernel's face order: on the pin it happened to be the +X side the step was made on, on scx it is the post's -Y side, so the dry run read +30° where the step was -60°.
- **Now:** the edit dialog offers the side whose outward normal is nearest the member profile's x axis (`end_cap::member_profile_x`), the outermost of equals; the kernel's face order no longer decides.
- **Decided:** round 25 (gate 964), scx swap-time sc-911 G5 [200]: the kernel answer was right for the face it was given; the choice of face hung on face order.
- **Why:** the side the user turned the member against is the profile's own x side; it must not change with the kernel's numbering.
- **Tests:** ui-egui `dialogs_frame::tests::rotate_member_edit_works_parallel_to_out_with_another_component_active`.
- **Status:** round 25 (gate 964), branch `scx-prototype` (fd0f4f5fd2).

### 60. A hatch dot finer than the model's resolution is still drawn
- **Before:** a sheet's hatch fill dot was built at the model resolution (1e-5 mm), so a dot of radius 0.00001 mm was refused as smaller than the resolution, where the pin draws it.
- **Now:** a hatch dot is paper ink, not model geometry: it is held at 1/64 of its radius when that is finer than the model resolution (`route/hatch.rs`). Only the pin's own representability rules refuse a dot.
- **Decided:** round 25 (gate 964), parity with the pin (swap-time app list, `sheet_fill_dots_are_checked_on_every_paper_writers_grid`).
- **Why:** the dot is printed at the paper writer's scale; the model's resolution says nothing about ink.
- **Tests:** engine `drawing_scene::tests::sheet_fill_dots_are_checked_on_every_paper_writers_grid`.
- **Status:** round 25 (gate 964), branch `scx-prototype` (e199f8c0b3).

### 61. The prototype's app-geometry check is judged against the prototype's own baseline, not main
- **Before:** `cargo xtask app-geometry` judged a tree against its merge base with main. On `scx-prototype` every geometry function the port added, moved or renamed read as new (273 problems at round 25), so the gate failed whatever a round did.
- **Now:** on the prototype, with no `--base`, the check reads `xtask/app-geometry-prototype-base.txt` (one commit) first: the baseline is the prototype's, not main's. The ledger `xtask/app-geometry.txt` was regenerated in round 25 to hold the port's sites against main and round 25's own additions as debt; the baseline file names that commit. From then on a round that adds app geometry fails the gate. `--base REF` still judges against REF, and a tree without the file still uses main.
- **Decided:** the coordinator (round 25), ruling (a); standing direction: scx is the full CAD geometry base, so the debt moves into scx helpers over time (plans/scx-port handoff-pending).
- **Why:** the gate's purpose (no new maths in the app) only holds on the prototype if it is measured from the prototype's own state.
- **Tests:** xtask `app_geometry::tests::the_workspace_has_no_new_app_geometry`.
- **Status:** round 25 (gate 964), branch `scx-prototype` (320a80b1ea, 404ea794c3).
- **D48 (Brett, round 26):** scx-profile and scx-planar join scx's base crates (`SCX_BASE` in xtask/src/layers.rs; `xtask/scx-base.txt` still only shrinks), so any SolidCraft crate may call them directly. The working rule: [base] means value types and pure maths with no body state; anything that touches a body goes through the kernel, by the capability traits of scx research 107 §9 once D49 names their crate.

### 62. An SVG path that crosses itself comes in as the area its fill rule fills
- **Before:** an SVG path whose outline crosses itself came into the sketch as drawn. Extruded as one loop, scx refused it (decision 54, "segment 1 touches segment 2"); the pin built its signed area, so a lobe wound the other way counted negative.
- **Now:** the SVG import reads a filled path (`fill` not `none`, from the element, its `style` or the groups and `use` round it) by its `fill-rule` (`nonzero`, the default, or `evenodd`, inherited the same way), as a browser fills it, before it reaches the sketch (`crates/io/src/svg_fill.rs`):
  - its pieces are put end to end in its subpaths; a cubic that loops over itself is cut between its two passes through its double point;
  - every pair of pieces is crossed by scx's exact crossings (`solidcraft_kernel::curves::planar_meets`: `scx_planar::crossings` for lines, arcs, quadratics and cubics against any of those and each other, certified (two cubics since scx CBX1, PF4894, round 26); `scx_curve::Curve::meetings` only for two cubics on one line, which `crossings` leaves pending, `Pending::BezierPair`; two arcs of one circle, which an implicit crossing cannot part, meet where an end of one lies on the other), and each piece is cut there exactly (a cubic stays a cubic, an arc an arc, no polylines);
  - the parts make a planar arrangement; each face's winding number comes from its neighbours across each part, from the outside of each connected group, whose winding about the other groups is scx's (`planar_winding`, `scx_planar::loop_winding`);
  - the parts with a filled face on one side only are its outline, walked into simple loops with the filled side on the left, turning as tightly as possible at a vertex: two filled areas touching at a point are two loops meeting there, and under nonzero the parts between two filled faces are left out.
  - A path that does not cross or touch itself and a stroke-only path (`fill="none"`) come in as drawn, as before. A filled path that crosses or touches itself and that the import cannot settle (a subpath that does not close, pieces running along each other, a crossing or winding scx cannot decide, a curve kept with a curve warning) comes in as drawn with a warning naming it and why (`FillWarning`, in the import's warnings beside the curve warnings), never silently; so does a filled path of more than 4096 pieces, too many to check (round 26). A sketch's own outline that crosses itself is still refused (decision 54).
- **Decided:** Brett (via the round-24 coordinator): a self-crossing SVG path is an SVG-import problem, not a sketch one; the path has a defined filled shape, the one its fill rule gives.
- **Why:** the drawing means its filled shape: that is what the user sees in any viewer, and it has a solid. Refusing it, or building its signed area, both lose what was drawn.
- **Tests:** io `svg::tests::imported_cubic_outlines_extrude_to_valid_solids` (Test change: path h is restored to the original `C 900 1450, 1100 1600, 1000 1499.99`, the 22 px lobe, and builds at its nonzero-filled volume 330830.96020404953 mm^3: two regions meeting at three points, the lower lobe filled (winding -1) and the upper one empty (winding 0). Derived: the crossings to 80 digits (bisection in rationals on the line's cubic, Newton on the two cubics), the exact (x dy - y dx) / 2 integral of the polynomials over the pieces between them, the signed area 2361745.85 px^2 plus twice the lower lobe's 592.96301247771 px^2, times (25.4 / 96)^2 x 2 mm; the same integration gives the pin's 330664.92026605903. Round 23's non-crossing notch is kept as path n, at 330764.66595030384); `svg::tests::a_self_crossing_path_comes_in_as_its_fill_rule_fills_it` (a figure eight of two cubics: two lobes of 1875/2 each under both rules, 3750 mm^3; a pentagram: nonzero 314490/49 mm^3 as one region, evenodd 217380/49 as five, apart by twice the centre pentagon's 48555/49; the rule inherited from a group and on a polygon; a bow tie with a circle hole of two arcs, (800 - 16 pi) 2 mm^3 under both rules; a stroke-only path stays as drawn); `svg::tests::an_outline_that_crosses_itself_is_refused_outside_svg_import`; `svg::tests::a_crossing_path_whose_fill_cannot_be_settled_comes_in_as_drawn_with_a_warning` (an open bow tie, a piece running back along another, a crossing through a refused cubic, a 4100-sided polygon; none for a simple path, a stroke-only crossing or a settled one) (a bow-tie loop handed to the kernel is refused); `svg::tests::shapes_paths_and_units` (Test change: its path's closing line crosses its cubic and its arc, so it comes in as the three loops it fills, 8 pieces where it was 4).
- **Status:** branch `svg-fill-rule` (from `scx-prototype` 99c41d8322, gate 948; numbered 58 there), merged in round 26 (gate 988) as decision 62.

### 65. A saved projection keeps its curves when the kernel reads them as other curves
- **Before:** a projected link with no edge names (a face's outline whose rims a coil cut, numbered by place) kept a curve's id only when the fresh reading was the held spline with fewer knot copies, to 1e-9. On scx a coil's rim is the exact screw's (scx PF4809/CRF1: Hermite spans on the true wall, its end on the rod's circle in closed form), where the pin read it on control nets within pitch x 1e-4 of the screw: the rim, and the arcs and lines meeting it, came back as new curves (`s3`, `a3`), and every profile picked by the old ids was lost.
- **Now:** a link whose source edges are identified by their names keeps its curves by those names and takes the fresh, exact geometry, as before (no tolerance is widened). Where no name identifies them and a fresh spline is not one the link holds, the curves are told by their shape (`doc/src/project.rs` `saved_curves_by_shape`): each held curve must be answered by exactly one fresh curve of its kind within `SAVED_SHAPE_REACH` (8e-3 mm: the pin's coil nets were within pitch x 1e-4 = 8e-3 of the screw at the 80 mm pitch, which also covers a rim's end sliding 3.08e-3 along the circle it meets almost tangentially), splines by the whole curve both ways and their ends, never the ends alone; a curve two fresh curves answer, or none, leaves the link to the usual matching. The matched curves keep their ids and take the fresh geometry, so the curves meeting a rim move to its fresh ends.
- **Decided:** Brett (D39, via scx, 2026-12-16): fix it on SolidCraft's side, scx keeps its exact rim; do not re-save the fixture.
- **Why:** a design saved on the pin must keep its picked profiles; the true rim is what the user's part has.
- **Tests:** engine `cmd::sketch_project::tests::a_design_saved_with_two_projected_coil_rims_keeps_its_picked_profiles` (Test change: the rims keep their ids and end at the exact crossing, angle 2 pi sqrt(10.5^2 - 5.5^2) / 80 on the r 6.5 circle, within 1e-5, not the saved knots).
- **Status:** round 26 (gate 988), branch `scx-prototype`.

### 67. A chamfer built at other sizes than asked says so on the feature
- **Before:** where a chamfer's faces bend on an exact section (a shallow distance-and-angle chamfer of a cylinder's rim onto a sphere) and no chamfer of the asked sizes fits their curves, the pin builds the chamfer measured on the straight section, at other sizes, and says nothing; scx builds the same chamfer (CHS1, closed form to 10 digits).
- **Now:** scx names the edge with a `PickNotHonoured` warning, `NotHonoured::ChamferOnStraightSection { along, asked, built }` (PF4823), and the feature shows it: "Chamfer at (x, y, z): built at <built> instead of <asked>, as no chamfer of the asked size fits the curved faces there" (`kernel::CHAMFER_BUILT_AT`; sizes `a mm × b mm` or `d mm, a°`, the first along `along`). The interface translates it in every language (`diagnostic.chamfer_built_at`).
- **Decided:** round 26 (gate 988), per the coordinator (handoff 2026-12-16, PF4823/CHS1: no silent size change); best for users over the pin's silence (decision 29's rule: a pick not honoured is said on the feature).
- **Why:** a size the user typed that the part does not have is a size they would otherwise find only by measuring.
- **Tests:** kernel `chamfer_sides_curved_tests::a_chamfer_built_on_its_straight_section_warns_with_the_sizes_built_and_asked` (scx's three shallow chamfers of the sphere-ended pin; the built sizes from scx's closed form, to the 6 decimals shown); ui-egui `i18n::tests::a_chamfer_built_at_other_sizes_is_said_in_every_language`.
- **Status:** round 26 (gate 988), branch `scx-prototype`.

### 69. An exchange snapshot's record is the body as scx's kernel-neutral model
- **Before:** `export-snapshot --record` (`Options::with_record`) gave each body's exact B-rep as scx's text record (`scx_record::write_text`), a kernel-private form; at the pin it was solidcore's record.
- **Now:** the record is the body as scx-cadir-model (`scx_cadir::write`, through `solidcraft_kernel::cadir::write_json`), in a JSON form of that model's own types (`solidcraft_kernel::cadir::json`, `"format": "scx-cadir-model/1"`): every field of every type as the model names it, its faces in the body's face order. The snapshot reader reads it back through scx's model reader (`kernel::cadir::read`) and refuses a record that does not come back as the body. docs/formats/exchange-snapshot.md.
- **Decided:** the coordinator (round 25 ruling 1), Brett: scx-cadir-model is the kernel-neutral body format, not a new SolidCraft type and not scx's text record.
- **Why:** analysis tools read the snapshot without SolidCraft's kernel; a neutral model (STEP's topology, carriers by kind) is one they can read field by field and that no kernel change reshapes. scx-cadir-model has no serialisation of its own (std only), so the JSON form is SolidCraft's, a field-for-field writing of scx's types with no types of its own (scx ask: a serialisation in scx-cadir-model would replace it).
- **Tests:** cli `export_snapshot::export_snapshot_writes_the_design_at_the_values_given` (Test change: a round trip, written, read back by kernel::cadir, one solid of 7 faces at the closed form 3920 + 20 pi within MASS_ACCURACY); exchange `contract::the_record_comes_when_asked_numbered_as_the_body` (Test change: the model's face, edge and vertex counts are the body's and each vertex is a body corner).
- **Status:** round 26 (gate 988), branch `scx-prototype`.

<!-- Decisions 80-85: the catch-up merge with main 22d4cd3e4c (2026-12-16), numbered from 80 to stay clear of round 26's (62 on). -->

### 80. A Fillet keeps or rolls past the far edge as the feature says (main's per-fillet overflow over scx)
- **Before (decisions 48, 51):** every lone round kept the far edge first and rolled past where scx refused, with no per-feature setting.
- **Now:** main's Fillet `overflow` (`keep_edges` / `roll_past`, format 92 field, #30466) is taken whole in doc. `solidcraft_kernel::fillet_overflow_scope(FilletOverflow)` holds a thread-local overflow; every scx blend made under it (`blend_keeping_or_rolling_past`, the largest-fit search, setback blends) takes it as `BlendOptions::edge_overflow` (`KeepEdges` -> `EdgeOverflow::KeepEdges`, `RollPast` -> `EdgeOverflow::RollPast`). Outside a scope a blend rolls past, as the pin's kernel does (amended 2026-12-18, PF5093; scx's own default stays KeepEdges, decision 48). An unscoped caller that needs the edge kept must hold `fillet_overflow_scope(FilletOverflow::KeepEdges)` itself, on the thread that does the work. With decision 87 (a Taper rolls past) the three read as one rule: a plain Fillet as its `overflow` says, a Taper and every unscoped blend roll past. `FilletOverflowScope::kept_edges()` is true when a blend under the scope was asked to keep edges and built a face rolling on the far edge.
  - The two retries do not double: decision 51's per-blend retry answers scx's own `InsertError::KeptEdge` by rolling past (that blend then does not count as having kept edges); main's document-level retry re-evaluates the whole feature rolling past only when a blend did keep an edge and the feature still failed later (its Boolean or check). A blend asked to roll past is never asked again. Designs saved before the field load as `roll_past` (main's MISSING), so they skip both.
- **Decided:** the coordinator, catch-up 22d4cd3e4c (Brett: take main's format 92 and per-fillet overflow; map it to scx `edge_overflow`).
- **Tests:** kernel `scx::ops::blend::tests::a_fillet_overflow_scope_sets_the_blends_overflow_and_restores_the_one_before`; main's doc `eval_cost_tests` overflow tests.
- **Status:** branch `catchup-22d4cd3e4c`.

### 81. CADIR 11 parts (cadmpeg 0.7) keep the port's per-face refusals
- **Now:** with main's move to cadmpeg 0.7.3 (CADIR 11), `crates/io` cadir_read refuses a face whose boundary the file states only in part alone (decision 21; main refuses the whole region); a closed edge with no vertex refuses only the faces using it; a torus whose parameter frame is marked reversed turns its faces' sense (main ignores the flag); a body marked unstated with no region stated gets one body-level failure.
- **Why:** decision 21 (a part with faces left out imports as surfaces Repair Part is offered for); the torus flag is geometry the file states.
- **Decided:** the coordinator, catch-up 22d4cd3e4c (rest resolver's port of cadir_read/cadir_write).
- **Status:** branch `catchup-22d4cd3e4c`; untested on files beyond main's cadmpeg tests.

### 82. The viewport's meshing note shows the two-stage counts, not "Loading parts n/N"
- **Now:** main's notices module reads the port's two-stage meshing (decisions 37, 42): drawn and drawn for good, in place of main's "Loading parts n/N".
- **Decided:** the coordinator, catch-up 22d4cd3e4c.
- **Status:** branch `catchup-22d4cd3e4c`.

### 83. An exported mesh shapes flat and curved faces alike or not at all
- **Now:** main's export face modes (#24520/#25950, `PlanarFaces`/`CurvedFaces`/`FaceModes`) are taken as pairs scx can mesh (shaped+shaped, compact+chord); a mix (compact flat faces with shaped curved ones) is unported (`Gap::Helper`): scx shapes every face of a mesh or none.
- **Decided:** the coordinator, catch-up 22d4cd3e4c.
- **Status:** branch `catchup-22d4cd3e4c`; main's `mesh_memo_tests` compact-flat test fails naming the gap.

### 84. A picture's meshes are sampled and not kept (the port's form of main's #29801)
- **Now:** main's thumbnail/picture warming makes picture meshes on all cores, but as sampled display meshes (decision 20), never kept as a body's mesh.
- **Decided:** the coordinator, catch-up 22d4cd3e4c.
- **Status:** branch `catchup-22d4cd3e4c`.


### 85. STEP import leaves out what it cannot read, with a warning, and does not refuse the file (scx PF5012)
- **Now:** an assembly cycle, nesting past the limit, too many instances or bodies, or a mapped item that cannot be placed no longer refuses the read of the product structure: the rest of the file comes in. A region refused on one face comes in as a sheet of the faces that build. A face with more than 10000 bounds is left out (the pin's cap). The user still sees which component or face was left out and why, in the import warnings: "assembly: some components were left out: ...", "mapped item #n: left out: ...", "more than 10000 bodies: the rest are left out", "solid 'Body1': left out: face #900000: 100000 bounds, more than the 10000 allowed", and a part read as surfaces says "face #45: edge #35 lies up to 1.5 mm off its face, ...".
- **Decided:** the coordinator, scx PF5012 (the pin reads such files leniently; scx used to drop the whole file for one refused part or structure).
- **Status:** branch `scx/PF5012-step-leniency`; needs the scx gate after 1004. The eleven tests that waited on PF5012 are un-ignored; not run here.
- **D56 (Brett 12-17):** fillet/chamfer pairs at a saddle vertex build on scx, as the bare solidcore kernel does; SolidCraft on the pin refused them in kernel-solidcore's SMLib corner check, which isn't ported.

### 86. Failure locations are shown in the viewport
- **Now:** when an operation fails and the error knows where (a point, an edge, a face), the view shows the place: a cross in a ring at the point, the edge drawn thick over the model and the face tinted with its outline, in the error colour, drawn on top of the model (never hidden by it). It is shown for a feature window whose preview fails, and for a failed feature (or one that built with a warning naming a point, drawn in the warning colour) hovered or selected in the History. Clicking the marker, or the window's "Show where it failed", frames the place. The place is in the world, after the part's placement.
- **Data:** `FailureLocation` (kernel-api, re-exported by the kernel: point, edge, face, parameter, each optional; the edge's and face's shapes sampled from the body the error refers to, so a place on a body that is not shown, such as a check's finding on a result that was never kept, is still drawn). It is carried in the error value itself: `KernelError::Located`, `BackendError::Located` and `DocError::Located` wrap an error with its place in the same words (`.at(site)`), so it survives rewording, wrapping ("Fillet2: …"), threads (a detached check, the preview worker) and shared words; a caller that reads the error's kind reads `.peeled()`. The feature's result takes it from the error (`FeatureResult::location`, the part's frame) and `EngineError::Feature` carries it in the world. A warning's place is said alongside its words (`kernel::warned_at`, the feature's notice channel), never matched by them. Given as data for scx's blend refusals (`err.loci()`), a fold's point (`WallFolds`), the check's first failing finding (face, edge, parameter, witness or vertex point), a pick-indexed blend refusal (the picked edge), a lost reference (the saved pick point and the edge there), and every SolidCraft error or feature warning that says `(x, y, z)`. A place is never read back out of words; an error that names no place in its data has none. `cargo xtask failure-locations` fails on a message that says a point without its place; `xtask/failure-locations.txt` lists what says a point that is no failure's (labels, readouts) and what is not converted yet (import and Midsurface report notes, Convert to Sheet), and only shrinks. scx's blend refusals give their places as data (`scx_brep::Located`, scx PF5415, from gate 1051), read in one function, `scx::ops::blend::site::loci` (the places, own then cause's; an entity only where the blended body holds it; a point first).
- **Why:** Brett (#34569): on a part with many alike edges the user cannot tell from coordinates which corner, rim or round failed.
- **Decided:** Brett, 2026-12-17.
- **Status:** branch `scx/failure-point-marker`.

### 87. A Taper rolls past the far edge whether or not it tapers; a plain Fillet keeps it (decision 80)
- **Before:** decision 80 said which overflow a constant Fillet of the radius asked takes (main's per-fillet `overflow`, new fillets `keep_edges`). It did not say what a Fillet with `fit: taper` does when its radius fits and it does not taper.
- **Now:** a Fillet whose fit is Taper runs under `FilletOverflow::RollPast` whatever its radii, tapered or not (doc `eval.rs`, the feature's `fillet_overflow_scope`: only a constant round with fit Exact takes the feature's `overflow`). That covers its first attempt at the constant radius (kernel `fillet_tapered`'s first `fillet`) as well as the taper it falls back to, so the two agree: no attempt keeps the edge, and none is refused keeping it and rolled past (decision 51). A Fillet over several bodies blends each on its own thread; the overflow scope now reaches those threads (kernel `par::map_on_threads`), where before they kept the edge, scx's default, whatever the feature said, and the edges they kept count for the keep-edges retry. A plain Fillet keeps `KeepEdges`/`RollPast` as its `overflow` says, as decision 80 says.
- **Why:** choosing Taper asks "make it fit past the edges": an untapered Taper behaves as a tapered one would, and never refuses valid input that RollPast builds. On `tapering_plate(2, wall)` the R 25 taper builds the round rolled past the front's bottom edge, the wall whole (36862.004210, the section integral of scx PRD1/PF5527).
- **Decided:** the peer, 2026-12-18 (PF5528). Brett may overrule.
- **Tests:** engine `tests::a_taper_that_fits_rolls_past_like_a_tapered_one` (the R 25 Taper's first constant attempt builds 36862.004210 with no warning, so no keep-edges refusal on the way; the plain Fillet keeping the edge builds over 800 mm³ more; two such plates, one thread each, build twice the volume); kernel `par::tests::map_on_threads_carries_the_fillet_overflow_scope`.
- **Status:** branch `scx/D87-taper-rollpast`.

### 88. A STEP solid left out of an import is named with the part that holds it
- **Before:** the warning named the solid alone: "solid 'Body1': not imported: ...". Most writers name every part's solid Body1, so it did not say which part was missing, and parts refused alike merged into one warning, one report issue and one count.
- **Now:** when the file names the product that holds the solid, and that name is not the solid's own, the warning adds it: "solid 'Body1' of part 'Spring': not imported: ..." (`refused_label`, `crates/kernel/src/step_in/mod.rs`). A solid whose product has its own name, or none, reads as before.
- **Why:** on the Stealthchanger assembly 12 bodies of 9 parts read as 6 warnings, none naming four of the parts.
- **Decided:** the coordinator, on the owner's standing rule (best for users), in the fork's STEP reader on 2026-12-14; recorded here 2026-12-18 (PF5568).
- **Tests changed:** cli `tests/run_strict.rs` `step_inputs` (used by `fail_on_import_warnings_stops_before_scripts_exports_and_reports` and `run_and_eval_report_import_refusals_even_when_quiet`): the refusal reads "solid 'Rejected' of part 'boxes': ...".
- **Status:** done.

### 90. Chamfers have one way: no "as before" knife-edge chamfer (main #33301, c16)
- **Now:** main (repin c16, `bbb1e5b47b`) builds a chamfer at a knife edge (two faces tangent along it, folded back on each other) by the ball for designs saved before chamfer sizes were measured exactly (`ChamferMeasure::as_before`, `kernel::chamfers_as_before_scope`), and with the sizes asked for new ones. The port keeps the scope but it changes nothing: scx's chamfer is the one chamfer, for every design (developmental: no legacy modes).
- **Decided:** the c16 catch-up merge, under Brett's no-legacy-modes ruling; confirmed by the scx coordinator 2026-12-18 (one behaviour per op). Brett may overrule.
- **Status:** branch `catchup-bbb1e5b47b`; main's knife-edge chamfer tests are on the c16 watch list.

### 91. A joint drive's interference depth is scx's certified upper bound, shown as a bound (main's `penetration_at`, c17)
- **Now:** main (repin c17, `a04dce878a`) measures how deep two parts of a joint drive pass into each other on the exact bodies (`kernel::penetration_at`: the greatest depth either boundary reaches inside the other, as a certified bracket), and decides a pair whose bracket straddles the drive's tolerance by their shared volume. scx has no such search. The port answers from scx's interference of the placed solids (`scx_boolean::interference`): apart or touching is `[0, 0]`; overlapping is `[0, upper]`, `upper` the top of scx's bracket on the shortest translation that separates them, which bounds the boundary depth from above; a query scx cannot answer is undecided. Whether there is a hit is main's own test: a bracket that straddles the tolerance (on scx every overlap) is decided by the pair's shared volume (Motion Interference's pairs, and `joint.sweep`/`joint.find_limits`' parts overlapping at the start).
  - **Depth reported (interim, coordinator 2026-12-19):** a real hit never reports depth 0, which a user reads as no penetration. Where no lower bound above 0 is proved (on scx, every hit), the reply's `depth_mm` is scx's certified upper bound, marked as a bound, as a sampled answer is marked "sampled, not proved" (decision 68): `depth_not_proved: "upper bound, not proved exact: they pass no deeper into each other than this"` beside it (`null` for a proved lower bound), on `motion.interference`'s `collisions` and `joint.find_limits`' `overlapping_at_start` (`engine::cmd::contact_sweep::ContactDepth::reported`, `HitDepth`). A pair with no depth bound at all (undecided) still reports 0. The placements are not recentred first as main's are (`cad_geom::affine::recenter_pair`).
  - **Next:** scx PF5786 adds a proved lower bound (a boundary depth search); the drive then reports `[lower, upper]` and recentres the placements as main does.
- **Why:** parity first with what scx can certify: no new kernel maths in the port, no depth claimed that scx did not prove, and no hit that reads as none.
- **Decided:** the c17 catch-up merge; depth shown as a bound by the scx coordinator, 2026-12-19.
- **Tests:** engine `cmd::motion_analysis::tests::interference_names_the_step_two_parts_start_to_collide` (B 5 mm into A: depth in [5, 5 + 1e-6], marked as a bound); `interference_is_deepest_where_the_parts_share_the_most_volume` (Test change: the depth was a lower bound at most the true 5 mm; now an upper bound, at least 5 and at most the 10 mm push along z that parts them at every step, marked); `cmd::motion_sweep::tests::find_limits_sees_arms_meet_behind_pins_already_in_each_other` (the pins already in each other are found by shared volume, depth at least the true 2 mm, marked); engine unit `schema::motion_analysis_tests` (Test change: the pair's keys gain `depth_not_proved`).
- **Status:** branch `catchup-a04dce878a`; main's contact-sweep depth tests are on the c17 watch list.

### 92. Check Contact on exact bodies: a straddling bracket is an overlap confirmed by shared volume, its depth bracket shown and its threshold unresolved (main #33126, c18)
- **Now:** main (repin c18, `6b3886e7c2`) moves Check Contact (`contact.check`, `collide_set`) off the display meshes onto the kernel's depth query (`penetration_at`). At the pin a bracket that straddles the contact tolerance emits no hit: `collide_set` returns it unmeasured and lists both bodies `unchecked`. On scx every overlap is such a bracket, `[0, upper]` (decision 91: scx proves no lower bound), so main's rule would report no collision ever. The port adds a verdict where the pin's check was incomplete, in this order (`collide_set_bounded`, `bracket_says`):
  1. A proved lower bound past the tolerance is a hit at that depth (also `unchecked` `overlap` when the bracket is wider than the tolerance, as main).
  2. An upper bound at most the tolerance, equality included, is clear.
  3. A bracket that straddles the tolerance is decided by the exact volume the pair shares: shared volume is one collision that says the bodies overlap, with no claim that they pass deeper than the tolerance. Its reply carries `basis: "shared_volume"`, `depth_bracket_mm: [lower, upper]`, and `depth_mm` = upper with decision 91's upper-bound note (`depth_not_proved`). The UI row reads "Overlap confirmed, penetration ≤ U mm, threshold unresolved". Both bodies are listed once in `unchecked` with the code `depth_unresolved` ("it overlaps another body, but how deep is not resolved against the contact tolerance"). That reason does not suggest a smaller set; a pair that could not be measured at all keeps `overlap` and its old hint, and wins over `depth_unresolved` for the same body. A straddle whose shared volume is 0 or was not worked out has no verdict (`overlap`): a straddle comes from an overlap scx found, and a failed or indeterminate measurement never clears it.
  4. No bracket (a face with no depth bound, or the command's depth work ran out): shared volume is a collision with `basis: "shared_volume"`, `depth_mm` 0 and `depth_not_proved: "depth unavailable: ..."` (the UI row reads "Overlap confirmed, depth unavailable"); no shared volume (disjoint interiors) is clear; a volume not worked out leaves the pair `unchecked` (`overlap`).
  5. An open sheet has no depth bracket and no shared-volume verdict: `unchecked` (`overlap`).
  6. Cancellation stops the command (`Cancelled`).
  - **One placement for both decisions:** each pair is recentred on `a`'s translation once (scx `Affine::recentred_pair`, main's `recenter_pair`), and both the depth query and the shared volume use those frames. The rounding bound widens the bracket (`lower - r`, floored at 0, and `upper + r`). A pair whose rounding passes the tolerance, or whose frames cannot be recentred, is left unresolved (`overlap`). Before, the depth query read world frames while the volume recentred, so a common shift of 1e15 mm could round a 0.01 mm overlap away before the volume was asked.
  - Nothing ranks or drives by the upper bound: Check Contact lists pairs in set order.
- **Why:** this is an interim verdict compatible with D91 for an unresolved pair of closed solids. No hit reads as none, no depth is claimed that scx did not prove, and the threshold is not said to be passed.
- **Next:** scx PF5786 adds a proved lower bound. A pair in the tolerance band is then measured as main measures it, and main's exact-depth tests (`motion_collide_tests`, `check_contact_measures_overlapping_coaxial_cylinders`, the `contact_check_*` depth tests) pass unchanged.
- **Decided:** the c18 catch-up merge, under decision 91. Confirmed with changes by t1 after scx's reviewer, 2026-12-19 (round 35): the order above, the bracket exposed, `unchecked` kept as the deduplicated body warning, and one placement for both decisions.
- **Tests:** engine `cmd::motion::tests::a_contact_bracket_clears_at_the_tolerance_and_straddles_past_it` (upper == tol clears), `contact_check_confirms_coincident_copies_by_shared_volume`, `contact_check_clears_a_flush_touch`, `contact_check_reports_a_straddling_bracket_with_shared_material`, `contact_check_confirms_a_shallow_overlap_after_a_far_common_translation`, `contact_check_with_its_work_spent_says_the_depth_is_unavailable` and `contact_check_leaves_a_sheet_through_a_solid_unresolved`, all on the serialized reply. Main's Check Contact tests are unchanged; those that expect a measured depth with nothing `unchecked` stay red until PF5786.
- **Status:** branch `r1093` (round 35).

### 95. A draft of 0° stands the face upright, and says so when it was tilted (scx PF5888, c19)
- **Now:** main refuses a draft angle of 0 ("draft angle must be between −90° and 90°, and not 0°"). scx (PF5888, `70fdf1a9e6`) reads 0 as a target angle: each picked planar face is set parallel to the pull about its trace on the neutral plane. A face already upright is left as it is and nothing is said; a face that was tilted is straightened, and scx names it with its draft before (`WarningKind::DraftStraightened { tilt }`). The port passes 0 to scx. Angles from a right angle less 0.001 rad (about 89.9427°) on are refused, naming that bound (the bound itself is tracked separately). The parting draft is separate and unchanged.
  - **The notice is data:** each straightened face is a typed `kernel::FeatureNote::DraftStraightened` (the input face, the signed tilt, whether several faces were picked), queued only after the drafted body is made, carried on the feature's result (`FeatureResult::typed_notes`) to the display, which says one localised message per note from its key and arguments (`diagnostic.draft_straightened`, `diagnostic.draft_straightened_face` in `assets/locales/pending/draft-straightened.json`). `FeatureNote` is the general mechanism for typed feature notes (the shell notices of pf6010 are to move onto it). The kernel stays locale-free; the feature's `warning`, which commands and the CLI give, keeps the plain English (`FeatureNote::words`). The face is named where several were picked; the tilt keeps its sign and four significant digits when small (0.0001° prints as 0.0001000, not 0.000).
- **Why:** a zero draft is the natural way to undo a draft; refusing it leaves no way back but deleting the feature. Best for users over the pin; scx's ruling (PF5888) is that zero means upright, beyond the pin.
- **Decided:** the c19 catch-up, on the scx coordinator's instruction of 2026-12-20. Reviewed by t2 (2026-12-20): the decision and the test change OK; the notice on hold until it is carried as data and localised (done here).
- **Tests:** engine `cmd::features_more_tests::a_tilted_wall_drafted_to_zero_stands_upright_and_says_so_once` (one body: 5°, then 0: 8000 mm³ back and one notice saying exactly 5.000, then 0 again: unchanged and silent); `a_tiny_signed_draft_reset_to_zero_says_its_sign_and_value` (+0.0001° says exactly 0.0001000, −0.0001° exactly −0.0001000); ui-egui `timeline` and `timeline_2d::canvas` tooltip tests with a translation that reorders the arguments; `several_walls_drafted_to_zero_each_name_their_face`; `a_draft_angle_of_zero_sets_an_upright_wall_upright_and_a_right_angle_is_refused` (Test change: 0 on an upright wall builds unchanged, no warning; 90° refused with the bound; small drafts by 20³·tan|θ|/2).
- **Not kept:** a result read back from a saved model cache has no data for the notice; its warning shows the plain English until the feature is evaluated again.
- **Status:** branch `catchup-64e7045992`.

### 96. A STEP export writes no part number or revision yet; the import reads them as main does (main #30509, c20)
- **Now:** main's export writes a part's part number as `PRODUCT.id` and its revision as `PRODUCT_DEFINITION_FORMATION.id` (empty when it has none, never the file's or the body's generated name), and its import takes the part number from `PRODUCT.id` only (not the product definition's id, which names a view such as `design`), refuses placeholders (`NONE`, `UNKNOWN`, `ANY`) and keeps a revision equal to the part number. scx-step's writer has no fields for either: it writes the product's name as `PRODUCT.id` and an empty formation id. The port takes main's `part_number` and `revision` on `ExportProduct` and `StepHeader`, and writes the file without them, as every export did before #30509; nothing is refused. The import side is ported whole (`step_in/metadata.rs`).
- **Why:** a part number is metadata: refusing the export over it would stop users exporting at all, and writing it any other way (in the name, in a property) would be a file main's reader does not read back the same. The file is what the port wrote before #30509.
- **Next:** scx PF6089: `scx_step::write::Part` with a part number (`PRODUCT.id`, empty for none) and a revision (`PRODUCT_DEFINITION_FORMATION.id`). Then the port passes them through and main's three tests in `step_out.rs` (`part_number_tests`) pass; they are red until then.
- **Decided:** the c20 catch-up merge (da0f968e06); confirmed by the coordinator, 2026-12-20, the writer side under scx PF6089.
- **Tests:** kernel `step_in::tests::step_import_product_identifiers_ignore_view_ids_and_placeholders`, `step_import_keeps_numeric_part_numbers_and_revisions_and_skips_an_oversized_one` (green: the reader); `step_out::part_number_tests::*` (red until PF6089).
- **Status:** branch `catchup-da0f968e06`.

### 97. Opening a saved design: a rebuild is "the same" only when it is proved the same solid (main #34113, PF6091)
- **Before:** an open of a design another build saved compares each rebuilt body with the saved one by topology counts first (after discounting vertices that only split a curve), then vertex by vertex, then edges and faces matched one to one, with a closest-point solve that took an unanswered solve as a hit. A body whose rebuild partitions a smooth wall differently was reported as having "come out differently" and kept as saved: the 0.60.2 `slot-tangent-to-bore-0.60.2.sc` block (22 faces, 56 edges, 36 vertices; each bore wall split in two) against scx's true solid (20, 56, 38; 1499.382327 mm³).
- **Now:** one geometric criterion (`solidcraft_kernel::same_solid`, on scx queries). The saved body and its rebuild are the same when they occupy the same region in the same model frame within the bodies' local tolerances, and the comparison says so only with a proof; a measured difference says the body came out differently; anything else is undecided.
  - **Differences are measured:** every face of each body is probed along scx's iso lines cut to its trims (`TrimmedFace::v_spans`, `iso_pieces`; the lines' ends on its boundary included, and on a NURBS face a line through and a probe at the middle of every knot span, at most 64 each way), and each probe must lie on the other body's faces as trimmed (`scx_bodyq::pick_at` through its box tree) within its local tolerance; where the face holding a probe changes along a line the stretch is halved until a probe is held by faces of both sides (at most 60 halvings). Every physical edge (scx proves its faces turn across it, `tangent_all_along` past `scx_surface::CREASE`, or it has other than two faces) is probed the same way against the other body's proved creases; where none is within reach, the probe must be within its own recorded tolerance of an end of one of this edge's counterparts (the other body's edges holding its other probes: 0.60.2 records 1.2e-4 mm at the corner it cut 0.06 µm short, twice that), or the other body's faces must turn there as the edge's faces do (`tangent_between`). A probe off the other body, or a crease the other body turns otherwise, is a difference.
  - **Same is proved, face by face, both ways:** a face is covered by the other body's faces on its own surface (scx `same_surface` over the two faces' boxes): its rim lies on them, the rim of their union does not pass through its inside, and a point inside it lies on one of them with the material on the same side (equal records, or `tangent_between` along an iso line of the face). Its inside is connected and does not meet the union's rim, so it is all covered or none. This settles a partition of a smooth wall, an extra seam or a vertex that only splits a curve. The rims are read along the edges (scx's edge samples, changes of holder halved).
  - **Different supports are not yet proved:** where one body covers a face with a face on another surface (the slot's side plane over the bore's 0.00013 mm strip, a NURBS net against another), scx gives no certified bound on the gap between two surfaces over a cell yet (row requested); such a face is not proved covered and the comparison is undecided. Counts are a diagnostic beside a difference, volume and area only a consistency check of a proved match, never a way to one: a through-hole moved sideways keeps every count, the volume and the area, and two bumps on one bicubic net keep them too (t2's batch zzOL).
  - **Components and cavities:** the shells holding each body's probes (those of the halvings too) pair off one to one, and their regions with them.
  - **Local tolerances:** a probe's reach is `scx_num::units::coincident` of its body's resolution and its own entity's recorded accuracy (the face's, its rim's at its boundary, an edge's), never under the app's floor (1e-6 mm); `pick_at` adds the other entity's own record.
  - **Undecided keeps the saved body:** a question scx cannot answer (refused, out of work, cancelled), an edge kind scx leaves undecided where it matters, a change of face not followed within the halvings, or a face not proved covered keeps the body as saved, as a difference does, and the open says "… was rebuilt by this version of SolidCraft, but the rebuild could not be verified to match the body as saved (…). The body as it was saved is kept, as the base feature …; Undo shows the rebuilt one instead". A tangency query that runs out of work stops the comparison; only proved creases hold an edge's probes.
  - **Saved picks and attachments are a separate check:** an equivalent solid does not make a saved face id safe to reuse. A body proved the same is shown as rebuilt, and the design's picks and attachments resolve on the rebuild as any evaluation resolves them.
  - The messages stay in the engine's plain English beside the other open warnings (the engine has no message catalog).
- **Why:** the saved file and this build describe one solid; a partition of a smooth wall is how a kernel happened to cut it, not its shape. Keeping such a body froze a correct rebuild behind a base feature. Counts and mass properties cannot tell a moved hole or a moved bump from the same one, and sampled agreement is no proof: the rebuild replaces the saved body only when proved.
- **Decided:** by the coordinator (t1) after review zzLB §4, 2026-12-20, PF6091 (`plans/scx-port/pf6091/rule.md`); held by t2 (batch zzOL, 2026-12-21) until Same is proved, the corner exception tied to the edge's counterparts and the tests strengthened (this entry).
- **Next:** an scx row for a certified one-sided gap bound between a face's cell and another surface (with the trim events of the faces over it); with it a face covered across different supports is proved, and the 0.60.2 block opens as rebuilt.
- **Tests:** kernel `same_solid::tests::a_bump_moved_on_a_bicubic_top_is_not_the_same_solid` (t2's reproducer: equal counts, volume 10240.225 and area; differs; each block the same as itself); engine `cmd::open_saved_model::tests::a_slot_tangent_to_a_bore_saved_by_0_60_2_is_not_proved_the_same_across_its_narrow_strip` (every probe within the strip's 4 − √(4² − 0.00013²) ≈ 2.1e-9 mm, the change of face followed, undecided on the slot's side), `the_bores_alone_are_not_the_slotted_block`, `a_bore_moved_sideways_comes_out_differently` (equal counts, volume and area), `a_rebuild_that_cannot_be_verified_keeps_the_saved_body_and_says_so`, `reordered_faces_compare_equal` (Test change: the old solve count is gone). Test changes, the same solid and opened as rebuilt where they said the body came out differently: integration `unit::delete_face_tests::a_split_piece_deleted_by_0_64_0_opens_as_rebuilt` (renamed; split line elsewhere on a flat side), `unit::split_face_tests::a_split_face_on_a_moved_part_saved_by_0_62_0_opens_as_rebuilt` (renamed; split line elsewhere on a flat top, both pieces checked where shown), engine `cmd::surface::tests::a_large_patch_saved_by_0_64_0_is_made_again_and_thickens` (a vertex splitting a trimmed edge; the saved nine-edge sheet and the rebuilt one each thickened, their four flats checked). Unchanged and red until the row above, the bodies kept as saved, undecided: main's `cmd::file::tests::a_slot_tangent_to_a_bore_saved_by_0_60_2_opens_as_rebuilt` (the strip: plane against cylinder) and `cmd::drawing_view::tests::a_mirrored_bend_saved_by_0_64_0_is_drawn_exact_once_opened` (0.64.0's surface of revolution against scx's torus: one point set, two records `same_surface` and `same_revolution` do not pair).
- **Status:** branch `pf6091-saved-equivalence` (on `catchup-da0f968e06` dd6f7e9145, scx a0965d3f20).
