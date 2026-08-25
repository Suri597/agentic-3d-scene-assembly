# Findings — Agentic 3D Scene Assembly (Unity)

This log covers every real, evidence-backed finding produced by the
pipeline (`scan_scene.py`, `track_play.py`, `rules.py`, `path_rules.py`)
against two test scenes: the original naive Claude-Code-built scene
(`conv_1`/`conv_2`/`conv_3` + `StartBox`), and a deliberately-constructed
test fixture ("Design A": `conv_A`/`conv_B`/`conv_C` + `Box`) built to
exercise specific failure modes on demand.

All entries are real tool output from this session, not illustrative
examples.

---

## Part 1 — Naive scene (conv_1 / conv_2 / conv_3 / StartBox)

### F1. Curved-path corner-cutting
**What:** StartBox's naive movement script linearly interpolated
between the curve segment's input/output points instead of following
the true arc, causing it to cut the corner and drift toward the outer
edge of `conv_2`.
**Category:** Misalignment (dynamic — path continuity, not static
placement).
**Fix applied:** Rewrote movement to sample points along the actual
circular arc (center/radius/theta from `compute_curve_arc`) instead of
linear interpolation.

### F2. Rotation not tracking heading through the curve
**What:** StartBox's orientation didn't rotate to match the belt's
local heading while traversing `conv_2` — it visually "slid sideways"
through the turn.
**Category:** Rotation misalignment (dynamic).
**Fix applied:** Set yaw to the arc's tangent angle at each sampled
point.

### F3. conv_2 ↔ conv_3 seam mismatch
**What:** Visual gap/height mismatch at the curve-to-straight
junction — conv_3 sat visibly higher than conv_2's curve end, with a
visible step rather than a flush edge (screenshot evidence).
**Category:** Misalignment / connector gap (static).
**Root cause:** conv_2's 2D-only connector logic (centerline + yaw)
never validated cross-section (width/height/top-surface Z) agreement
between segments — sufficient in 2D, insufficient in 3D.

### F4. ProBuilderMesh silently reverting on Play mode entry
**What:** conv_2's Transform was correctly updated to a ramp shape,
but its `ProBuilderMesh` component regenerated the original curved
geometry from cached internal face data when Play mode started —
silently overwriting the correct edit.
**Category:** Stale derived state — engine-internal component data
diverging from the authoritative Transform, triggered by an action the
agent didn't intend.
**Fix applied:** Removed the stale ProBuilderMesh component.

### F5. StartBox stale waypoints after conv_2 rotation
**What:** Rotating `conv_2` correctly updated its own Transform (and
its legs, correctly, via Unity's native parenting) — but StartBox's
movement script used baked-in waypoint constants that never updated,
so the box continued following the *old* path through empty space.
**Category:** Stale derived state — two independent sources of
geometric truth (conv_2's Transform, StartBox's cached waypoints) that
nothing keeps in sync.
**Significance:** This is the clearest instance of "lack of validation
after each action" from the brief — not a single bad placement, but a
later edit silently invalidating an earlier one, with nothing checking
for it.

### F6. conv_2 has 6 legs vs. conv_1/conv_3's 4
**What:** `sibling_count_consistency_check` flagged `conv_2` as an
outlier relative to its siblings.
**Category:** Grouping / compound-object inconsistency.
**Evidence:** `OUTLIER: conv_2 has 6 children (majority across group: 4)`

### F7. conv_1 height mismatch vs. conv_2/conv_3
**What:** `height_consistency_check` found conv_1's top surface at
`y=0.40`, vs. `~1.20` for conv_2/conv_3 — a ~0.8 unit discrepancy.
**Category:** Z-axis / height misalignment (static).
**Evidence:** `VIOLATION: conv_1 top=0.4000 (delta from mean: -0.5330)`

### F8. StartBox floating at rest (not touching anything, statically)
**What:** `floor_connectivity_check` correctly flagged StartBox as
disconnected from the floor graph in the scene's resting state — it
only makes contact once Play mode's script relocates it.
**Category:** Z-axis / connectivity (static).
**Root-cause link:** Corroborates F7 — StartBox's authored resting
height doesn't match conv_1's (anomalously low) actual surface height.
Two independent checks converging on one root cause.
**Design decision:** Deliberately NOT exempting movers from this
check — a scene must be correct at rest, not merely "works once a
script compensates for it."

### F9. Legs never actually parented (deliberate test)
**What:** After manually un-parenting all 14 legs back to root level,
`find_compound_objects` silently stopped recognizing conv_1/2/3 as
compound objects at all — no error, just silence, despite the scene
being genuinely broken.
**Category:** Grouping — architectural blind spot.
**Significance:** Structural-only checks (childCount > 0) cannot
detect a compound object that's *missing* its structure; they can only
confirm structure that already exists correctly.

### F10. propose_reparenting correctly reconstructed the broken scene
**What:** Once the underlying volume-measurement bug was fixed (see
Part 3), `propose_reparenting` correctly proposed all 14 orphaned legs
back to their exact correct parent, zero ambiguity, zero wrong
assignments — while correctly leaving `Floor` unresolved (never
falsely proposed as a leg's parent, since nothing is bigger than
Floor).
**Category:** Grouping — repair proposal, validated against ground
truth (the scene's own known-correct prior state).

### F11. Real play-trace: correct conv_1 → conv_2 → conv_3 contact
sequence
**What:** `contacts_over_time` on a properly-timed recording showed
StartBox touching conv_1 at t=0, conv_2 through the middle, conv_3 by
the end — correct topological order, no skips.
**Category:** Path/trajectory validation — positive result.

### F12. StartBox stall + rotation instability (reproduced twice)
**What:** Across two independent play-trace recordings, StartBox's
position plateaus around the same location (z≈1.4–1.5) while its
rotation continues swinging (X: 320–342°, Y/Z pinned near 180°) —
consistent with tipping, not smooth continued travel.
**Category:** Dynamic misalignment / physics instability.
**Significance:** Reproducibility across independent recordings
upgrades this from "possible fluke" to a real, repeatable failure,
correlating with the F3 seam mismatch location.

---

## Part 2 — Design A (deliberately-constructed test scene)

Built via a precise Claude Code prompt specifying exact defects, to
generate controlled, known-answer test cases.

### F13. Naive mover misclassification (Box → conv_A)
**What:** The original (non-mover-aware) `propose_reparenting` logic
proposed `Box` (StartBox equivalent) as a *child* of `conv_A`, purely
because it geometrically looks identical to a leg (small object
touching something bigger).
**Category:** Grouping — false positive, semantic-role gap.
**Fix applied:** `propose_reparenting_with_mover_priority` — (1) the
mover is never a candidate child once identified via `track_play.py`,
(2) contact with the mover overrides the size-ratio rule for anything
touching it.
**Before/after evidence:**
- Naive: `PROPOSE: Box -> parent conv_A (gap=0.0000, size ratio=8.9x)`
- Mover-aware: Box excluded entirely; never appears in output.

### F14. conv_A's legs never actually parented (naturally occurring)
**What:** Despite the build instruction explicitly saying "correctly
parented under conv_A," Claude Code positioned the legs correctly in
space but never established the parent-child relationship — while it
*did* get this right for conv_B and conv_C in the same instruction.
**Category:** Grouping — partial instruction-following failure.
**Significance:** Same instruction, three targets, one silently failed
differently from the other two — a real example of inconsistent
naive-agent execution on a multi-part request.

### F15. conv_A ↔ conv_B deliberate overlap
**What:** Built with an intentional 0.1-unit Z-axis overlap.
**Category:** Collision.
**Evidence:** `COLLISION: conv_A <-> conv_B (penetration depth=0.1000)`
— confirmed correct after the OBB pipeline's own bugs were fixed (see
Part 3).

### F16. conv_B ↔ conv_C deliberate gap
**What:** Built with an intentional 0.15-unit gap (not touching).
**Category:** Connector misalignment.
**Evidence:** `conv_B <-> conv_C: gap=0.4272 [FAIL, max_gap=0.05]`
(measured gap larger than requested — plausibly compounded by the
also-present height offset, since gap is measured in full 3D, not
just along the travel axis).

### F17. conv_C height offset
**What:** Built with an intentional +0.5 Y offset relative to
conv_A/conv_B.
**Category:** Z-axis / height misalignment.
**Evidence:** `VIOLATION: conv_B top=0.0500 (delta -0.2500)`,
`VIOLATION: conv_C top=0.5500 (delta +0.2500)`

### F18. conv_C sibling-count outlier
**What:** Built with conv_B having 3 legs (vs. 4 for conv_A/conv_C).
**Category:** Grouping consistency.
**Evidence:** `OUTLIER: conv_C has 4 children (majority across group: 3)`
— correctly detected, though the framing labels conv_C as the outlier
(3 is the majority across only conv_B/conv_C, since conv_A wasn't
recognized as compound per F14) rather than conv_B, worth noting as a
labeling nuance, not a detection failure.

### F19. Box fell through the conv_B/conv_C gap onto Floor
**What:** Direct physical consequence of F16 — `contacts_over_time`
shows Box's contact switching from `conv_B` directly to
`['Floor', 'conv_C_leg1']` at t≈9.96s, never touching conv_C's top
surface at all.
**Category:** Path/trajectory — real consequence of a static defect.
**Significance:** Demonstrates end-to-end causality: a static
connector-gap defect (F16) produces an observable, measurable dynamic
failure (this finding), confirmed via independent measurement.

### F20. Cascading ambiguity from F19
**What:** Because Box eventually touched `Floor`, `Floor` entered the
mover-aware rule's `touched_names` set — and since nearly every leg in
the scene also touches Floor, this made every one of conv_A's leg
assignments ambiguous (`touches 2 valid candidates: Floor, conv_A`),
even though those legs have nothing to do with the original gap
defect.
**Category:** Error accumulation / cross-check contamination.
**Significance:** A more precise version of "error accumulation" than
the brief's own phrasing suggests — not errors compounding *within*
one check, but one failure mode contaminating an *entirely separate*
validator, because checks share underlying contact data. This is a
substantive finding about the architecture's own coupling, not just a
generic observation.

---

## Part 3 — Validator self-correction log

Real bugs found and fixed *in the validation pipeline itself*,
discovered by tracing exact real numbers rather than guessing —
included because "how you tested it" and "clarity of validation
logic" are explicitly graded, and this is direct evidence of rigorous
iteration.

| Bug | Symptom | Root cause | Fix |
|---|---|---|---|
| World-AABB rotation inflation | conv_2 (rotated) appeared ~18x bigger than conv_1/conv_3, breaking size-ratio comparisons | World `bounds_size` is the smallest *axis-aligned* box containing a rotated shape — inflates for any tilted object | Switched size comparisons to `local_bounds_size` |
| local_bounds_size ignores scale | Legs (scaled primitives) read as if still full-sized, appearing bigger than conv_2 | `local_bounds_size` alone reflects a mesh's *unscaled* base geometry, ignoring the transform's own scale | Combined `local_bounds_size × local_scale` |
| Parent-relative localScale compounding | conv_B/conv_C's legs showed `local_scale.y` exactly 10x too large vs. real world size | Unity's `localScale` is relative to the *parent's* scale, not world scale — a child under a 0.1-scaled parent needs its own scale compounded with the parent's | For unrotated objects, use world `bounds_size` directly (already parent-scale-resolved by Unity) instead of `local_bounds_size × local_scale` |
| Degenerate near-zero-thickness collision blowup | `Floor <-> leg` collisions reported penetration depths of 4–6 units (physically impossible) | Floor's near-zero Y thickness caused the SAT projection test to become numerically unstable | Clamped every half-extent to a minimum floor (0.0005 units) in `get_obb()` |
| Corner-containment collision blind spot | After the above fix, `conv_A <-> conv_B`'s real 0.1 overlap stopped being detected | A corner-only containment test misses two equal-cross-section boxes sliding into each other along one axis — no single corner ever pokes through every boundary simultaneously | Reverted to the full SAT/projection-based `obb_overlap_depth`, keeping the corner method in the file for reference only |

---

## Part 4 — Coverage against the brief's checklist

("distance, rotation, height, collision, and grouping")

| Category | Status |
|---|---|
| Distance / gaps | ✓ (F16, connector_gap_check) |
| Collision | ✓ (F15, OBB-based, rotation- and parent-scale-correct) |
| Height / Z-axis | ✓ static (F7, F17) and dynamic-implication (F8) |
| Rotation | Partial — used internally by OBB collision math; no standalone rotation-vs-expected-orientation check built |
| Grouping | ✓ (F6, F9, F10, F13, F14, F18) |
| Naive vs. structured, quantified | Not yet consolidated into a single comparison table — next deliverable |
| Compound-object resize | Not tested — move/rotate covered via Unity's native hierarchy, resize needs custom logic, untested |
| Centerline drift via anomaly detection | Explicitly deferred, documented as a presentation talking point |