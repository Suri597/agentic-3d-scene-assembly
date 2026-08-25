"""
Path rules -- checks on MOVING objects over time, using playtrace
data from track_play.py. Separate from rules.py (which is about
static structure/grouping) because these need time-series data and
answer a different question: not "is the scene graph correct," but
"did the moving object's actual journey go wrong."

Reuses load_latest_playtrace / detect_movers_from_trace / the AABB-gap
math from rules.py rather than duplicating them.

*** REMINDER FOR THE PRESENTATION ***
Centerline/path MISALIGNMENT detection (is the mover drifting off the
belt's centerline, e.g. cutting the corner on a curve) is NOT built
here yet. The plan is to detect that via anomaly detection over the
path shape, not a hardcoded rule -- explicitly deferred. Bring this up
in the presentation as a known next step, not a finished check.

*** ADDITIONAL REMINDER ***
The current scene has no curved segment in place, so the stuck /
motion-mode-shift checks above ran clean on a scene that can't
actually exercise the alignment failure mode -- re-test moving-part
alignment (and re-check stuck/rotation behavior) once a curved
segment is back in the scene.

What IS built right now:
  - stuck_check: displacement between consecutive samples drops near
    zero (the mover stopped moving).
  - motion_mode_shift_check: displacement drops while rotation stays
    high -- i.e. the object stopped translating but is still
    rotating/tipping in place, a different failure signature than
    just "stuck." This is exactly the pattern StartBox's real
    playtrace data already showed (position plateaus, rotation keeps
    swinging) -- this check would have caught that automatically.
  - collision_check_between_movers: for scenes with more than one
    moving object, flags any pair whose reconstructed boxes come
    within `tolerance` of each other at any sampled moment.
"""

import math

from rules import load_latest_playtrace, detect_movers_from_trace, _gap_from_center_size, contacts_over_time

# The intended, DECLARED order of the chain -- this is the one
# legitimately hardcoded piece here, because it represents the
# designer's own stated intent (which segment should connect to
# which), not something inferred from geometry. Update this if the
# chain changes.
DECLARED_CHAIN_PAIRS = [("conv_1", "conv_2"), ("conv_2", "conv_3")]


def _euler_delta(rot_a, rot_b):
    """Angular change between two euler-angle samples, per axis, with
    wraparound handled (e.g. 359 -> 1 is a 2-degree change, not 358)."""
    total = 0.0
    for k in ("x", "y", "z"):
        raw = abs(rot_a[k] - rot_b[k]) % 360
        delta = min(raw, 360 - raw)
        total += delta
    return total


def _position_delta(pos_a, pos_b):
    return math.sqrt((pos_a["x"] - pos_b["x"]) ** 2 +
                      (pos_a["y"] - pos_b["y"]) ** 2 +
                      (pos_a["z"] - pos_b["z"]) ** 2)


def displacement_per_step(playtrace, mover_instance_id):
    """Returns [(t, displacement_since_previous_sample), ...] for one
    mover. First sample has no previous step, so it's skipped."""
    key = str(mover_instance_id)
    samples = playtrace["samples"]
    steps = []
    for i in range(1, len(samples)):
        prev_pos = samples[i - 1]["positions"].get(key)
        curr_pos = samples[i]["positions"].get(key)
        if prev_pos is None or curr_pos is None:
            continue
        d = _position_delta(prev_pos, curr_pos)
        steps.append((samples[i]["t"], d))
    return steps


def rotation_per_step(playtrace, mover_instance_id):
    """Returns [(t, angular_change_since_previous_sample), ...]."""
    key = str(mover_instance_id)
    samples = playtrace["samples"]
    steps = []
    for i in range(1, len(samples)):
        prev_rot = samples[i - 1]["rotations"].get(key)
        curr_rot = samples[i]["rotations"].get(key)
        if prev_rot is None or curr_rot is None:
            continue
        d = _euler_delta(prev_rot, curr_rot)
        steps.append((samples[i]["t"], d))
    return steps


def stuck_check(playtrace, mover_instance_id, displacement_epsilon=0.02):
    """
    Flags every step where the mover's position barely changed --
    it effectively stopped moving. Returns a list of (t, displacement)
    for the flagged steps -- empty list means it never got stuck.
    """
    steps = displacement_per_step(playtrace, mover_instance_id)
    return [(t, d) for t, d in steps if d < displacement_epsilon]


def motion_mode_shift_check(playtrace, mover_instance_id,
                             displacement_epsilon=0.02, rotation_epsilon=5.0):
    """
    Flags steps where displacement is low (not really moving forward)
    BUT rotation is still high (still actively rotating/tipping) --
    a distinct failure signature from plain "stuck": the object isn't
    frozen, its motion mode has shifted from translating along the
    path to rotating in place. Returns [(t, displacement, rotation), ...].
    """
    disp_steps = dict(displacement_per_step(playtrace, mover_instance_id))
    rot_steps = dict(rotation_per_step(playtrace, mover_instance_id))

    flagged = []
    for t in disp_steps:
        d = disp_steps[t]
        r = rot_steps.get(t)
        if r is None:
            continue
        if d < displacement_epsilon and r > rotation_epsilon:
            flagged.append((t, d, r))
    return flagged


def collision_check_between_movers(playtrace, movers, tolerance=0.02):
    """
    For every PAIR of moving objects, checks every sample for whether
    their reconstructed boxes (sampled position + static bounds_size)
    come within `tolerance` of each other -- a moving-object-to-
    moving-object collision, distinct from mover-to-static contact
    (which contacts_over_time in rules.py already covers).
    Returns [(name_a, name_b, t, gap), ...] for every flagged moment.
    """
    flagged = []
    for i in range(len(movers)):
        for j in range(i + 1, len(movers)):
            mover_a, mover_b = movers[i], movers[j]
            if mover_a["bounds_size"] is None or mover_b["bounds_size"] is None:
                continue
            key_a, key_b = str(mover_a["instanceID"]), str(mover_b["instanceID"])

            for sample in playtrace["samples"]:
                pos_a = sample["positions"].get(key_a)
                pos_b = sample["positions"].get(key_b)
                if pos_a is None or pos_b is None:
                    continue
                gap = _gap_from_center_size(pos_a, mover_a["bounds_size"],
                                             pos_b, mover_b["bounds_size"])
                if gap <= tolerance:
                    flagged.append((mover_a["name"], mover_b["name"], sample["t"], gap))
    return flagged


def build_expected_chain(declared_pairs):
    """
    Turns a list of declared adjacent pairs into one ordered sequence
    -- assumes a simple linear chain (no branches), which matches the
    current 3-segment design. Starts from whichever segment only
    appears once (an endpoint of the chain) so the resulting order
    goes start-to-end, not just an arbitrary walk.
    """
    graph = {}
    for a, b in declared_pairs:
        graph.setdefault(a, set()).add(b)
        graph.setdefault(b, set()).add(a)

    endpoints = [name for name, neighbors in graph.items() if len(neighbors) == 1]
    start = endpoints[0] if endpoints else next(iter(graph))

    order = [start]
    visited = {start}
    current = start
    while True:
        next_candidates = [n for n in graph[current] if n not in visited]
        if not next_candidates:
            break
        nxt = next_candidates[0]
        order.append(nxt)
        visited.add(nxt)
        current = nxt
    return order


def expected_vs_actual_flow_check(playtrace, mover_instance_id, declared_pairs):
    """
    Compares the mover's ACTUAL observed contact sequence (from real
    playtrace data) against the EXPECTED sequence (derived from
    declared connections) -- confirms the mover genuinely passed
    through every segment on its intended route, in the right order,
    not just that it eventually touched all of them in any order.

    Returns a dict:
      expected_order: the intended sequence, e.g. [conv_1, conv_2, conv_3]
      actual_order: the order segments were FIRST touched, filtered to
                    only the segments that are part of the expected chain
      missing: expected segments the mover never touched at all
      order_correct: True if the segments it did touch were touched in
                     the same relative order as expected (skips allowed,
                     but no going backward/out of sequence)
      passed: True only if nothing is missing AND the order is correct
    """
    expected_order = build_expected_chain(declared_pairs)
    contacts_per_sample, _ = contacts_over_time(playtrace, mover_instance_id)

    actual_order = []
    for t, names in contacts_per_sample:
        for name in names:
            if name in expected_order and name not in actual_order:
                actual_order.append(name)

    missing = [name for name in expected_order if name not in actual_order]
    order_correct = actual_order == [name for name in expected_order if name in actual_order]
    passed = not missing and order_correct

    return {
        "expected_order": expected_order,
        "actual_order": actual_order,
        "missing": missing,
        "order_correct": order_correct,
        "passed": passed,
    }


if __name__ == "__main__":
    playtrace, path = load_latest_playtrace()
    print(f"Loaded {path.name}\n")

    movers = detect_movers_from_trace(playtrace)
    real_movers = [m for m in movers if m["bounds_size"] is not None]
    print(f"Movers with usable geometry: {[m['name'] for m in real_movers]}\n")

    for mover in real_movers:
        print(f"--- '{mover['name']}' ---")

        stuck = stuck_check(playtrace, mover["instanceID"])
        if stuck:
            print(f"  STUCK at: {[f't={t:.2f}s (moved {d:.4f})' for t, d in stuck]}")
        else:
            print("  never stuck")

        shifts = motion_mode_shift_check(playtrace, mover["instanceID"])
        if shifts:
            for t, d, r in shifts:
                print(f"  MOTION MODE SHIFT at t={t:.2f}s: displacement={d:.4f} (low), "
                      f"rotation={r:.1f} deg (high) -- rotating in place, not translating")
        else:
            print("  no translate-to-rotate mode shift detected")

        flow = expected_vs_actual_flow_check(playtrace, mover["instanceID"], DECLARED_CHAIN_PAIRS)
        status = "PASSED" if flow["passed"] else "FAILED"
        print(f"  EXPECTED VS ACTUAL FLOW: {status}")
        print(f"    expected order: {flow['expected_order']}")
        print(f"    actual order:   {flow['actual_order']}")
        if flow["missing"]:
            print(f"    MISSING (never touched): {flow['missing']}")
        if not flow["order_correct"]:
            print(f"    OUT OF ORDER")

    print("\n--- Collision between moving objects ---")
    collisions = collision_check_between_movers(playtrace, real_movers)
    if collisions:
        for name_a, name_b, t, gap in collisions:
            print(f"  COLLISION: {name_a} <-> {name_b} at t={t:.2f}s, gap={gap:.4f}")
    else:
        print("  none (only relevant with 2+ moving objects)")

