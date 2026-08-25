"""
Structured validation report (Layer 3).

Runs every check in rules.py and collects the results into ONE
uniform list of issues -- instead of each check printing its own
scattered output independently. Each issue carries:

  type          -- what kind of problem (collision, connector_gap,
                   height, sibling_count, reparenting)
  severity      -- rough priority tier (see PRIORITY_ORDER below)
  objects       -- which object(s) are involved
  detail        -- human-readable specifics
  repair_status -- one of:
                     "auto_repairable"  -- rules.py already computed
                                           the one correct fix
                                           (reparenting proposals)
                     "escalate"         -- genuinely ambiguous, needs
                                           an LLM decision with a
                                           bounded choice (unresolved
                                           reparenting)
                     "detected_only"    -- a real finding, but no
                                           repair ACTION exists yet
                                           for this category (collision,
                                           gap, height, sibling-count --
                                           these need a "move/resize by
                                           how much" solve that isn't
                                           built)

PRIORITY_ORDER matters because issues aren't independent -- a
connector gap can cause a moving object to fall through onto the
floor, which then creates a spurious grouping ambiguity for unrelated
objects (confirmed in this session: the conv_B/conv_C gap caused
conv_A's legs to become "ambiguous" once the mover reached Floor
through that gap). Geometric/positional issues are listed before
grouping issues so a human or future automated repair step fixes root
causes first, rather than chasing a downstream symptom that may
resolve on its own once the real cause is fixed.
"""

import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from rules import (
    load_latest_snapshot,
    load_latest_playtrace,
    detect_movers_from_trace,
    contacts_over_time,
    find_compound_objects,
    detect_floor,
    find,
    _vec,
    collision_check,
    connector_gap_check,
    height_consistency_check,
    sibling_count_consistency_check,
    propose_reparenting,
    propose_reparenting_with_mover_priority,
)

# Lower number = higher priority = fix first. Geometric/positional
# issues come before grouping, per the reasoning above.
PRIORITY_ORDER = {
    "collision": 1,
    "connector_gap": 1,
    "height": 2,
    "sibling_count": 3,
    "reparenting": 4,
}

DECLARED_CONNECTOR_PAIRS = [("conv_A", "conv_B"), ("conv_B", "conv_C")]

# How close to zero a lateral (off-length-axis) gap component must be
# to count as "purely a length gap" rather than needing a real move.
LATERAL_TOLERANCE = 0.02


def _length_axis_index(obj):
    """Which world axis (0=x, 1=y, 2=z) an object's own length runs
    along, found from its forward vector -- whichever axis forward
    points most strongly along."""
    fx, fy, fz = _vec(obj["forward"])
    comps = [abs(fx), abs(fy), abs(fz)]
    return comps.index(max(comps))


def _axis_gaps(obj_a, obj_b):
    """Per-axis (x, y, z) gap components between two objects' world
    AABBs -- the same math as aabb_gap(), but returning the three
    components separately instead of combining them into one distance,
    so a purely-along-length gap can be told apart from one with a
    real lateral/off-axis component."""
    ac, asz = _vec(obj_a["bounds_center"]), _vec(obj_a["bounds_size"])
    bc, bsz = _vec(obj_b["bounds_center"]), _vec(obj_b["bounds_size"])
    gaps = []
    for i in range(3):
        a_min, a_max = ac[i] - asz[i] / 2, ac[i] + asz[i] / 2
        b_min, b_max = bc[i] - bsz[i] / 2, bc[i] + bsz[i] / 2
        gaps.append(max(0.0, max(a_min, b_min) - min(a_max, b_max)))
    return gaps


def classify_connector_gap(snapshot, name_a, name_b):
    """
    Decides whether a connector gap can be closed by a simple resize
    (auto-repairable) or genuinely needs an object moved (needs a
    human choice of which one).

    Returns a dict with repair_status + the data the repair step needs:
      - "auto_repairable_resize": gap is purely along the segment's
        own length axis -> closing it is just "make one segment
        longer," no ambiguity about direction, safe to automate.
        Includes: length_axis (x/y/z), gap_amount, target (randomly
        chosen between name_a/name_b -- either one closing the gap is
        equally valid).
      - "query_user_move": gap has a real lateral/off-axis component
        -> resizing alone can't fix it, something must MOVE, and
        which of the two objects should move is a real design choice,
        not something geometry alone can decide.
    """
    obj_a, obj_b = find(snapshot, name_a), find(snapshot, name_b)
    if obj_a is None or obj_b is None or obj_a.get("forward") is None:
        return None

    axis_gaps = _axis_gaps(obj_a, obj_b)
    length_idx = _length_axis_index(obj_a)
    length_gap = axis_gaps[length_idx]
    lateral_gap = max(g for i, g in enumerate(axis_gaps) if i != length_idx)

    axis_names = ["x", "y", "z"]

    if lateral_gap <= LATERAL_TOLERANCE:
        target = random.choice([name_a, name_b])
        return {
            "repair_status": "auto_repairable_resize",
            "length_axis": axis_names[length_idx],
            "gap_amount": length_gap,
            "target": target,
        }
    else:
        return {
            "repair_status": "query_user",
            "issue_kind": "connector_gap",
            "candidates": [name_a, name_b],
            "length_axis": axis_names[length_idx],
            "length_gap": length_gap,
            "lateral_gap": lateral_gap,
        }


def _axis_overlaps(obj_a, obj_b):
    """Per-axis (x, y, z) overlap components between two objects'
    world AABBs -- positive means genuine overlap on that axis, <=0
    means separated or exactly touching on that axis. Same idea as
    _axis_gaps() but for penetration instead of separation."""
    ac, asz = _vec(obj_a["bounds_center"]), _vec(obj_a["bounds_size"])
    bc, bsz = _vec(obj_b["bounds_center"]), _vec(obj_b["bounds_size"])
    overlaps = []
    for i in range(3):
        a_min, a_max = ac[i] - asz[i] / 2, ac[i] + asz[i] / 2
        b_min, b_max = bc[i] - bsz[i] / 2, bc[i] + bsz[i] / 2
        overlaps.append(min(a_max, b_max) - max(a_min, b_min))
    return overlaps


def classify_collision(snapshot, name_a, name_b):
    """
    Same idea as classify_connector_gap(), mirrored for overlap
    instead of separation: decides whether a collision can be closed
    by shrinking one object (safe to automate) or genuinely needs a
    human choice of move-or-resize.

    Directional classification (which axis the overlap runs along)
    uses the simpler world-AABB axis breakdown, which is only reliable
    for unrotated objects -- for a rotated pair, direction can't be
    cleanly attributed to one axis, so those always go to the human
    query rather than risk a wrong automated shrink.

    KEY CALCULATION -- not "does overlap exist on the non-length axis"
    (that's ALWAYS true for any confirmed collision by definition, so
    it can't be the deciding signal). Instead: is the cross-section
    overlap COMPLETE (both objects' full width lines up, meaning
    they're correctly aligned and the only real problem is the
    length-axis overlap) or PARTIAL (they're genuinely offset
    sideways)? Measured as a DEFICIT from full overlap:
        deficit = min(width_A, width_B) - actual_overlap
    Verified against conv_A/conv_B's real data: both share identical
    position and width on X and Y (deficit = 0 on both), confirming
    that case really is pure length-axis overlap.

    Returns:
      - "auto_repairable_shrink": deficit ~0 on every non-length axis
        -- cross-sections fully aligned, only the length axis overlaps.
        Safe to fix by shrinking one randomly chosen object's length.
      - "query_user": a real deficit on a non-length axis (genuine
        lateral offset) -- could be fixed by moving OR resizing, and
        both the action type and which object is a real choice.
    """
    obj_a, obj_b = find(snapshot, name_a), find(snapshot, name_b)
    if obj_a is None or obj_b is None or obj_a.get("forward") is None:
        return {"repair_status": "query_user", "issue_kind": "collision", "candidates": [name_a, name_b],
                "reason": "missing data for directional classification"}

    floor = detect_floor(snapshot)
    if floor is not None and floor["name"] in (name_a, name_b):
        return {"repair_status": "query_user", "issue_kind": "collision", "candidates": [name_a, name_b],
                "reason": "one object is the floor -- it has no meaningful 'length axis' "
                          "(no travel direction), so the shrink-along-length logic below "
                          "doesn't apply to it and would misfire; needs a human decision instead"}

    rx, ry, rz = _vec(obj_a["rotation_euler"])
    unrotated = all(abs(a) < 0.5 or abs(a - 360) < 0.5 for a in (rx, ry, rz))
    if not unrotated:
        return {"repair_status": "query_user", "issue_kind": "collision", "candidates": [name_a, name_b],
                "reason": "rotated object -- direction can't be reliably attributed to one axis"}

    overlaps = _axis_overlaps(obj_a, obj_b)
    asz, bsz = _vec(obj_a["bounds_size"]), _vec(obj_b["bounds_size"])
    length_idx = _length_axis_index(obj_a)
    axis_names = ["x", "y", "z"]

    worst_deficit, worst_axis = 0.0, None
    for i in range(3):
        if i == length_idx:
            continue
        deficit = min(asz[i], bsz[i]) - overlaps[i]
        if deficit > worst_deficit:
            worst_deficit, worst_axis = deficit, i

    if worst_deficit <= LATERAL_TOLERANCE:
        target = random.choice([name_a, name_b])
        return {
            "repair_status": "auto_repairable_shrink",
            "length_axis": axis_names[length_idx],
            "overlap_amount": overlaps[length_idx],
            "target": target,
        }
    else:
        return {
            "repair_status": "query_user",
            "issue_kind": "collision",
            "candidates": [name_a, name_b],
            "length_overlap": overlaps[length_idx],
            "lateral_deficit": worst_deficit,
            "lateral_axis": axis_names[worst_axis],
        }


def classify_floor_collision(snapshot, floor_name, other_name):
    """
    Dedicated, fully AUTOMATIC classification for any collision
    involving the floor -- no user query needed: the floor never
    moves or resizes (enforced separately by guarded_manage_gameobject
    too, as defense-in-depth), so it's always the OTHER object that
    gets corrected, by RESIZING (not moving) -- shrinking only the
    edge facing the floor while keeping the object's opposite edge
    fixed, so e.g. a leg's connection to the conveyor above it isn't
    disturbed just to fix its bottom sinking into the floor.

    AXIS: hardcoded to Y (Unity's fixed up-convention).

    CALCULATION: uses world bounds_center/bounds_size -- the SAME data
    collision_check() itself trusts (via get_obb(), which already
    handles unrotated objects correctly). A prior version of this
    function tried local_scale x local_bounds_size instead, which
    reintroduced an already-fixed bug: local_scale is relative to an
    object's PARENT, not world space -- confirmed directly this
    session (conv_B_leg1 showed local_scale.y=9.5, not its real
    value, because it's relative to conv_C's own scale). World bounds
    are already parent-resolved by Unity, so they're safe here.
    """
    floor, other = find(snapshot, floor_name), find(snapshot, other_name)

    floor_center = _vec(floor["bounds_center"])
    floor_size = _vec(floor["bounds_size"])
    floor_top_y = floor_center[1] + floor_size[1] / 2

    other_center = _vec(other["bounds_center"])
    other_size = _vec(other["bounds_size"])
    other_bottom_y = other_center[1] - other_size[1] / 2

    overlap_amount = max(floor_top_y - other_bottom_y, 0.0)

    return {
        "repair_status": "auto_repairable_resize_from_floor",
        "issue_kind": "floor_collision",
        "floor_name": floor_name,
        "other_name": other_name,
        "axis": "y",
        "overlap_amount": overlap_amount,
    }


def collect_issues(snapshot, declared_pairs=DECLARED_CONNECTOR_PAIRS):
    issues = []

    floor = detect_floor(snapshot)
    floor_name = floor["name"] if floor else None

    for name_a, name_b, depth in collision_check(snapshot, epsilon=0.05):
        if floor_name is not None and floor_name in (name_a, name_b):
            other_name = name_b if name_a == floor_name else name_a
            classification = classify_floor_collision(snapshot, floor_name, other_name)
        else:
            classification = classify_collision(snapshot, name_a, name_b)
        issues.append({
            "type": "collision",
            "severity": PRIORITY_ORDER["collision"],
            "objects": [name_a, name_b],
            "detail": f"penetration depth {depth:.4f}",
            **classification,
        })

    for name_a, name_b in declared_pairs:
        ok, gap = connector_gap_check(snapshot, name_a, name_b, max_gap=0.05)
        if gap is not None and not ok:
            classification = classify_connector_gap(snapshot, name_a, name_b)
            if classification is None:
                repair_status, extra = "detected_only", {}
            else:
                repair_status = classification["repair_status"]
                extra = classification
            issues.append({
                "type": "connector_gap",
                "severity": PRIORITY_ORDER["connector_gap"],
                "objects": [name_a, name_b],
                "detail": f"gap {gap:.4f} exceeds max 0.05",
                "repair_status": repair_status,
                **extra,
            })

    compound_names = [o["name"] for o in find_compound_objects(snapshot)]
    for name, height, delta in height_consistency_check(snapshot, compound_names):
        issues.append({
            "type": "height",
            "severity": PRIORITY_ORDER["height"],
            "objects": [name],
            "detail": f"top surface {height:.4f} (delta from mean {delta:+.4f})",
            "repair_status": "detected_only",
        })

    for name, count, majority in sibling_count_consistency_check(snapshot, compound_names):
        issues.append({
            "type": "sibling_count",
            "severity": PRIORITY_ORDER["sibling_count"],
            "objects": [name],
            "detail": f"{count} children (group majority: {majority})",
            "repair_status": "detected_only",
        })

    # Reparenting -- prefer mover-aware if a playtrace exists.
    try:
        playtrace, _ = load_latest_playtrace()
        movers = detect_movers_from_trace(playtrace)
        mover_ids = {m["instanceID"] for m in movers if m["bounds_size"] is not None}
        touched_names = set()
        for mover in movers:
            if mover["bounds_size"] is None:
                continue
            _, ever_contacted = contacts_over_time(playtrace, mover["instanceID"])
            touched_names |= ever_contacted
        proposals, unresolved = propose_reparenting_with_mover_priority(snapshot, touched_names, mover_ids)
    except FileNotFoundError:
        proposals, unresolved = propose_reparenting(snapshot)

    for entry in proposals:
        child_name, parent_name = entry[0], entry[1]
        issues.append({
            "type": "reparenting",
            "severity": PRIORITY_ORDER["reparenting"],
            "objects": [child_name, parent_name],
            "detail": f"{child_name} should be parented under {parent_name}",
            "repair_status": "auto_repairable",
        })

    for name, candidate_parents, reason in unresolved:
        issues.append({
            "type": "reparenting",
            "severity": PRIORITY_ORDER["reparenting"],
            "objects": [name],
            "detail": reason,
            "repair_status": "query_user",
            "issue_kind": "reparenting",
            "child": name,
            "candidate_parents": candidate_parents,
        })

    issues.sort(key=lambda i: i["severity"])
    return issues


if __name__ == "__main__":
    snapshot, path = load_latest_snapshot()
    print(f"Loaded {path.name}\n")

    issues = collect_issues(snapshot)

    if not issues:
        print("No issues found.")
    else:
        print(f"{len(issues)} issue(s), in repair-priority order:\n")
        for issue in issues:
            print(f"  [{issue['type']}] ({issue['repair_status']}) {issue['objects']}: {issue['detail']}")

        by_status = {}
        for issue in issues:
            by_status.setdefault(issue["repair_status"], []).append(issue)

        print("\nSummary:")
        for status in sorted(by_status.keys()):
            print(f"  {status}: {len(by_status[status])}")