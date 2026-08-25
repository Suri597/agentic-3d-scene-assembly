"""
Repair (Layer 4).

Runs an ITERATIVE loop: rescan the live Unity scene, recompute the
full structured issue list (check_scene.collect_issues), fix the
single highest-priority repairable issue, then rescan again -- rather
than batch-computing fixes off one stale snapshot. This matters
because repairs aren't independent: fixing one issue can change what
another check reports (confirmed this session -- closing the
conv_B/conv_C gap changes whether conv_A's legs still read as
ambiguous once Box no longer reaches Floor through that gap).

Repair categories, matching check_scene.py's repair_status values:
  auto_repairable           -- reparenting, no ambiguity, just executed.
  auto_repairable_resize    -- connector gap purely along a segment's
                                length axis -- grows one (randomly
                                chosen) object to close it.
  auto_repairable_shrink    -- collision purely along a segment's
                                length axis (two same-cross-section
                                objects overlapping end-to-end) --
                                shrinks one (randomly chosen) object to
                                resolve it.
  query_user_move           -- connector gap with a lateral component;
                                resizing can't fix it, an object must
                                move -- asks which one, then snaps it
                                flush.
  query_user_move_or_resize -- collision with a lateral component (or
                                a rotated pair, where direction can't
                                be reliably attributed to one axis) --
                                asks move-or-resize AND which object.
  escalate                  -- genuinely ambiguous grouping, would
                                route to an LLM with a bounded choice
                                in a full implementation -- not
                                attempted.
  detected_only              -- height/sibling-count: real findings,
                                no repair action built for these yet.

Run: python fix_scene.py
Requires: Unity Editor open, MCP bridge running, NOT in Play mode.

NOTE ON COST: this now re-enters Play mode and re-records a full
play-trace after EVERY successful fix (not just at the end), per an
explicit requirement -- catches cases where a resize/reparent subtly
changes the mover's actual dynamic behavior in ways the static checks
alone might miss. This is real wall-clock cost (each cycle is Play
mode entry + full trace duration + exit, on top of the fix itself) --
worth knowing when interpreting how long a full repair run takes.
"""

import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from unity_client import call_tool
from rules import find, _vec, group_rigidity_check, detect_floor
from check_scene import collect_issues
from scan_scene import scan as rescan_live
from track_play import track as track_play_mode, save_playtrace

AXIS_INDEX = {"x": 0, "y": 1, "z": 2}
REPAIRABLE_STATUSES = {
    "auto_repairable", "auto_repairable_resize", "auto_repairable_shrink",
    "auto_repairable_resize_from_floor", "query_user",
}


async def set_play_mode(enabled: bool):
    """Same first-attempt action name as run_pipeline.py's version --
    action='play'/'stop' via manage_editor. If this errors, the raw
    response will show the real accepted action name."""
    action = "play" if enabled else "stop"
    result = await call_tool("manage_editor", {"action": action})
    success = result.structured_content is not None and result.structured_content.get("success", False)
    return success


async def retrace_after_fix():
    """
    Re-enters Play mode and records a fresh play-trace, called after
    EVERY successful repair action. Real, non-trivial time cost (see
    module docstring) -- included because a fix that looks correct
    statically (right positions, right connections) could still
    change the mover's actual dynamic behavior in ways only a real
    trace would reveal.
    """
    print("    Re-tracing: entering Play mode ...")
    started = await set_play_mode(True)
    if not started:
        input("    Could not confirm Play mode started -- press Play manually in Unity, "
              "then press Enter here to continue: ")
    else:
        await asyncio.sleep(1.0)

    objects, samples = await track_play_mode()
    save_playtrace(objects, samples)

    stopped = await set_play_mode(False)
    if not stopped:
        print("    Could not confirm Play mode stopped automatically -- stop it manually if still running.")


async def guarded_manage_gameobject(snapshot, params):
    """
    Single choke point for every manage_gameobject call this file
    makes. Refuses outright if 'target' is the detected floor object
    -- Floor should never be moved, resized, or reparented by any
    repair action, regardless of which code path tried to do it. This
    is a hard, defense-in-depth guard: even if a classification bug
    elsewhere (like the one that caused a real runaway resize loop on
    Floor earlier this session) tries to target it, this stops the
    actual Unity call from ever being sent.
    """
    floor = detect_floor(snapshot)
    if floor is not None and params.get("target") == floor["name"]:
        print(f"    REFUSED: repair actions may never target the floor ('{floor['name']}').")
        return False, "refused -- target is the floor, which is never a valid repair target"
    result = await call_tool("manage_gameobject", params)
    success = result.structured_content is not None and result.structured_content.get("success", False)
    return success, result


async def apply_reparenting(snapshot, child_name, parent_name):
    return await guarded_manage_gameobject(snapshot, {
        "action": "modify", "target": child_name, "search_method": "by_name",
        "parent": parent_name,
    })


async def apply_edge_correction(snapshot, target_name, other_name, axis, edge_movement):
    """
    Closes a gap/overlap at the edge of `target_name` FACING
    `other_name`, by EXACTLY edge_movement, in one step -- WITHOUT
    disturbing the object's opposite edge.

    edge_movement is signed relative to "toward other": positive
    extends the near edge toward other (closes a gap), negative
    retracts it away from other (resolves an overlap).

    This replaces the old symmetric-only apply_scale_delta, which had
    a confirmed real bug: scaling alone changes BOTH edges equally, so
    requesting the full gap/overlap amount only closed HALF of it at
    the relevant edge (observed directly this session -- a 0.1 overlap
    only closed to 0.05 after one "full amount" shrink, needing a
    second repair pass). The correct combined fix: shift the object's
    CENTER by edge_movement/2 toward (or away from) other, AND change
    its length-axis scale by edge_movement/2 -- together these move
    the near edge by the full edge_movement while leaving the far edge
    exactly where it was.

    CORRECTED after a real verified error: the WORLD LENGTH (= 2 x
    half-length) must change by the FULL edge_movement for the
    half-length itself to change by edge_movement/2 -- only the scale
    delta was mistakenly halved in the original version (position
    delta was already correct at edge_movement/2). That bug left a
    real residual overlap (0.025, on a 0.1 correction) that was small
    enough to look "basically fixed" in printed numbers but was still
    visibly wrong in Unity -- confirmed by manually re-deriving the
    edge positions against real logged data.
    """
    obj, other = find(snapshot, target_name), find(snapshot, other_name)
    axis_idx = AXIS_INDEX[axis]

    obj_center = _vec(obj["bounds_center"])
    other_center = _vec(other["bounds_center"])
    direction = 1 if other_center[axis_idx] >= obj_center[axis_idx] else -1

    bounds = _vec(obj["local_bounds_size"])
    world_size = _vec(obj["bounds_size"])
    if bounds[axis_idx] == 0 or world_size[axis_idx] == 0:
        return False, "target's length-axis bounds size is zero"

    current_scale = list(_vec(obj["local_scale"]))
    original_scale_axis = current_scale[axis_idx]
    scale_delta = edge_movement * (original_scale_axis / world_size[axis_idx])
    current_scale[axis_idx] += scale_delta

    # POSITION: PROBE-AND-CORRECT, not a theoretical formula.
    #
    # Three formula attempts for converting a desired WORLD position
    # change into the correct LOCAL position delta (local_scale/world_size,
    # then local_bounds_size x local_scale/world_size) both produced
    # wrong results for a parented object (conv_C_leg1) -- confirmed
    # directly this session, including one case where two different
    # formulas produced the EXACT same wrong number, meaning the
    # error wasn't where it was assumed to be. Rather than guess a
    # fourth formula, this measures the real local-to-world
    # relationship empirically: send a small known local-position
    # probe, observe the ACTUAL resulting world-space change via a
    # rescan, derive the true conversion factor from that measurement,
    # then compute and apply the real correction. This is correct
    # regardless of what the underlying hierarchy/scale relationship
    # actually is, because it's calibrated against reality instead of
    # assumed from theory.
    world_target_delta = direction * (edge_movement / 2)
    obj_name = target_name

    probe_size = 0.01 if world_size[axis_idx] > 0 else -0.01
    position = list(_vec(obj["position"]))
    probed_position = list(position)
    probed_position[axis_idx] += probe_size

    probe_success, probe_result = await guarded_manage_gameobject(snapshot, {
        "action": "modify", "target": obj_name, "search_method": "by_name",
        "position": probed_position,
    })
    if not probe_success:
        return False, f"position probe failed: {probe_result}"

    from scan_scene import scan as rescan_for_probe
    snapshot_after_probe = await rescan_for_probe()
    obj_after_probe = find(snapshot_after_probe, obj_name)
    world_after_probe = _vec(obj_after_probe["bounds_center"])[axis_idx]
    world_before_probe = obj_center[axis_idx]
    observed_world_shift = world_after_probe - world_before_probe

    if abs(observed_world_shift) < 1e-9:
        return False, "position probe produced no measurable world-space movement -- cannot calibrate"

    conversion_factor = observed_world_shift / probe_size  # world units per local unit, measured
    real_local_delta = world_target_delta / conversion_factor

    final_position = list(probed_position)
    final_position[axis_idx] = position[axis_idx] + real_local_delta

    return await guarded_manage_gameobject(snapshot_after_probe, {
        "action": "modify", "target": obj_name, "search_method": "by_name",
        "scale": current_scale, "position": final_position,
    })


def compute_connector_move_position(snapshot, moving_name, anchor_name, length_axis):
    """
    Correct connector-alignment move: closes the gap edge-to-edge ONLY
    on the length axis (the actual connecting direction). On the
    lateral axes, ALIGNS CENTERS (matches cross-section) instead of
    snapping edge-to-edge.

    This fixes a real, confirmed bug: the previous version
    (compute_snap_position, designed for grouping/parent-child
    snapping, not connector alignment) snapped ALL THREE axes
    edge-to-edge -- which on the X axis (where the two segments should
    share the exact same cross-section) pushed the moving object a
    full object-width sideways instead of keeping it centered. Real
    example from this session: conv_C's X jumped from 0 to 0.6 (a full
    width shift) using the old logic.
    """
    moving, anchor = find(snapshot, moving_name), find(snapshot, anchor_name)
    m_center, m_size = _vec(moving["bounds_center"]), _vec(moving["bounds_size"])
    a_center, a_size = _vec(anchor["bounds_center"]), _vec(anchor["bounds_size"])
    length_idx = AXIS_INDEX[length_axis]

    new_center = list(m_center)
    for i in range(3):
        if i == length_idx:
            if m_center[i] >= a_center[i]:
                new_center[i] = (a_center[i] + a_size[i] / 2) + m_size[i] / 2
            else:
                new_center[i] = (a_center[i] - a_size[i] / 2) - m_size[i] / 2
        else:
            new_center[i] = a_center[i]  # align cross-section, don't snap edge-to-edge

    position = _vec(moving["position"])
    delta = tuple(new_center[i] - m_center[i] for i in range(3))
    return [position[0] + delta[0], position[1] + delta[1], position[2] + delta[2]]


async def apply_connector_move(snapshot, moving_name, anchor_name, length_axis):
    new_position = compute_connector_move_position(snapshot, moving_name, anchor_name, length_axis)
    return await guarded_manage_gameobject(snapshot, {
        "action": "modify", "target": moving_name, "search_method": "by_name",
        "position": new_position,
    })


async def fix_one_issue(snapshot, issue):
    """Executes the appropriate repair for one issue. Returns
    (description, success, result)."""
    status = issue["repair_status"]

    if status == "auto_repairable":
        child_name, parent_name = issue["objects"]
        desc = f"Reparent {child_name} -> {parent_name}"
        success, result = await apply_reparenting(snapshot, child_name, parent_name)

    elif status == "auto_repairable_resize":
        target = issue["target"]
        other = issue["objects"][0] if issue["objects"][1] == target else issue["objects"][1]
        desc = f"Extend {target} along {issue['length_axis']} by {issue['gap_amount']:.4f} (close gap to exactly 0, one step)"
        success, result = await apply_edge_correction(snapshot, target, other, issue["length_axis"], issue["gap_amount"])

    elif status == "auto_repairable_shrink":
        target = issue["target"]
        other = issue["objects"][0] if issue["objects"][1] == target else issue["objects"][1]
        desc = f"Retract {target} along {issue['length_axis']} by {issue['overlap_amount']:.4f} (resolve overlap to exactly 0, one step)"
        success, result = await apply_edge_correction(snapshot, target, other, issue["length_axis"], -issue["overlap_amount"])

    elif status == "auto_repairable_resize_from_floor":
        other_name = issue["other_name"]
        floor_name = issue["floor_name"]
        desc = (f"Shrink {other_name} along {issue['axis']} by {issue['overlap_amount']:.4f} "
                f"to rest exactly on {floor_name} (opposite edge -- e.g. its connection to a "
                f"conveyor above -- stays fixed; floor never moves)")
        success, result = await apply_edge_correction(
            snapshot, other_name, floor_name, issue["axis"], -issue["overlap_amount"])

    elif status == "query_user" and issue.get("issue_kind") == "connector_gap":
        name_a, name_b = issue["candidates"]
        length_axis = issue["length_axis"]
        print(f"  Gap between {name_a} and {name_b} "
              f"(length={issue['length_gap']:.4f}, lateral={issue['lateral_gap']:.4f})")
        choice = input(f"  Move (A) {name_a} or (B) {name_b}? [A/B]: ").strip().upper()
        moving, anchor = (name_a, name_b) if choice == "A" else (name_b, name_a)
        desc = f"Move {moving} to connect edge-to-edge with {anchor} along {length_axis} (cross-section stays aligned)"
        success, result = await apply_connector_move(snapshot, moving, anchor, length_axis)

    elif status == "query_user" and issue.get("issue_kind") == "collision":
        name_a, name_b = issue["candidates"]
        print(f"  Collision between {name_a} and {name_b} ({issue.get('reason', 'lateral overlap component')})")
        lateral_axis = issue.get("lateral_axis")
        lateral_amount = issue.get("lateral_deficit", 0.0)
        if lateral_axis is None:
            print("  (No lateral axis known for this pair -- e.g. it involves the floor or a rotated "
                  "object -- so only Move is offered; a resize can't be safely auto-computed here.)")
            action = "M"
        else:
            action = input("  (M)ove one apart, or (R)esize one smaller? [M/R]: ").strip().upper()
        target_choice = input(f"  Which object -- (A) {name_a} or (B) {name_b}?: ").strip().upper()
        target, other = (name_a, name_b) if target_choice == "A" else (name_b, name_a)
        if action == "M":
            desc = f"Move {target} away from {other}"
            if lateral_axis is None:
                success, result = False, "no lateral axis known for this pair -- cannot auto-compute a move; needs manual correction in Unity"
            else:
                success, result = await apply_edge_correction(snapshot, target, other, lateral_axis, -lateral_amount)
        else:
            desc = f"Shrink {target} along {lateral_axis}"
            success, result = await apply_edge_correction(snapshot, target, other, lateral_axis, -lateral_amount)

    elif status == "query_user" and issue.get("issue_kind") == "reparenting":
        child = issue["child"]
        candidates = issue["candidate_parents"]
        print(f"  '{child}' has multiple valid parent candidates: {candidates}")
        for i, name in enumerate(candidates):
            print(f"    ({i + 1}) {name}")
        raw_choice = input(f"  Which should be {child}'s parent? [1-{len(candidates)}]: ").strip()
        try:
            chosen_parent = candidates[int(raw_choice) - 1]
        except (ValueError, IndexError):
            chosen_parent = candidates[0]
            print(f"  Invalid choice, defaulting to {chosen_parent}.")
        desc = f"Reparent {child} -> {chosen_parent} (user choice)"
        success, result = await apply_reparenting(snapshot, child, chosen_parent)

    else:
        desc = f"(no handler for status '{status}')"
        success, result = False, None

    return desc, success, result


async def run_repair(max_iterations=25):
    iteration = 0
    # Safety guard: tracks the last magnitude used to fix each unique
    # (type, sorted-objects) issue signature. If the SAME issue
    # reappears with a magnitude that's growing instead of shrinking,
    # that's a runaway/non-converging fix -- skip it (not abort
    # everything) rather than keep compounding it (this exact pattern
    # happened for real this session: a misclassified Floor collision
    # grew from 0.05 to 29.8 across iterations before being caught).
    last_magnitude = {}

    # Issues that failed once are permanently skipped, not retried --
    # a single unresolvable issue (e.g. the user picking an action
    # that genuinely can't be computed) should not halt repair of
    # every OTHER issue. The loop only stops entirely once nothing
    # repairable remains outside this skip set.
    permanently_skipped = set()

    while iteration < max_iterations:
        iteration += 1
        print(f"\n=== Rescanning live scene (iteration {iteration}) ===")
        snapshot = await rescan_live()

        issues = collect_issues(snapshot)
        repairable = [i for i in issues if i["repair_status"] in REPAIRABLE_STATUSES]
        remaining_other = [i for i in issues if i["repair_status"] not in REPAIRABLE_STATUSES]

        actionable = [
            i for i in repairable
            if (i["type"], tuple(sorted(i["objects"]))) not in permanently_skipped
        ]

        print(f"Total issues: {len(issues)}  "
              f"(repairable now: {len(repairable)}, actionable: {len(actionable)}, "
              f"skipped: {len(permanently_skipped)}, "
              f"escalate/detected_only: {len(remaining_other)})")

        if not actionable:
            if repairable:
                print("Remaining repairable issues are all permanently skipped (failed earlier) -- stopping.")
            break

        issue = actionable[0]  # highest priority among what's still actionable
        signature = (issue["type"], tuple(sorted(issue["objects"])))

        magnitude = issue.get("overlap_amount") or issue.get("gap_amount") or 0.0
        if signature in last_magnitude and magnitude > last_magnitude[signature]:
            print(f"\nSKIPPING (not aborting): issue {signature} is GROWING instead of resolving "
                  f"({last_magnitude[signature]:.4f} -> {magnitude:.4f}). "
                  f"This fix is not converging -- likely a misclassification, not a real "
                  f"repairable case. Marking permanently skipped and continuing with other issues.")
            permanently_skipped.add(signature)
            continue
        last_magnitude[signature] = magnitude

        print(f"\nFixing: [{issue['type']}] {issue['objects']} -- {issue['detail']}")
        snapshot_before_fix = snapshot
        desc, success, result = await fix_one_issue(snapshot, issue)
        print(f"  {desc}")
        print(f"  [{'OK' if success else 'FAILED'}]")
        if not success:
            print(f"  raw response: {result}")
            print(f"  Marking this issue permanently skipped and continuing with other issues "
                  f"(not aborting the whole repair run).")
            permanently_skipped.add(signature)
            continue

        print("  Fix applied -- capturing new state: static scan ...")
        snapshot = await rescan_live()
        print("  ... and a fresh play-trace ...")
        await retrace_after_fix()

        
        target = issue.get("target")
        if issue["repair_status"] in ("auto_repairable_resize", "auto_repairable_shrink") and target:
            target_before = find(snapshot_before_fix, target)
            if target_before and target_before.get("childCount", 0) > 0:
                print(f"  Verifying children of '{target}' were not distorted by this resize ...")
                snapshot_after = await rescan_live()
                violations = group_rigidity_check(snapshot_before_fix, snapshot_after, target)
                if violations is None:
                    print(f"    Could not verify -- '{target}' not found in one of the snapshots.")
                elif violations:
                    print(f"    WARNING: {len(violations)} child(ren) of '{target}' did NOT stay rigid "
                          f"with the parent during this resize (Unity scaled them along with it):")
                    for name, delta in violations:
                        print(f"      {name}: offset changed by {delta if isinstance(delta, str) else f'{delta:.4f}'}")
                    print(f"    No automatic compensation exists for this yet -- children's positions/"
                          f"sizes need manual correction, or this resize should be reverted.")
                else:
                    print(f"    OK -- all children of '{target}' stayed rigid with the parent.")

    print("\n=== Final state ===")
    snapshot = await rescan_live()
    issues = collect_issues(snapshot)
    if not issues:
        print("No issues remaining.")
    else:
        for issue in issues:
            print(f"  [{issue['type']}] ({issue['repair_status']}) {issue['objects']}: {issue['detail']}")


if __name__ == "__main__":
    asyncio.run(run_repair())