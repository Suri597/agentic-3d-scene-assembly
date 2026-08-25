"""
Full pipeline (all components, one flow):

  scan_scene  ->  rules (static checks)  ->  [auto Play mode ON]
  ->  track_play  ->  [auto Play mode OFF]  ->  path_rules (trajectory)
  ->  check_scene (unified structured report)  ->  fix_scene (repair loop)

Run: python run_pipeline.py
Requires: Unity Editor open, MCP bridge running, scene NOT already in
Play mode when this starts.
"""

import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from unity_client import call_tool
from scan_scene import scan as scan_static, save_snapshot
from track_play import track as track_play_mode, save_playtrace
from check_scene import collect_issues
from fix_scene import run_repair


async def set_play_mode(enabled: bool):
    """
    FIRST ATTEMPT, UNVERIFIED -- action name/params are a guess based
    on manage_editor's documented purpose ("editor mode control,"
    confirmed to exist via web search) but not confirmed against this
    exact tool's schema. If this errors, the raw response will show
    the actual accepted action name (same pattern as every other
    first-attempt tool call this session, e.g. find_gameobjects'
    max_results rejection) -- fix from that error, don't re-guess blind.
    """
    action = "play" if enabled else "stop"
    result = await call_tool("manage_editor", {"action": action})
    print(f"  manage_editor action='{action}' raw response: {result}")
    success = result.structured_content is not None and result.structured_content.get("success", False)
    return success


async def run_pipeline():
    print("Starting in 5 seconds -- go ahead and start your screen recording now...")
    for remaining in (5, 4, 3, 2, 1):
        print(f"  {remaining}...")
        await asyncio.sleep(1)
    print("Starting now.\n")

    print("=== Step 1: Static scan ===")
    static_snapshot = await scan_static()
    save_snapshot(static_snapshot)

    print("\n=== Step 2: Static structural checks (pre-play) ===")
    static_issues = collect_issues(static_snapshot)
    print(f"  {len(static_issues)} static issue(s) found (full detail in check_scene output).")

    print("\n=== Step 3: Entering Play mode (automated) ===")
    play_started = await set_play_mode(True)
    if not play_started:
        print("  Could not confirm Play mode started automatically.")
        manual = input("  Press Play manually in Unity now, then press Enter here to continue: ")
    else:
        print("  Play mode started. Waiting a moment for physics/scripts to settle...")
        await asyncio.sleep(1.0)

    print("\n=== Step 4: Recording play-trace ===")
    objects, samples = await track_play_mode()
    save_playtrace(objects, samples)

    print("\n=== Step 5: Exiting Play mode (automated) ===")
    play_stopped = await set_play_mode(False)
    if not play_stopped:
        print("  Could not confirm Play mode stopped automatically -- stop it manually if still running.")

    print("\n=== Step 6: Full structured report (static + trajectory + mover-aware grouping) ===")
    final_snapshot = await scan_static()
    save_snapshot(final_snapshot)
    issues = collect_issues(final_snapshot)
    for issue in issues:
        print(f"  [{issue['type']}] ({issue['repair_status']}) {issue['objects']}: {issue['detail']}")

    print("\n=== Step 7: Repair loop ===")
    proceed = input("Run the repair loop now? [y/n]: ").strip().lower()
    if proceed == "y":
        await run_repair()
    else:
        print("Skipped repair. Run 'python fix_scene.py' manually when ready.")
        return

    print("\n=== Step 8: Re-verify with a FRESH play-trace ===")
    print("Repairs change static geometry (connector gaps closed, grouping fixed) --")
    print("the moving object's actual path can be completely different now. The trace")
    print("from Step 4 is stale; re-recording confirms the repairs produced correct")
    print("real-world behavior, not just correct-looking static numbers.")
    reverify = input("Re-enter Play mode and re-record the trace now? [y/n]: ").strip().lower()
    if reverify != "y":
        print("Skipped re-verification. Run 'python run_pipeline.py' again later, or "
              "manually re-run track_play.py after re-entering Play mode.")
        return

    play_started = await set_play_mode(True)
    if not play_started:
        input("  Press Play manually in Unity now, then press Enter here to continue: ")
    else:
        await asyncio.sleep(1.0)

    objects, samples = await track_play_mode()
    save_playtrace(objects, samples)

    await set_play_mode(False)

    print("\n=== Final structured report (post-repair, fresh trace) ===")
    final_snapshot = await scan_static()
    save_snapshot(final_snapshot)
    issues = collect_issues(final_snapshot)
    if not issues:
        print("  No issues remaining -- confirmed against fresh static AND dynamic data.")
    else:
        for issue in issues:
            print(f"  [{issue['type']}] ({issue['repair_status']}) {issue['objects']}: {issue['detail']}")


if __name__ == "__main__":
    asyncio.run(run_pipeline())