"""
Standalone floor-penetration trim. No dependency on check_scene.py's
layered classification logic -- just: find the floor, find its top Y,
for every other object find its bottom Y, and if the bottom is below
the floor's top, shrink+reposition that object on Y only so its
bottom sits exactly at the floor's top. Prints every number computed
so a wrong result is visible directly, not guessed at.

Run: python floor_trim.py
"""

import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from unity_client import call_tool
from scan_scene import scan as rescan_live
from rules import _vec, detect_floor


async def trim_floor_penetrations():
    snapshot = await rescan_live()
    floor = detect_floor(snapshot)
    if floor is None:
        print("No floor detected.")
        return

    floor_pos = _vec(floor["position"])
    floor_scale = _vec(floor["local_scale"])
    floor_bounds = _vec(floor["local_bounds_size"])
    floor_top_y = floor_pos[1] + (floor_bounds[1] * floor_scale[1]) / 2
    print(f"Floor: '{floor['name']}'  position_y={floor_pos[1]:.4f}  "
          f"local_scale_y={floor_scale[1]:.6g}  local_bounds_y={floor_bounds[1]:.6g}  "
          f"-> top_y={floor_top_y:.4f}\n")

    for obj in snapshot:
        if obj["name"] == floor["name"]:
            continue
        if obj.get("local_bounds_size") is None or obj.get("local_scale") is None or obj.get("position") is None:
            continue

        pos = _vec(obj["position"])
        scale = _vec(obj["local_scale"])
        bounds = _vec(obj["local_bounds_size"])
        half_y = (bounds[1] * scale[1]) / 2
        bottom_y = pos[1] - half_y

        print(f"{obj['name']}: position_y={pos[1]:.4f}  local_scale_y={scale[1]:.6g}  "
              f"local_bounds_y={bounds[1]:.6g}  half_y={half_y:.4f}  -> bottom_y={bottom_y:.4f}")

        if bottom_y < floor_top_y - 1e-4:
            overlap = floor_top_y - bottom_y
            new_half_y = half_y - overlap / 2
            new_scale_y = (new_half_y * 2) / bounds[1]
            new_pos_y = pos[1] + overlap / 2

            print(f"  PENETRATING by {overlap:.4f}")
            print(f"  -> new_scale_y={new_scale_y:.4f} (was {scale[1]:.4f}), "
                  f"new_position_y={new_pos_y:.4f} (was {pos[1]:.4f})")

            new_scale = [scale[0], new_scale_y, scale[2]]
            new_pos = [pos[0], new_pos_y, pos[2]]

            result = await call_tool("manage_gameobject", {
                "action": "modify", "target": obj["name"], "search_method": "by_name",
                "scale": new_scale, "position": new_pos,
            })
            success = result.structured_content is not None and result.structured_content.get("success", False)
            print(f"  [{'OK' if success else 'FAILED'}] raw: {result}\n")
        else:
            print("  OK (not penetrating)\n")


if __name__ == "__main__":
    asyncio.run(trim_floor_penetrations())