"""
Full-scene play-mode tracker (Layer 1, play-mode variant -- the
general case).

Repeatedly snapshots EVERY object's Transform at a fixed interval
while Unity is in Play mode, over a set duration. No object names are
assumed anywhere -- the object list itself is discovered fresh via
find_gameobjects, same as scan_scene.py's static scan.

From this one time-series dataset, all of the following can be
computed afterward without re-running anything in Unity:
  - which objects are movers (position varies across samples)
  - a mover's actual observed path (its samples over time)
  - what a mover was in contact with at any given moment (compare its
    position + static size against other objects' bounds at that
    same sample index)

The object list (instance IDs) is fetched ONCE at the start --
assumes no objects are created/destroyed mid-trace. Each object's
static bounds_size is also captured once at the start (reused across
samples) since re-reading MeshRenderer every sample for every object
would be expensive; only position + rotation are re-read each sample.

Usage:
  1. Start Play mode in the Unity Editor yourself first.
  2. Run: python track_play.py
  3. Let it run for DURATION_SECONDS, then stop Play mode.

Saves to ../data/scans/playtrace_<timestamp>.json:
  {
    "interval_seconds": ...,
    "objects": [{name, instanceID, parentInstanceID, bounds_size}, ...],
    "samples": [
      {"t": 0.0, "positions": {instanceID: {x,y,z}, ...}, "rotations": {...}},
      ...
    ]
  }
"""

import asyncio
import json
import sys
import time
from datetime import datetime
from pathlib import Path

from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client

sys.path.insert(0, str(Path(__file__).parent))
from scan_scene import get_all_instance_ids, get_object_row, parse_resource_json

UNITY_MCP_URL = "http://127.0.0.1:8080/mcp"

DURATION_SECONDS = 15
INTERVAL_SECONDS = 1


async def get_position_rotation(session, instance_id):
    """Cheaper than get_object_row -- only reads Transform, not
    MeshRenderer, since bounds_size is captured once up front and
    doesn't need re-reading every sample for a rigid object."""
    uri = f"mcpforunity://scene/gameobject/{instance_id}/component/Transform"
    raw = await session.read_resource(uri)
    parsed = parse_resource_json(raw)
    if not parsed.get("success"):
        return None, None
    comp = parsed["data"]["component"]
    return comp.get("position"), comp.get("eulerAngles")


async def track():
    async with streamable_http_client(UNITY_MCP_URL) as (read, write):
        async with ClientSession(read, write) as session:
            print("Connecting...")
            await session.initialize()
            print("Connected. Make sure Play mode is already running.\n")

            print("Discovering objects (once) and their static bounds...")
            instance_ids = await get_all_instance_ids(session)
            objects = []
            for instance_id in instance_ids:
                row = await get_object_row(session, instance_id)
                if row is not None:
                    objects.append({
                        "name": row["name"],
                        "instanceID": instance_id,
                        "parentInstanceID": row["parentInstanceID"],
                        "bounds_size": row["bounds_size"],
                    })
            print(f"Tracking {len(objects)} objects for {DURATION_SECONDS}s "
                  f"every {INTERVAL_SECONDS}s...\n")

            samples = []
            start = time.monotonic()
            sample_num = 0
            while (elapsed := time.monotonic() - start) < DURATION_SECONDS:
                positions = {}
                rotations = {}
                for obj in objects:
                    pos, rot = await get_position_rotation(session, obj["instanceID"])
                    positions[obj["instanceID"]] = pos
                    rotations[obj["instanceID"]] = rot
                samples.append({"t": round(elapsed, 3), "positions": positions, "rotations": rotations})
                sample_num += 1
                print(f"  sample {sample_num} at t={elapsed:.2f}s")
                await asyncio.sleep(INTERVAL_SECONDS)

    return objects, samples


def save_playtrace(objects, samples):
    out_dir = Path(__file__).parent.parent / "data" / "scans"
    out_dir.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = out_dir / f"playtrace_{timestamp}.json"
    with open(out_path, "w") as f:
        json.dump({
            "interval_seconds": INTERVAL_SECONDS,
            "objects": objects,
            "samples": samples,
        }, f, indent=2)
    print(f"\nSaved playtrace to {out_path}")
    return out_path


if __name__ == "__main__":
    objects, samples = asyncio.run(track())
    save_playtrace(objects, samples)