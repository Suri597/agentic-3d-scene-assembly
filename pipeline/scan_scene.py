"""
Static scene scan (Layer 1).

Finds every GameObject in the scene (flat, via find_gameobjects),
reads each one's Transform and MeshRenderer bounds, and PARSES the
nested JSON responses into one clean flat row per object:

    {name, instanceID, parentInstanceID, childCount,
     position, rotation_euler, local_scale,
     bounds_center, bounds_size}

bounds_center/bounds_size are Unity's own world-space, already
rotated-and-scaled AABB (from MeshRenderer) -- not recomputed by us,
so rotated objects (like conv_2) get correct real-world extents.
Objects with no mesh (lights, cameras) get bounds: null.

Run: python scan_scene.py
Saves a timestamped JSON snapshot to ../data/scans/
"""

import asyncio
import json
from datetime import datetime
from pathlib import Path

from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client

UNITY_MCP_URL = "http://127.0.0.1:8080/mcp"


def parse_resource_json(resource_result):
    """A read_resource() result wraps the actual JSON payload as a
    text string inside .contents[0].text. Unwrap and parse it."""
    text = resource_result.contents[0].text
    return json.loads(text)


async def get_all_instance_ids(session):
    print("Searching for all GameObjects (by Transform component)...")
    result = await session.call_tool(
        "find_gameobjects",
        {"search_method": "by_component", "search_term": "Transform"},
    )
    data = result.structured_content.get("data") if result.structured_content else None
    ids = data.get("instanceIDs") if data else None
    if ids is None:
        print(f"  [could not get instanceIDs] raw response: {result}")
        return []
    return ids


async def get_object_row(session, instance_id):
    """Reads Transform + MeshRenderer for one object and returns one
    flat, parsed dict -- or None if the Transform read itself fails."""
    t_uri = f"mcpforunity://scene/gameobject/{instance_id}/component/Transform"
    t_raw = await session.read_resource(t_uri)
    t_parsed = parse_resource_json(t_raw)

    if not t_parsed.get("success"):
        print(f"  [Transform read failed for {instance_id}]: {t_parsed.get('error')}")
        return None

    t_data = t_parsed["data"]["component"]
    row = {
        "name": t_parsed["data"].get("gameObjectName"),
        "instanceID": instance_id,
        "parentInstanceID": t_data.get("parentInstanceID"),
        "childCount": t_data.get("childCount"),
        "position": t_data.get("position"),
        "rotation_euler": t_data.get("eulerAngles"),
        "local_scale": t_data.get("localScale"),
        "forward": t_data.get("forward"),
        "right": t_data.get("right"),
        "up": t_data.get("up"),
        "bounds_center": None,
        "bounds_size": None,
        "local_bounds_size": None,
    }

    b_uri = f"mcpforunity://scene/gameobject/{instance_id}/component/MeshRenderer"
    try:
        b_raw = await session.read_resource(b_uri)
        b_parsed = parse_resource_json(b_raw)
        if b_parsed.get("success"):
            props = b_parsed["data"]["component"]["properties"]
            bounds = props["bounds"]
            row["bounds_center"] = bounds["center"]
            row["bounds_size"] = bounds["size"]
            # localBounds is size in the object's OWN local space --
            # unaffected by its rotation, and unlike local_scale, also
            # correct for custom/ProBuilder meshes whose real size
            # lives in vertex data rather than the transform scale.
            local_bounds = props.get("localBounds")
            if local_bounds:
                row["local_bounds_size"] = local_bounds["size"]
    except Exception as e:
        print(f"    [no bounds for {row['name']}: {e}]")

    return row


async def scan():
    async with streamable_http_client(UNITY_MCP_URL) as (read, write):
        async with ClientSession(read, write) as session:
            print("Connecting...")
            await session.initialize()
            print("Connected.")

            instance_ids = await get_all_instance_ids(session)
            print(f"Found {len(instance_ids)} objects. Reading + parsing transforms...")

            snapshot = []
            for instance_id in instance_ids:
                row = await get_object_row(session, instance_id)
                if row is not None:
                    print(f"  {row['name']}: pos={row['position']}")
                    snapshot.append(row)

    return snapshot


def save_snapshot(snapshot):
    out_dir = Path(__file__).parent.parent / "data" / "scans"
    out_dir.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = out_dir / f"scan_{timestamp}.json"
    with open(out_path, "w") as f:
        json.dump(snapshot, f, indent=2)
    print(f"Saved snapshot to {out_path}")
    return out_path


if __name__ == "__main__":
    snapshot = asyncio.run(scan())
    save_snapshot(snapshot)