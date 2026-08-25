"""
Generic constraint rules (Layer 2).

Every function here takes snapshot data (the flat list scan_scene.py
produces) plus object names/references, and returns a measured
result -- never a hardcoded judgment about a specific object. None of
these know what "conv_1" or "StartBox" means; they just compute
geometry and consistency over whatever names you pass in.

check_scene.py (Layer 3) is what decides which of these to run and
what tolerances make something a pass or fail.
"""

import json
import math
from pathlib import Path


# --- Loading -----------------------------------------------------------

def load_snapshot(path):
    with open(path) as f:
        return json.load(f)


def load_latest_snapshot():
    scans_dir = Path(__file__).parent.parent / "data" / "scans"
    files = sorted(scans_dir.glob("scan_*.json"))
    if not files:
        raise FileNotFoundError(f"No snapshots found in {scans_dir}")
    return load_snapshot(files[-1]), files[-1]


def find(snapshot, name):
    """First object in the snapshot with this exact name, or None."""
    for obj in snapshot:
        if obj["name"] == name:
            return obj
    return None


def filter_by_prefix(snapshot, prefix):
    return [obj for obj in snapshot if obj["name"] and obj["name"].startswith(prefix)]


def is_root(obj):
    return obj["parentInstanceID"] in (0, None)


def has_mesh(obj):
    return obj["bounds_center"] is not None


def find_objects_with_mesh(snapshot):
    """Every object (any hierarchy level) that has real geometry --
    used for spatial checks like adjacency, where non-visual objects
    (lights, cameras, empty group containers) aren't relevant."""
    return [o for o in snapshot if has_mesh(o)]


def find_compound_objects(snapshot):
    """
    Generic, name-free definition of 'compound object': a root-level
    object that has BOTH its own mesh AND children. This is exactly
    what a compound object structurally IS -- a parent with geometry,
    made of sub-parts -- derived only from parentInstanceID,
    childCount, and bounds data already in the snapshot. No object
    names are read anywhere in this function, so it applies to any
    scene, not just this one.
    """
    return [o for o in snapshot if is_root(o) and has_mesh(o) and o["childCount"] > 0]


def children_of(snapshot, parent_obj):
    """All objects whose parentInstanceID matches parent_obj's instanceID."""
    return [obj for obj in snapshot if obj["parentInstanceID"] == parent_obj["instanceID"]]


# --- Geometry helpers ----------------------------------------------------

def _vec(d):
    return (d["x"], d["y"], d["z"])


def center_distance(obj_a, obj_b):
    """Straight-line distance between two objects' Transform positions
    (pivot to pivot -- not face-to-face)."""
    ax, ay, az = _vec(obj_a["position"])
    bx, by, bz = _vec(obj_b["position"])
    return math.sqrt((ax - bx) ** 2 + (ay - by) ** 2 + (az - bz) ** 2)


def aabb_gap(obj_a, obj_b):
    """
    Approximate gap between two objects' world-space axis-aligned
    bounding boxes (from MeshRenderer bounds). Returns 0.0 if the
    boxes overlap/touch, otherwise the distance between their nearest
    faces along each axis, combined. This is a real face-to-face
    measure (uses actual size), not a center-to-center guess -- but
    it's still an AXIS-ALIGNED approximation: for a rotated object
    (like conv_2) the true oriented box is tighter than its AABB, so
    this can slightly overstate the gap for rotated objects.
    Returns None if either object has no bounds data.
    """
    if obj_a["bounds_center"] is None or obj_b["bounds_center"] is None:
        return None

    ac, asz = _vec(obj_a["bounds_center"]), _vec(obj_a["bounds_size"])
    bc, bsz = _vec(obj_b["bounds_center"]), _vec(obj_b["bounds_size"])

    axis_gaps = []
    for i in range(3):
        a_min, a_max = ac[i] - asz[i] / 2, ac[i] + asz[i] / 2
        b_min, b_max = bc[i] - bsz[i] / 2, bc[i] + bsz[i] / 2
        gap = max(0.0, max(a_min, b_min) - min(a_max, b_max))
        axis_gaps.append(gap)

    return math.sqrt(sum(g ** 2 for g in axis_gaps))


def overlap_depth(obj_a, obj_b):
    """
    True 3D interpenetration depth between two objects' world AABBs --
    NOT the same thing as aabb_gap()==0. Surface contact (a leg
    resting exactly on the floor, a child touching its parent) has
    zero overlap on the touching axis even though the objects'
    footprints may fully overlap on the OTHER two axes -- that's
    legitimate contact, not a collision. A real collision requires
    genuine positive overlap on ALL THREE axes simultaneously.

    Returns the penetration depth (positive = objects are actually
    interpenetrating; 0.0 = touching or separated, not a violation).
    Returns None if either object has no bounds data.
    """
    if obj_a["bounds_center"] is None or obj_b["bounds_center"] is None:
        return None

    ac, asz = _vec(obj_a["bounds_center"]), _vec(obj_a["bounds_size"])
    bc, bsz = _vec(obj_b["bounds_center"]), _vec(obj_b["bounds_size"])

    axis_overlaps = []
    for i in range(3):
        a_min, a_max = ac[i] - asz[i] / 2, ac[i] + asz[i] / 2
        b_min, b_max = bc[i] - bsz[i] / 2, bc[i] + bsz[i] / 2
        overlap = min(a_max, b_max) - max(a_min, b_min)
        axis_overlaps.append(overlap)

    # Real 3D interpenetration only exists if EVERY axis has positive
    # overlap. If any axis is <=0 (separated or exactly touching),
    # the boxes don't actually interpenetrate in 3D -- that's contact
    # or a gap, not a collision.
    if all(o > 0 for o in axis_overlaps):
        return min(axis_overlaps)
    return 0.0


def is_parent_child(obj_a, obj_b):
    """True if either object is the direct parent of the other."""
    return (obj_a["parentInstanceID"] == obj_b["instanceID"] or
            obj_b["parentInstanceID"] == obj_a["instanceID"])


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _normalize(v):
    mag = math.sqrt(_dot(v, v))
    if mag < 1e-9:
        return None
    return (v[0] / mag, v[1] / mag, v[2] / mag)


def get_obb(obj):
    """
    Builds an ORIENTED bounding box for an object -- its center, its
    actual right/up/forward axes (Unity's own computed vectors, so
    this is correct for any rotation), and its true half-extents.

    Half-extent source depends on rotation:
    - UNROTATED objects (or negligibly rotated) use world bounds_size
      directly. This is always correct regardless of parent scaling,
      because Unity's MeshRenderer.bounds already resolves the full
      parent-chain scale for you -- confirmed by real data where a
      leg parented under a conveyor with local_scale.y=0.1 itself
      reported local_scale.y=9.5 (relative to ITS parent, not world),
      and only 0.1 x 9.5 = 0.95 matched the real world size. Using
      local_bounds_size x local_scale (the object's own scale only,
      ignoring parent scale) was silently wrong by exactly the
      parent's scale factor for any parented, non-unit-scaled object.
    - ROTATED objects fall back to local_bounds_size x local_scale
      (rotation-invariant, but inherits the parent-scale-compounding
      caveat above -- a known limitation for rotated objects nested
      under a non-unit-scaled parent, not hit by anything in the
      current scenes since only conv_2 rotates and it's unparented).

    Returns None if required fields are missing.
    """
    required = ("bounds_center", "right", "up", "forward", "local_bounds_size", "local_scale", "rotation_euler")
    if any(obj.get(k) is None for k in required):
        return None

    center = _vec(obj["bounds_center"])
    right, up, forward = _vec(obj["right"]), _vec(obj["up"]), _vec(obj["forward"])

    rx, ry, rz = _vec(obj["rotation_euler"])
    is_unrotated = all(abs(a) < 0.5 or abs(a - 360) < 0.5 for a in (rx, ry, rz))

    min_half_extent = 0.0005  # guards against near-zero-thickness objects like Floor

    if is_unrotated and obj.get("bounds_size") is not None:
        wx, wy, wz = _vec(obj["bounds_size"])
        half_extents = (max(wx / 2, min_half_extent), max(wy / 2, min_half_extent), max(wz / 2, min_half_extent))
    else:
        bx, by, bz = _vec(obj["local_bounds_size"])
        lx, ly, lz = _vec(obj["local_scale"])
        half_extents = (
            max(bx * lx / 2, min_half_extent),
            max(by * ly / 2, min_half_extent),
            max(bz * lz / 2, min_half_extent),
        )

    axes = (right, up, forward)
    return center, axes, half_extents


def obb_overlap_depth(obj_a, obj_b):
    """
    Real 3D oriented-box overlap test (Separating Axis Theorem) --
    catches genuine penetration in ALL cases, including two
    equal-cross-section boxes sliding into each other along one axis
    (e.g. conv_A/conv_B overlapping lengthwise) -- the corner-only
    test (_obb_corners/_point_in_obb, kept below for reference) misses
    this case entirely, since neither box's corners actually poke
    through the other box's boundary on every axis simultaneously
    when the cross-sections match.

    Tests all 15 potential separating axes (each box's own 3 axes,
    plus the 9 cross products between every pair of axes from A and
    B) -- if any one of them separates the boxes, they don't overlap
    at all (returns 0.0). If none separate them, the boxes truly
    overlap, and the return value is the minimum penetration depth
    across every tested axis.

    The earlier numerical blowup on near-zero-thickness objects (like
    Floor) is fixed at the source in get_obb(), which now clamps
    half-extents to a small minimum rather than letting them reach
    numerically unstable near-zero values.

    Returns None if either object lacks the data needed to build an OBB.
    """
    obb_a, obb_b = get_obb(obj_a), get_obb(obj_b)
    if obb_a is None or obb_b is None:
        return None

    center_a, axes_a, extents_a = obb_a
    center_b, axes_b, extents_b = obb_b
    center_diff = _sub(center_b, center_a)

    candidate_axes = list(axes_a) + list(axes_b)
    for axis_a in axes_a:
        for axis_b in axes_b:
            cross_axis = _normalize(_cross(axis_a, axis_b))
            if cross_axis is not None:
                candidate_axes.append(cross_axis)

    min_overlap = None
    for axis in candidate_axes:
        axis_n = _normalize(axis)
        if axis_n is None:
            continue

        projected_extent_a = sum(extents_a[i] * abs(_dot(axes_a[i], axis_n)) for i in range(3))
        projected_extent_b = sum(extents_b[i] * abs(_dot(axes_b[i], axis_n)) for i in range(3))
        projected_center_dist = abs(_dot(center_diff, axis_n))

        overlap_on_this_axis = projected_extent_a + projected_extent_b - projected_center_dist
        if overlap_on_this_axis <= 0:
            return 0.0  # a separating axis exists -- boxes do not overlap at all

        if min_overlap is None or overlap_on_this_axis < min_overlap:
            min_overlap = overlap_on_this_axis

    return min_overlap if min_overlap is not None else 0.0


def _obb_corners(obb):
    """The 8 real corner points of an oriented box in world space,
    using its center, its actual rotated axes, and its half-extents."""
    center, axes, half_extents = obb
    corners = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                offset = tuple(
                    sx * half_extents[0] * axes[0][i] +
                    sy * half_extents[1] * axes[1][i] +
                    sz * half_extents[2] * axes[2][i]
                    for i in range(3)
                )
                corners.append((center[0] + offset[0], center[1] + offset[1], center[2] + offset[2]))
    return corners


def _point_in_obb(point, obb, epsilon):
    """
    Whether a world-space point sits truly INSIDE a box -- not just on
    its surface. Converts the point into the box's own local frame
    (project onto its right/up/forward axes) and checks it's within
    half-extent minus epsilon on every axis. Subtracting epsilon means
    a point exactly on the boundary (surface contact/touching) does
    NOT count as inside -- only genuine penetration does.
    """
    center, axes, half_extents = obb
    diff = _sub(point, center)
    local = tuple(_dot(diff, axes[i]) for i in range(3))
    return all(abs(local[i]) <= half_extents[i] - epsilon for i in range(3))


def obb_collision(obj_a, obj_b, epsilon=1e-4):
    """
    NOTE: kept for reference, NOT used by collision_check() -- this
    corner-only test misses real overlaps between equal/larger
    cross-section boxes sliding into each other (proven on
    conv_A/conv_B: neither box's corners poke through the other's
    full boundary even though genuine Z-axis overlap exists). Use
    obb_overlap_depth() instead, which correctly handles this case.

    Returns True if genuine interpenetration exists, False if the
    boxes are only touching or separated. Returns None if either
    object lacks the data needed to build an OBB.
    """
    obb_a, obb_b = get_obb(obj_a), get_obb(obj_b)
    if obb_a is None or obb_b is None:
        return None

    for corner in _obb_corners(obb_a):
        if _point_in_obb(corner, obb_b, epsilon):
            return True
    for corner in _obb_corners(obb_b):
        if _point_in_obb(corner, obb_a, epsilon):
            return True
    return False


def collision_check(snapshot, names=None, epsilon=1e-4):
    """
    Flags every pair of objects with genuine 3D interpenetration,
    using the OBB (rotation-aware) corner-containment test -- excludes
    direct parent/child pairs, since a child legitimately touches/rests
    against its own parent and that is not a collision.

    names: restrict the check to this list of object names, or None
    to check every meshed object in the snapshot.

    Returns [(name_a, name_b, depth), ...] -- empty list means clean.
    """
    if names is None:
        objs = find_objects_with_mesh(snapshot)
    else:
        objs = [find(snapshot, n) for n in names]
        objs = [o for o in objs if o is not None]

    violations = []
    for i in range(len(objs)):
        for j in range(i + 1, len(objs)):
            obj_a, obj_b = objs[i], objs[j]
            if is_parent_child(obj_a, obj_b):
                continue
            depth = obb_overlap_depth(obj_a, obj_b)
            if depth is not None and depth > epsilon:
                violations.append((obj_a["name"], obj_b["name"], depth))

    return violations


def curved_construction_check(snapshot, declared_curved_names):
    """
    For every object DECLARED as having a curved centerline (a real
    design intent, not something inferable from bounding-box geometry
    alone -- a curve and a straight segment can have similarly-shaped
    AABBs), checks whether it was actually built with a ProBuilderMesh
    component. A curved segment built as a naive box (or chain of
    straight boxes) will look geometrically plausible in isolation but
    won't actually be smooth -- this is a construction-METHOD check,
    not a geometry check.

    Returns a list of names that are declared curved but missing
    ProBuilderMesh -- empty list means all declared-curved objects are
    correctly built.
    """
    violations = []
    for name in declared_curved_names:
        obj = find(snapshot, name)
        if obj is None:
            continue
        if not obj.get("has_probuilder", False):
            violations.append(name)
    return violations


def detect_floor(snapshot):
    """
    Generically identifies the floor -- no name matching. A floor is
    the object with the largest horizontal footprint (X x Z, since Y
    is Unity's up-axis) combined with being thin vertically (small Y
    extent) -- flat and wide, exactly what a floor structurally is.
    Uses world bounds_size (floor is typically unrotated, so the AABB
    is accurate here). Returns the object dict, or None if nothing
    with mesh data exists.
    """
    candidates = find_objects_with_mesh(snapshot)
    scored = []
    for obj in candidates:
        w, h, d = _vec(obj["bounds_size"])
        footprint = w * d
        if footprint <= 0:
            continue
        # Reward large footprint, penalize thickness -- a small
        # epsilon in the denominator avoids divide-by-zero for a
        # perfectly flat (zero-thickness) plane.
        score = footprint / (h + 1e-6)
        scored.append((obj, score))

    if not scored:
        return None
    return max(scored, key=lambda pair: pair[1])[0]


def build_contact_graph(snapshot, touch_epsilon=0.01):
    """
    Builds an undirected graph over every meshed object: an edge
    exists between two objects if they're touching (aabb_gap <=
    touch_epsilon) OR are in a direct parent/child relationship (even
    if slightly embedded rather than exactly touching, e.g. a leg a
    few mm into the floor -- see the earlier collision-threshold
    discussion). Returns (graph, id_to_name) where graph maps
    instanceID -> set of connected instanceIDs.
    """
    objs = find_objects_with_mesh(snapshot)
    ids = [o["instanceID"] for o in objs]
    graph = {i: set() for i in ids}
    id_to_name = {o["instanceID"]: o["name"] for o in objs}

    for i in range(len(objs)):
        for j in range(i + 1, len(objs)):
            obj_a, obj_b = objs[i], objs[j]
            id_a, id_b = obj_a["instanceID"], obj_b["instanceID"]

            connected = is_parent_child(obj_a, obj_b)
            if not connected:
                gap = aabb_gap(obj_a, obj_b)
                connected = gap is not None and gap <= touch_epsilon

            if connected:
                graph[id_a].add(id_b)
                graph[id_b].add(id_a)

    return graph, id_to_name


def floor_connectivity_check(snapshot, touch_epsilon=0.01):
    """
    Detects the floor, then checks whether every other meshed object
    is reachable from it through the contact graph (directly touching,
    or connected via a chain of touches/parent-child links). Anything
    NOT reachable is a floating, structurally disconnected object --
    a distinct failure mode from collision or misalignment: not "in
    the wrong place," but "not actually attached to anything."

    Returns (floor_name, disconnected_names) -- empty
    disconnected_names means everything is properly grounded.
    Returns (None, []) if no floor could be detected.
    """
    floor = detect_floor(snapshot)
    if floor is None:
        return None, []

    graph, id_to_name = build_contact_graph(snapshot, touch_epsilon)

    visited = set()
    stack = [floor["instanceID"]]
    while stack:
        current = stack.pop()
        if current in visited:
            continue
        visited.add(current)
        for neighbor in graph.get(current, []):
            if neighbor not in visited:
                stack.append(neighbor)

    all_ids = set(graph.keys())
    disconnected_ids = all_ids - visited
    disconnected_names = [id_to_name[i] for i in disconnected_ids]
    return floor["name"], disconnected_names


def top_surface_height(obj):
    """Y of the object's top face, using its world bounds. Returns
    None if the object has no bounds data."""
    if obj["bounds_center"] is None:
        return None
    return obj["bounds_center"]["y"] + obj["bounds_size"]["y"] / 2


# --- Constraint checks ---------------------------------------------------

def pairwise_gaps(snapshot, names):
    """
    Computes aabb_gap for every pair among `names` and returns them
    sorted ascending (closest pairs first). This is the full distance
    matrix in list form -- adjacency_candidates() then picks out the
    statistical outliers from this same data.
    """
    objs = [find(snapshot, n) for n in names]
    objs = [o for o in objs if o is not None]

    pairs = []
    for i in range(len(objs)):
        for j in range(i + 1, len(objs)):
            gap = aabb_gap(objs[i], objs[j])
            if gap is not None:
                pairs.append((objs[i]["name"], objs[j]["name"], gap))

    return sorted(pairs, key=lambda p: p[2])


def adjacency_candidates(snapshot, names, z_thresh=-1.0):
    """
    Flags pairs from pairwise_gaps() whose gap is a statistical LOW
    outlier (more than abs(z_thresh) standard deviations below the
    mean gap) -- candidate "these two are probably connected" pairs,
    inferred from geometry alone.
    """
    pairs = pairwise_gaps(snapshot, names)
    if len(pairs) < 2:
        return []

    gaps = [p[2] for p in pairs]
    mean = sum(gaps) / len(gaps)
    variance = sum((g - mean) ** 2 for g in gaps) / len(gaps)
    std = math.sqrt(variance)

    threshold = mean + z_thresh * std
    return [p for p in pairs if p[2] <= threshold]


def connector_gap_check(snapshot, name_a, name_b, max_gap=0.05):
    """
    Checks whether two declared-adjacent objects are actually within
    max_gap of touching. Returns (ok, measured_gap).
    """
    obj_a, obj_b = find(snapshot, name_a), find(snapshot, name_b)
    if obj_a is None or obj_b is None:
        return False, None
    gap = aabb_gap(obj_a, obj_b)
    if gap is None:
        return False, None
    return gap <= max_gap, gap


def height_consistency_check(snapshot, names, tolerance=0.05):
    """
    Checks that every named object's TOP SURFACE sits at the same Y.
    Returns a list of (name, height, delta_from_mean) for objects
    that violate tolerance -- empty list means all consistent.
    """
    heights = []
    for name in names:
        obj = find(snapshot, name)
        if obj is None:
            continue
        h = top_surface_height(obj)
        if h is not None:
            heights.append((name, h))

    if len(heights) < 2:
        return []

    mean_h = sum(h for _, h in heights) / len(heights)
    violations = []
    for name, h in heights:
        delta = h - mean_h
        if abs(delta) > tolerance:
            violations.append((name, h, delta))
    return violations


def child_count_check(snapshot, parent_name, expected_count):
    """
    Returns (ok, actual_count) -- whether parent_name has exactly
    expected_count children in the snapshot. expected_count must come
    from somewhere real: your own declared design intent, not a
    guessed literal.
    """
    parent = find(snapshot, parent_name)
    if parent is None:
        return False, None
    actual = len(children_of(snapshot, parent))
    return actual == expected_count, actual


def sibling_count_consistency_check(snapshot, parent_names):
    """
    Compares child COUNT across a group of same-role parents against
    each other, not against any hardcoded number -- flags whichever
    ones don't match the majority. This is how to check "does every
    conveyor have the same number of legs" without knowing or
    assuming what that number should be; it only requires that
    same-role objects agree with each other.
    Returns a list of (parent_name, count, majority_count) for
    outliers -- empty list if all parents agree.
    """
    counts = {}
    for name in parent_names:
        parent = find(snapshot, name)
        if parent is None:
            continue
        counts[name] = len(children_of(snapshot, parent))

    if len(counts) < 2:
        return []

    values = list(counts.values())
    majority_count = max(set(values), key=values.count)

    return [(name, c, majority_count) for name, c in counts.items() if c != majority_count]


def group_rigidity_check(before_snapshot, after_snapshot, parent_name, tolerance=0.02):
    """
    Compares a parent's children BEFORE and AFTER some operation.
    For each child, computes its offset vector from the parent's
    center in both snapshots. If a child's offset changed by more
    than `tolerance`, it did NOT move rigidly with the parent -- this
    is the actual test for "did resize/rotate/move apply to the whole
    compound object, or only part of it."
    Returns a list of (child_name, offset_delta) violations.
    """
    parent_before = find(before_snapshot, parent_name)
    parent_after = find(after_snapshot, parent_name)
    if parent_before is None or parent_after is None:
        return None

    children_before = {c["name"]: c for c in children_of(before_snapshot, parent_before)}
    children_after = {c["name"]: c for c in children_of(after_snapshot, parent_after)}

    pb = _vec(parent_before["position"])
    pa = _vec(parent_after["position"])

    violations = []
    for name, cb in children_before.items():
        ca = children_after.get(name)
        if ca is None:
            violations.append((name, "MISSING_AFTER"))
            continue

        offset_before = tuple(c - p for c, p in zip(_vec(cb["position"]), pb))
        offset_after = tuple(c - p for c, p in zip(_vec(ca["position"]), pa))
        delta = math.sqrt(sum((b - a) ** 2 for b, a in zip(offset_before, offset_after)))

        if delta > tolerance:
            violations.append((name, delta))

    return violations


def _volume(obj):
    """Volume from LOCAL BOUNDS SIZE combined with LOCAL SCALE,
    multiplied together per axis. Neither alone is sufficient:
    - local_bounds_size alone is wrong for scaled primitives (conv_1,
      conv_3, every leg): it reports the mesh's base/unscaled size in
      its own local space, completely ignoring the transform's scale
      that actually shrinks/stretches it to real size -- confirmed by
      real data where a tiny leg's local_bounds_size read as if it
      were still a full-sized unit cylinder, making it look bigger
      than conv_2 itself.
    - local_scale alone is wrong for custom/ProBuilder meshes like
      conv_2, whose real size is baked into mesh vertices rather than
      expressed via transform scale (its local_scale reads 1,1,1
      despite being the largest object in the scene).
    Multiplying the two together gives the correct real-world size in
    both cases: for scaled primitives, base_size x scale = true size;
    for baked meshes, base_size x 1 = base_size (already correct)."""
    if obj.get("local_bounds_size") is None or obj.get("local_scale") is None:
        return None
    bx, by, bz = _vec(obj["local_bounds_size"])
    lx, ly, lz = _vec(obj["local_scale"])
    return (bx * lx) * (by * ly) * (bz * lz)


def propose_reparenting(snapshot, gap_tolerance=0.01, size_ratio_threshold=3.0):
    """
    Proposes parent assignments for root-level, currently-unparented
    objects that are geometrically touching something -- catches the
    exact failure mode of "legs were created and placed correctly,
    but never actually parented."

    Two safeguards, both required before a proposal is made:

    1. SIZE RATIO: a candidate parent must be at least
       size_ratio_threshold times larger by volume than the candidate
       child. Proximity alone isn't enough -- conv_1 and conv_2 are
       touching each other (gap ~0) but are peers, not parent/part;
       size is what actually distinguishes "this is a sub-part of
       that" from "these are two independent assemblies that happen
       to connect."

    2. NO AMBIGUITY: if an object is touching more than one
       size-valid candidate parent, or touching none, it is NOT
       assigned -- it's reported as unresolved instead. A single
       child is never proposed for two different parents, and a
       guess is never made when the evidence doesn't clearly point
       to one answer.

    Only considers root-level objects (parentInstanceID == 0/None) as
    both candidate children and candidate parents -- an object that's
    already correctly parented elsewhere is left alone. The FLOOR is
    excluded entirely from both roles: it should never be proposed as
    a child (nothing is bigger than it to be its parent, and it isn't
    a sub-part of anything) and never as a parent (the floor is the
    ground-truth anchor everything rests on, not a container for
    legs/objects to be reparented into -- even though it's often the
    largest touching candidate, that's a coincidence of size, not a
    real structural relationship).

    Returns: (proposals, unresolved)
      proposals: list of (child_name, parent_name, gap, size_ratio)
      unresolved: list of (child_name, candidate_names, reason) for
                  anything touching zero or 2+ valid candidates
    """
    floor = detect_floor(snapshot)
    floor_id = floor["instanceID"] if floor else None
    roots = [o for o in snapshot if is_root(o) and has_mesh(o) and o["instanceID"] != floor_id]

    proposals = []
    unresolved = []

    for obj in roots:
        obj_vol = _volume(obj)
        if obj_vol is None or obj_vol == 0:
            continue

        candidates = []
        for other in roots:
            if other["instanceID"] == obj["instanceID"]:
                continue
            other_vol = _volume(other)
            if other_vol is None or other_vol == 0:
                continue

            gap = aabb_gap(obj, other)
            if gap is None or gap > gap_tolerance:
                continue

            ratio = other_vol / obj_vol
            if ratio >= size_ratio_threshold:
                candidates.append((other["name"], gap, ratio))

        if len(candidates) == 1:
            parent_name, gap, ratio = candidates[0]
            proposals.append((obj["name"], parent_name, gap, ratio))
        elif len(candidates) == 0:
            pass  # not touching anything that qualifies as a parent -- fine, not every object is a child
        else:
            names = [c[0] for c in candidates]
            unresolved.append((obj["name"], names, f"touches {len(candidates)} valid-size candidates: {names}"))

    return proposals, unresolved


def propose_reparenting_with_mover_priority(snapshot, mover_touched_names, mover_instance_ids=None,
                                             gap_tolerance=0.01, size_ratio_threshold=3.0):
    """
    Mover-aware version of propose_reparenting(). Requires track_play.py
    to have already run so mover_touched_names (from
    contacts_over_time's ever_contacted set) and mover_instance_ids
    (from detect_movers_from_trace) are known -- this is why track_play
    now runs BEFORE this function, not after.

    Two rules layered on top of the original size+touching logic:

    1. The mover itself is NEVER a candidate child (or parent) --
       excluded from consideration entirely. A moving object at rest
       against a conveyor is not a structural sub-part of it, even
       though it looks geometrically identical to one (small object
       touching something bigger) -- this is exactly the false
       positive seen with 'Box' being proposed as conv_A's child.

    2. Contact with the mover OVERRIDES the size-ratio rule. If
       object X is directly touched by the mover, X can never be
       classified as a child of anything it touches (protected,
       regardless of size), AND X automatically qualifies as a valid
       parent for anything touching X (regardless of whether X is
       actually bigger) -- e.g. small rollers that the mover directly
       rides on stay "anchor" status even against a much larger
       supporting frame; the frame becomes the roller's child instead
       of the reverse, because contact-with-mover indicates functional
       importance that plain size does not capture.
       Objects untouched by the mover fall back to the original
       size-ratio rule unchanged.

    3. The FLOOR is also excluded entirely, same reasoning as
       propose_reparenting() -- it should never be a candidate child
       or parent, even though rule 2 above would otherwise make it a
       very tempting "always valid" parent (since almost everything
       touches the floor at some point). This is a hard exclusion,
       not something that has to wait for rule 2's mover-contact
       logic to happen to route around it.

    Returns (proposals, unresolved) -- same shape as propose_reparenting().
    """
    mover_instance_ids = mover_instance_ids or set()
    floor = detect_floor(snapshot)
    floor_id = floor["instanceID"] if floor else None
    excluded_ids = mover_instance_ids | ({floor_id} if floor_id is not None else set())
    roots = [o for o in snapshot
             if is_root(o) and has_mesh(o) and o["instanceID"] not in excluded_ids]

    proposals = []
    unresolved = []

    for obj in roots:
        if obj["name"] in mover_touched_names:
            continue  # rule 1: mover-touched objects are never proposed as a child

        obj_vol = _volume(obj)
        candidates = []

        for other in roots:
            if other["instanceID"] == obj["instanceID"]:
                continue
            gap = aabb_gap(obj, other)
            if gap is None or gap > gap_tolerance:
                continue

            if other["name"] in mover_touched_names:
                # rule 2: mover-contact overrides size -- valid parent
                # candidate regardless of relative size
                candidates.append((other["name"], gap, "mover_contact_priority"))
                continue

            other_vol = _volume(other)
            if obj_vol and other_vol and obj_vol > 0 and other_vol / obj_vol >= size_ratio_threshold:
                candidates.append((other["name"], gap, f"size_ratio_{other_vol/obj_vol:.1f}x"))

        if len(candidates) == 1:
            proposals.append((obj["name"], *candidates[0]))
        elif len(candidates) == 0:
            pass
        else:
            names = [c[0] for c in candidates]
            unresolved.append((obj["name"], names, f"touches {len(candidates)} valid candidates: {names}"))

    return proposals, unresolved


def propose_reparenting_stage2(snapshot, stage1_proposals, moving_object_path_points,
                                gap_tolerance=0.01, path_contact_tolerance=0.05):
    """
    STAGE 2 -- runs only on objects Stage 1 (propose_reparenting)
    left unresolved or unassigned. Handles singleton attachments that
    Stage 1's "small + repeated" evidence can't catch (a single
    gearbox/motor/sensor bracket -- not necessarily small, not
    repeated, so no size-ratio+multiplicity signal exists for it).

    Rule: an unassigned root object gets proposed as a child of
    parent P if it's touching (gap <= gap_tolerance) something ALREADY
    confirmed to belong to P by Stage 1 -- either P itself, or one of
    P's Stage-1-confirmed children. This is deliberately NOT "touches
    the moving object's path" directly; it's anchored to Stage 1's
    already-validated structure, which is a safer signal and avoids
    depending on the moving object's path being itself already
    correct (which hasn't been validated yet at this point).

    moving_object_path_points is accepted but only used as a
    LAST-RESORT tiebreaker (see below) -- it is not the primary
    signal, precisely because the path is unvalidated data.

    Same ambiguity rule as Stage 1: touching confirmed structure
    belonging to more than one parent -> unresolved, never guessed.

    Returns: (proposals, unresolved) -- same shape as Stage 1.
    """
    # Build the set of "confirmed structure" per parent from Stage 1.
    confirmed_by_parent = {}
    for child_name, parent_name, _, _ in stage1_proposals:
        confirmed_by_parent.setdefault(parent_name, set()).add(child_name)
    for parent_name in confirmed_by_parent:
        confirmed_by_parent[parent_name].add(parent_name)  # the parent itself counts as its own structure

    already_assigned = {c for c, _, _, _ in stage1_proposals}
    roots = [o for o in snapshot if is_root(o) and has_mesh(o)]
    unassigned = [o for o in roots if o["name"] not in already_assigned
                  and o["name"] not in confirmed_by_parent]

    proposals = []
    unresolved = []

    for obj in unassigned:
        touched_parents = set()
        for parent_name, structure_names in confirmed_by_parent.items():
            for struct_name in structure_names:
                struct_obj = find(snapshot, struct_name)
                if struct_obj is None:
                    continue
                gap = aabb_gap(obj, struct_obj)
                if gap is not None and gap <= gap_tolerance:
                    touched_parents.add(parent_name)
                    break

        if len(touched_parents) == 1:
            proposals.append((obj["name"], next(iter(touched_parents)), "stage2_structural_contact"))
        elif len(touched_parents) == 0:
            unresolved.append((obj["name"], "touches no Stage-1-confirmed structure"))
        else:
            unresolved.append((obj["name"], f"touches confirmed structure of {len(touched_parents)} different parents: {sorted(touched_parents)}"))

    return proposals, unresolved


# --- Play-mode trace analysis --------------------------------------------

def load_playtrace(path):
    with open(path) as f:
        return json.load(f)


def load_latest_playtrace():
    scans_dir = Path(__file__).parent.parent / "data" / "scans"
    files = sorted(scans_dir.glob("playtrace_*.json"))
    if not files:
        raise FileNotFoundError(f"No playtraces found in {scans_dir}")
    return load_playtrace(files[-1]), files[-1]


def detect_movers_from_trace(playtrace, epsilon=0.01):
    """
    Compares each object's position in the FIRST vs LAST sample of a
    playtrace. Anything that moved more than epsilon is a mover --
    the same idea as detect_movers.py's two-snapshot diff, just using
    a track_play.py dataset that also has everything in between.
    Returns a list of object metadata dicts (from playtrace["objects"]).
    """
    samples = playtrace["samples"]
    if len(samples) < 2:
        return []
    first, last = samples[0], samples[-1]

    movers = []
    for obj in playtrace["objects"]:
        key = str(obj["instanceID"])
        p0 = first["positions"].get(key)
        p1 = last["positions"].get(key)
        if p0 is None or p1 is None:
            continue
        d = math.sqrt((p0["x"] - p1["x"]) ** 2 + (p0["y"] - p1["y"]) ** 2 + (p0["z"] - p1["z"]) ** 2)
        if d > epsilon:
            movers.append(obj)
    return movers


def _gap_from_center_size(c1, s1, c2, s2):
    """Same AABB-gap math as aabb_gap(), but taking raw center/size
    dicts directly (playtrace samples aren't wrapped in the same
    object shape as a static snapshot)."""
    axis_gaps = []
    for k in ("x", "y", "z"):
        a_min, a_max = c1[k] - s1[k] / 2, c1[k] + s1[k] / 2
        b_min, b_max = c2[k] - s2[k] / 2, c2[k] + s2[k] / 2
        gap = max(0.0, max(a_min, b_min) - min(a_max, b_max))
        axis_gaps.append(gap)
    return math.sqrt(sum(g ** 2 for g in axis_gaps))


def contacts_over_time(playtrace, mover_instance_id, tolerance=0.02, candidate_instance_ids=None):
    """
    For a given mover, checks EVERY sample in the playtrace for
    contact (gap <= tolerance) against every candidate object.

    APPROXIMATIONS worth knowing:
    - Uses each object's STATIC bounds_size (captured once, at trace
      start) combined with its per-sample position as an approximate
      moving AABB. For a mover that rotates significantly during the
      trace (StartBox's rotation data shows real tipping), its true
      swept footprint can differ from this axis-aligned approximation
      -- this can under- or over-report contact for a tipped object.
    - Treats each object's position as its AABB center. This matched
      exactly for every object checked in this scene's actual
      MeshRenderer data, but isn't guaranteed for a mesh with an
      off-center pivot.

    Returns:
      contacts_per_sample: list of (t, [candidate names in contact])
      ever_contacted: set of candidate names touched at ANY sample
    """
    objects_by_id = {o["instanceID"]: o for o in playtrace["objects"]}
    mover_meta = objects_by_id.get(mover_instance_id)
    if mover_meta is None or mover_meta["bounds_size"] is None:
        raise ValueError(f"Mover {mover_instance_id} has no bounds_size -- cannot compute contact")
    mover_size = mover_meta["bounds_size"]
    mover_key = str(mover_instance_id)

    if candidate_instance_ids is None:
        candidate_instance_ids = [o["instanceID"] for o in playtrace["objects"]
                                   if o["instanceID"] != mover_instance_id and o["bounds_size"] is not None]

    contacts_per_sample = []
    ever_contacted = set()

    for sample in playtrace["samples"]:
        mover_pos = sample["positions"].get(mover_key)
        in_contact = []
        if mover_pos is not None:
            for cand_id in candidate_instance_ids:
                cand_meta = objects_by_id[cand_id]
                cand_pos = sample["positions"].get(str(cand_id))
                if cand_pos is None:
                    continue
                gap = _gap_from_center_size(mover_pos, mover_size, cand_pos, cand_meta["bounds_size"])
                if gap <= tolerance:
                    in_contact.append(cand_meta["name"])
                    ever_contacted.add(cand_meta["name"])
        contacts_per_sample.append((sample["t"], in_contact))

    return contacts_per_sample, ever_contacted


if __name__ == "__main__":
    snapshot, path = load_latest_snapshot()
    print(f"Loaded {len(snapshot)} objects from {path.name}\n")

    compound_objects = find_compound_objects(snapshot)
    compound_names = [o["name"] for o in compound_objects]
    print(f"Compound objects found (root + mesh + children, no name filtering): {compound_names}\n")

    print("--- Pairwise gap matrix (compound objects only, closest first) ---")
    all_pairs = pairwise_gaps(snapshot, compound_names)
    for a, b, gap in all_pairs:
        print(f"  {a} <-> {b}: gap={gap:.4f}")

    print("\n--- Objects that appear CONNECTED (statistical low-outlier gaps) ---")
    connected = adjacency_candidates(snapshot, compound_names)
    for a, b, gap in connected:
        print(f"  {a} <-> {b}: gap={gap:.4f}")

    print("\n--- Height consistency (top surface Y) across compound objects ---")
    violations = height_consistency_check(snapshot, compound_names)
    if violations:
        for name, h, delta in violations:
            print(f"  VIOLATION: {name} top={h:.4f} (delta from mean: {delta:+.4f})")
    else:
        print("  all consistent")

    print("\n--- Child count consistency across compound objects (no hardcoded number) ---")
    outliers = sibling_count_consistency_check(snapshot, compound_names)
    if outliers:
        for name, count, majority in outliers:
            print(f"  OUTLIER: {name} has {count} children (majority across group: {majority})")
    else:
        print("  all consistent")

    print("\n--- Connector gap check (declared pairs, edge-to-edge distance) ---")
    declared_pairs = [("conv_A", "conv_B"), ("conv_B", "conv_C")]
    for name_a, name_b in declared_pairs:
        ok, gap = connector_gap_check(snapshot, name_a, name_b, max_gap=0.05)
        if gap is None:
            print(f"  {name_a} <-> {name_b}: could not compute (object not found in this snapshot)")
            continue
        status = "OK" if ok else "FAIL"
        print(f"  {name_a} <-> {name_b}: gap={gap:.4f} [{status}, max_gap=0.05]")

    print("\n--- Collision check (true 3D interpenetration, excludes parent/child) ---")
    collisions = collision_check(snapshot)
    if collisions:
        for name_a, name_b, depth in collisions:
            print(f"  COLLISION: {name_a} <-> {name_b} (penetration depth={depth:.4f})")
    else:
        print("  none")

    print("\n--- Floor detection + connectivity check ---")
    floor_name, disconnected = floor_connectivity_check(snapshot)
    if floor_name is None:
        print("  no floor detected")
    else:
        print(f"  detected floor: {floor_name}")
        if disconnected:
            print(f"  DISCONNECTED (not reachable from floor): {disconnected}")
        else:
            print("  everything is connected to the floor")

    print("\n=== Play-trace contact analysis ===")
    try:
        playtrace, pt_path = load_latest_playtrace()
        print(f"Loaded {pt_path.name}\n")

        movers = detect_movers_from_trace(playtrace)
        print(f"Detected movers: {[m['name'] for m in movers]}\n")

        mover_ids = set()
        touched_names = set()

        for mover in movers:
            if mover["bounds_size"] is None:
                print(f"--- Skipping '{mover['name']}' (no mesh/bounds -- likely an animated group node, not a physical part) ---")
                continue
            print(f"--- Contacts over time for '{mover['name']}' ---")
            contacts_per_sample, ever_contacted = contacts_over_time(playtrace, mover["instanceID"])
            for t, names in contacts_per_sample:
                print(f"  t={t:.2f}s: {names if names else '(none)'}")
            print(f"  Ever contacted: {sorted(ever_contacted)}")

            mover_ids.add(mover["instanceID"])
            touched_names |= ever_contacted

        print("\n--- Mover-aware reparenting (mover excluded, mover-contact overrides size) ---")
        print(f"  mover instance IDs excluded: {mover_ids}")
        print(f"  objects touched by a mover (protected + size-override): {sorted(touched_names)}")
        mover_proposals, mover_unresolved = propose_reparenting_with_mover_priority(
            snapshot, touched_names, mover_ids)
        if mover_proposals:
            for child, parent, gap, reason in mover_proposals:
                print(f"  PROPOSE: {child} -> parent {parent} (gap={gap:.4f}, {reason})")
        else:
            print("  none")
        if mover_unresolved:
            print("  unresolved:")
            for name, reason in mover_unresolved:
                print(f"    {name}: {reason}")
    except FileNotFoundError as e:
        print(f"  {e}")