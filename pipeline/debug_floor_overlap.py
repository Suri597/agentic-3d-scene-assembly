from rules import load_latest_snapshot, find, _vec

snapshot, _ = load_latest_snapshot()
floor = find(snapshot, "Floor")
leg = find(snapshot, "conv_C_leg1")

print("Floor bounds_center:", floor["bounds_center"])
print("Floor bounds_size:", floor["bounds_size"])
print()
print("Leg bounds_center:", leg["bounds_center"])
print("Leg bounds_size:", leg["bounds_size"])
print()

fc, fs = _vec(floor["bounds_center"]), _vec(floor["bounds_size"])
lc, ls = _vec(leg["bounds_center"]), _vec(leg["bounds_size"])

for i, axis in enumerate(["x", "y", "z"]):
    f_min, f_max = fc[i] - fs[i]/2, fc[i] + fs[i]/2
    l_min, l_max = lc[i] - ls[i]/2, lc[i] + ls[i]/2
    overlap = min(f_max, l_max) - max(f_min, l_min)
    print(f"{axis}: floor=[{f_min:.4f}, {f_max:.4f}]  leg=[{l_min:.4f}, {l_max:.4f}]  overlap={overlap:.4f}")
