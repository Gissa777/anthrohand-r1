from audit import load, tm, json, out, spec

cm = tm.collision.CollisionManager()
for n in [
    "forearm_frame",
    "controller",
    "zh",
    "mantle",
    *[f"lead{j}" for j in range(1, 7)],
]:
    cm.add_object(n, load(n))
for h in spec["hardware_placements"]:
    if h["part"] == "hw_n20_motor":
        cm.add_object(h["id"], load(h["part"]), h["T"])
wires = load("bundles").split(only_watertight=False)
print("bundles", len(wires), flush=True)
for j, m in enumerate(wires):
    cm.add_object("loom" + str(j), m)
hit, pairs = cm.in_collision_internal(return_names=True)
print("pairs", len(pairs), sorted(pairs)[:10], flush=True)
(out / "fit.json").write_text(json.dumps(sorted(pairs), indent=2))
