from audit import load, spec, routes, tm, out, obj, dist, np, json
from collections import Counter

frame = load("forearm_frame")
mount = load("forearm_mount")
allparts = {
    h["id"].split("/")[-1]: load(h["part"]).apply_transform(h["T"])
    for h in spec["hardware_placements"]
    if h["comp"] == "forearm_frame"
}
cm = tm.collision.CollisionManager()
cm.add_object("frame", frame)
blocked = {}
for prefix, direction in [("motor", -1), ("drumL", 1), ("drumU", 1), ("pcb", -1)]:
    for n, m in allparts.items():
        if not n.startswith(prefix):
            continue
        for z in range(60, 0, -1):
            hit, pairs = cm.in_collision_single(
                m,
                tm.transformations.translation_matrix([0, 0, z * direction]),
                return_names=True,
            )
            if hit:
                blocked.setdefault(n, {}).update({p: z for p in pairs})
        cm.add_object(n, m)
print("blocked", str(blocked)[:350], flush=True)
M = obj(mount)
springs = [
    obj(load(h["part"]).apply_transform(h["T"]))
    for h in spec["hardware_placements"]
    if h["part"] == "hw_spring"
]
gaps = {}
lengths = {}
for s in routes["sheaths"]:
    if not s["name"].startswith("fa_"):
        continue
    n = s["name"]
    end = -98.5 if n.endswith("_E") else -85
    pts = [p for k, p in s["points"] if p[1] < end]
    pts.append([pts[-1][0], end, pts[-1][2]])
    lengths[n] = round(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum(), 2)
    # flat-end socket envelope
    t = tm.creation.cylinder(
        1, segment=[pts[-1][:1] + [-115, pts[-1][2]], pts[-1]], sections=64
    )
    c = obj(t)
    gaps[n] = round(min(dist(c, b) for b in [M] + springs), 5)
print("socket min", min(gaps.values()), Counter(gaps.values()), flush=True)
(out / "install.json").write_text(
    json.dumps(
        dict(
            step_mm=1,
            components=len(allparts),
            blocked=blocked,
            socket_gap=gaps,
            neutral_lengths=lengths,
        ),
        indent=2,
    )
)
