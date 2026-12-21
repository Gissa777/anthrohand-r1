import sys, json, trimesh
from model import CAD, OUT, MESH
import numpy as np

sys.path.insert(0, str(CAD))
import generate as G

spec = json.loads((CAD.parent / "design/hand_spec.json").read_text())
lib = json.loads((CAD.parent / "design/gestures.json").read_text())
cm = trimesh.collision.CollisionManager()
parents = {}
for c in spec["components"]:
    i, p = c["id"], c["part"]
    if i == "forearm_frame":
        continue
    for n in [p, p + "_pad"] if p.endswith("_dp") else [p]:
        f = MESH / (n + ".stl")
        k = i + n[len(p) :]
        m = trimesh.load(
            f
            if f.exists()
            else next(
                p
                for p in [MESH.parent / "r4" / f.name, MESH.parent / f.name]
                if p.exists()
            )
        )
        if f.exists():
            assert m.is_volume and m.body_count == 1, n
        cm.add_object(k, m)
        parents[k] = i
for name in ("fan_dorsal",):
    cm.add_object(name, trimesh.load(MESH / (name + ".stl")))
    parents[name] = "palm"
rest = {c["joint"]: c["rest"] for c in spec["components"] if c["joint"]}
report = {}
for gesture, q in lib["gestures"].items():
    for j in range(21):
        poses = G.fk(
            spec,
            {
                k: v
                + (q.get(k, v) - v)
                * (
                    (j / 20) ** 2
                    if gesture == "fist" and k.startswith("thumb_")
                    else j / 20
                )
                for k, v in rest.items()
            },
        )
        for k, i in parents.items():
            cm.set_transform(k, np.array(poses[i]))
        hit, pairs = cm.in_collision_internal(return_names=True)
        if hit:
            for a, b in sorted(pairs):
                report.setdefault(a + " " + b, {}).setdefault(gesture, []).append(j)
print(report)
(OUT / "checks.json").write_text(
    json.dumps(
        dict(
            poses=len(lib["gestures"]) * 21, mesh_count=len(parents), collisions=report
        ),
        indent=2,
    )
    + "\n"
)
if report:
    raise SystemExit("Mesh collisions found")
