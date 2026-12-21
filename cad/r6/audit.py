import numpy as np, trimesh as tm, fcl, json
from pathlib import Path

out = Path(__file__).resolve().parent
mesh = out.parents[1] / "docs/meshes"
spec = json.loads((out.parents[1] / "design/hand_spec.json").read_text())
routes = json.loads((out.parent / "routes.json").read_text())


def load(n):
    for d in ["r6", "r5", "r4", ""]:
        p = mesh / d / (n + ".stl")
        if p.exists():
            return tm.load(p)


def obj(m):
    b = fcl.BVHModel()
    b.beginModel(len(m.vertices), len(m.faces))
    b.addSubModel(m.vertices, m.faces)
    b.endModel()
    return fcl.CollisionObject(b)


def dist(a, b):
    return fcl.distance(a, b, fcl.DistanceRequest(), fcl.DistanceResult())


def capsule(a, b, r):
    v = b - a
    return fcl.CollisionObject(
        fcl.Capsule(r, np.linalg.norm(v)),
        fcl.Transform(tm.geometry.align_vectors([0, 0, 1], v)[:3, :3], (a + b) / 2),
    )


if __name__ == "__main__":
    import sys

    sys.path.insert(0, str(out.parent / "r5"))
    from hardware import clamps

    spec["hardware_placements"].extend(list(clamps(spec)))
    frame = load("forearm_frame")
    F = obj(frame)
    guard = obj(load("mantle"))
    print("mantle", dist(F, guard), flush=True)
    parts = {
        h["id"].split("/")[-1]: load(h["part"]).apply_transform(h["T"])
        for h in spec["hardware_placements"]
        if h["comp"] == "forearm_frame"
    }
    obs = {n: obj(m) for n, m in parts.items()}
    centers = {n: m.centroid for n, m in parts.items()}
    gaps = {}
    hits = {}
    hardware = {}
    for n, m in parts.items():
        hardware[n] = round(dist(obs[n], F), 5)
    print(
        "frame",
        frame.volume,
        [(n, v) for n, v in hardware.items() if v < 0][:6],
        flush=True,
    )
    for s in routes["sheaths"]:
        if not s["name"].startswith("fa_"):
            continue
        xyz = np.array([p for k, p in s["points"]])
        name = s["name"]
        vals = []
        for a, b in zip(xyz, xyz[1:]):
            if np.linalg.norm(a - b) < 1e-6:
                continue
            c = capsule(a, b, routes["sheath_r"])
            for n, o in [("frame", F), ("mantle", guard)] + [
                (n, o)
                for n, o in obs.items()
                if n.startswith(("drum", "washer", "screw"))
                and abs(centers[n][1] - a[1]) < 14
                and abs(centers[n][0] - a[0]) < 12
            ]:
                d = dist(c, o)
                vals.append(d)
                if d < 0:
                    hits.setdefault(name, {}).setdefault(n, []).append(
                        a.round(2).tolist()
                    )
        gaps[name] = round(min(vals), 4)
    print(len(hits), str(hits)[:520], flush=True)
    (out / "routing.json").write_text(
        json.dumps(
            dict(frame_volume=frame.volume, hardware=hardware, gaps=gaps, hits=hits),
            indent=2,
        )
    )
