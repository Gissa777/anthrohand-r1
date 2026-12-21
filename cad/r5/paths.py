from audit import spec, routes, obj, load, dist, capsule, out, np, json, tm
import sys

sys.path.insert(0, str(out.parent))
import generate as G

w = G.fk(spec)


def world(i, p):
    return (np.asarray(w[i]) @ [*p, 1])[:3]


parts = {
    c["id"]: load(c["part"]).apply_transform(w[c["id"]])
    for c in spec["components"]
    if c["id"] != "forearm_frame"
}
parts["cover"] = load("fan_dorsal")
obs = {i: obj(m) for i, m in parts.items()}
boxes = {i: m.bounds for i, m in parts.items()}
hits = {}
for t in routes["tendons"] + routes["sheaths"]:
    if t["name"].startswith("fa_"):
        continue
    for chain in t.get("chains", [t["points"]]):
        pts = [world(i, p) for i, p in chain]
        for j, (a, b) in enumerate(zip(pts, pts[1:])):
            if np.linalg.norm(a - b) < 1e-5:
                continue
            r = routes["line_r"] if "joint" in t else routes["sheath_r"]
            if r == routes["sheath_r"]:
                u = (b - a) / np.linalg.norm(b - a)
                if j == 0:
                    a = a + 1.03 * u
                if j == len(pts) - 2:
                    b = b - 1.03 * u
            c = capsule(a, b, r)
            for i, (lo, hi) in boxes.items():
                if (np.minimum(a, b) > hi + r).any() or (
                    np.maximum(a, b) < lo - r
                ).any():
                    continue
                if dist(c, obs[i]) <= 0:
                    hits.setdefault(
                        ("line" if "joint" in t else "sheath") + " " + t["name"], []
                    ).append([chain[j][0], chain[j + 1][0], i, j])
cm = tm.collision.CollisionManager()
cm.add_object("palm", parts["palm"])
clear = [
    cm.min_distance_single(
        parts["thumb_base"],
        tm.transformations.translation_matrix(-np.array(G.thumb_mount()[-1]) * j / 2),
    )
    for j in range(33)
]
(out / "paths.json").write_text(
    json.dumps(
        dict(thumb_slide_min_mm=min(clear), neutral_chord_contacts=hits), indent=2
    )
)
print(len(hits), min(clear))
