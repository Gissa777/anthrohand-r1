from audit import spec, routes, obj, load, dist, capsule, out, np, json
import sys

sys.path.insert(0, str(out.parent))
import generate as G

w = G.fk(spec)


def world(i, p):
    return (np.asarray(w[i]) @ [*p, 1])[:3]


obs = {i: obj(load(i).apply_transform(w[i])) for i in ["palm", "little_mc", "ring_mc"]}
result = {}
for s in routes["sheaths"]:
    if s["name"].startswith("fa_"):
        continue
    n = s["name"]
    (_, p), (i, q), (_, r) = s["points"]
    a, b, c = [world(k, v) for k, v in s["points"]]
    d = np.array(
        next(t["p1"] for t in routes["channels"]["palm"] if t["label"] == "Stop_" + n)
    )
    u = (d - a) / np.linalg.norm(d - a)
    v = (c - b) / np.linalg.norm(c - b)
    best = -100
    for offset in [1, 2, 3, 4, 5]:
        start = d + u * offset
        end = b - v * offset
        if end[1] - start[1] < 2:
            continue
        length = np.linalg.norm(end - start)
        for scale in [0.22, 0.33, 0.45]:
            h = length * scale
            pts = (
                [a + 1.04 * u]
                + [
                    (1 - t) ** 3 * start
                    + 3 * (1 - t) ** 2 * t * (start + u * h)
                    + 3 * (1 - t) * t * t * (end - v * h)
                    + t**3 * end
                    for t in np.linspace(0, 1, 12)
                ]
                + [c - 1.04 * v]
            )
            gap = min(
                dist(o, capsule(x, y, 1))
                for x, y in zip(pts, pts[1:])
                for o in obs.values()
            )
            if gap > best:
                best = gap
                result[n] = dict(gap=gap, points=np.array(pts).round(5).tolist())
    print(n, best, flush=True)
(out / "bridges.json").write_text(json.dumps(result, indent=2))
