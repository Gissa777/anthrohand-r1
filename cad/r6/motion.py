"""Sample mobile CMC sleeve travel at 1 degree with flexible interpolation."""

from audit import out, obj, load, capsule, dist, json, np, spec
import sys

sys.path.insert(0, str(out.parent))
import generate as G

paths = json.loads((out.parent / "r5/bridges.json").read_text())
results = {}
w0 = G.fk(spec)
for digit in ["ring", "little"]:
    mc = digit + "_mc"
    joint = digit + "_cmc"
    comp = next(c for c in spec["components"] if c["id"] == mc)
    results[joint] = {}
    palm = obj(load("palm"))
    for angle in range(int(comp["limits"][0]), int(comp["limits"][1]) + 1):
        w = G.fk(spec, {joint: angle})
        delta = np.array(w[mc]) @ np.linalg.inv(w0[mc])
        obs = [palm, obj(load(mc).apply_transform(w[mc]))]
        tubes = {}
        for name, item in paths.items():
            if not name.startswith(digit):
                continue
            base = np.array(item["points"])
            t = np.clip((np.arange(len(base)) - 1) / (len(base) - 3), 0, 1)[:, None]
            p = base + (3 * t * t - 2 * t**3) * (
                base @ delta[:3, :3].T + delta[:3, 3] - base
            )
            caps = [capsule(a, b, 1) for a, b in zip(p, p[1:])]
            gap = min(dist(c, o) for c in caps for o in obs)
            mutual = min(
                (
                    dist(c, o)
                    for c in caps
                    for group in tubes.values()
                    for o in group["caps"]
                ),
                default=None,
            )
            diff = (
                np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
                - np.linalg.norm(np.diff(base, axis=0), axis=1).sum()
            )
            tubes[name] = dict(gap=gap, mutual=mutual, extension_mm=diff, caps=caps)
        for v in tubes.values():
            del v["caps"]
        results[joint][angle] = tubes
(out / "motion.json").write_text(json.dumps(results, indent=1))
