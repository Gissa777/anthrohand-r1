"""Independent joint sweeps with the same coupled abduction envelope."""

from audit import spec, out, load, tm, np, json
import sys, math

sys.path.insert(0, str(out.parent))
import generate as G

cm = tm.collision.CollisionManager()
parents = {}
rest = {}
for c in spec["components"]:
    if c["joint"]:
        rest[c["joint"]] = c["rest"]
    if c["id"] == "forearm_frame":
        continue
    for n in [c["part"]] + ([c["part"] + "_pad"] if c["part"].endswith("_dp") else []):
        i = c["id"] + n[len(c["part"]) :]
        cm.add_object(i, load(n))
        parents[i] = c["id"]
cm.add_object("cover", load("fan_dorsal"))
parents["cover"] = "palm"
results = {}
count = 0
for c in spec["components"]:
    j = c["joint"]
    if not j or not j.endswith("_mcp_abd"):
        continue
    a, b = c["limits"]
    steps = math.ceil((b - a) / 2)
    hits = []
    for v in np.linspace(a, b, steps + 1):
        q = G.clamp_coupled(spec, rest | {j: float(v)})
        q = G.clamp_coupled(
            spec,
            {
                k: (value + v - rest[j] if k.endswith("_mcp_abd") else value)
                for k, value in rest.items()
            },
        )
        w = G.fk(spec, q)
        for i, k in parents.items():
            cm.set_transform(i, np.array(w[k]))
        hit, pairs = cm.in_collision_internal(return_names=True)
        if hit:
            hits.append([q[j], sorted(pairs)])
        count += 1
    results[j] = hits
    print(j, len(hits), flush=True)
(out / "coordinated.json").write_text(
    json.dumps(dict(samples=count, hits=results), indent=1)
)
