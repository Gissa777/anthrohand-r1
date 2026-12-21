from audit import out, json, np, capsule, dist
from itertools import combinations

curves = json.loads((out / "bridges.json").read_text())
parts = {}
for n, c in curves.items():
    p = np.array(c["points"])
    parts[n] = [capsule(a, b, 1) for a, b in zip(p, p[1:])]
gaps = {
    a + " " + b: min(dist(x, y) for x in parts[a] for y in parts[b])
    for a, b in combinations(parts, 2)
}
print(min(gaps.items(), key=lambda p: p[1]), [k for k, v in gaps.items() if v <= 0])
(out / "pairs.json").write_text(json.dumps(gaps, indent=2))
