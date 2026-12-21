from audit import np, out, load, obj, routes, dist, capsule, json

stats = {}
for n, items in routes["channels"].items():
    b = obj(load(n))
    hit = []
    for item in items:
        a, c = np.array(item["p0"]), np.array(item["p1"])
        v = c - a
        if np.linalg.norm(v) < 1e-6:
            continue
        r = routes["line_r"]
        if item["r"] >= 1.1 and np.linalg.norm(v) > 2.1:
            # flat-ended tube seats
            u = v / np.linalg.norm(v)
            a, c = a + 1.03 * u, c - 1.03 * u
            r = routes["sheath_r"]
        d = dist(b, capsule(a, c, r))
        if d <= 0:
            hit.append(item["label"])
    stats[n] = dict(records=len(items), contacts=hit)
    print(n, len(hit), hit[:3], flush=True)
(out / "channels.json").write_text(json.dumps(stats, indent=2))
