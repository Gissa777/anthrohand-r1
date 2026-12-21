from model import CAD, original, json, primitive, save, cq

for n in ["ring_mc", "little_mc"]:
    s = original(n)
    for o in json.loads((CAD / "ops" / (n + ".json")).read_text()):
        f = o["feature"]
        if n == "little_mc" and f["name"] == "Sheath-1E":
            u = cq.Vector(*f["axis"]).normalized()
            s = s.cut(
                cq.Solid.makeCone(1.51, 1.15, 3.7, cq.Vector(*f["at"]) - u * 1.5, u)
            )
        if f["name"].startswith("Mcp") and "Guide" in f["name"]:
            # Tunnel bosses added after guide cuts plug their entrances. Reopen through to the stop.
            f["at"][1] += 0.1
            f["params"]["height"] += 0.1
            s = s.cut(primitive(f))
    if n == "little_mc":
        assert s.isValid() and len(s.Solids()) == 1
        s.exportStep(str(CAD / "r5" / "little_mc.step"))  # validated STL via Chudware
    else:
        save(s, n)
