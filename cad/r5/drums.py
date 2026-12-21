from model import OUT, CAD, json

for name in ["drum_lower", "drum_upper"]:
    ops = []
    for o in json.loads((CAD / "ops" / (name + ".json")).read_text()):
        f = o["feature"]
        k = f["name"]
        f.pop("redundant", None)
        if k.startswith(("ClampTap", "ClampSlot", "KnotPocket")):
            continue
        if k == "HubPost":
            f["at"][2] = 7.35
            f["params"]["height"] = 4.7
        if k == "TendonHole":
            f["at"][0] = 3.2 if name == "drum_lower" else -3.2
            f["axis"] = "+y"
            f["params"]["radius"] = 0.35
        if k == "ShaftFlat":
            f["mode"] = "boss"
            f["at"][0] = 1.55
        ops.append(o)
    if name == "drum_lower":
        ops.append(
            dict(
                op="add_feature",
                feature=dict(
                    type="cylinder",
                    name="AxialPilot",
                    at=[0, 0, 8.5],
                    mode="cut",
                    params=dict(radius=0.625, height=3.4),
                ),
            )
        )
    (OUT / (name + ".json")).write_text(json.dumps(ops, indent=2))
