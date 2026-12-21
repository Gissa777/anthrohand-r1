from copy import deepcopy


def clamps(spec):
    for h in spec["hardware_placements"]:
        if h["part"] != "drum_upper":
            continue
        for tag, dz in [("washer", 4.8), ("screw", 5.3)]:
            k = deepcopy(h)
            k["part"] = "hw_clamp_" + tag
            k["id"] = k["id"].replace("drumU", tag)
            k["T"][2][3] += dz
            yield k
