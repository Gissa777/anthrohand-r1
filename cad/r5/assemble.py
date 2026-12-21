import sys, json
from model import CAD, OUT, cq
from OCP.gp import gp_Trsf
import numpy as np

sys.path.insert(0, str(CAD))
import generate as G

spec = json.loads((CAD.parent / "design/hand_spec.json").read_text())
from hardware import clamps

spec["hardware_placements"].extend(list(clamps(spec)))
world = G.fk(spec)
assy = cq.Assembly(name="Anthrohand_R5")
cache = {}


def place(i, p, T):
    if p not in cache:
        path = OUT / (p + ".step")
        cache[p] = cq.importers.importStep(
            str(
                path
                if path.exists()
                else next(
                    q
                    for q in (CAD / "r4" / path.name, CAD / "step" / path.name)
                    if q.exists()
                )
            )
        ).val()
    tr = gp_Trsf()
    tr.SetValues(*np.array(T)[:3].flatten())
    color = (
        "coral"
        if p.endswith("_pad")
        else "slategray"
        if p.startswith(("hw_", "forearm", "drum", "cross"))
        else "ivory"
    )
    assy.add(
        cache[p], name=i.replace("/", "_"), loc=cq.Location(tr), color=cq.Color(color)
    )


for c in spec["components"]:
    i, p = c["id"], c["part"]
    place(i, p, world[i])
    if p.endswith("_dp"):
        place(i + "_pad", p + "_pad", world[i])
for name in ("fan_dorsal",):
    place(name, name, world["palm"])
place("mantle", "mantle", world["forearm_frame"])
for ix, h in enumerate(spec["hardware_placements"]):
    place(str(ix) + "_" + h["id"], h["part"], np.array(world[h["comp"]]) @ h["T"])
print(len(assy.children), flush=True)
assy.export(str(OUT / "Anthrohand_R5.step"))
