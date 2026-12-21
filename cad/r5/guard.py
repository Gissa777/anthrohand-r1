from model import cq, box, save


# Crown and curled lips follow the sheath stack. Mount on the two transverse combs.
def rib(y, w, h, e):
    def curve(delta):
        return [
            (-w, y, e + delta),
            (-w + 0.1, y, h + delta),
            (-w + 9, y, h + delta),
            (0, y, h + 1 + delta),
            (w - 9, y, h + delta),
            (w - 0.1, y, h + delta),
            (w, y, e + delta),
        ]

    a, b = curve(0), curve(2)
    return cq.Wire.assembleEdges(
        [
            cq.Edge.makeBezier([cq.Vector(*p) for p in a]),
            cq.Edge.makeLine(a[-1], b[-1]),
            cq.Edge.makeBezier([cq.Vector(*p) for p in b[::-1]]),
            cq.Edge.makeLine(b[0], a[0]),
        ]
    )


stations = [
    (-345, 31, 16, 10),
    (-312, 36, 23, 12),
    (-266, 37, 25, 14),
    (-223, 37, 30, 17),
    (-184, 37, 32, 22),
    (-164, 37, 33, 30.3),
    (-141, 37, 33, 30.3),
    (-121, 32, 27, 22),
]
s = cq.Solid.makeLoft([rib(y, w, h + 3.5, e + 3.5) for y, w, h, e in stations])
for y in [-165, -141]:
    s = s.fuse(box(0, y, 33.4, 32, 2.8, 8.8))
for j in range(6):
    for side in (-1, 1):
        vent = (
            box(0, 0, 0, 5, 16, 60, 2.4, "Z")
            .rotate((0, 0, 0), (0, 0, 1), side * 16)
            .translate((side * (10 + j * 0.9), -313 + j * 22, 20))
        )
        s = s.cut(vent)
save(s, "mantle")
