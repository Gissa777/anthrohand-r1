"""Open underside shields over the fixed radial fan only."""

from build import cq, save


def cover():
    # Elliptic ribs, lofted along the hand. Tilt follows the rising guide bank.
    wires = []
    for y, x, w, h in [
        (31, 10, 3, 1.25),
        (36, 11, 11, 2.25),
        (48, 13, 14, 2.8),
        (62, 15, 15, 2.8),
        (73, 16, 14, 2.4),
        (79, 16, 6, 1.35),
    ]:
        z = 9.8 + (y - 31) * 0.086
        wires.append(cq.Workplane("XZ", origin=(x, y, z)).ellipse(w, h).val())
    hood = cq.Solid.makeLoft(wires)
    # Bond lands on the 5 mm web, running between channel banks.
    web = (
        cq.Workplane("XY", origin=(0, 0, 2.65))
        .polyline([(11.5, 59), (15.3, 59), (19.2, 73), (13, 73)])
        .close()
        .extrude(9.6)
        .edges("|Z")
        .fillet(1.3)
        .val()
    )
    save(hood.fuse(web), "fan_dorsal")


cover()
