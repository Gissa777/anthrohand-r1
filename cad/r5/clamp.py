from model import cq, save

# Purchased hardware envelopes. Thread and drive recess omitted.
save(cq.Workplane().circle(3.5).circle(0.9).extrude(0.5).val(), "hw_clamp_washer")
save(
    cq.Solid.makeCylinder(1.6, 1.6).fuse(cq.Solid.makeCylinder(0.8, 3, (0, 0, -3))),
    "hw_clamp_screw",
)
