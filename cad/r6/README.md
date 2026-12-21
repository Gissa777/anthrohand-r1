# R6 · integration and test record

[Assembly STEP](Anthrohand_R6.step) · [Wiring preview](wiring.png) · [R5 baseline](../r5/README.md)

**Engineering trial only.** Keep the drive unpowered during fitting. The motor connector envelope, harness installation, spring preload, thumb retention and full-range routing still need bench verification. Dimensions below are in mm.

## Frame and harness

The 48 forearm tube paths use 2 mm OD. The R5 comb slots and end plate lips caused the tightest gaps. The revised combs use 2.72 wide slots and the entry bores have tapered relief. Two rear board posts also have local relief for motor plugs. Minimum radial gap in the nominal [frame and drum check](routing.json) rose from [0.0105](baseline.json) to 0.1933. No tolerance stack or printed shrinkage is included. Inspect the thin webs and gauge the slots before ordering a full frame.

The [loom](loom.json) connects motor slot N to J_MN using the actual KiCad footprint coordinates. The populated HandCtl STEP replaces the simple PCB box. Four 10 mm spacers move the board away from the encoder backs. Allow for longer mounting hardware and greater assembly depth. In the local viewer select **Wiring view** to hide the controller and guard.

The [Waveshare motor](https://www.waveshare.com/product/robotics/motors-servos/motors/dcgm-n20-12v-en-200rpm.htm) has an L-shaped six-pin connector. The [project contract](../../electronics/CONTRACT.md) specifies straight-through JST ZH. The [JST drawing](https://www.jst-mfg.com/product/pdf/eng/eZH.pdf) gives 1.5 pitch and a 10.5 six-position header width. The CAD uses simplified mated envelopes and six contacts per end. The motor-side ZH identification, exit orientation, plug seating depth and exact dimensions need confirmation on the delivered motor. Check pin polarity and continuity before powering.

Model assumptions include 0.68 insulated wire diameter, 2.82 bundle diameter and six colored breakout leads at each end. The middle runs represent packed bundles. The leads and bundle sections are separate envelope solids, not a continuous crimp model. [Contact pairs](fit.json) include deliberate seated interfaces. No central bundle intersects another central bundle or a frame member in that check. Pins, live strain relief, bend limits, insertion paths, external power leads and pull-test slack are outside that result. Route the rear two motors before fitting the PCB. Test the elbows with the board loose, then check the wiring again after closing the guard. Do not use the modeled centerlines as cut lengths.

## Thumb load case

The assumed transverse load is 10 N in local +X shared equally by the two 5.1 diameter bearing seats. The 6.8 diameter cylindrical post surface is fully restrained. This idealization is stiffer than a retained slip fit. The isolated PA12-like part uses E = 1650 MPa and Poisson ratio 0.39. This is a sensitivity check. It excludes thumb-tip leverage, socket compliance, screw slip, print anisotropy, creep, impact and fatigue.

| Gmsh / scikit-fem tetrahedra | Peak von Mises MPa | Maximum displacement |
|---:|---:|---:|
| [58,861](fea-1.3.json) | 12.24 | 0.216 |
| [80,318](fea-0.85.json) | 11.52 | 0.249 |
| [124,382](fea-0.62.json) | 11.89 | 0.275 |

The support reaction balances the 10 N load on all three meshes. Displacement changed about 11% in the final refinement. No converged safety factor or rated grip load is claimed.

## Motion and binding

- [3,304 poses](travel.json) include individual sweeps at up to two-degree steps, pairwise extremes and 1,200 seeded multi-joint cases. The R3 analytical wrap model gave 1.80–19.30 spring compression against 20.2 available with 11.5 preload. This screens for slack and bottoming. It cannot establish friction or freedom from snagging.
- [1,000 rigid-body samples](sweep.json) found 37 contacts during isolated finger abduction. All four fingers can strike their neighbors. [84 coordinated samples](coordinated.json) passed when their abduction offsets changed together. These are geometric screens. No motion limits have been changed in firmware.
- [Mobile palm sleeves](motion.json) were checked at one-degree increments per CMC joint against the palm, moving link and other sleeves of that digit. The interpolated curves clear those surfaces but require up to 3.98 change in length. Both ends cannot be assumed fixed. [Trial sleeve dimensions](sleeves.csv) allow the palm end to slide within a nominal 7 deep socket. Verify capture and sliding friction at both stops. The simulation does not address simultaneous adjacent CMC motion, tube buckling or transmitted force with a floating end.
- The R5 [neutral chord contacts](../r5/paths.json) still require checking where lines wrap and exit. Verify each line by slowly cycling unloaded with an inline tension gauge, then repeat with the intended load. Record hysteresis, wear, clearances and force spikes before enabling unrestricted trajectories.

## Reproduction

Use Python 3.12 with requirements.txt. Run frame.py, loom.py, harness.py, assemble.py and review.py from this folder. The build uses the original KiCad export and R4/R5 dependencies. Run audit.py, fit.py, travel.py, sweep.py, coordinated.py, motion.py, slip.py and fea.py for the reports. The STEP assembly uses physical solids with no dynamic mates. The harness stubs and clamp hardware are separate solids. The local viewer uses the same mesh revision.
