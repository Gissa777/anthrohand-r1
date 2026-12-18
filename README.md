# ANTHROHAND-R1

A tendon-driven robot hand laid out on human hand anatomy: five digits, 24 joints, 19 actuators, 22 printable parts and a bill of materials of real, purchasable components.

**Status: design stage.** Nothing here has been printed, assembled or load-tested. The CAD, kinematics and animations are checked as described under [What has been verified](#what-has-been-verified); everything else is untested.

**[Open the live 3D viewer](https://gissa777.github.io/anthrohand-r1/)** — drag to orbit, pick a gesture, or move any joint with its slider.

![Demo sequence](media/demo.gif)

| Thumb opposition to each finger | Grasp and spread (palm side) |
|---|---|
| ![Opposition](media/oppose.gif) | ![Grasp](media/grasp.gif) |

The animations are rendered from the same STL meshes that were exported from the CAD parts, posed by the kinematic model in `design/hand_spec.json`.

![CAD assembly](media/assembly_iso.png)

## At a glance

| | |
|---|---|
| Side | Left hand as modelled. Mirror the palm, metacarpals and thumb base for a right hand; the other parts are symmetric |
| Joints | 24: wrist 2, thumb 4, four fingers × 4, plus the mobile 4th and 5th metacarpals |
| Actuators | 19 servos in the forearm, driving braided tendons through PTFE sheaths |
| Size | About 190 mm wrist to middle fingertip, 140 × 208 × 78 mm overall at the neutral pose, including the wrist mount |
| Printed parts | 22 unique, 26 placed |
| Purchased parts | Listed with part numbers, vendors and prices in [bom/BOM.md](bom/BOM.md) |

## How it follows the human hand

- **Bone lengths** of all 14 phalanges and the metacarpals follow published adult mean values.
- **Knuckles (MCP)** are true two-axis universal joints with intersecting flexion and abduction axes, like the condyloid joints they stand in for.
- **Finger joints (PIP, DIP)** are hinges. The DIP follows the PIP through a shared flexor tendon, as it largely does in a real finger.
- **Index and middle metacarpals** are rigid in the palm; **ring and little metacarpals** hinge at the wrist end so the palm can cup.
- **The thumb** sits on a two-axis base joint set in the thumb's resting, rotated orientation. A reach test confirms its pad can meet the pad of every finger inside the joint limits.
- **The wrist** flexes, extends and deviates on a larger universal joint.
- **Muscles are in the forearm**: tendons cross the wrist and knuckles through printed eyelets, as the extrinsic flexors and extensors do.

Joint ranges, the full link table and the list of places where the design departs from anatomy are in [design/DESIGN.md](design/DESIGN.md).

## What has been verified

| Check | Result |
|---|---|
| All 22 parts build as single valid solids in the Chudware CAD kernel | Passed; STEP exports validate |
| Whole-hand interference at the neutral pose (26 components, 325 pairs) | No overlapping pair. This is an overlap check only; it does not measure clearances |
| Thumb pad reaches each finger pad within joint limits | Index 1.00 mm, middle 1.00 mm, ring 1.00 mm, little 0.93 mm pad-to-pad gap (target 1 mm). Solved kinematically; **not collision-checked** |
| Mated motion study of the index finger across each joint's range | Each joint alone (abduction −24…+16°, MCP −30…90°, PIP 0…105°, DIP −5…80°) and a full curl: no overlap in 25 sampled poses each. **Known defect:** with the knuckle held at an abduction limit, the proximal phalanx fork touches the palm ear arm once flexion passes about 50° (at −24°) or 71° (at +16°); overlap reaches 3.5 mm³ at 90°. See [design/index_finger_motion_study.json](design/index_finger_motion_study.json) |
| Viewer loads all 26 meshes and plays the gesture sequence | Checked in a browser |

Until the knuckle arms are slimmed, keep abduction near neutral when a finger is flexed past about 50° (a human knuckle loses most of its abduction when flexed, too). The other four universal joints share this geometry and were not swept.

Not verified: collisions in any pose other than those listed, strength, tendon friction and routing, printability and fits, actuator sizing under load, anything electrical.

## Repository layout

```
cad/generate.py        one parameter table -> every part recipe, the kinematic spec and the neutral pose
cad/ops/*.json         Chudware feature recipes, one per part (what was actually sent to the CAD engine)
cad/parts/*.step+      editable Chudware part files
cad/step/*.step        exact geometry for any CAD program, plus the full assembly
cad/anthrohand_r1_assembly.step+   the 26-component assembly
design/hand_spec.json  kinematic tree: frames, axes, limits, couplings
design/gestures.py     gesture library and the thumb reach test
design/DESIGN.md       anatomy mapping, joint ranges, actuation, known departures
bom/BOM.md             purchased parts with part numbers, vendors and prices
docs/                  the web viewer (GitHub Pages) and the STL meshes
media/                 animations and renders
tools/serve.py         local preview server
CHUDWARE_TOOLING_NOTES.md   problems met with the Chudware MCP tooling while building this
```

Three part files carry an `_r2` suffix (`palm_r2`, `ring_mc_r2`, `little_mc_r2`). They are the corrected revisions; the CAD engine would not release the original file names during the session.

## Reproduce

```
python cad/generate.py        # regenerates cad/ops, design/hand_spec.json, cad/rest_pose.json
python design/gestures.py     # regenerates gestures and re-runs the reach test (about 2 minutes)
python tools/serve.py         # then open http://127.0.0.1:8765
```

Standard-library Python only. The part recipes in `cad/ops` are replayed through the Chudware MCP `add_features` tool to rebuild the solids.

## Building one

1. Print the 26 components (PETG to start; MJF nylon for strength). Print phalanges on their sides so the pin bores are round.
2. Ream the 2 mm and 3 mm pin bores, then press the dowel pins through the outer ears.
3. Thread the tendon line through the channels, crimp at the anchor holes, and run each tendon through a PTFE sheath to its servo pulley.
4. Thread the 1 mm elastic cord along the dorsal channels for extension return.
5. Mount the servos in a forearm frame. That frame is not designed yet.

Expect to tune clearances for your printer. Expect fingertip forces of a few newtons with the servos listed, well below a human hand.

## Licence

MIT. See [LICENSE](LICENSE).
