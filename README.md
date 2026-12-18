# ANTHROHAND-R1

A tendon-driven robot hand laid out on human hand anatomy: five digits, 24 joints, **one motor per joint**, bone-shaped links, and a bill of materials of real, purchasable components. Every servo reports its position (encoder) and its current, so the hand can grip at a chosen strength and know where its fingers stopped.

**Status: design stage.** Nothing here has been printed, assembled or load-tested, and the control code has only run against a simulator. What has been checked, and what failed, is listed under [What has been verified](#what-has-been-verified).

**[Open the live 3D viewer](https://gissa777.github.io/anthrohand-r1/)** — drag to orbit, pick a gesture, move any joint, or try the grip-strength panel.

![Hand and forearm actuator bay; the orange marks show each drum turning](media/drive.gif)

| Full gesture sequence | Fingertip joints moving on their own |
|---|---|
| ![Demo](media/demo.gif) | ![Independent joints](media/independent.gif) |

| Thumb to each fingertip | Grasp and spread (palm side) |
|---|---|
| ![Opposition](media/oppose.gif) | ![Grasp](media/grasp.gif) |

The animations are rendered from the STL meshes exported from the CAD parts, posed by the kinematic model in `design/hand_spec.json`.

## At a glance

| | |
|---|---|
| Side | Left hand as modelled. Mirror the palm, metacarpals and thumb base for a right hand |
| Joints | 24: wrist 2, thumb 4, four fingers × 4, plus the mobile 4th and 5th metacarpals |
| Actuators | 24 servos in the forearm (22 × DYNAMIXEL XL330-M288-T, 2 × XC330-M288-T at the wrist), no coupled joints, no spring returns |
| Drive | Each servo turns a 6 mm capstan drum that winds a flexor and an extensor tendon in opposite directions. Braided UHMWPE line in PTFE sheaths |
| Feedback | Per servo: 12-bit absolute encoder (position) and motor current (force) |
| Size | Hand 140 × 208 × 78 mm at the neutral pose; with the forearm actuator bay 140 × 403 × 98 mm |
| Printed parts | 24 unique (22 hand and wrist parts, forearm frame, capstan drum × 24) |
| Purchased parts | About USD 1,066 at listed prices. Part numbers, vendors and prices in [bom/BOM.md](bom/BOM.md) |

## How it follows the human hand

- **Bone lengths** of all 14 phalanges and the metacarpals follow published adult mean values.
- **Bone shapes**: phalanx and metacarpal shafts are waisted like real bones, wide at the joints and narrow in the middle, with a collar at each end.
- **Tendons run like tendons**: through holes in the end collars (the "pulleys") and in the open along the waist between them, a flexor on the palm side and an extensor on the back, for every joint.
- **Knuckles (MCP)** are true two-axis universal joints, like the condyloid joints they stand in for.
- **PIP and DIP** are hinges with their own tendon pair and motor each, so the fingertip can curl without the middle joint, as the separate deep and superficial flexors allow.
- **Ring and little metacarpals** hinge at the wrist end so the palm can cup, each on its own motor.
- **The thumb** sits on a two-axis base joint set in the thumb's resting, rotated orientation.
- **Muscles are in the forearm**, as the extrinsic hand muscles are.
- **Position and force sense** come from the motors: encoder for where, current for how hard.

Joint ranges, the tendon moment-arm model and the places where the design departs from anatomy are in [design/DESIGN.md](design/DESIGN.md).

## Grip strength from motor current

`control/anthrohand.py` runs every servo in current-based position mode: go to the goal angle, but never push harder than a current ceiling. To grip, it drives toward a closed pose with the ceiling set from the requested strength. Each finger stops where it meets the object and holds that force; the encoders give the pose it stopped in.

```
python control/anthrohand.py --selftest
```

```
grip on a simulated object at three strengths:
  strength 0.1: 14 joints in contact, index PIP  147 mA ->  40.7 N*mm at the joint, bus draw 2.2 A
  strength 0.3: 14 joints in contact, index PIP  441 mA -> 122.2 N*mm at the joint, bus draw 6.3 A
  strength 0.6: 14 joints in contact, index PIP  882 mA -> 244.4 N*mm at the joint, bus draw 12.5 A
  empty hand: closes fully, no contact reported
```

That is a simulation of the drive logic, not of contact physics, and the torque figures come from data-sheet stall values. The controller has not been run on hardware. Check the control-table addresses against the ROBOTIS e-Manual before powering a real hand.

## What has been verified

| Check | Result |
|---|---|
| All 25 CAD parts build as valid solids in the Chudware CAD kernel | Passed; STEP exports validate (servo bank: 48 reference bodies) |
| Whole hand plus actuator bay, neutral pose, 28 components, 378 pairs | No overlap. Joint clearances measured at their design values (0.2 mm hinges, 0.3 mm knuckle crosses, 0.5 mm forks) |
| Index finger, mated motion sweeps (25 samples each) | Every joint alone, full curl, and knuckle flexion 0–90° held at each abduction limit: all clear. Clearance palm to finger at 90° flexion is 0.35 mm at one limit and 0.40 mm at the other |
| Knuckle defect from the first revision | **Fixed.** The finger's fork arm used to hit the palm's knuckle arm when flexed at an abduction limit. The arm is now necked to 3.4 mm near the joint. Re-tested on the index finger only; the other knuckles share the geometry |
| Static pose checks in CAD (26 hand components, 325 pairs each) | Relaxed, claw, point, peace, hook: clear |
| Finger knuckles at the corners of their limits (abduction limit with 60° and 90° flexion) | Clear, 0.35 mm or more, except the little finger at one corner (0.01 mm, effectively touching) |
| **Wrist at combined flexion and deviation limits** | **Fails.** The palm's wrist fork cuts 0.7–1.8 mm into a forearm yoke arm at all four corners (2.6–23.6 mm³). Clear at neutral (0.58 mm) and for each axis within its mid range; see [issue 14](https://github.com/Gissa777/anthrohand-r1/issues/14) |
| **Thumb base joint at two limit corners** | **Marginal.** 0.16–0.22 mm nicks (0.02–0.06 mm³) |
| **Fist and thumb-to-finger poses** | **Not clean.** The pose solver avoids collisions with a simplified link model; in CAD the solved poses still overlap: 12–105 mm³ between the two pinching fingertips, 35 mm³ thumb on index in the fist, and the index crossing the middle finger in the index pinch (203 mm³). The animations show these poses. Results in `design/pose_interference_a.json` and `_b.json` |
| Thumb pad reaches each finger pad within joint limits | Pad-to-pad gaps: index 1.07 mm, middle 1.49 mm, ring 0.99 mm, little 0.96 mm (target 1 mm). Solved kinematically; see the row above for the body overlaps |
| Tendon map: 24 actuators, joint angles to drum angles and back | Round-trips for every gesture (error below 1e-12°). Largest drum rotation about 230° |
| Grip controller | Passes its simulated self-test. **Not run on hardware** |
| Viewer | Loads all 28 meshes, plays the sequence, grip panel works. Checked in a browser |

Not verified: collisions in poses or along paths other than those listed, the thumb and wrist joints under a mated sweep, strength of printed parts (the necked knuckle arm in particular), tendon friction and routing, real moment arms, printability and fits, servo mounting and horn patterns against the ROBOTIS drawings, anything electrical.

## Repository layout

```
cad/generate.py        one parameter table -> every part recipe, the kinematic spec, the actuator table
cad/ops/*.json         Chudware feature recipes, one per part (what was sent to the CAD engine)
cad/native/*.step+     editable Chudware part and assembly files
cad/step/*.step        exact geometry for any CAD program, plus the full assembly
cad/poses/*.json       component placements for the poses that were interference-checked
control/anthrohand.py  tendon map, DYNAMIXEL interface, current-limited grip, simulator and self-test
design/hand_spec.json  kinematic tree, limits, 24 actuators with tendon moment arms
design/gestures.py     gesture library and the collision-aware thumb reach solver
design/*.json          motion-study and pose-interference results
design/DESIGN.md       anatomy mapping, joint ranges, actuation and feedback, known departures
bom/BOM.md             purchased parts with part numbers, vendors and prices
docs/                  the web viewer (GitHub Pages) and the STL meshes
media/                 animations
tools/                 local preview server, pose exporter
CHUDWARE_TOOLING_NOTES.md   problems met with the Chudware MCP tooling while building this
```

## Reproduce

```
python cad/generate.py                 # regenerates cad/ops, design/hand_spec.json, cad/rest_pose.json
python design/gestures.py              # re-solves the gestures (several minutes)
python control/anthrohand.py --selftest
python tools/serve.py                  # then open http://127.0.0.1:8765
```

Standard-library Python only. The part recipes in `cad/ops` are replayed through the Chudware MCP `add_features` tool to rebuild the solids.

## Building one

1. Print the hand parts, the forearm frame and 24 drums (PETG to start; MJF nylon for strength). Print phalanges on their sides so the pin bores are round.
2. Ream the 2 mm and 3 mm pin bores, then press the dowel pins through the outer ears.
3. Mount the 24 servos on the forearm frame and fit a drum to each horn. Take the mounting and horn hole positions from the ROBOTIS drawing; they are not in the CAD yet.
4. For each joint, anchor a flexor and an extensor tendon at the link, run both through their collar holes and PTFE sheaths to the sheath comb, and wind them onto the drum in opposite directions.
5. Set servo IDs 1–24 in the order of the `actuators` table in `design/hand_spec.json`, hold the hand in the rest pose and call `Hand.calibrate()`.

Expect to tune clearances and tendon tension, and to measure the real moment arms. Expect fingertip forces of several newtons with the servos listed, well below a human hand.

## Licence

MIT. See [LICENSE](LICENSE).
