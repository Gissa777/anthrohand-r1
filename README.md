# ANTHROHAND-R1

> **[R6 engineering trial](cad/r6/README.md)** · [Assembly STEP](cad/r6/Anthrohand_R6.step) · [Wiring preview](cad/r6/wiring.png). The viewer uses the N20 design. The servo specifications, prices and animations below refer to an older revision. Full-range operation is not cleared.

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
| Knuckle defect from the first revision | **Fixed.** The finger's fork arm used to hit the palm's knuckle arm when flexed at an abduction limit. The arm is now necked near the joint, sized per joint from its abduction range |
| Static pose checks in CAD (26 hand components, 325 pairs each, exact mode) | Relaxed, claw, peace, hook, point, fist and all four thumb-to-fingertip pinches: **no overlapping bodies** |
| Thumb tip reaches each fingertip within joint limits | Collision-free tip pinches found for all four fingers. Measured gap between the two distal phalanges in CAD: index 3.9 mm, middle 3.4 mm, ring 2.6 mm, little 1.8 mm. The solver aimed for 1 mm with a simplified fingertip model, so these are near-pinches, to be closed by the silicone pads or a finer solve |
| Fist | No overlap; thumb lies over the index finger, 0.31 mm from its middle phalanx |
| **Wrist at combined flexion and deviation limits** | **Fixed.** 0.50 mm clearance at all four corners (it overlapped by 0.7-1.8 mm before the yoke arms were narrowed) |
| Finger knuckles at the corners of their limits | Clear: 0.35 mm or more (index 0.35, ring 0.35, little 0.31 mm at their tightest corners) |
| Thumb base joint at its limit corners | Clear but tight at one corner: 0.07 mm at abduction 50° with flexion 50°; 0.40 mm at the other three |
| Tendon map: 24 actuators, joint angles to drum angles and back | Round-trips for every gesture (error below 1e-12°). Largest drum rotation about 230° |
| Grip controller | Passes its simulated self-test. **Not run on hardware** |
| Viewer | Loads all 28 meshes, plays the sequence, grip panel works. Checked in a browser |

Not verified: collisions in poses or along paths other than those listed (the wrist and thumb joints were checked at static corner poses, not swept), strength of printed parts (the necked knuckle, thumb-base and wrist arms in particular: the wrist yoke arms are now 4.2 mm wide, the thumb-base arms 2.6 mm), tendon friction and routing, real moment arms, printability and fits, servo mounting and horn patterns against the ROBOTIS drawings, anything electrical.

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
