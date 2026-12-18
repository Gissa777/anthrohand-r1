# Design notes

## Anatomy the design follows

| Human structure | In this hand |
|---|---|
| 5 digits, 14 phalanges | 14 phalanx links at mean adult bone lengths (table below) |
| Finger MCP joints (condyloid, 2 axes) | True universal joint: a 7 mm cross with intersecting flexion and abduction axes |
| PIP, DIP, thumb MCP and IP (hinges) | Single-axis tongue-in-clevis hinges on 2 mm steel pins |
| Rigid 2nd and 3rd metacarpals | Part of the one-piece palm |
| Mobile 4th and 5th metacarpals (palm arch) | Separate links hinged at the carpus (15° and 25°) |
| Thumb CMC saddle joint (2 axes) | Same universal joint as the knuckles, on a base set in the thumb's resting, pronated orientation |
| Wrist flexion/extension and radial/ulnar deviation | Universal joint with a 12 mm cross and 3 mm pins |
| Extrinsic flexor and extensor tendons, muscles in the forearm | A flexor/extensor tendon pair per joint, braided UHMWPE in PTFE sheaths, wound on capstan drums on 24 servos in the forearm |
| Separate deep and superficial flexors (DIP and PIP) | PIP and DIP each have their own tendon pair and motor, so the fingertip can curl on its own |
| Bone shafts: wide at the joints, waisted in the middle | Phalanx and metacarpal shafts are hourglass shaped (two cones), with a collar at each end |
| Annular pulleys holding the flexor tendon to the bone | The end collars carry the tendon holes; between them the tendons run in the open along the waist, as they do between pulleys |
| Muscle spindles and tendon organs (position and force sense) | Encoder position and motor current from every servo |
| Flexor pulleys at the metacarpal heads | Printed eyelet blocks under and over each metacarpal head |

### Link lengths (joint centre to joint centre, mm)

| Digit | Metacarpal | Proximal | Middle | Distal |
|---|---|---|---|---|
| Thumb | 46.0 | 32.0 | — | 22.0 |
| Index | 68 (rigid, in palm) | 40.0 | 22.5 | 16.0 |
| Middle | 65 (rigid, in palm) | 44.5 | 26.5 | 17.5 |
| Ring | 58 (mobile) | 41.5 | 26.0 | 17.5 |
| Little | 54 (mobile) | 33.0 | 18.0 | 16.0 |

Lengths follow the mean values reported by Buryanov and Kotiuk, "Proportions of hand segments", *Int. J. Morphol.* 28(3), 2010, rounded to 0.5 mm. They were entered from memory of that paper and should be checked against it before being cited.

### Joint ranges (degrees)

| Joint | Range | Typical human active range |
|---|---|---|
| Finger MCP flexion | −30 to 90 | about −30 to 90 |
| Finger MCP abduction | ±20 about the resting splay | about ±20 |
| PIP | 0 to 105 | 0 to 100–110 |
| DIP | −5 to 80 | −5 to 80 |
| 4th / 5th CMC | 0–15 / 0–25 | about 10–15 / 20–30 |
| Thumb CMC abduction | −20 to 50 | 0 to 45–70 |
| Thumb CMC flexion | −25 to 50 | about −20 to 45 |
| Thumb MCP / IP | 0–60 / −15–80 | 0–60 / −15–80 |
| Wrist flexion (+) / extension (−) | −70 to 80 | about −70 to 80 |
| Wrist deviation, ulnar (+) / radial (−) | −20 to 30 | about −20 to 30 |

The human ranges are textbook approximations, given for comparison only.

## Where it departs from anatomy

- The thumb CMC is modelled as two intersecting axes. A real saddle joint has offset, non-perpendicular axes and couples in axial rotation; here the pronation is built into the fixed base orientation instead.
- The universal joints put the abduction axis proximal to the flexion axis for every digit. In the real thumb the order is the other way round.
- The carpus is one rigid block. The eight carpal bones and the midcarpal joint are not modelled.
- Forearm pronation and supination are outside the scope (that motion belongs to the forearm).
- Link shafts are bone-like (waisted) but the joint ends are still square blocks sized to finger breadth. No skin, and the intrinsic muscles (lumbrical, interosseous) are replaced by forearm motors.
- 24 joints, 24 actuators. The human hand and wrist are usually counted at about 27 degrees of freedom.
- A human hand has about 34 muscles, many shared between joints. Here each joint has exactly one motor.

## Actuation: one motor per joint

24 servos sit in the forearm, like the extrinsic hand muscles. Each turns a 6 mm radius capstan drum. A flexor tendon and an extensor tendon wrap the drum in opposite directions, so turning it one way pulls the joint closed and the other way pulls it open. Nothing is spring-returned and no two joints share a motor.

| Motion | Servos | Model |
|---|---|---|
| Finger MCP flexion × 4, MCP abduction × 4, PIP × 4, DIP × 4 | 16 | XL330-M288-T |
| Thumb CMC abduction, CMC flexion, MCP, IP | 4 | XL330-M288-T |
| 4th and 5th CMC (palm arch), separately | 2 | XL330-M288-T |
| Wrist flexion, wrist deviation | 2 | XC330-M288-T |

The servos stand in two banks of twelve on either side of a 4 mm spine plate (`forearm_frame`). The bay is 90 mm wide, about 71 mm thick and 170 mm long, which is bulkier than a slim forearm. Tendons leave through a 48-seat sheath comb behind the wrist.

### Tendons that cross several joints

A tendon to a distal joint passes the joints before it, so moving any of those changes its length. `hand_spec.json` lists, for every actuator, the moment arm at each joint on its path. The controller uses

    drum angle = Σ (moment arm × joint angle) / drum radius

so a proximal joint can move without disturbing the distal ones, and the same matrix inverted turns the 24 encoder readings back into joint angles. The arms in the spec come from the hole positions in the CAD. Real arms change a little with joint angle, and the wrist crossing is not in the matrix yet (the sheaths are meant to bridge the wrist so tendon length does not change there). Both need calibrating on a built hand.

### Feedback and grip force

| Signal | From | Used for |
|---|---|---|
| Position | 12-bit encoder in each servo (4096 counts per turn) | Actual joint angles; where a finger stopped on an object |
| Current | Present-current reading in each servo (1 mA) | Tendon tension, so grip force; contact detection |

The servos run in current-based position mode: go to the goal angle, but never push harder than the goal current. To grip, the controller drives toward a closed pose with the current ceiling set from the requested strength. Each finger stops where it meets the object and holds that force. A joint is reported in contact when its current is at the ceiling and its encoder is short of the target. `control/anthrohand.py` implements this and tests it against a simple simulator. It has not been run on hardware.

Back-of-envelope force, not a measurement: an XL330-M288-T stalls at 0.52 N·m, which on a 6 mm drum is about 87 N of tendon tension (the line is rated 289 N). With the 7 mm moment arm at the knuckle that is about 0.6 N·m, or roughly 7.5 N at the tip of a straight 80 mm finger from the MCP motor alone. Sheath friction will reduce it. Current is only a proxy for force: friction and the gearbox make it read high while closing and low while yielding.

Not designed yet: a tendon pre-tensioner, the anchoring of each tendon on its drum beyond a cross hole, and the exact sheath routes.

## What is and is not modelled in CAD

Modelled: the 22 printed parts of the hand and wrist with pin bores, joint clearances, tendon holes (1.1 mm), eyelets and anchor holes; the forearm frame; the capstan drum; and the servo bodies and drums as reference blocks.

Not modelled yet: servo mounting holes and horn details, tendon and sheath paths, fingertip silicone pads, the set-screw hole that locks the thumb post, and pin retention features.

## Knuckle, thumb-base and wrist arm necks

Each two-axis joint is a cross held between two ears on the parent link, and the child link's fork straddles it. When the child flexes towards 90° its fork arms swing through the level of the parent's arm; if the joint is also abducted, a full-width arm is in their way. The arms are therefore necked near the joint. With the fork's inner face at distance `fo` from the axis and half thickness `c`, an arm of half width `hw` clears at abduction angle `a` when

    hw / cos(a) + c · tan(a) ≤ fo − clearance

and the full-width part of the arm must stop `(c + clearance + aw · sin(a)) / cos(a)` short of the joint centre (`aw` = full half width). `cad/generate.py` sizes every neck from this rule and the joint's abduction range. CAD checks at the limit corners agree with it to within 0.05 mm.

| Joint | Arms necked | Neck width | Measured clearance at the worst limit corner |
|---|---|---|---|
| Finger knuckles | palmar | 3.4 mm (little finger 2.8 mm) | 0.31–0.40 mm |
| Wrist | both (it flexes both ways) | 4.2 mm | 0.50 mm |
| Thumb base | both | 2.6 mm | 0.07 mm at abduction 50° with flexion 50°; 0.40 mm elsewhere |

The thumb base abducts to 50°, where the rule cannot be met for a full 90° of flexion; its neck was set from the flexion it actually has (50°). These necks are the thinnest load-bearing sections in the hand and their strength is unchecked.

## Fits

- Pins press into the outer ears (bore 2.00 mm nominal; ream after printing) and run in the centre part (bore 2.10 mm).
- Hinge tongues are 5.0 mm wide in 5.4 mm slots. Universal-joint lugs clear the cross by 0.3 mm a side.
- These are nominal CAD values. Printed clearances need tuning per printer and material.
