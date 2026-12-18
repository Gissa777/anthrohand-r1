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
| Extrinsic flexor and extensor tendons, muscles in the forearm | Braided UHMWPE tendons in PTFE sheaths, servos in the forearm |
| DIP flexes with PIP (shared deep flexor) | One flexor tendon crosses both joints; an elastic cord on the dorsal side returns them. The viewer uses DIP = 0.7 × PIP |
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
- Links are prismatic envelopes sized to finger breadth, not bone shapes. No skin, no intrinsic (lumbrical, interosseous) muscles.
- 24 joints, 19 actuators. The human hand and wrist are usually counted at about 27 degrees of freedom.

## Actuation

19 servos sit in the forearm, like the extrinsic hand muscles:

| Motion | Servos | Tendon arrangement |
|---|---|---|
| Finger MCP flexion/extension × 4 | 4 | Antagonist pair on one pulley |
| Finger MCP abduction × 4 | 4 | Antagonist pair on one pulley, anchored in the proximal phalanx lugs |
| Finger PIP + DIP × 4 | 4 | One flexor tendon to the distal phalanx, elastic return |
| Thumb CMC flexion, CMC abduction, MCP, IP | 4 | As above |
| Palm arch (4th + 5th CMC together) | 1 | One tendon, elastic return |
| Wrist flexion, wrist deviation | 2 | Antagonist pairs, stronger servo |

Back-of-envelope force, not a measurement: an XL330-M288-T stalls at 0.52 N·m. On an 8 mm radius pulley that is about 65 N of tendon tension, below the 289 N rating of the tendon line. With the roughly 7 mm moment arm at the MCP joint, that gives about 0.45 N·m at the knuckle, or roughly 5 N at the tip of a straight 80 mm finger. A human finger manages several times that. Friction in the sheaths will reduce it further.

## What is and is not modelled in CAD

Modelled: all 22 printed parts of the hand and wrist, with pin bores, joint clearances, tendon channels (1.3 mm), tendon eyelets and anchor holes.

Not modelled yet: the forearm servo bay and pulleys, the fingertip silicone pads, the set-screw hole that locks the thumb post, pin retention features, and the Bowden sheath seats.

## Fits

- Pins press into the outer ears (bore 2.00 mm nominal; ream after printing) and run in the centre part (bore 2.10 mm).
- Hinge tongues are 5.0 mm wide in 5.4 mm slots. Universal-joint lugs clear the cross by 0.3 mm a side.
- These are nominal CAD values. Printed clearances need tuning per printer and material.
