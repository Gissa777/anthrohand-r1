# Anthrohand R5 · assembly and fit report

[Combined STEP](Anthrohand_R5.step) · [Hand preview](hand.png) · [Drive preview](drive.png) · [Changed meshes](../../docs/meshes/r5)

Use R5 files first, then unchanged R4 links and pads, then the original CAD library. The STEP is a placement model. Threads, wiring and flexible lines are not modeled as production solids. All dimensions are mm. This prototype remains on hold for physical fit and strength trials.

## What changed

- A domed dorsal shell spans the fixed and mobile metacarpals. Only the fixed web carries its mounting foot. Leave 0.15 for the trial bond. Test peel and knuckle movement before fixing it. The palm-side guides remain accessible.
- The thumb base has a flared shoulder over the exposed span, clipped to the guide width. The post still fits the existing 7 mm socket. The former cross-hole was off the palm screw axis. The new blind seat is aligned to it. The post, joint necks, socket and locking screw need load and pullout tests. The palm bore is nominal 2.5 diameter, so qualify retention or an insert before loading. Do not rely on a thread cut directly in this clearance-size hole.
- A pass-through under the combs clears the lower sheath bank. The open side rails provide board and motor access. Frame solid volume falls from 195 to 114 cm³. The vented guard adds 32 cm³. The frame is 6 mm shorter. The cover increases dorsal height and the board still sets the width. Trial the cover on the two comb lands with 0.2 bond clearance and provide temporary rear support. Qualify vibration and cantilever deflection.
- The two Chudware-native drum halves use offset 0.70 chord holes for 0.40 line. The original through-holes crossed occupied shaft and hub space. A single axial clamp replaces the blocked cross-flange screw paths. Machine the D seat with the flat at 1.05 from center. Check the upper hole's thin remaining wall, break edges and test line pullout and clamp slip.

## Bench sequence

1. Use the [fit ladder](../r4/fit_ladder.step) and one motor station before ordering sets. Confirm the [Waveshare motor](https://www.waveshare.com/product/robotics/dcgm-n20-12v-en-200rpm.htm) against the part in hand. The simplified 12 × 10 motor model includes a 13 × 12 encoder envelope and 34.5 body length. Its L-shaped connector, harness sweep, screw threads and driver access remain unverified.
2. Install each motor from below before the board. Check that both flush M1.6 screw heads seat in the new 90° countersinks and clear the rotating flange. Verify actual thread depth. Install the lower drum from above with its D flat aligned. Trial the upper half and 7 × 1.8 × 0.5 washer. The central 1.25 pilot needs finishing for an M1.6 × 3 screw. Its CAD envelope intentionally overlaps the unthreaded pilot. Verify bottom clearance and thread engagement. Establish axial retention of the lower hub on the shaft separately.
3. With the guard and board off, fish leader lines between the wrist plate, combs and motor stops. Feed the most deeply buried lines first. At each spring seat terminate the extensor tube against the spring at Y = −98.5, leaving only the bare line through the spring bore. Flexor tubing ends at −85. [Neutral lengths](install.json) are geometric references before socket and trim allowances. Dry fit the wiring and board before final tensioning.
4. Assemble the unpowered hand with lines prethreaded. Reopened ports and guides are essential on the palm and both mobile metacarpals. Use the [neutral bridge paths](bridges.json) for those short sleeves. Slide the reinforced thumb into the socket along its own post axis before securing it. Flex by hand and measure travel, drag, spring compression and return. Fit the guard last. The viewer groups hardware by parent and shows schematic line chords. It does not simulate threading or establish preload.

## Evidence and release gates

| Test | Result and limits |
|---|---|
| [Rigid pose sweep](checks.json) | 32 meshes, 399 samples, no detected collisions. Excludes actuator frame, hardware and flexible lines. |
| [Insertion](install.json) | 24 motors, 48 drum halves and board in sequence, 60 positions each at 1 mm spacing approaching the seat. No sampled obstruction. No continuous sweep or tool access proof. Tube ends touch socket shoulders or springs by design. |
| [Forearm routes](routing.json) | All 48 nominal 2 mm tubes clear the frame, guard and nearby drums and clamp envelopes. Original frame intercepted 24. Minimum nominal gap 0.0105 is inadequate for release without tolerance work. |
| [Channel screen](channels.json) | 2,321 local records. No detected contact using 0.20-radius line capsules and 1.00-radius sleeve capsules in large seats with ends inset 1.03. This tests recorded cuts, not through-threading. |
| [Short sleeves](pairs.json) | 16 curved neutral paths clear palm and mobile metacarpals by at least 0.051. Minimum mutual gap 0.595. Check bend limits and length changes through motion. |
| [Straight chord screen](paths.json) | 40 bare lines and one short sleeve flag surface contacts in the original neutral polyline approximation. The curved sleeve study replaces the straight sleeve path. Bare-line contacts include wraps, stops and anchors. Confirm each with physical threading and full travel before powering. Thumb insertion sampled every 0.5 over 16 gives 0.070 minimum nominal gap. |

## Rebuild

Use the R4 Python environment. Run model.py with arguments forearm thumb palm, followed by guard.py, metacarpals.py, exits.py, clamp.py and drums.py. Export palm and little_mc STL from their STEP files using Chudware validated mesh export. The direct tessellator produced invalid meshes there. The two drum JSON batches build native 6061-T6 parts in Chudware. Save STEP+ and export STEP here, then STL to docs/meshes/r5. Run assemble.py, check.py, audit.py, channels.py, install.py, paths.py, bridges.py and pairs.py in order. Preserve the R3 specification and R4 geometry dependencies.
