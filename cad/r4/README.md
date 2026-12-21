# Anthrohand R4 · mechanical fit study

[Open the assembly](Anthrohand_R4.step) · [Preview](preview.png) · [Index trial kit](index_trial.zip)

Use the left-hand N20 revision 3 mechanism with the following substitutions. Units are mm. The STEP is a static placement of 209 solids including hardware representations. Use the local docs viewer for motion. Neither the previous pricing nor its servo instructions apply.

| Part | Qty | Proposed first article |
|---|---:|---|
| Three rigid links per digit | 15 | PA12 powder bed, four-section waists on long shafts, radiused head blocks and distal rims |
| Matching dp_pad | 5 | TPU, flat face toward the recess, rounded edge out |
| fan_dorsal | 1 | PA12 protective cover over the fixed palm web |
| fit_ladder | 1 per process and orientation | Same material, finishing and bore orientation as the links |

Use the original palm, moving metacarpals, crosses, wrist and drive frame. The thumb metacarpal is replaced. Keep the palmar guide bank open for thumb clearance. The forearm remains a bench frame. The cover and pad attachment methods are provisional.

## First article

1. Start with the coupon alone. Looking into the counterbores with the edge notch at left, read across the rows. Bearing seats are 4.90, 4.95, 5.00, 5.05, 5.10 and 5.15 diameter by 2.35 deep. Pin holes are 1.80 through 2.05 in 0.05 increments. Measure finished holes and record the matching hardware lot. Check a seated 682ZZ for retention and free rotation, then check pin retention and cracking. The supplied links use 5.10 seats and 1.90 press bores. At nominal dimensions a 5.00 bearing has clearance. Qualify retention before committing to the links. Adjust BRG_FIT and PRESS in the R3 source if necessary and regenerate all affected geometry, including mating parts.
2. Build the index links and cross only after the fit trial. The kit includes the unchanged cross. Use six 682ZZ bearings, two 2×5 half pins and three 2×12 pins for the link and cross placements. The abduction pin needs the palm and its two additional bearings for a mounted test. Keep the assembly unpowered. Orient bores consistently with the coupon.
3. Verify powder removal from every passage before assembly. Pass the actual line through each route in both directions. Inspect the loop and crimp openings. Reject blocked or abrasive paths. The 1.2 diameter curved channels need supplier review and a physical cleaning trial. If inaccessible, split the guide or use open grooves before ordering a batch.
4. Dry fit the index pad. The nominal gap is 0.20 per side and 0.10 under the flat face. For the dorsal cover the foot lands between the fixed guide banks with a 0.15 bond gap. Trial the bond on process-matched scraps and check peel resistance and line clearance before fitting. No adhesive system has been qualified.
5. Check joint travel, bearing migration, tendon friction and pad retention by hand. Log measured angle, line excursion, applied load and wear. Hold powered testing until stops, tension limits and current limiting are verified. Release requires load and life targets, tolerance studies, actuator and cable clearances and repeated physical trials.

## Evidence and limitations

Chudware reopened the combined STEP as 209 solids with zero invalid bodies. [Mesh checks](checks.json) cover 19 rest-to-gesture paths at 21 samples each. The fist uses squared interpolation progress for the thumb because synchronous closure intersected the index middle link. This change is in the viewer and check script only. The test covers 32 rigid meshes including pads and cover. It excludes the actuator frame, hardware and flexible lines. It does not establish minimum clearance, continuous motion, arbitrary gesture transitions, strength or fatigue life.

## Rebuild from repository root

Use Python 3.12 with cadquery 2.8.0, trimesh 5.2.5 and python-fcl 0.7.0.11. Keep the R3 ops and spec in sync. The generator below reads the existing operation batches. Use a separate checkout for changes to the R3 generator, which writes shared project files.

```bash
python cad/r4/build.py {index,middle,ring,little}_{pp,mp,dp} thumb_{mc,pp,dp}
python cad/r4/covers.py
# Refresh native pads from the generated operation lists before assembling.
python cad/r4/assemble.py
python cad/r4/check.py
```

The five pad JSON files and fit_ladder.json are Chudware add_features batches for separate new parts. Set TPU for pads and PA12 for the ladder. Save STEP+ and export STEP here and STL under docs/meshes/r4. Re-export after edits. The combined STEP has no motion mates. The original native R3 assembly remains unchanged.
