# Chudware MCP tooling: problems met while building this project

Session of 2026-12-18, Chudware MCP server driven by Claude Code with no project folder configured. Each item is also filed as a GitHub issue on this repository (label `chudware-tooling`).

What worked well: every part recipe built first time, parallel `add_features` calls on separate documents never cross-talked, a 325-pair interference check and the mate solver returned promptly, and STEP exports validated.

## Blocking

1. **`render_animation` cannot write anywhere without a project directory.** `save_path` is required, and any path, absolute or relative, is refused with "save_path needs a project/workspace directory to save INTO, and none is configured (CHUDWARE_PROJECT_SAVE_DIR / CHUDWARE_PROJECT_DIR / CHUDWARE_FS_ROOT are all unset)". An MCP client cannot set server environment variables, so no turntable, explode or motion film could be produced. `save_part` and `export_part` accepted absolute paths to the same folder in the same session. The animations in this repository had to be rendered in a browser instead.
2. **`render_part` `save_path` has the same refusal, with contradictory guidance.** An absolute path is refused as above; a relative path is refused with "Pass an ABSOLUTE save_path".
3. **`close_part(discard=true)` returns `ok:true` while reporting `closed:false, discarded:false`.** Three of four identically created documents stayed "held", with nothing in `list_parts` saying by whom. The held documents kept their file paths bound, so the corrected parts could not be saved under their own names (`save_part` → `path_bound_to_other_doc`). They are saved here with an `_r2` suffix.
4. **`fresh:true` on an inline `{"op":"new_part"}` is silently ignored.** The old document was resumed instead, with no entry in `interpreted` or `assumptions`. Only the standalone `new_part(fresh=True)` works, and it renames the document `<name>2`.
5. **STL export hard-fails on a single non-manifold edge that every other check passes.** Two tangent bores gave an edge shared by four facets. `add_features` reported one valid body with no warning, STEP export validated, OBJ export succeeded, and STL export refused with only `face_index`/`facet_index` numbers to go on. (The tangency was a real design flaw and is fixed; the inconsistency between checks is the tooling issue.)

## Noise that hides real problems

6. **`add_features` replies run 10–25 KB for small primitive parts.** Most of it is `overlap_warnings` listing every ordinary boss/cut overlap. The summary count also disagrees with the list length ("27 overlapping tool pair(s)", 20 listed).
7. **`attachment_warnings` flags plain rounded ends as "OVERHANGS its support"** and suggests fixing a sketch that does not exist (the features are primitives). On the 46-feature palm it says "see not_checked" but no `not_checked` field is present.
8. **`model_history.findings` contains exact duplicate entries** (the same `repeated_dimension` line twice).
9. **Every reply carries `persisted:false` with `persist_error: no_project_save_dir` beside `ok:true`**, although the documentation says agent edits persist automatically.
10. **`export_part` returns `validated:false` next to `ok:true` for meshes**, and `bytes` as a float (`83284.0`) where `save_part` returns an integer.

## Motion and assembly

11. **`simulate_motion` digest hides intermediate collisions.** Pairs and volumes are given only for the first and last colliding frames; full detail for 25 frames is too large to return (a 12-frame, 5-body sweep was 49 KB, with `pose_check` repeated per frame).
12. **Multi-driver sweeps report only the first driver** in `first_collision_value` and each frame's `value`, which is misleading when the first driver is a held joint.
13. **The angle-mate sign convention is undocumented** and had to be found with a probe sweep.
14. **`query_geometry` on an assembly returns no owning component per face**, so coaxial bores of different parts have to be told apart by coordinates.
15. **`check_interference` in threshold mode reports `distance_lower_bound_mm: 0.0` for every pair**, including parts far apart, and its summary points to a `warnings` field that is absent.
16. **`asm_add_component` has no batch form** (26 components took 26 calls) and repeats a long placement note on every reply.

## Smaller

17. `measure_part` returns no bounding box; `add_features` does.
18. `render_part(annotate=false)` still draws tile letters and axis triads, and may insert a section view unasked. Its caption reports missing view-ranking weights on every call.
19. There is no documented way to send an op batch from a file, so every recipe has to be passed inline by the client.
