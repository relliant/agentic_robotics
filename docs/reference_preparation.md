# Reference preparation and direct catalog loading

The preparation path consumes real FK-complete numerical references. It does not synthesize standing, walking, stopping, support labels or task success. The [runtime index](/home/sia_luo/Project/agentic_robotics/configs/control/references.yaml) remains empty until actual assets are prepared.

## Bind the recovered video source

When importing the GMR result, supply the same authorized demo ID that will be given to TaskCompiler:

```bash
.venv/bin/atlas motion import-retarget \
  G1_Q29_NPZ G1_Q29_JSON OUTPUT_STEM \
  --motion-id DEMO_SOURCE_ID --demo-id DEMO_ID \
  --body-names BODY_NAMES.txt \
  --fk atlas_harness.adapters.kinematics_client.process:forward_kinematics \
  --support-phase unknown
```

`unknown` is valid source provenance, **not execution permission**. The recovered source keeps its true timestamps. Demo times are seconds on that same zero-based prepared-video timeline, not wall time, arbitrary frame numbers or retimed playback. NAS references must not receive a demo ID just to satisfy compilation.

## Cut actual source frames

```bash
.venv/bin/atlas motion slice SOURCE_STEM CUT_DEFINITION_YAML OUTPUT_STEM
```

The local YAML definition contains:

| Field | Meaning |
|---|---|
| `motion_id` | New, distinct reference ID |
| `start_s`, `end_s` | Model-selected half-open source interval `[start_s, end_s)` |
| `allowed_successors` | Explicit IDs of compatible next references; no inference from filenames |
| `execution` | Explicit stage, root/support, transition-limit, safe-stop and terminal-hold annotations |
| `support_phase` | Optional supplied string or one label per selected frame; omitted means retain the source labels |

Allowed execution fields are `root_body`, `support_bodies`, `transition_limits`, `safe_stops`, `hold_motion`, `execution_stages` and `demo_phase`. Transition limits name `max_support_drift_m`, `max_joint_jump_rad` and `max_velocity_jump`. A demo phase is one of reach/contact/lift/carry/place/release/retreat and requires a source already bound to the demo. These declarations must describe actual prepared motion; they are not contact/grasp/support judgments about the manipulated object.

The [cutter](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/core/reference_compiler.py) selects existing 50 Hz samples without interpolating artificial endpoints, changing root motion or recalculating edge velocities. Times remain on the original timeline. It records the requested interval, selected frame range and source reference ID. Old execution/stop/hold declarations are discarded because cutting changes endpoints; callers must supply appropriate new declarations. Unknown support stays unknown.

A segment shorter than a sample with no included frame fails. A requested endpoint may extend to the end of the last sample's 20 ms interval, but no extra frame is fabricated. Re-cutting preserves the original source identity while recording the immediate parent.

Outputs are numeric NPZ plus JSON. Existing outputs, including symlinks, are refused; metadata must serialize without NaN or object arrays. A write failure removes only files created by that save operation.

## Load the execution catalog

The existing index maps IDs directly to motion stems, absolute or relative to the project root. It also declares `hold_ids` and `initial_hold_id`. It does not search directories or select motions automatically.

```bash
.venv/bin/atlas motion catalog
.venv/bin/atlas motion catalog REFERENCE_CONFIG_YAML
```

The [loader](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/storage/reference_catalog.py) checks 50 Hz/wxyz/Z-up, ID/layout consistency, declared support and successor/stop/hold references. Unannotated recovered sources can be present for TaskCompiler but are not executable skills. Every executable skill requires a terminal hold and safe-stop declaration. A hold explicitly permits repetition. The existing ReferenceManager still checks actual numerical joins when scheduling and executing; catalog loading is not an IK, collision or dynamics certificate.

TaskCompiler can select either a full recovered source followed by cutting, or an already cut phase reference. The dispatcher accepts the corresponding source-linked cut, checks demo/phase identity, and checks the recorded interval against the compiled phase. It does not silently execute a different time range from the same demonstration.

This is a loading/preparation interface, not a development gate or a generated task library. The official 1,135-frame paired robot demonstration and nine NAS numerical sources with actual CUDA FK are now present. A real configured-model TaskCompiler run produced a validated seven-phase task on 2026-11-20. The CLI also has an `atlas run` entry; it has not completed a real Isaac task. The remaining preparation gap is the executable motion set and its annotations, not the absence of a demonstration or a new runtime bridge. The dispatcher already accepts source-linked phase cuts with matching demo, phase and exact interval.

The existing `atlas motion slice` CLI has now produced seven nonexecutable drafts from that real model output: 100 reach, 100 contact, 50 lift, 250 carry, 550 place, 49 release and 36 retreat frames. Together they reconstruct all 1,135 source samples. Timestamps, positions and all velocities match exactly; quaternion coefficients differ by at most 1.11e-16 from repeated normalization in `ReferenceMotion`. The first diagnostic incorrectly required bitwise quaternion equality; it was corrected to allow only floating-point normalization roundoff, without changing production slicing or motion values. Results are in the deletable [draft summary](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/phase-slices-normalized.GZtPBV/summary.json), not in the execution catalog. Support remains unknown, successors remain empty, and no execution stages, safe stops or terminal holds were invented. An actual `atlas motion catalog` call still exits 1 with `reference catalog is empty`; no physics was executed.
