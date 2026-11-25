# Public model-process traces and offline video rendering

This guide describes a local archival and presentation path for **public model
activity**. It does not expose hidden reasoning, alter simulation timing, or
prove a robot or service result.

## Scope and boundaries

The model trace may contain only explicitly public material:

- public reasoning summaries supplied by the Responses-compatible provider;
- public structured decisions, tool calls, and public JSON tool results;
- request errors/cancellation, plus worker/action receipt, activation, and
  completion events when their producer is connected.

It does **not** contain raw reasoning, opaque continuation state, Authorization
headers, API keys, request bodies, image/base64 payloads, or simulator ground
truth. A service that supplies no public summary is recorded as
`reasoning_summary_unavailable`; the system does not ask a model to recreate
hidden reasoning later.

`API_REASONING_EFFORT=xhigh` and `API_REASONING_SUMMARY=auto` are optional
request parameters exported before the process starts. When configured, the
Responses payload includes:

```json
{"reasoning": {"effort": "xhigh", "summary": "auto"}}
```

They do not establish that a configured service supports either option or that
it allocated a particular amount of reasoning computation. Unsupported options
remain a provider error: the client does not silently remove them, downgrade, or
retry. They also add no project token, output, media, tool-round, or request-time
quota.

## Creating a trace

The runtime-facing command accepts an explicit output directory:

```bash
.venv/bin/atlas run … --model-trace-output /absolute/path/to/public_trace
```

Trace producers create flat `*.jsonl` files and adjacent
`*.jsonl.status.json` receipts. Records carry a schema version, producer/order,
task identity, optional episode/attempt/spec/job/role/request IDs, wall and
monotonic emission times, optional simulation tick, and sanitized public data.
A receipt reports `complete`, `errors`, and `dropped`. A trace failure is
observational and must not veto a valid model action.

The current temporary full-task recorder forwards this option, the selected task package, and optional `--robot-config`. It records the resolved package/profile provenance and the filtered public `robot_context`; it does not record credentials, source media, simulator GT, or a claim that the configured asset was physically validated. The wrapper decorates that plugin's scene factory to add the spectator camera without mutating the plugin (the box plugin is frozen), and forwards its physics, randomization and evaluation unchanged. Omitted manifest/reference/catalog arguments use the task package, including reference-only mode. Its per-task camera profiles are authored framing inputs for the seven known task plugins; `runtime_visibility_verified=false` until a particular native recording is inspected, so profile selection is not a visibility guarantee.

Recorder integration is **partially in progress**: selector/provenance/camera support is implemented in [isaac_full_task_recording.py](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/isaac_full_task_recording.py), and its real FFmpeg seven-frame/every-PTS, cooperative-cancellation, and late-progress fixtures pass. It remains a tmp-only wrapper and has not yet performed the newly approved seven-task Dex3 debug batch. Those fixtures establish neither native Isaac capture nor a task result, physics success, public-trace completeness, or video delivery.

For a **separately authorized future real run**, this records a single debug
and public model events (fresh output paths required):

```bash
.venv/bin/python tmp/diagnostics/isaac_full_task_recording.py \
  tmp/diagnostics/my_task_recording \
  --task-config configs/tasks/box_transport.yaml \
  --robot-config configs/robots/scaletrack_g1_dex3.yaml \
  --debug-only --seed 17 \
  --model-trace-output tmp/diagnostics/my_task_public_trace
```

The wrapper exports the root environment for its child. This command really
calls the model service and launches Isaac; it was **not** run during the
refactor. `atlas run` without the recorder does not itself create robot videos.
The spectator placement remains the original scene's placement; inspect and
configure it for a new scene rather than assuming transport will be visible.
Do not use a historical sealed-recording copy as a launcher.

## Offline rendering

The renderer requires one or more flat public trace files, one or more original
50 Hz videos, the simulation tick represented by video frame zero, and a fresh
output directory:

```bash
.venv/bin/python tools/render_model_process.py \
  --trace /absolute/path/to/public_trace/worker-….jsonl \
  --trace /absolute/path/to/public_trace/parent-….jsonl \
  --video /absolute/path/to/third_person.mp4 \
  --video /absolute/path/to/robot_view.mp4 \
  --sim-start-tick 0 \
  --output-dir /absolute/path/to/model_process_render \
  --replay-seconds-per-page 5
```

Options:

- `--trace PATH` (repeatable): public event JSONL. Every selected record must
  have the same task ID and definition digest. A compilation chapter (`episode`
  `0` in current archives) and one runtime episode may be rendered together;
  retries and spec revisions in that runtime episode are retained. Different
  task/digest values or more than one runtime episode are rejected. The adjacent
  `.status.json` is consumed if present.
- `--video PATH` (repeatable): immutable original **constant 50 Hz** video. It
  is read only.
- `--sim-start-tick N`: nonnegative tick represented by video frame zero.
- `--output-dir PATH`: a fresh, nonexistent directory for rendered sidebars,
  offline replay, and manifest. This prevents overwriting or source aliasing.
- `--replay-seconds-per-page S`: positive duration that is an integral number of
  50 Hz frames (default `5`).

The renderer creates one `<video>_public_process_sidebar.mp4` per input and
`public_event_replay_offline_not_simulation.mp4`. The sidebar video is checked
against the input for exact frame count and per-frame PTS. It neither pads
physics nor regenerates original frames. Its entries synchronize only on a
parent-recorded `kind=event_received` or `kind=action_activated` with exact
`sim_tick`, whose public `event_id` matches the model/worker event under that
same task/digest, episode, attempt, spec version, and job sequence. Direct
parent lifecycle ticks (including revision, completion and termination) are
displayed even when they have no target event ID. UUID-bearing producer names
are supported. It never estimates simulation time from worker wall time.
Unreceived events remain labelled unknown. Include all worker files for the
selected episode and its compilation file, not just the parent archive; worker
files hold the full public content before UI truncation.

The replay is an explicitly labelled offline text reading aid, not a simulation.
It includes compilation as “simulation has not started,” preserves public
long-form Chinese/English/tool output through measured-line pagination, and
labels unavailable observation images rather than fabricating them. It renders
at 50 Hz with the requested exact page duration. Long receipt labels are visibly
marked as excerpts and the complete receipt remains in `render_manifest.json`.
Missing, unreadable, invalid, or incomplete producer receipts are visibly
labelled **INCOMPLETE** in both video products and are retained there.

The original videos remain unmodified. Old sealed videos that lack a public
trace must not be backfilled or represented as model-process evidence.

## Offline fixture evidence

The synthetic-only check is:

```bash
.venv/bin/python \
  tmp/diagnostics/generic-task-template.fg8yjvow/video/check_offset_and_renderer.py
```

It creates a new `render_edges_*` directory, produces changing synthetic frames,
invokes the real renderer CLI and ffmpeg, fully decodes artifacts, checks the
source hash and source/sidebar PTS, and deliberately supplies an incomplete
receipt. Public summary, unavailable summary, cancellation and unknown timing
are covered. The [verified edge-case output](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/video/render_edges_ur_2gv3c) contains the report and inspected images.

A second check consumes the archives generated by the actual application with
fake model/physics and overlays them on a 450-frame synthetic input:

```bash
.venv/bin/python \
  tmp/diagnostics/generic-task-template.fg8yjvow/check_renderer_full_episode.py
```

The [verified full-episode output](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/video/renderer_verified_flyxbeo2/rendered)
has a 450-frame sidebar and 404-page/4040-frame text replay. Every public text
line was checked across page boundaries, all videos fully decoded, source and
sidebar PTS matched, and source/trace hashes remained unchanged. Actual images
were inspected at request receipt 118, activation 228, revisions 260/400,
completion 375, termination 405, and in the compilation chapter. The fixture
uses 0.2 seconds per page for verification; normal reading defaults to 5 seconds
per page and can be paused. Earlier `runtime_actual_render*` outputs predate the
UUID-parent timing correction and are not final timing evidence.

These are synthetic presentations, **not robot videos, real service reasoning,
or task-success evidence**. The fake application's model finish and independent
geometry result deliberately differ.
