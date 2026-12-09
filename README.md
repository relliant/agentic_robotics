# ATLAS task-switchable harness

## 许可证与版权

Copyright (c) 2026 本项目贡献者。本项目的原创代码及其配套文档采用 [MIT 许可证](LICENSE)。

第三方代码、机器人模型与网格、场景资产、权重和演示数据不因收录于本仓库或被本项目引用而获得 MIT 授权。使用或再分发这些材料前，请核对其各自的许可条款。

## QUICKSTART：启动 ATLAS 全流程仿真

在仓库根目录打开 Bash，先加载模型服务配置，再从下面两个场景中选一个运行。每次执行 `atlas run` 都会先调用配置的模型编译任务，再启动模拟器，进入从机器人观测、模型规划到冻结 ScaleBFM 控制的闭环。无需单独执行 `atlas task compile`。

### 1. 准备当前终端

以下示例使用本机 CUDA 和可见窗口（`DISPLAY=:1`），假定所选场景资产、ScaleBFM 和 SAM3 权重已就位。Isaac 使用根环境 `.venv`；MuJoCo 使用 `.venv-mujoco` 运行仿真，并通过根环境运行 SAM3。首次配置环境可查阅 [根环境说明](#environments) 和 [MuJoCo 安装说明](tools/mujoco/README.md#install)。

确认仓库根目录的 `.env` 已配置 `BASE_URL`、`API_KEY` 和 `API_MODEL`，在同一终端执行：

```bash
set -a
source .env
set +a
export DISPLAY=:1
```

### 2. 选择场景，运行一个完整调试回合

**MuJoCo · Scene13 开冰箱**（原生 G1/Dex3，模式 2）。模型根据机器人观测给出双手 TCP 和骨盆目标。保留 `--sam3-config`，让感知工具使用根环境中已安装的 SAM3。

```bash
.venv-mujoco/bin/atlas run \
  --task-config configs/tasks/locomanilab_open_fridge_scene13.yaml \
  --robot-config configs/robots/locomanilab_g1_dex3_mujoco.yaml \
  --control-mode 2 \
  --sam3-config configs/services/sam3_mujoco.yaml \
  --debug-only --seed 17
```

同场景也支持[开抽屉](configs/tasks/locomanilab_open_drawer_scene13.yaml)和[开烤箱](configs/tasks/locomanilab_open_oven_scene13.yaml)。将 `--task-config` 的路径换成对应的 YAML 即可。

**Isaac · 原始仓库搬箱**（ScaleTrack G1/Revo2，模式 7）。任务配置已指定官方机器人演示和全身参考动作。接受 Isaac/Omniverse EULA 后执行：

```bash
OMNI_KIT_ACCEPT_EULA=Y .venv/bin/atlas run \
  --task-config configs/tasks/box_transport.yaml \
  --debug-only --seed 17
```

### 3. 可选：启动时录制机器人视角和第三人称视角

需要录像时，先完成第 1 步，然后**直接选择下面一条录像命令，跳过第 2 步**。录像器会调用模型服务并启动一个调试回合，将同一回合的两个视角分别写成 50 fps MP4。示例使用当前工作区 `tmp/diagnostics` 中的临时脚本，需要保留这些脚本并安装 `ffmpeg`、`ffprobe`；仅克隆 Git 仓库不会带上录像器。

**MuJoCo · Scene13**　在仓库根目录的第一个终端执行。将 `scene=fridge` 改为 `drawer` 或 `oven` 可切换任务。三个入口均使用 G1/Dex3、模式 2 和种子 17。

```bash
scene=fridge
recorder="$PWD/tmp/diagnostics/scene13-render-fix-20261127.yexn55ne/recorder_v5"
mkdir -p "$recorder/outputs"
record_dir=$(mktemp -d "$recorder/outputs/$scene.XXXXXXXX")/run
printf '选镜头时，在第二个终端执行：cd %q\n' "$record_dir"
MUJOCO_GL=glfw ATLAS_MUJOCO_RECORDING_OUTPUT="$record_dir" \
  ATLAS_MUJOCO_RECORDER_HELPER="$PWD/tmp/diagnostics/mujoco-recording-wrapper-v4-20261127.bfNRov/mujoco_episode_recording.py" \
  .venv-mujoco/bin/python -u "$recorder/$scene/run_fullflow.py"
```

仿真复位后会停在第 0 帧等待选镜头。在**第二个终端**执行上面打印的 `cd` 命令。等 `preview_ready.json` 出现后，打开该目录的 `spectator_previews.png`，挑选能同时看到机器人和目标的机位。下面以 `0` 为例，可换成预览图中的 `0`–`7`；保存选择后，第一个终端会自动继续。

```bash
printf '{"candidate": 0}\n' > spectator_selection.tmp && mv spectator_selection.tmp spectator_selection.json
```

回合结束后，在该目录查看 `recording/robot_rgb.mp4`（机器人）、`recording/spectator.mp4`（第三人称）和 `recording/capture_manifest.json`（采集记录）。此版 MuJoCo 录像入口已做离线检查，尚未用它验证新的原生回合。

**Isaac · 原始仓库搬箱**　在完成第 1 步并接受 Isaac/Omniverse EULA 后执行。录像器沿用任务配置中的 G1/Revo2 和模式 7，自动设置第三人称相机。

```bash
record_dir=$(mktemp -d "$PWD/tmp/diagnostics/isaac-box.XXXXXXXX")/run
printf '录像输出目录：%s\n' "$record_dir"
.venv/bin/python tmp/diagnostics/isaac_full_task_recording.py "$record_dir" \
  --task-config configs/tasks/box_transport.yaml \
  --debug-only --seed 17 \
  --model-trace-output "$record_dir/public_trace"
```

在打印的目录查看 `debug/robot_view.mp4`（机器人）和 `debug/third_person.mp4`（第三人称）。`video_verification.json` 给出解码和逐帧时间戳检查结果，`debug/capture_manifest.json` 记录回合与采集信息。

### 4. 查看结果或运行正式组

- `--debug-only` 运行一个独立调试回合。若只运行正式组，将它替换为 `--no-debug --episodes 10`。省略这两种调试选项时，默认先运行一个调试回合，再运行十个正式回合。
- 回合结束后查看终端的 JSON 摘要。`model_declared_finish` 表示模型是否宣布完成；独立物理评估的 `status` 和 `geometry_success` 给出模拟器的评估状态和几何判定。
- 普通 `atlas run` 可追加 `--model-trace-output tmp/atlas-trace` 保存公开模型事件，每次运行选用新目录。第 3 步的两个录像示例已将事件写入各自输出目录的 `public_trace/`。若要把这些事件叠加到已有录像上，见[公开过程回放说明](docs/model_process_video.md#offline-rendering)。


This project independently implements the [approved reproduction plan](/home/sia_luo/Project/agentic_robotics/ATLAS_REPRODUCTION_PLAN.md), not the official ATLAS harness. Shared infrastructure now accepts explicit task packages through `--task-config`; the default task remains original Arena warehouse box transport with G1 body29 and articulated Revo2 hands. Task switching does not imply arbitrary robot support or successful physical execution.

## Fixed ScaleBFM conditioning modes (2026-11-25)

`--control-mode {1,2,7}` is independent of task and robot selection. CLI selection overrides optional task `control_mode`; omission defaults to **7**. One application uses one frozen actor and one fixed mode; close/recompose to change modes, with separate task digests and learner/replay/snapshot scopes. Existing mode-7 identity and reference execution remain compatible.

| Mode | Model command | Body reference requirement |
|---|---|---|
| 1 | Left/right TCP world positions and optional wxyz orientations | None; starts from measured TCP poses |
| 2 | Both TCPs plus optional pelvis world pose | None; starts from measured TCP/pelvis poses |
| 7 (default) | Existing reference selection and local TCP edits | Actual source motions/catalog and startup entry |

Modes 1/2 still run the model TaskCompiler, returning semantic compilation with `segments: []`. They do not load a full-body motion, use a hidden mode-7 warmup, or route through cuRobo IK. Continuous 50Hz target interpolation and holding are commands, **not measured arrival or task success**. The original independent hands, fast residual adaptation, slow revision and world-preserving retries remain. All target poses use configured **virtual, uncalibrated TCPs**; no physics/asset/gain tuning is included.

Offline inspection (no API or simulator):

```bash
.venv/bin/atlas task inspect --task-config configs/tasks/box_transport.yaml \
  --robot-config configs/robots/scaletrack_g1_dex3.yaml --control-mode 1
```

The same selector is accepted by `task compile`, `demo compile` and `run`; those commands still make real model requests and/or start Isaac when explicitly invoked. This feature's checks use the real CPU checkpoint with fake model/physics feedback only, not new native runs. See [sparse action format and semantics](/home/sia_luo/Project/agentic_robotics/docs/task_authoring.md#L64) and [validation status](/home/sia_luo/Project/agentic_robotics/docs/implementation_status.md).

## Task selection and public model-process replay

- [Task-authoring guide](/home/sia_luo/Project/agentic_robotics/docs/task_authoring.md): choose a prepared package or copy the [non-executable template](/home/sia_luo/Project/agentic_robotics/configs/tasks/template.yaml), supply real sources/assets and a trusted scene/evaluator plugin. Public compiler/dispatcher/workers require no task-specific branches. Reference-only compilation is model-driven too.
- `atlas task inspect --task-config …` is offline presence/schema inspection. `atlas task compile --task-config …` calls the configured model; `atlas run --task-config …` performs compilation and explicitly starts simulation. Close and rebuild the application to switch tasks; no live hot switching.
- Left/right semantic hand modes, descriptive stages, unique segment IDs with repeatable labels, task/digest-scoped jobs/evidence/replay/snapshots replace global box-stage assumptions. The original box package retains full transport/support/release/retreat/stability semantics and effective physical settings.
- Exported environment now requests `API_REASONING_EFFORT=xhigh` and `API_REASONING_SUMMARY=auto`. Exact configured service/model is unchanged; real service acceptance of these parameters is **not yet tested**.
- The nominal TCP-offset 0.15m amplitude limit is removed from prompt/parser/controller. Finite `[2,3]` shape, smooth interpolation and 0.008m/tick rate remain; fast residual bounds/exploration are unchanged. This is not a reachability or stability guarantee.
- Optional `--model-trace-output` archives public summaries, outputs, tools and sparse execution events before UI truncation. [Process-video guide](/home/sia_luo/Project/agentic_robotics/docs/model_process_video.md) covers synchronized excerpts and complete paginated public-text replay. Hidden reasoning, credentials, base64 media and simulator GT are excluded; missing summaries/timing remain explicitly unknown.

This refactor is verified offline with real source arrays, spawned fake models, real CPU frozen actor calls and synthetic FFmpeg footage. **No new real API or Isaac run, no second physical task success, no new robot video.** Historical physical failures and sealed deliveries below remain unchanged.

Stage one, approved on 2026-11-19, uses **official HumanoidArena robot demonstrations** and defers human-motion recovery/retargeting. TaskCompiler, SAM3/RGB-D tools, model planning, one frozen ScaleBFM, fast adaptation, slow revision and world-preserving retries remain in scope. Stage two adds GVHMR/GMR as another motion source. Provider-neutral compilation and Isaac application wiring are implemented. SAM3 weights are present at the user-selected location and have passed a real local CUDA RGB inference check. The user has approved the experiment plan, authorized Isaac EULA acceptance, and configured a Responses-compatible API through root environment variables. Formal reference preparation and an original-scene inspection launch have now passed; closed-loop model/control integration remains in progress. **No full Isaac task or real-robot success has been demonstrated.** Details are in [implementation status](/home/sia_luo/Project/agentic_robotics/docs/implementation_status.md).

## Environments

Use only environments created by uv inside this project:

| Environment | Purpose |
|---|---|
| Root Python 3.11 | Harness, ScaleBFM, SAM3, GMR/ScaleRetarget, learner and Isaac integration |
| GVHMR Python 3.10 | Offline video preparation and human-motion recovery |
| Independent cuRobo Python 3.11 | FK/IK through a bounded local stdio child process |

cuRobo is split only because an actual conflict was established: Isaac requires `websockets==12`, whereas cuRobo's required viser dependency needs `websockets>=13.1`. Do not remove upstream dependencies or alternate incompatible groups in the root environment. Worker processes otherwise share compatible environments; no external Conda/venv, global `PYTHONPATH`, or external editable installation is used.

All three project locks exist. Root **base + perception + simulation** synchronization completed: Isaac Sim/kernel 5.1.0.0 and local IsaacLab 0.48.8 distribution metadata are present; local SAM3 0.1.0 imports successfully. SAM3's actual `pkg_resources` dependency requires `setuptools<81` (locked to 80.10.2); upstream was not modified. Root retarget remains deferred for stage two. [GVHMR](/home/sia_luo/Project/agentic_robotics/tools/gvhmr/uv.lock) and [independent cuRobo](/home/sia_luo/Project/agentic_robotics/services/kinematics/uv.lock) synchronization and import checks completed. GVHMR uses Torch 2.3.0+cu121; root/cuRobo use Torch 2.7.0+cu128. Installation/imports do not prove Isaac startup or model inference. The first authorized Isaac launch exposed missing extension caches and the initial wheel-stub download failed SHA-256 verification. A newly authorized direct download from NVIDIA subsequently matched the official size and SHA-256. Kit, Kit SDK and Physics caches are now installed at 5.1.0.0; no checksum bypass or IsaacLab branch switch was needed. The locked offline sync succeeded. `uv pip check` still exits 1 because official Decord 0.6.0 advertises `py3-none` in its wheel filename but `cp36-cp36m` inside its WHEEL metadata. Actual project Python 3.11 import and decoding of the official video passed. On 2026-11-19 the user explicitly accepted this known upstream metadata defect as nonblocking; do not reinstall Decord or alter its wheel tags merely to silence it. The official artifact remains unchanged, and the actual dependency-check exit status remains 1.

**Lock update and preservation sync completed (2026-11-20):** after the user explicitly authorized and personally stopped `corplink.service`, ordinary same-cache `uv lock --dry-run` and `uv lock` succeeded without EPERM. The lock adds only `h5py 3.16.0` and its root simulation dependency metadata; all existing package versions, sources and artifacts remain unchanged. A subsequent locked sync refreshed only editable `atlas-harness`, preserving NumPy 1.26.0, Torch 2.7.0+cu128 and Isaac 5.1.0.0. Both exclusions below are needed: without the Decord exclusion, uv proposes reinstalling the accepted upstream wheel-tag defect. Actual `uv pip check` still exits 1 for Decord alone; no wheel was retagged or reinstalled. Earlier Replicator/Kernel metadata refusals were not worked around by changing caches, permissions or using root uv. Do not use plain sync.

```bash
# Preserve the verified Kit wheel and accepted Decord wheel:
uv sync --locked --group perception --group simulation \
  --no-install-package isaacsim-extscache-kit --no-install-package decord \
  --inexact --link-mode copy
# Stage-two human recovery environment:
uv sync --locked --project tools/gvhmr
.venv/bin/atlas --help
.venv/bin/atlas status
```

Downloads use official sources and, when needed, the user-authorized command-scoped Mac proxy. Check the current port forward: on 2026-11-20 Mac port 7897 maps to host port 17897, so commands on this host use `http://127.0.0.1:17897`, not the old host port 7897. Temporary build/download cache belongs in the project's [tmp directory](/home/sia_luo/Project/agentic_robotics/tmp). Copy linking avoids making environments depend on deletable cache symlinks. Do not weaken TLS, change system proxies/SSH trust, use unofficial mirrors or retry indefinitely.

## Resource and inference status

`atlas status` checks local paths/configuration and installed distribution metadata only. It does not initialize CUDA, load checkpoints, launch Isaac, contact APIs or access hardware. A `present` result is **not** model validation or readiness.

- The official **ScaleBFM M** checkpoint was downloaded from `WeishuaiZeng/ScaleBFM` into the required [pretrained_models directory](/home/sia_luo/Project/agentic_robotics/third_party/ScaleBFM/pretrained_models), and [tracker configuration](/home/sia_luo/Project/agentic_robotics/configs/control/scalebfm.yaml) points to it. Actual CPU/CUDA actor-only inference passed with synthetic state/reference inputs. This is not Isaac tracking.
- SAM3's HF checkpoint URL returned HTTP 401, but the user subsequently authorized [ModelScope facebook/sam3](https://www.modelscope.cn/models/facebook/sam3/files). The complete local file matches the official SHA-256 and **actual CUDA inference on one recorded RGB frame passed**. The project wrapper uses upstream's BF16 autocast context and returns float32 scores/boxes; no upstream code was changed. ModelScope labels this repository `USER_UPLOAD`, so do not infer official Meta control from its name. See [provenance](/home/sia_luo/Project/agentic_robotics/docs/source_notes.md). Live RGB-D and Isaac coexistence remain unverified. GVHMR/detector/SMPL-X are separate stage-two needs.
- The configured robot now uses the [ScaleTrack-body/Revo2 USD](/home/sia_luo/Project/agentic_robotics/assets/robots/scaletrack_g1_revo2/scaletrack_g1_29dof_revo2.usda), generated by the native composition CLI from the actual official ScaleTrack USD plus selectively copied Revo2 branches. Static reopening confirms 74 rigid bodies, 51 revolute joints, ten native mimic constraints and one articulation. This is not a physics or tracking result. The [legacy URDF](/home/sia_luo/Project/agentic_robotics/assets/robots/g1_revo2/g1_29dof_revo2.urdf) and [legacy USD](/home/sia_luo/Project/agentic_robotics/assets/robots/g1_revo2/g1_29dof_revo2.usd) remain untouched; the new selection fails explicitly if missing and never falls back to URDF conversion. Body inertias are official values with Revo2 mass added, not an exact hand-mass substitution or training-equivalent mass model.
- Following two interrupted transfers and the user's fresh retry authorization, the official Google Drive scene ZIP completed at **2,683,806,071 bytes**. All 1,406 entries passed CRC, and the original files were extracted into [Arena assets](/home/sia_luo/Project/agentic_robotics/third_party/HumanoidArena/isaaclab_twist2_g1/assets). The configured warehouse, box and shelf USD files are present. Original-scene initialization and RGB-D now pass, while several original local/remote MDL materials still fail, so transitive asset closure is not fully healthy; asset licensing also remains unverified. The computed archive SHA-256 is a local fingerprint, not a match to an independently published checksum. No toy scene substitutes for these assets.
- Official `WilliamWang16/HumanoidArena_raw` has paired robot state/action and front video under CC-BY-NC-4.0. A **1135-frame / 22.70-second box-transport recording**, its raw source and demo manifest are now persisted under data, along with a reference compiled using actual CUDA cuRobo 14-link FK. Local CLI reloads verify provenance, names and timing. All-zero source hand-binary labels do not negate visible bimanual box transport; they also cannot establish release or success. Task-phase support remains `unknown`; the executable catalog contains only the separate initial waiting hold described below, and dataset object GT stays outside agent/learner inputs.
- [VLM configuration](/home/sia_luo/Project/agentic_robotics/configs/services/vlm.yaml) selects the user's Responses-compatible service. The client reads exported `BASE_URL`, `API_KEY` and `API_MODEL`; allowed media scopes are the official demo and simulation robot RGB. The initial text request was refused before HTTP. After the user restored access and explicitly authorized a retry on 2026-11-19, real text, official-demo image input, and a native function-call/result continuation all completed. This verifies those request paths, not semantic accuracy or TaskCompiler/task success. No replacement provider/model was selected and credentials were not logged.
- NVML warnings remain. Successful CUDA numerical inference does not establish Isaac/Vulkan readiness. No driver changes, reboot, DDS, LCM, serial or other robot hardware access occurred.

## Stage-two offline video and human-motion path

### 1. Prepare a genuine 30 Hz video

```bash
.venv/bin/atlas video prepare INPUT_VIDEO OUTPUT_30HZ_MP4 TIMELINE_JSON
```

The local input must have appropriate usage rights. FFprobe reads source PTS; FFmpeg resamples timestamps, then encoded PTS are checked against the source/30 Hz/50 Hz mapping. Existing outputs and aliases are refused; staging stays under the project tmp directory. Preparation does not upload video.

### 2. Recover global SMPL-X with GVHMR

```bash
.venv/bin/atlas video recover \
  OUTPUT_30HZ_MP4 GVHMR_WORK_DIR GLOBAL_SMPLX_NPZ GLOBAL_SMPLX_JSON \
  --mapping-json TIMELINE_JSON
```

This invokes GVHMR's static-camera preprocess/predict path with CUDA and a local checkpoint, without rendering. `--checkpoint` can override its configured default. The work directory must be fresh and under project tmp; stale cached outputs and existing exports are refused. AY global parameters and per-coefficient median shape are exported as numerical NPZ plus JSON, not pickle/object arrays.

### 3. Retarget with ScaleRetarget GMR

```bash
.venv/bin/atlas retarget \
  GLOBAL_SMPLX_NPZ G1_Q29_NPZ G1_Q29_JSON \
  --source-fps 30 --target-fps 50
```

The wrapper uses ScaleRetarget's `AmassLoader` and `GmrRetargeter`, with the viewer disabled. Licensed SMPL-X models are required (`--body-models` overrides their default location). It converts AY roots about the shaped canonical pelvis into Z-up and derives q29 ordering from named MuJoCo hinge joints, excluding the free root. Temporary compatibility archives are cleaned up; formal output contains root xyz/wxyz, named q29 and timestamps.

## Stage-one robot demonstrations

The official raw TWIST2 reader imports measured world root/body29, verifies named joint order and video timing, excludes object GT/target actions, and supplies real FK-complete source motion rather than another body controller. The two longer locally viewed candidates visibly transport a box despite all-zero hand-binary labels; those labels alone do not establish grasp or release. See [robot-demonstration preparation](/home/sia_luo/Project/agentic_robotics/docs/robot_demonstrations.md) for provenance, boundaries and the `motion import-arena` / `demo inspect` commands. Source import does not automatically create executable holds or a completed task.

## Reference-motion import

Use explicit source joint, target joint and requested body manifests. The project FK callback launches the separate cuRobo environment and maps columns by name, not array length:

```bash
.venv/bin/atlas motion import \
  INPUT.csv OUTPUT_STEM \
  --motion-id ID --source-fps FPS \
  --source-joints SOURCE_NAMES.txt --target-joints TARGET_NAMES.txt \
  --body-names BODY_NAMES.txt \
  --fk atlas_harness.adapters.kinematics_client.process:forward_kinematics \
  --support-phase PHASE

.venv/bin/atlas motion import-retarget \
  G1_Q29_NPZ G1_Q29_JSON OUTPUT_STEM \
  --motion-id ID --body-names BODY_NAMES.txt \
  --fk atlas_harness.adapters.kinematics_client.process:forward_kinematics \
  --support-phase PHASE

.venv/bin/atlas motion inspect OUTPUT_STEM
```

The [stdio client](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/kinematics_client/process.py) requires a synchronized project-owned cuRobo environment. It reuses its child across FK chunks, limits numeric JSON message sizes, names all joints/links and closes the child on deadline/protocol failure. No socket, pickle, runtime files or per-tick FK is used. Transport was checked with fake kinematics and then with **actual CUDA cuRobo**: 14-link FK, full world-root rotation/translation, separate left/right wrist IK from perturbed seeds, FK verification and child cleanup passed. Single-target IK preserves YAML joint locks while selecting only the requested tool frame. These small known-reachable cases do not establish collision/support constraints or task feasibility.

Both importers save `atlas-reference-motion-v1` numerical NPZ plus JSON and resample to 50 Hz. For video sources, `motion import-retarget --demo-id DEMO_ID` binds the recovered reference to the authorized demo. `--support-phase` is an explicit annotation, not inferred contact. Existing numerical outputs are never overwritten.

```bash
.venv/bin/atlas motion slice SOURCE_STEM CUT_DEFINITION_YAML OUTPUT_STEM
.venv/bin/atlas motion catalog
```

The cutter keeps real samples, root displacement and velocities on the source timeline; it discards obsolete transition declarations rather than generating stop/hold motion. The catalog loads direct configured paths and validates names, layouts, timing and numerical metadata; support/successor/stage/stop annotations no longer qualify model-selected execution. Offline compilation still checks source identity and cut times. See [reference preparation](/home/sia_luo/Project/agentic_robotics/docs/reference_preparation.md) for the annotation format. The executable catalog now contains only the initial waiting hold `nas_standing_hold_A351_3p52_4p08`; `atlas motion catalog` exits 0. This formal 28-frame slice uses source frames 176:204 (3.52–4.08 s), explicitly permutes named joints into the control body layout, and retains the source velocities and root motion. Its `kinematic_double_support` annotation records trajectory-analysis evidence—ankle heights 0.031688–0.034696 m, maximum speed 0.007563 m/s and coordinate spans no greater than 0.000388 m—plus the threshold, method, assumed source ground 0 and uncertainty. It is not force-contact evidence, box support or an exactly stationary pose: retained per-cycle drift is about 0.000578 m/0.00381 rad. Repeat seams are bounded (ankles ≤0.001315 m, joints ≤0.04931 rad, linear velocity ≤0.02568 m/s, angular velocity ≤0.25944 rad/s), and existing checks pass a 280-preview-tick repeat. The approved plan permits this trajectory analysis; force contacts are not a prerequisite for the initial waiting hold. This is the base configuration index, not the complete task runtime catalog: formal task preparation adds the compiled official cuts in memory. Separately, the official measured demo and nine NAS sources with actual CUDA FK are present, and the model's seven formal phase references retain all 1,135 source frames. Their support remains unknown and `allowed_successors` remains empty; those annotations no longer disqualify execution. The later actor-order comparison passed bounded tracking, while complete task execution remains unproven.

## Robot asset preparation

The current task selects `asset_source: scaletrack_revo2`. Its formal asset has already been generated. To prepare a fresh, non-existing output, the explicit native composition entry is:

```bash
DISPLAY=:1 OMNI_KIT_ACCEPT_EULA=Y .venv/bin/atlas robot compose-scaletrack-revo2
```

Defaults select the actual [official ScaleTrack USD](/home/sia_luo/Project/agentic_robotics/third_party/ScaleBFM/ScaleTrack/source/scaletrack/scaletrack/assets/robots/g1_29dof/g1_29dof.usda), the [existing Revo2 donor](/home/sia_luo/Project/agentic_robotics/assets/robots/g1_revo2/g1_29dof_revo2.usd), and the new formal derived output. The command refuses to overwrite an existing output; use `--help` for explicit source/output arguments. It references the official default robot prim, preserving body inertias, joint properties and seven 0.01 m capsules per foot, then copies only the Revo2 branches and their dependencies. Both original fixed-hand half-sphere visuals/collisions are disabled; no old-body foot hull or articulation is imported. Native generation and an independent static reopening passed ([structure report](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scaletrack-compose-native.A1YtTb/structure.json)); full composition-error enumeration is unavailable in this binding, not zero.

For this source the wrapper adopts official robot self-collision, damping/depenetration and solver settings while preserving Arena scene/material, initial pose and controller gains. Camera/contact paths follow the official nested body layout; see [runtime wiring](/home/sia_luo/Project/agentic_robotics/docs/runtime_composition.md). After the fifth debug, the 2026-11-23 timestep adjustment changed physics from `.005 × 4` to `.001 × 20`, retaining 50 Hz policy/reference updates and holding each target for 20 ms. This matches TWIST2's box-task timing, not ScaleTrack's original training timestep; only offline checks have passed for the new setting, not physical stability or full-task execution. Earlier run results retain their original `.005 × 4` timing. The asset replacement was not an isolated foot-geometry comparison. Missing selected USD is an error before Kit startup, never a request to regenerate the legacy body.

Legacy preparation commands retain their original meanings; they do not build or replace the currently selected official-body asset:

```bash
.venv/bin/atlas robot build \
  --output assets/robots/g1_revo2/g1_29dof_revo2.urdf

.venv/bin/atlas robot convert-usd INPUT.urdf OUTPUT.usd --headless
```

USD conversion explicitly launches Isaac before importing its converter; `--force` requests regeneration. The adapter preserves articulated Revo2 and mimic joints, leaves the root floating, does not merge fixed joints, and creates zero-gain position drives. The user explicitly authorized EULA acceptance. Launches now use command-scoped `OMNI_KIT_ACCEPT_EULA=Y`; the original noninteractive EULA block is resolved. The first authorized launch reached extension loading but failed to resolve its uncached registry dependencies. Official extension-cache packages were added to the existing uv simulation group, but synchronization failed on the Kit wheel's SHA-256 mismatch. A fresh official wheel download subsequently passed the declared SHA-256, and all three caches are now installed. The bounded visible retry reached `Simulation App Startup Complete` and exited 0, but logged short reads, `Operation not permitted` while loading USD schemas, missing MDL modules and unresolved robot visual references. Generated files remain [conversion drafts](/home/sia_luo/Project/agentic_robotics/tmp/conversions/g1_revo2_verified_kit), not validated formal assets. A read-only follow-up found sampled affected configs intact and matching installed wheel RECORD hashes, with ordinary ownership/permissions and ample disk space. The launch instead short-read unrelated files at 0/4096/8192-byte boundaries before TOML/MDL failures; explicit schema EPERM followed. A subsequent user-run ordinary-terminal conversion still had 13 short reads and a schema EPERM, so an agent-runner-only explanation is not supported. The read failure was still unresolved at that stage; the later user-authorized service-stop comparison is described below. Separately, the loaded NVIDIA kernel module is 570.172.18 while nvidia-smi attempts NVML 580.178 (installed library target 580.178.04), establishing a driver/library mismatch—not a proven Isaac 5.1 version incompatibility. Visual-reference failures occur later during conversion and are not yet explained independently. Further converter-base inspection itself returned EPERM and stopped; no PXR query or alternate-access workaround was attempted. No checksum or file-access restriction was bypassed. Startup markers and generated files do not establish a healthy GUI, valid conversion or task execution.

A later user-run syscall trace did not reproduce the read failures, but still exposed a missing `h5py` dependency and 360 unresolved visual-reference warnings; it does not validate the final USD. User-authorized external-environment comparisons are now closed: native `env_isaaclab` startup returned with short reads/schema EPERM, and the single native `haic` launch segfaulted before startup completion (exit 139). Neither was a healthy baseline. They were diagnostic exceptions only, not replacement project environments; their dependencies/source were not repaired. Work has returned to the project-owned dependencies and original implementation plan. The 360 visual warnings reduce to 15 links whose URDF intentionally has no visual geometry, not 360 missing physical links. A subsequent normal project Kit inspection still failed in AppLauncher after six short reads and four schema EPERM errors; `omni.ui` did not load, so the script never reached the existing USD or produced its structural report. Its exit 0 and Startup Complete marker are not success. No visual references were removed, and no USD was promoted to a formal asset.

**Post-stop inspection (2026-11-20):** after the user explicitly authorized and personally stopped `corplink.service`, the same-cache lock update succeeded and project AppLauncher no longer reproduced short reads, schema EPERM or missing MDL modules. A remaining diagnostic-only API error (`Stage.GetCompositionErrors` is absent in this installed Python binding) was exposed before Kit shutdown and corrected without changing upstream code. The subsequent [actual structure report](/home/sia_luo/Project/agentic_robotics/tmp/conversions/project-usd-structure.A5Nf2X/report.json) confirms all 82 URDF links, visual meshes on every link that should have them, 128 total meshes and 51 revolute joints. Full composition-error enumeration remains unknown, not zero. Fifteen empty-visual reference warnings remain; the source URDF has ten mimic declarations but the inspected old USD has no applied Mimic schemas. Its conversion config had `convert_mimic_joints_to_normal_joints=False`, which was subsequently found to disable native mimic parsing in the installed IsaacLab version, contrary to the field name. NVML/NGX/OptiX errors also remain. This inspection did not step physics, load the original task scene or promote a robot USD. The service remained inactive; a residual user process had no fanotify fd in the ordinary-permission inspection. The before/after comparison strongly implicates the file-access component, but does not identify a particular FAN_DENY event or product policy.

**Native mimic repair (2026-11-20):** the project [conversion wrapper](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/robot_asset.py#L14-L35) now enables the installed converter's actual `set_parse_mimic` option through that misleadingly named field. A fresh forced CLI conversion and [structure report](/home/sia_luo/Project/agentic_robotics/tmp/conversions/robot-mimic-native.d1e9Oi/report.json#L220) confirm exactly ten native Mimic schemas, the correct same-side proximal reference joints, gearing equal to the negative URDF multipliers, zero offsets and no follower drive attributes. All 82 links, expected visual meshes and 51 revolute joints remain. Each hand still accepts six normalized channels: six active joints plus five mechanically coupled followers do not require eleven independent commands. No upstream source, actuator grouping or manual schema authoring was changed. The fifteen known empty-visual warnings are not a prerequisite to fix; per the user's direction, leave them alone unless a concrete loading/physics/perception failure points to them. The new conversion and inspection both have zero short reads/EPERM/MDL mentions but retain NVML/NGX/OptiX errors. Existing old USDs are not repaired automatically by changing the wrapper. The user subsequently explicitly accepted the official hand asset and directed us to skip a separate physical-following check and proceed to original-scene integration. This check is skipped, not passed. The user personally observed the native Isaac GUI displaying normally and confirmed display availability; NVML errors are accepted as nonblocking. Do not make warning cleanup or standalone hand validation prerequisites. Formal asset integration, camera output, contact and closed-loop task execution are reported separately as they actually run.

## Model-driven runtime

The multimodal model owns high-level planning, entity association and grasp/support/release/retreat/completion judgments from observation sequences. SAM3, RGB-D geometry and cuRobo are optional analysis tools, not replacement planners or hand-written contact authorities.

The [dispatcher](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/dispatcher.py) accepts structured `execute / observe / revise / retry / finish / abort` decisions. **At the user's explicit request on 2026-11-23, project-added action-age and semantic admission gates are removed.** Old supplied captures remain valid sources; unknown review, support/grasp labels, stage/hand combinations, 25 HOLD ticks, reference annotations and retry counts do not veto model decisions. The execution layer retains actual source/current-context identity, schema, finite numerical/physical limits and continuity. Optional review/revision errors are nonblocking; no extra confirmation call is added. One frozen ScaleBFM controls body29, with independent Revo2 commands. Model-selected TCP offsets, including with CLOSE/RELEASE, modify nominal references smoothly and remain separate from learned residuals. Observe/revise do not issue hand/body commands. Retry preserves the world and current hand; an already active entry finishes continuously before attempt bookkeeping. `model_declared_finish` (and the compatibility `success` field) records only the model declaration, never independent physical verification.

The [model worker](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/model_worker.py) runs review/planning and optional same-batch revision with provider-neutral image blocks. [Application composition](/home/sia_luo/Project/agentic_robotics/docs/runtime_composition.md) loads one frozen tracker, both hands and fast learner. `compile_demonstration()` invokes TaskCompiler in a spawned worker before simulation, using PTS-selected frames from one explicit demo manifest. **Online and offline model calls have no project-imposed text, token, frame, media-byte, tool-round or request-duration quotas**, as explicitly requested on 2026-11-23. SAM3 returns every detection with visible-depth statistics over all valid pixels, not semantic judgments. Explicit cancellation/application shutdown closes the worker, including blocked provider I/O; there is no automatic model deadline. Schema/provenance, physical/action limits, concurrent queue capacity and bounded display/replay memory remain; the observation-cache window does not expire submitted jobs or accepted actions.

The CLI now includes `atlas demo compile` and `atlas run`. The experiment entry launches Kit once, uses an isolated debug application, then builds a fresh main application over the same simulator. The main group retains learner/replay and activated task revisions, and reports bounded episode summaries with actual randomizer seeds. Navigation candidates distinguish nominal scheduled world endpoints from measured root-relative displacement and tracking error; live clearance is still unknown because the observed-space envelope is not connected. Visible runs construct an Isaac-native operation panel after Kit startup, with bounded model events and a separate current-state label; optional external callbacks are off the control thread. Responses tool continuations preserve full active multi-round history privately without a count-based eviction cap, and are released with their conversation handles. These integrations have passed offline interface checks. Real Responses text, official-demo image input and native tool continuation passed. Earlier TaskCompiler attempts failed on arbitrary offline budgets, then on ambiguous/undocumented output fields; those are historical failures, not current limits or proof of missing demonstration phases. Offline limits have now been removed throughout the public path, tool descriptions explain sparse PTS sampling, and the role lists the exact accepted hand-stage and predicate values without weakening validation.

**Real TaskCompiler compilation passed on 2026-11-20:** the production `atlas demo compile` command, using the exact configured service/model and official 22.70-second paired robot demo, exited 0 and returned a validated seven-phase `CompiledTask`. The model selected reach 0–2 s, contact 2–4 s, lift 4–5 s, carry 5–10 s, place 10–21 s, release 21–21.98 s and retreat 21.98–22.70 s, all bound to the measured official source. `predicate_params` is empty, retaining built-in observation requirements rather than asserting grasp/support/success. The one-off [result](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/live-compile.GZtPBV/compiled.json) records the actual output; it is not a runtime dependency or physical validation. The original-scene archive is complete and extracted, all three extension caches are installed, and a subsequent production-launcher inspection with the previous URDF-derived robot initialized the original task scene and returned real RGB-D. File-read/schema failures did not recur, but original scene-material failures remain and the executable catalog contains only an initial waiting hold; navigation/manipulation/carry/stop chains are still missing. **No closed-loop Isaac task execution has passed.**

**All model-usage limits removed (2026-11-23).** This supersedes the earlier offline-only relaxation and online bounded defaults. The public model APIs no longer accept budget/deadline parameters, and `--compile-timeout` has been removed. The Responses request omits `max_output_tokens`; HTTP/SSE reads have no project byte cap or usage timeout. Demo probe/decode has no source frame/duration, image-size, per-read or subprocess time cap. `read_demo_segment(start_s, end_s, count)` lets the model choose any positive sample count, limited only by available source frames. Task phrases, association/reference IDs, reasons and SAM3 queries are not rejected by arbitrary text lengths. Defaults such as seven initial overview frames are sampling choices, not maximum allowances. Service/model-native limits still apply; network failures are surfaced without automatic retries. Explicit cancellation remains, with blocked I/O interrupted by closing the worker process rather than claiming urllib is asynchronously cancellable.

[Local focused checks](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/model_usage_removal_check.json) passed with 42,000-character context/tool results, 140 cumulative image blocks (62,072,920 bytes), seven responses, 8.1 MB JSON/SSE responses and 40 native continuation turns; released conversations leave no continuation cache entries. Real spawned fake-client review/planning accepted 24 captures plus 40,000 additional context characters. Spawned offline compilation accepted 24 initial plus six reads of 20 frames (144 total), produced seven validated segments, and a blocked fake client was cancelled through the parent. Schema/media authorization remain effective. The stale-evidence rejection exercised in that historical check was subsequently removed by the user's action-admission requirement. These checks use fixtures, not real model inference or robot physics.

From the project root, export the user-supplied environment without printing its contents:

```bash
set -a
source .env
set +a
export DISPLAY=:1
export OMNI_KIT_ACCEPT_EULA=Y

.venv/bin/atlas demo compile \
  data/demos/humanoidarena/arena_box_twist2_1776605980780576.json \
  --reference arena_twist2_1776605980780576_measured=data/reference_motions/arena_twist2_1776605980780576_measured

.venv/bin/atlas run \
  data/demos/humanoidarena/arena_box_twist2_1776605980780576.json \
  --reference arena_twist2_1776605980780576_measured=data/reference_motions/arena_twist2_1776605980780576_measured \
  --episodes 10 --seed 17
```

**Episodes have no tick or elapsed-time limit (2026-11-25).** `--max-ticks` and the runtime API's `max_ticks` argument have been removed; old invocations fail explicitly. Each episode continues until model finish/abort, explicit cancellation, fall or a real execution/worker fault. Finite-reference exhaustion continues closed-loop terminal waiting, not episode termination. The 50Hz pacing, user-selected episode count, bounded memory and cleanup remain.

`run` invokes the model compiler itself; running `demo compile` first is optional. Use `--debug-only` for exactly one isolated debug episode, then `--no-debug --episodes 10` for a fresh main group. With neither flag, the default remains debug plus ten main episodes. These are implemented entry points, not commands that have completed the experiment. Model semantic success is reported separately from the simulator-internal Arena box-on-shelf geometry result; the latter does not prove release, retreat or stable completion.

**Full-flow integration (2026-11-22):** the user accepts the official HumanoidArena motions as usable references. The runtime now adds exact cuts from the current `CompiledTask` and formal full-source mapping to the in-memory catalog. Missing foot-support annotations and an incomplete stop graph do not exclude these official references; their labels remain unknown rather than fabricated contact. This supersedes the historical “only initial hold executable” limitation for `atlas run`, while the standalone configured base catalog still contains the initial hold. New execution wrappers preserve source timing, named layouts and world-frame continuity. Model proposals do not immediately change hand commands, and the model still owns current-scene grasp/support/release judgments. The 2026-11-24 terminal-wait repair supersedes the original reference-exhaustion failure: after every real source frame is consumed, fresh closed-loop control continues on a clearly derived stationary terminal pose until the model selects a continuation, retry, finish or abort, or an existing episode termination condition occurs. It does not replay the skill or freeze physics.

The previously corrected actor input/output joint mapping is retained. The four-arm comparison established a bounded four-second smooth-entry/hold pass with both corrections, not full-task success; no longer standalone hold or hand-following validation is required before full-flow debugging. The temporary full-task recording wrapper records synchronized robot and non-agent spectator RGB from reset through the final completed control tick for both successful and failed episodes. Its encoder/interface checks are not new robot-video evidence; actual full-flow outcomes are recorded in [implementation status](/home/sia_luo/Project/agentic_robotics/docs/implementation_status.md).

**2026-11-23 targeted repairs:** generic cross-reference entry now uses localized one-tick endpoint tangents, an independently bounded smooth middle, named physical pose limits and the existing stateless FK. Episode startup and actor/physics remain unchanged. This removes the global-Hermite position excursion without rewriting official references; recorded versus incoming FK chord differences remain explicit, not a claim of full-body discrete velocity continuity. The temporary recorder now supports cooperative cancel-file finalization, episode-bound frozen progress summaries and non-vacuous whole-video verification. These numerical/fixture checks do not establish a new physical task result.

**Second full-task debug (2026-11-23, historical):** the second run completed 15,000 ticks / 300 simulation seconds but remained in OBSERVE: all 2,980 worker submissions errored, with zero activated actions, learning updates or semantic revisions. Worker submissions are not API-call counts. The recorded result is unsuccessful at the tick limit, not a new reported fall; independent shelf geometry is false. Both complete 15,001-frame / 50 Hz streams fully decode. Eight spectator samples show the robot head/feet and table/box without the previous warehouse occlusion; this is not a per-frame visibility claim. The five-file [video package](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-second/video_delivery) was copied to the user's Mac Downloads. A local reconstruction confirmed the removed 32,000-character cap could reject before any client call; historical individual errors were not retained, so it does not prove every failed job had that cause. Error summaries are now retained, and nonretryable local errors explicitly terminate.

After removing all model usage quotas, a fresh production compilation with the exact configured service/model **exited 0 with empty stderr and seven validated phases** ([result](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/no-usage-cap-compile.nqoNll/compiled.json)). Compilation is not task success; the subsequent actual task result follows.

**Third full-task debug (2026-11-23, historical):** [this run](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-third) again ended unsuccessfully after 15,000 ticks / 300 simulation seconds in OBSERVE, with native exit 0 and outer exit 1. Unlike the second run, bounded events now contain real OutcomeReviewer/OnlinePlanner responses and validated proposals. The result records **39 worker submissions, 1 model error, 37 action rejections and 0 activations**; these are not API-call counts, and schema-valid proposals are not executed actions. Fast updates/replay and slow revisions remain zero; independent shelf geometry is false. The last model error is `RuntimeError: model client failed: ResponsesClientError`, without enough retained detail to identify its HTTP/transport cause. Both original videos fully decode with 15,001 frames at 50 Hz; runtime inputs are unchanged, capture errors are empty, and no extra physics steps were added. Initial/final spectator images show the robot and table/box, while the final robot image no longer contains the target box. The recorded terminal reason is the tick limit, not a new fall. No ten-episode main group has run; real model responses do not establish model-driven motion, transport or full-flow success. The [five-file video package](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-third/video_delivery), including the complete original-speed side-by-side, was copied to the user's Mac Downloads. All three videos pass full decoding and every-frame 50 Hz timestamp checks. Eight inspected samples retain spectator head/feet/table/box; the robot view has only a tiny clipped box fragment at 220 s, and no recognizable box in the 240 s/final samples. [Read-only diagnosis](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-third/failure_analysis.md) identifies serial model work followed by current-time evidence revalidation as the strongest rejection explanation, not a proven per-job account. The separate observe loop cannot currently improve the viewpoint or establish live clearance. The later action-admission repair below preserves continuous physics and original timestamps while removing action freshness permission at the user's explicit request. The repair initially ran only focused checks; the subsequent user-authorized fourth original-scene result is recorded below. Physics settings remain unchanged.

### Model action admission repair (2026-11-23)

The approved repair removes age-based result rejection throughout parsing, queueing, commitment and activation. A single real capture can seed planning; capture cadence remains five control ticks and the bounded two-second rolling cache is retention only. Submitted sources keep their original IDs/timestamps even after cache eviction. Reviewer/refiner/scorer failures are recorded separately and do not discard a valid planner action. Existing source/context/schema and media-authorization checks remain; no additional confirmation request or model usage quota is introduced.

Accepted execute actions use one continuation slot, build their bridge from the actual current reference endpoint, and change hand/offset only on actual entry. Busy scheduling is backpressure, not semantic approval. Reference support/stage/successor/safe-stop annotations and unknown clearance are descriptive facts, not eligibility. `--max-attempts` is removed. Finish is a model declaration; simulator geometry remains separately false/unknown/true as actually evaluated. `EpisodeResult` now separates accepted/activated/rejected counts, auxiliary errors and last classified action error.

Focused [parser/worker checks](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/model_result_admission_check.json), [dispatcher lifecycle fixture](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dispatcher_action_admission_check.py), [runtime result check](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/runtime_action_admission_check.py) and [reference checks](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/action-admission-reference-check/report.json) exercise the real parsers/reference manager with fake clients/physics. They are **not** new model inference or robot-task evidence. The waiting reference still accumulates yaw; this repair does not change it, the frozen actor mapping, physical settings, original scene or recorded source trajectories. No Isaac episode was launched as part of those focused repair checks; the subsequent explicitly requested run follows.

### Fourth full-task debug after admission repair (2026-11-23)

The [fourth original-scene run](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-fourth/recording) used fresh real model compilation and the corrected production admission path. **The planner's execute/reach/preshape action was accepted and physically activated: 1 accepted, 1 activated, 0 rejected.** The run nevertheless **fell in BIMANUAL_REACH after 815 control ticks / 16.30 simulation seconds**, with native exit 0 and outer exit 1. Model-declared finish is false, and the independent simulator geometry result is false. This establishes real model-to-reference execution, not stable reach tracking or completed box transport.

There were 2 worker submissions (not API-call counts), 0 model errors and 0 auxiliary errors; the second job had no completed result at termination. Saved status first shows the generic reference entry at tick 636 and official reach/preshape at tick 736. These are five-loop status samples, not exact substep transition timestamps. Fast metrics report 8 model updates, 4 actor updates, replay size 64 and snapshot version 2, while the execution-side adopted actor version remains 0. No newly trained snapshot, slow revision or retry was activated; frozen ScaleBFM was not trained.

The two original videos and complete original-speed side-by-side each contain **816 frames at 50 Hz**, PTS 0–16.30 s, container duration 16.32 s. All three pass full decoding and every-frame timestamp checks. Twelve inspected samples show the spectator robot/table/box, including the final overturn; early robot RGB clearly contains the box. No waits or failed footage were removed. The [five-file video package](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-fourth/video_delivery) was copied to the user's Mac Downloads, and all three destination video SHA-256 values match. Monitored runtime inputs were unchanged; no cancellation or extra physics steps were used. [Evidence analysis](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-fourth/failure_analysis.md) records the missing actor/reference/contact telemetry: the fall cause is not yet established. No main group or further automatic launch followed.

### Historical original-scene integration evidence

With the previous URDF-derived body, a second inspection-only production-launcher run exited 0 after native PhysX initialization returned at about 436.6 s and RGB-D became available at about 477 s. The earlier 360+15 s timeout ended with exit 137 and is historical timeout evidence, not proof of deadlock; no exact cause for the long waits has been established, and no asynchronous-rendering, collision or scene simplification was introduced.

The report confirms the original scene with the formal robot asset: 51 joints, 82 bodies, and derived randomizer seed `11400714785074694806`. The 640×480 RGB image visibly contains the box on the red table and robot hands (`min=1`, `max=253`). Depth is finite and positive for all 307,200 pixels, spanning 0.104728–2.310653 m; intrinsics are `fx=fy=243.2`, `cx=320`, `cy=240`. The native panel was constructed, received scene information and rendered for 30 s. However, `model_requests=0`, `control_ticks=0`, and `sim_time_s=0`: this is scene/camera/panel initialization evidence only, not real model-event integration, ScaleBFM tracking, transport or task success. Original asset closure is also incomplete: the local `M_TrafficCone` material cannot resolve `OmniUe4Base_1`, and several remote packing-table MDLs fail. These material failures are distinct from the historical EPERM/short-read issue.

A subsequent frozen-body control attempt reached **3 real control ticks (0.06 s)**, then the adapter rejected the fourth right-elbow PD target as outside its soft position limits. Its [report](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-tracking.rhtdmC/report.json) records `completed=false`; the outer diagnostic correctly exited 1 despite Kit exiting 0. This is actual controller/physics execution, but not a passed 100-tick tracking check or model/task success. Official ScaleTrack does not clamp inference PD targets to its soft position range; the additional adapter rejection has now been removed only for the explicitly named 29 frozen-policy body targets. Physical joint/actuator limits, finite/name checks, Revo2 position checks and the frozen actor formula are unchanged. Right-elbow limits match the source and converted assets. Mock-boundary checks passed. The corrected original-scene run then reached **32 ticks / 0.64 s before falling** and terminated: root height 0.437795 m, maximum root tracking error 0.635520 m, `completed=false`, `model_requests=0`. The [actual report](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-pd-targets.3u556D/report.json) distinguishes a maximum PD-target range excursion of 3.79125 rad from a maximum measured joint excursion of only 0.000494 rad. Physical limits remained effective; stable tracking and the 100-tick run did not pass. The fall cause remains under investigation; no gain tuning, action clipping or driver changes were made.

A diagnostic-only reference-state initialization then matched the recorded initial body joints to within **4.52e-8 rad**, retaining the original scene, robot XY/yaw, seed, controller and gains. It still **fell after 35 ticks / 0.70 s**, with root height 0.413887 m and maximum root tracking error 0.650049 m ([report](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-reference-reset.CMFlwJ/report.json)). Initial and final RGB were inspected; actual runtime actuator parameters and bounded first/last-four controller inputs were captured. Removing the initial joint mismatch alone did not resolve the failure. This was not a production reset change, a passed 100-tick check or a model/task run. Smooth measured-pose startup entry is now implemented in the reference layer, without blending actor outputs or replacing ScaleBFM. The configured 2 s quintic/SO(3) bridge uses measured link-origin velocities and the same tracker's FK for consistent body29/named14 references. It is episode-local, not a catalog skill; contact stays unknown during entry. Its endpoint is hold frame 0, followed by frame 1 without reanchoring or resetting the 50 Hz clock/history. Model requests wait until entry finishes. Actual-source CPU interpolation checks and 200 real frozen-actor calls with a **fixture, non-physical state** passed, including future-six boundary, single episode reset, and absence of model requests during entry. The subsequent original-scene interpolation comparison **fell at 52 ticks / 1.04 s, before the 2 s entry completed**; no post-entry hold ticks were executed. Root height reached 0.442635 m and maximum root error 0.616121 m; `completed=false`, `startup_entry_completed=false`, `model_requests=0` ([report](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-smooth-entry.l4OzrC/report.json)). Start/final RGB were inspected. The captured first future reference matches the native measured body positions exactly, confirming smooth entry was actually active; that does not establish dynamic stability. The requested 200-tick run did not pass, and the episode terminated on the fall. Do not infer a stable-tracking improvement from this single longer run.

**Official-body replacement and real run (2026-11-20):** the current ScaleTrack-body/Revo2 asset loaded in the original scene and the actual articulation reports **51 joints / 74 bodies**; contact-sensor names match all 74 bodies. The nested torso camera returned 640×480 RGB and depth with all 307,200 depth pixels finite and positive. Initial named-14 FK matches measured link origins within **6.54e-7 m**; the reported maximum quaternion-angle error is zero at the calculation's precision. Actual USD runtime attributes confirm the intended self-collision, damping, velocity/depenetration and solver settings. These are concrete asset/sensor/FK integration results, not mimic-dynamics or grasp validation.

The one planned 200-tick smooth-entry run nevertheless **fell after 59 ticks / 1.18 s**. Its [actual report](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-scaletrack-body.qSZ9bF/report.json) records `completed=false`, `startup_entry_completed=false`, `post_entry_control_ticks=0`, and `model_requests=0`; minimum root height was **0.427521 m**, maximum root tracking error **0.808390 m**. [Initial RGB](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-scaletrack-body.qSZ9bF/start_rgb.png) shows the box/table and Revo2 hands; [final RGB](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-scaletrack-body.qSZ9bF/final_rgb.png) shows the tilted view, and both were inspected. Kit returned 0, but the report-aware outer command correctly returned 1. Code/config hashes were unchanged during the run. No short-read/EPERM or PhysX/articulation/mimic error lines were found; known scene MDL and NVML/OptiX errors remain. The asset replacement is implemented and physically exercised, **but stable tracking is not fixed**; 59 versus the prior 52 ticks is not evidence of a stability improvement or task success. No blind retry, gain tuning, action clipping or legacy rollback followed.

## Check boundaries

```bash
.venv/bin/python -m compileall -q -x '(^|/)\.venv/' src services tools
```

Eleven current numerical/interface diagnostics passed, including nominal-reference bookkeeping, world-preserving retries, release→retreat→post-retreat stability ordering, paired slow revision, a spawned fake model worker and fake-kinematics stdio. These are bounded implementation evidence, not API/perception accuracy or physics success. Actual official ScaleBFM inference and the small CUDA cuRobo FK/IK checks are separate numerical evidence. SAM3 separately passed actual CUDA inference on one recorded RGB frame; this does not verify live RGB-D. Real GVHMR/GMR and the full Isaac transport task remain unverified.

All one-off checks live in [tmp/diagnostics](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics) and remain deletable. There is no development gate, resource registry, session tree or per-tick logging system. Replay/evidence stays in bounded memory; optional model saving is not session persistence.
