# Project-local LocoManiLab environment

This directory defines an independent uv environment, not another ATLAS package or
simulation service. It installs the same editable `atlas-harness` source into the
repository-root `.venv-mujoco`. The existing root `.venv` remains the Isaac/SAM3
environment.

## Install

Run from the repository root with the fixed project-owned
`third_party/humanoid_benchmark` checkout already prepared:

```bash
UV_PROJECT_ENVIRONMENT="$PWD/.venv-mujoco" uv sync \
  --project tools/mujoco --locked --python "$PWD/.venv/bin/python"
```

`UV_PROJECT_ENVIRONMENT` is command-scoped. Do not use `--active`, an external
virtual environment, global `PYTHONPATH`, or `--no-deps`. Network/proxy settings,
when needed, are also command-scoped; this environment does not configure them.

The independent lock pins NumPy 2.2.5, MuJoCo 3.3.1, SciPy 1.15.3, Numba 0.61.2,
and Torch 2.7.0 / torchvision 0.22.0 from the official CUDA 12.8 wheel index.
RoboCasa 1.0.1 is normally built and installed **noneditable** from the fixed donor;
its bundled RoboSuite 1.5.2 is installed editable from that same project-owned
checkout. Do not modify either upstream initializer or its version assertions.

The complete donor dependency metadata is honored, including LeRobot and ONNX
Runtime. Installing those libraries does not authorize running their controllers,
training code, hardware interfaces, or downloading policy weights. Isaac and SAM3
are not installed in this environment.

The shared package permits NumPy `>=1.26,<3`; the root uv project's separate
constraint retains NumPy 1.26.0. Do not use this environment's lock or groups to
synchronize the root environment. In particular, the root `mujoco-simulation`
group's MuJoCo 3.13 route is separate from this pinned native-task environment.

## Checks and entry point

```bash
uv pip check --python .venv-mujoco/bin/python
.venv-mujoco/bin/atlas --help
.venv-mujoco/bin/atlas status
```

`atlas status` reports local presence only; it does not construct a task or prove
physics, perception, or control readiness. Normal model workers inherit the
interpreter used to start `atlas`; no second ATLAS runtime is introduced.

For the approved native-task route, the explicit
`configs/services/sam3_mujoco.yaml` configuration selects a private stdio SAM3 tool
process in the existing project-root `.venv`. The original SAM3 configuration
remains in-process. The process uses the existing checkpoint and does not expose
a network service or share NumPy/site-packages between environments. Its transport
and lifecycle checks are distinct from real SAM3 inference.

## Verified boundary and remaining work

**Latest full-flow attempt (2026-11-27):** the user explicitly requested trying
one episode now. Fresh semantic compilation succeeded (empty segments), followed
by native Scene13/G1-Dex3 reset, RGB-D, visible viewer and same-model spectator
selection. The mode2 seed17 debug-only episode then terminated `fall` at tick0,
time0, before any physics or online planning. Initial imagery is upright while
reported root z=-.03363037109375. Read-only diagnosis confirms the plugin maps
canonical pelvis to a dummy freejoint holder after donor composition relocates
the physical pelvis contents under support/manipulator_mount. Correct the plugin's
body mapping and existing freejoint validation to distinguish those bodies, not
gains, fall threshold or spawn height. The exact generated carrier name remains
to be validated; source-derived physical-pelvis z≈.75937 is not a saved native pose. Model finish and independent
geometry are both false.44 forwards/0 steps, fast/slow/online workers0, no SAM3
inference. Both originals contain only frame0 and pass full decode/PTS checks;
2/2 public archives are complete (8records).7370 inputs remained identical before
documentation, donor clean,44 native run files sealed. The single debug
permission is consumed: no automatic repeat or production repair occurred.
[Run report](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-atlas-fullflow-20261127.w5jomx0_/result_analysis.md).
The earlier ray-comparison limitation and failed recorder v3 evidence remain.
All no-debug statements below describe preparation before this later request.

**Latest native preparation (2026-11-27):** one guarded target launch in this
environment constructed Scene13+G1/Dex3, performed native seeded reset on the
same model/data, and captured640×480 robot RGB-D at time0. All307200 depth pixels
are finite positive; native K and same-capture pose checks passed. Native jitter,
collision clearing and contact-based ground snap ran. Recorded `mj_forward` calls
were43 (40 target plus three auxiliary); physics steps, blocked step attempts,
donor control, model API and full debug episodes were all0.

The preparation nevertheless exited1 at its tmp five-point ray/depth assertion:
four passed, while pixel(400,300) rendered geom791 but the ray hit827, with a
10.232mm depth difference. The ray used `geomgroup=None` (no group exclusion),
whereas Renderer uses `MjvOption`; matching visible surfaces was not established.
Saved evidence cannot determine the exact cause. This is an unresolved comparison
method, not proof of a production camera defect or a passed preparation. Do not
relax the5mm diagnostic tolerance or change physics to force agreement.

[Preparation report](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-native-prepare-20261127.dtsLwFVb/result_analysis.md)
records normal owner/adapter/camera cleanup,7153 unchanged pre/post/current inputs
before documentation, a clean donor and12 sealed native originals. Joint-address
and private-dynamics snapshots after the assertion were not reached. Per the stop
rule, no second native launch, real SAM3, spectator preview, recorder wiring or
full debug followed. The once-only debug authorization remains unconsumed;
recorder bounded-memory, partial-encoder and repeated-close work remains pending.
The installation/resource paragraphs below describe earlier checks, not a claim
that composition/reset/RGB-D capture still has never been reached.

**Latest resource status (2026-11-27):** the later connection check retrieved the
exact fixed official base-world XML with normal TLS verification. After the user
requested dependency review and minimal restoration, the476-byte
[normal donor resource](/home/sia_luo/Project/agentic_robotics/third_party/humanoid_benchmark/robosuite_src/robosuite/models/assets/base.xml)
is now present, matching Git blob b52d438e453ba0a2d808052c8b85f5d0026860bb;
donor clean. This XML has no external file/include/extension dependencies; its
empty asset section does not require creating its declared meshdir directory.
Only this missing file was restored, with no new download or native construction.
[Restoration checks](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-base-resource-repair-20261127.xl7x5IyO/result_analysis.md)
verify7129 of7130 inputs unchanged before documentation, five selected XML roots,
and3052 size/SHA checks for1526 receipt files at both locations. Confirmed static
omissions are repaired; native composition/reset/RGB-D/SAM3/recording readiness
is still unverified. Earlier missing-file/TLS-failure paragraphs below describe
historical attempts, not the current presence of this resource. Full debug remains0.

The 2026-11-26 installation produced 142 distributions and passed `uv pip check`.
The original RoboCasa and RoboSuite initializers imported successfully under
NumPy 2.2.5 / MuJoCo 3.3.1, with byte-identical source and no `sys.path` insertion.
The installed RoboCasa wheel's 1,029 hashed RECORD entries, 213 source resources,
and 806 package Python files were verified; the fixed donor's 1,440 monitored
files and all 215 root installed-distribution metadata records remained unchanged
at that check.

Both interpreters passed the retained 63 task/profile/mode identity comparisons.
Real frozen ScaleBFM checks on synthetic feedback passed: 27 captured CPU arrays
were exactly equal across environments, and the new-environment CUDA comparison
had maximum absolute difference 1.0728836059570312e-6. These are interface and
actor-only checks, not physical tracking or task success.

The native Scene13 plugin, mode2 task and separate native G1/Dex3 profile now
exist. Both interpreters pass CLI/configuration inspection and the retained63
identities; native-shaped launcher/cleanup/hand fixtures are not physical results.
SAM3's final real-process/fake-model checks pass unexpected-exit terminality,
actual full-pipe cancellation and CLI stdout restoration. Actual Scene13 RGB-D
and real SAM3 inference remain unverified.

The [package-data installer](/home/sia_luo/Project/agentic_robotics/tools/mujoco/install_assets.py)
verified and copied1520 selected RoboCasa asset files, reused6 and subsequently
reused all1526 without changes. To inspect this receipt's installed resources
without copying or constructing a native task, run:

```bash
.venv-mujoco/bin/python tools/mujoco/install_assets.py --check-only
```

This checks only the selected RoboCasa receipt, not every resource dynamically
loaded by RoboSuite. The first guarded construction failed at the missing
NullGripper auxiliary XML, with5882 unchanged inputs and no forward/reset/step.
The user then authorized its minimal repair: the exact1432-byte tracked file is
now present and matches Git blob bd40cadf5f6be1e86109677853674bc7d4e04d7a;
the donor remains clean, with no source or physical-setting edits.

One guarded retry passed that loader but failed at another absent donor resource,
the base-world XML used by ManipulationTask/MujocoWorld. Its fixed-tree blob is
b52d438e453ba0a2d808052c8b85f5d0026860bb. The
[retry result](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-null-gripper-repair-20261126.mbb68v_v/native-zero-after-repair-1tsgpvpk/supervisor.json)
records6922 unchanged inputs,3 actual forwards,0 physics steps and0 API calls.
Full composed-task initialization/reset/RGB-D remained unreached and the owner
was closed. These are project filtered-checkout omissions, not missing user
training data. The next resource was not recovered and no further construction
was run, following the preparation-failure stop rule.

The subsequent 2026-11-27 [static resource audit](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-resource-closure-20261127.xidsh3_f/result_analysis.md)
verified all1520 existing Scene13 references,50 G1 meshes and1526 receipt entries
at both formal and installed locations (3052 size/SHA checks). Selected Python
calibration/metadata/support resources are present. The missing semantic-overrides
YAML is optional; the passive robot does not select donor controller ONNX weights.
Only the base-world XML is an additional confirmed selected gap; its own contents
and transitive references remain unknown. Two normal TLS requests to the same
fixed official URL through the authorized proxy failed unexpected EOF, and its
Git blob is absent locally. No file was restored and no new native construction
was launched.7090 inputs remained unchanged before documentation, donor clean.
Do not interpret908 unmaterialized entries in the whole donor as task requirements,
bulk-restore them, bypass TLS, or call these static checks full resource closure.

The [task](/home/sia_luo/Project/agentic_robotics/configs/tasks/locomanilab_open_fridge_scene13.yaml)
and [robot profile](/home/sia_luo/Project/agentic_robotics/configs/robots/locomanilab_g1_dex3_mujoco.yaml)
can be inspected without native construction or model requests:

```bash
.venv-mujoco/bin/atlas task inspect \
  --task-config configs/tasks/locomanilab_open_fridge_scene13.yaml \
  --robot-config configs/robots/locomanilab_g1_dex3_mujoco.yaml
```

The task explicitly selects mode2. Inspection success is not full resource closure
or readiness. Preserve the required native reset, camera, controller isolation and
recording checks; the tmp recorder is not yet a complete live launch wrapper.
The approved full debug remains unstarted: exactly one fresh-model Scene13 episode
after integration is ready, with no automatic repeat, other task, main group,
hardware run or Mac delivery.

The [evidence and exact blocker report](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/result_analysis.md)
is diagnostic only. Neither this manifest nor its lock depends on that directory.
