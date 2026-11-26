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

At this environment-check stage, native Scene13 composition/reset/RGB-D and the
full debug episode have not run. SAM3 transport repairs and independent review are
still being finalized. Do not treat installation or import success as permission
to skip native reset, camera, controller-isolation, or recording checks. The
approved execution remains exactly one fresh-model Scene13 debug episode after
integration is ready; no automatic repeat, other task, main group, or hardware run.

Evidence is in
`tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW`; it is diagnostic only.
Neither this manifest nor its lock depends on that directory.
