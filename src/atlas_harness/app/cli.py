"""Explicit ATLAS preparation, model compilation and simulation entry points."""
from __future__ import annotations

import argparse
import importlib.metadata
import json
import os
import shlex
import subprocess
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[3]
ROOT_PYTHON = PROJECT_ROOT / ".venv/bin/python"
GVHMR_PYTHON = PROJECT_ROOT / "tools/gvhmr/.venv/bin/python"
KINEMATICS_PYTHON = PROJECT_ROOT / "services/kinematics/.venv/bin/python"


def _python(path: Path, purpose: str) -> str:
    if not path.is_file():
        raise FileNotFoundError(f"{purpose} environment is missing: {path}")
    return str(path)


def _run(python: Path, script: Path, arguments: list[str], purpose: str) -> None:
    subprocess.run([_python(python, purpose), str(script), *arguments], cwd=PROJECT_ROOT, check=True)


def _status(_: argparse.Namespace) -> None:
    resources = {
        "root_python": ROOT_PYTHON,
        "gvhmr_python": GVHMR_PYTHON,
        "kinematics_python": KINEMATICS_PYTHON,
        "gvhmr_checkpoint": PROJECT_ROOT / "models/gvhmr/gvhmr_siga24_release.ckpt",
        "smplx_models": PROJECT_ROOT / "models/smplx",
        "sam3_checkpoint": PROJECT_ROOT / "third_party/sam3/pretrained_models/sam3.pt",
        "scalebfm_pretrained_models": PROJECT_ROOT / "third_party/ScaleBFM/pretrained_models",
        "isaaclab_source": PROJECT_ROOT / "third_party/IsaacLab",
        "arena_source": PROJECT_ROOT / "third_party/HumanoidArena",
        "demo_inputs": PROJECT_ROOT / "data/demos",
        "task_config": PROJECT_ROOT / "configs/tasks/box_transport.yaml",
        "arena_task_config": PROJECT_ROOT / "third_party/HumanoidArena/isaaclab_twist2_g1/tasks/common_env_config/pickplace_box_twist2.yaml",
        "composed_robot_urdf": PROJECT_ROOT / "assets/robots/g1_revo2/g1_29dof_revo2.urdf",
        "composed_robot_usd": PROJECT_ROOT / "assets/robots/g1_revo2/g1_29dof_revo2.usd",
        "root_uv_lock": PROJECT_ROOT / "uv.lock",
        "gvhmr_uv_lock": PROJECT_ROOT / "tools/gvhmr/uv.lock",
        "kinematics_uv_lock": PROJECT_ROOT / "services/kinematics/uv.lock",
    }
    result = {name: {"path": str(path), "present": path.exists()} for name, path in resources.items()}
    demo_dir = resources["demo_inputs"]
    media_suffixes = {".mp4", ".mov", ".avi", ".mkv", ".webm"}
    result["demo_media_files"] = (
        [str(path) for path in sorted(demo_dir.rglob("*")) if path.is_file() and path.suffix.lower() in media_suffixes]
        if demo_dir.is_dir() else []
    )
    try:
        result["isaacsim_distribution_version"] = importlib.metadata.version("isaacsim")
    except importlib.metadata.PackageNotFoundError:
        result["isaacsim_distribution_version"] = None
    try:
        import yaml
        scale = yaml.safe_load((PROJECT_ROOT / "configs/control/scalebfm.yaml").read_text())
        vlm = yaml.safe_load((PROJECT_ROOT / "configs/services/vlm.yaml").read_text())
        task = yaml.safe_load((PROJECT_ROOT / "configs/tasks/box_transport.yaml").read_text())
        result["scalebfm_checkpoint_configured"] = scale.get("checkpoint") is not None
        result["vlm_provider_configured"] = bool(vlm.get("provider"))
        result["vlm_environment_present"] = all(
            bool(os.environ.get(vlm.get(field, default))) for field, default in
            (("base_url_env", "BASE_URL"), ("api_key_env", "API_KEY"), ("model_env", "API_MODEL"))
        )
        result["vlm_media_scope"] = vlm.get("media_scope", [])
        task_assets = task.get("required_assets", {})
        asset_root = PROJECT_ROOT / task.get("arena_asset_root", "")
        robot_spec = task.get("robot", {})
        robot_source = robot_spec.get("asset_source", "urdf")
        robot_usd = robot_spec.get("usd")
        result["task_robot_asset"] = {
            "asset_source": robot_source,
            "legacy": robot_source == "urdf",
            "configured_path": robot_usd,
            "resolved_path": str((PROJECT_ROOT / robot_usd).resolve()) if robot_usd else None,
            "present": bool(robot_usd and (PROJECT_ROOT / robot_usd).is_file()),
        }
        result["task_required_assets"] = {
            name: {"configured_path": str(asset_root / path), "present_as_configured": (asset_root / path).exists()}
            for name, path in task_assets.items()
        }
        if robot_usd:
            result["task_required_assets"]["robot_usd"] = {
                "configured_path": robot_usd, "present_as_configured": (PROJECT_ROOT / robot_usd).exists()
            }
    except Exception as exc:
        result["config_read_error"] = str(exc)
    print(json.dumps(result, indent=2))


def _video_prepare(a: argparse.Namespace) -> None:
    _run(GVHMR_PYTHON, PROJECT_ROOT / "tools/gvhmr/prepare_video.py",
         [str(a.video), str(a.output_video), str(a.mapping_json),
          "--temp-root", str(PROJECT_ROOT / "tmp/conversions")], "GVHMR")


def _video_recover(a: argparse.Namespace) -> None:
    args = [str(a.video_30hz), str(a.output_root), str(a.output_npz), str(a.output_json),
            "--upstream", str(PROJECT_ROOT / "third_party/GVHMR"),
            "--checkpoint", str(a.checkpoint),
            "--temp-root", str(PROJECT_ROOT / "tmp/conversions")]
    if a.mapping_json: args += ["--mapping-json", str(a.mapping_json)]
    _run(GVHMR_PYTHON, PROJECT_ROOT / "tools/gvhmr/recover.py", args, "GVHMR")


def _retarget(a: argparse.Namespace) -> None:
    _run(ROOT_PYTHON, PROJECT_ROOT / "tools/retarget/retarget_human.py",
         [str(a.input_npz), str(a.output_npz), str(a.output_json), "--source-fps", str(a.source_fps),
          "--target-fps", str(a.target_fps), "--upstream",
          str(PROJECT_ROOT / "third_party/ScaleBFM/ScaleRetarget"),
          "--body-models", str(a.body_models),
          "--temp-root", str(PROJECT_ROOT / "tmp/conversions")], "root project")


def _motion_import(a: argparse.Namespace) -> None:
    args = [str(a.csv), str(a.output), "--motion-id", a.motion_id, "--source-fps", str(a.source_fps),
            "--source-joints", str(a.source_joints), "--target-joints", str(a.target_joints),
            "--fk", a.fk, "--body-names", str(a.body_names), "--support-phase", a.support_phase]
    _run(ROOT_PYTHON, PROJECT_ROOT / "tools/retarget/import_motion.py", args, "root project")


def _motion_import_retarget(a: argparse.Namespace) -> None:
    import importlib

    if str(PROJECT_ROOT) not in sys.path:
        sys.path.insert(0, str(PROJECT_ROOT))
    from atlas_harness.storage.motions import save_reference_motion
    from tools.retarget.import_motion import import_retarget_npz

    module_name, separator, attribute = a.fk.partition(":")
    if not separator:
        raise ValueError("FK callable must be module:function")
    fk = getattr(importlib.import_module(module_name), attribute)
    names = tuple(
        line.strip()
        for line in a.body_names.read_text(encoding="utf-8").splitlines()
        if line.strip()
    )
    motion = import_retarget_npz(
        a.npz,
        a.json,
        motion_id=a.motion_id,
        body_names=names,
        fk=fk,
        support_phase=a.support_phase,
    )
    if a.demo_id is not None:
        from dataclasses import replace
        if not a.demo_id.strip():
            raise ValueError("demo ID must be nonempty")
        motion = replace(motion, metadata={**motion.metadata, "source_demo_id": a.demo_id})
    save_reference_motion(motion, a.output)


def _motion_import_arena(a: argparse.Namespace) -> None:
    import importlib
    if len(a.paths) == 2:
        npz, output = a.paths
        video = a.video
    elif len(a.paths) == 3 and a.video is None:
        # Backward-compatible NPZ VIDEO OUTPUT invocation.
        npz, video, output = a.paths
    else:
        raise ValueError("import-arena accepts NPZ OUTPUT with optional --video, or legacy NPZ VIDEO OUTPUT")
    if video is None and (a.manifest_output is not None or a.expected_video_sha256 is not None):
        raise ValueError("manifest output and video SHA-256 require a paired video")
    if str(PROJECT_ROOT) not in sys.path:
        sys.path.insert(0, str(PROJECT_ROOT))
    from atlas_harness.storage.motions import save_reference_motion
    from tools.retarget.import_arena import import_arena_twist2

    module_name, separator, attribute = a.fk.partition(":")
    if not separator:
        raise ValueError("FK callable must be module:function")
    fk = getattr(importlib.import_module(module_name), attribute)
    names = tuple(line.strip() for line in a.body_names.read_text(encoding="utf-8").splitlines() if line.strip())
    motion = import_arena_twist2(
        npz, revision=a.revision, motion_id=a.motion_id, expected_task=a.expected_task,
        repository=a.repository, repository_url=a.repository_url, source_artifact_path=a.source_artifact_path,
        video_path=video, demo_id=a.demo_id, body_names=names, fk=fk, support_phase=a.support_phase,
        expected_sha256=a.expected_sha256, expected_video_sha256=a.expected_video_sha256,
    )
    save_reference_motion(motion, output)
    if video is not None and a.manifest_output is not None:
        from atlas_harness.storage.demos import save_demo_bundle
        save_demo_bundle(a.manifest_output, demo_id=a.demo_id, video=video,
                         source=(f"{a.repository_url}@{a.revision.lower()}; artifact {a.source_artifact_path}; "
                                 f"NPZ SHA-256 {motion.metadata['source_sha256']}"),
                         license="CC-BY-NC-4.0", project_root=PROJECT_ROOT)


def _demo_inspect(a: argparse.Namespace) -> None:
    from atlas_harness.app.task_compilation import create_demo_reader
    reader = create_demo_reader(manifest=a.manifest, project_root=PROJECT_ROOT)
    print(json.dumps(reader.context(), indent=2))


def _task_package(a: argparse.Namespace):
    from atlas_harness.storage.tasks import load_task_package
    sources = {}
    for entry in a.reference or ():
        motion_id, separator, stem = entry.partition("=")
        if not separator or not motion_id.strip() or not stem.strip() or motion_id in sources:
            raise ValueError("each --reference must be a unique ID=PATH mapping")
        sources[motion_id] = stem
    return load_task_package(a.task_config, project_root=PROJECT_ROOT,
                             manifest=a.manifest, source_references=sources or None,
                             reference_config=a.reference_config, robot_config=a.robot_config,
                             control_mode=a.control_mode, execution_config=getattr(a, "execution_config", None))


def _task_inspect(a: argparse.Namespace) -> None:
    print(json.dumps(_task_package(a).inspect(), ensure_ascii=False, indent=2))


def _compile_demo(a: argparse.Namespace):
    from atlas_harness.app.task_compilation import compile_demonstration
    from atlas_harness.app.vlm_provider import create_model_client, load_vlm_config

    package = _task_package(a)
    config = load_vlm_config(a.vlm_config)
    if a.model_worker_command is not None:
        from atlas_harness.app.remote_model import create_remote_model_client
        client_factory = create_remote_model_client
        client_options = {"command": shlex.split(a.model_worker_command)}
    else:
        client_factory = create_model_client
        client_options = {"config": config}
    result = compile_demonstration(
        package.manifest, package.source_references, definition=package.definition,
        client_factory=client_factory, client_options=client_options,
        media_scopes=tuple(config.get("media_scope", ())), project_root=PROJECT_ROOT,
        model_trace_output=a.model_trace_output, robot_config=a.robot_config,
        control_mode=a.control_mode,
    )
    if result.status != "complete":
        raise RuntimeError(f"task compilation did not complete: {result.status}: {result.reason}")
    return result.output, config, package


def _demo_compile(a: argparse.Namespace) -> None:
    from dataclasses import asdict

    compiled, _, _ = _compile_demo(a)
    print(json.dumps(asdict(compiled), ensure_ascii=False, indent=2))


def _experiment(a: argparse.Namespace) -> None:
    from dataclasses import asdict
    from atlas_harness.app.runtime import run_isaac_experiment, run_mujoco_experiment
    from atlas_harness.app.vlm_provider import create_model_client

    if a.episodes < 1:
        raise ValueError("episodes must be positive")
    package = _task_package(a)
    if package.simulator_backend == "g1_edu_real" and package.definition.control_mode == 2:
        raise ValueError("real mode 2 moved to 'atlas control start' followed by 'atlas task start'")
    compiled, config, package = _compile_demo(a)
    if package.simulator_backend == "g1_edu_real":
        from atlas_harness.app.runtime import run_g1_real_experiment
        run_experiment = run_g1_real_experiment
    elif package.simulator_backend == "isaac":
        run_experiment = run_isaac_experiment
    elif package.simulator_backend == "mujoco":
        run_experiment = run_mujoco_experiment
    else:
        raise ValueError(f"unsupported execution backend: {package.simulator_backend}")
    panel_factory = None
    if not a.headless and package.simulator_backend == "isaac":
        # Imported/constructed only after run_isaac_experiment has launched Kit.
        def panel_factory():
            from atlas_harness.adapters.isaac_arena.model_panel import ModelOperationPanel
            return ModelOperationPanel()
    if a.model_worker_command is not None:
        from atlas_harness.app.remote_model import create_remote_model_client
        client_factory = create_remote_model_client
        client_options = {"command": shlex.split(a.model_worker_command)}
    else:
        client_factory = create_model_client
        client_options = {"config": config}
    summary = run_experiment(
        compiled, client_factory=client_factory, client_options=client_options,
        media_scopes=tuple(config.get("media_scope", ())), project_root=PROJECT_ROOT,
        reference_config=package.reference_config,
        reference_sources=None if package.definition.control_mode in {1, 2} else package.source_references,
        task_config=a.task_config, robot_profile_config=a.robot_config, task_package=package,
        demo_manifest=package.manifest, sam3_config=a.sam3_config,
        sam3_worker_command=None if a.sam3_worker_command is None else shlex.split(a.sam3_worker_command),
        model_trace_output=a.model_trace_output,
        episodes=a.episodes, debug=not a.no_debug, debug_only=a.debug_only,
        seed=a.seed,
        device=a.device, learner_device=a.learner_device,
        headless=a.headless, panel_factory=panel_factory,
    )
    output = asdict(summary)
    output["result_semantics"] = {
        "success": "model-declared finish; not inferred physical task success",
        "independent_physics_evaluation": "separate simulator-side evaluation",
    }
    print(json.dumps(output, ensure_ascii=False, indent=2))


def _dashboard(a: argparse.Namespace) -> None:
    from atlas_harness.app.g1_dashboard import run_dashboard
    run_dashboard(port=a.port, project_root=PROJECT_ROOT)


def _control_start(a: argparse.Namespace) -> None:
    from atlas_harness.app.g1_control import run_control_owner
    run_control_owner(a)


def _control_shutdown(a: argparse.Namespace) -> None:
    from atlas_harness.app.g1_control_channel import shutdown_owner
    shutdown_owner()


def _task_start(a: argparse.Namespace) -> None:
    from atlas_harness.app.g1_control_channel import run_task
    package = _task_package(a)
    if package.simulator_backend != 'g1_edu_real' or package.definition.control_mode != 2:
        raise ValueError('task start requires a real G1 mode 2 task package')
    names = ('vlm_config', 'model_worker_command', 'sam3_config', 'sam3_worker_command', 'model_trace_output')
    options = {
        name: (None if getattr(a, name) is None else
               str(getattr(a, name).resolve()) if isinstance(getattr(a, name), Path) else getattr(a, name))
        for name in names
    }
    def path(value):
        return None if value is None else str(Path(value).resolve())
    selectors = {'task_config': path(a.task_config), 'manifest': path(a.manifest),
                 'robot_config': path(a.robot_config), 'execution_config': path(a.execution_config),
                 'reference_config': path(a.reference_config), 'control_mode': a.control_mode,
                 'reference': [entry.partition('=')[0] + '=' + path(entry.partition('=')[2])
                               for entry in (a.reference or ())]}
    result = run_task(package.definition.task_id, package.definition.definition_digest, options, selectors)
    print(json.dumps(result, ensure_ascii=False, indent=2))


def _task_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("manifest", type=Path, nargs="?", help="explicit authorized demo override; otherwise task input")
    parser.add_argument("--task-config", type=Path, default=PROJECT_ROOT / "configs/tasks/box_transport.yaml")
    parser.add_argument("--robot-config", type=Path,
                        help="optional whole-robot profile; replaces only the task's hardware selection")
    parser.add_argument("--execution-config", type=Path,
                        help="execution backend configuration; overrides a schema-v4 task reference")
    parser.add_argument("--control-mode", type=int, choices=(1, 2, 7),
                        help="fixed ScaleBFM control mode; defaults to the task declaration or historical mode 7")
    parser.add_argument("--reference", action="append", metavar="ID=PATH",
                        help="explicit source binding override; repeated entries replace the package source map")
    parser.add_argument("--reference-config", type=Path, help="explicit initial reference catalog override")


def _compile_arguments(parser: argparse.ArgumentParser) -> None:
    _task_arguments(parser)
    parser.add_argument("--vlm-config", type=Path, default=PROJECT_ROOT / "configs/services/vlm.yaml")
    parser.add_argument("--model-worker-command", help="trusted relay command as a shell-quoted argument vector (no shell)")
    parser.add_argument("--model-trace-output", type=Path,
                        help="explicit directory for public model events and completeness status; no hidden reasoning")


def _motion_slice(a: argparse.Namespace) -> None:
    import yaml
    from atlas_harness.core.reference_compiler import slice_reference_motion
    from atlas_harness.storage.motions import load_reference_motion, save_reference_motion

    definition = yaml.safe_load(a.definition.read_text(encoding="utf-8"))
    required = {"motion_id", "start_s", "end_s", "allowed_successors", "execution"}
    if not isinstance(definition, dict) or not required <= definition.keys() or set(definition) - required - {"support_phase"}:
        raise ValueError("slice definition requires ID, times, successors and execution annotations")
    motion = slice_reference_motion(load_reference_motion(a.source), **definition)
    save_reference_motion(motion, a.output)


def _motion_catalog(a: argparse.Namespace) -> None:
    from atlas_harness.storage.reference_catalog import load_reference_catalog
    catalog = load_reference_catalog(a.config, project_root=PROJECT_ROOT)
    print(json.dumps({"initial_hold_id": catalog.initial_hold_id, "hold_ids": catalog.hold_ids,
                      "motions": catalog.model_metadata()}, indent=2))


def _motion_inspect(a: argparse.Namespace) -> None:
    from atlas_harness.storage.motions import load_reference_motion
    motion = load_reference_motion(a.motion)
    print(json.dumps({"motion_id": motion.motion_id, "frames": len(motion.timestamps),
        "duration_seconds": float(motion.timestamps[-1] - motion.timestamps[0]) if len(motion.timestamps) > 1 else 0.0,
        "joint_names": list(motion.joint_names), "body_names": list(motion.body_names),
        "support_phases": sorted(set(motion.support_phase)),
        "allowed_successors": list(motion.allowed_successors), "metadata": dict(motion.metadata)}, indent=2))


def _robot_build(a: argparse.Namespace) -> None:
    _run(ROOT_PYTHON, PROJECT_ROOT / "tools/build_robot.py", ["--output", str(a.output)], "root project")


def _robot_convert(a: argparse.Namespace) -> None:
    # AppLauncher must exist before any Isaac converter implementation is imported.
    from isaaclab.app import AppLauncher

    launcher = AppLauncher({"headless": a.headless})
    try:
        from atlas_harness.adapters.isaac_arena.robot_asset import (
            convert_robot_urdf_after_app_launch,
        )

        result = convert_robot_urdf_after_app_launch(a.input, a.output, force=a.force)
        print(result)
    finally:
        launcher.app.close()


def _robot_compose_scaletrack_dex3(a: argparse.Namespace) -> None:
    # USD/Isaac imports in the composer remain strictly after AppLauncher.
    from isaaclab.app import AppLauncher

    launcher = AppLauncher({"headless": a.headless})
    try:
        from atlas_harness.adapters.isaac_arena.dex3_asset import (
            compose_scaletrack_dex3_after_app_launch,
        )
        try:
            output, inspection = compose_scaletrack_dex3_after_app_launch(
                a.official_usd, a.donor_usd, a.output,
            )
        except Exception as exc:
            print(f"atlas: ScaleTrack+Dex3 composition failed: {exc}", file=sys.stderr, flush=True)
            raise
        print(json.dumps({"output": str(output), "inspection": inspection}, indent=2), flush=True)
    finally:
        launcher.app.close()


def _robot_compose_scaletrack_revo2(a: argparse.Namespace) -> None:
    # USD/Isaac imports in the composer remain strictly after AppLauncher.
    from isaaclab.app import AppLauncher

    launcher = AppLauncher({"headless": a.headless})
    try:
        from atlas_harness.adapters.isaac_arena.robot_asset import (
            compose_scaletrack_revo2_after_app_launch,
        )

        try:
            result = compose_scaletrack_revo2_after_app_launch(
                a.official_usd,
                a.donor_usd,
                a.output,
                body_config=a.body_config,
                hand_config=a.hand_config,
            )
        except Exception as exc:
            # Kit shutdown is not evidence of composition success and can obscure
            # exceptions, so expose the actionable failure while Kit is still live.
            print(f"atlas: ScaleTrack+Revo2 composition failed: {exc}", file=sys.stderr, flush=True)
            raise
        print(result, flush=True)
    finally:
        launcher.app.close()


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="atlas", description=__doc__)
    sub = p.add_subparsers(dest="command", required=True)
    status = sub.add_parser("status", help="report configured local resource presence without loading models")
    status.set_defaults(func=_status)
    dashboard = sub.add_parser('dashboard', help='open the local G1 monitoring web service')
    dashboard.add_argument('--port', type=int, default=8765, help='loopback HTTP port (default: 8765)')
    dashboard.set_defaults(func=_dashboard)
    demo = sub.add_parser("demo", help="inspect a local demonstration or compile it with the configured model").add_subparsers(dest="demo_command", required=True)
    di = demo.add_parser("inspect", help="validate provenance and actual video PTS")
    di.add_argument("manifest", type=Path); di.set_defaults(func=_demo_inspect)
    dc = demo.add_parser("compile", help="compile the demonstration using the configured Responses model")
    _compile_arguments(dc); dc.set_defaults(func=_demo_compile)
    task = sub.add_parser("task", help="inspect or compile an explicitly selected task package").add_subparsers(dest="task_command", required=True)
    ti = task.add_parser("inspect", help="resolve schema, public semantics and file presence without loading plugins or models")
    _task_arguments(ti); ti.set_defaults(func=_task_inspect)
    tc = task.add_parser("compile", help="model-compile the package's demo or reference-only sources")
    _compile_arguments(tc); tc.set_defaults(func=_demo_compile)
    ts = task.add_parser("start", help="submit one task to the local G1 control owner")
    _compile_arguments(ts)
    ts.add_argument("--sam3-config", type=Path, default=PROJECT_ROOT / "configs/services/sam3.yaml")
    ts.add_argument("--sam3-worker-command", help="trusted RGB-only relay command as a shell-quoted argument vector (no shell)")
    g1_worker_ssh = '/usr/bin/ssh -T -F /home/unitree/.ssh/atlas-planner.conf atlas-dev'
    ts.set_defaults(func=_task_start, model_worker_command=f'{g1_worker_ssh} model',
                    sam3_worker_command=f'{g1_worker_ssh} sam3')
    control = sub.add_parser("control", help="manage the local G1 control owner").add_subparsers(dest="control_command", required=True)
    cs = control.add_parser("start", help="start the foreground G1 control owner",
                            description="Securely suspend the robot before starting: releasing the motion service can remove support, and the default-pose phase moves joints before the first R2 press. Stopping output can also remove support.")
    cs.add_argument('--execution-config', type=Path,
                    default=PROJECT_ROOT / 'configs/execution/g1_edu_29dof_real.yaml')
    cs.set_defaults(func=_control_start)
    control.add_parser("shutdown", help="request control owner shutdown").set_defaults(func=_control_shutdown)
    experiment = sub.add_parser("run", help="compile and run the selected task with the configured model")
    _compile_arguments(experiment)
    experiment.add_argument("--sam3-config", type=Path, default=PROJECT_ROOT / "configs/services/sam3.yaml")
    experiment.add_argument("--sam3-worker-command", help="trusted RGB-only relay command as a shell-quoted argument vector (no shell)")
    experiment.add_argument("--episodes", type=int, default=10)
    experiment.add_argument("--seed", type=int, default=17)
    debug_mode = experiment.add_mutually_exclusive_group()
    debug_mode.add_argument("--debug-only", action="store_true",
                            help="run exactly the isolated debug episode and no main learner episodes")
    debug_mode.add_argument("--no-debug", action="store_true", help="omit the separate debug episode")
    experiment.add_argument("--headless", action="store_true", help="omit the selected simulator's viewer and native model panel")
    experiment.add_argument("--device", default="cuda:0")
    experiment.add_argument("--learner-device", default="cpu")
    experiment.set_defaults(func=_experiment)
    video = sub.add_parser("video", help="prepare video or run static-camera GVHMR recovery").add_subparsers(dest="video_command", required=True)
    vp = video.add_parser("prepare", help="resample from zero and verify encoded 30 Hz PTS; refuses existing outputs")
    vp.add_argument("video", type=Path); vp.add_argument("output_video", type=Path); vp.add_argument("mapping_json", type=Path); vp.set_defaults(func=_video_prepare)
    vr = video.add_parser("recover", help="run fresh static-camera GVHMR and export AY SMPL-X; no rendering")
    vr.add_argument("video_30hz", type=Path); vr.add_argument("output_root", type=Path, help="fresh work directory under project tmp"); vr.add_argument("output_npz", type=Path); vr.add_argument("output_json", type=Path)
    vr.add_argument("--mapping-json", type=Path)
    vr.add_argument("--checkpoint", type=Path, default=PROJECT_ROOT / "models/gvhmr/gvhmr_siga24_release.ckpt"); vr.set_defaults(func=_video_recover)
    rt = sub.add_parser("retarget", help="convert AY about the licensed shaped pelvis and run ScaleRetarget GMR")
    rt.add_argument("input_npz", type=Path); rt.add_argument("output_npz", type=Path); rt.add_argument("output_json", type=Path)
    rt.add_argument("--source-fps", type=float, default=30.0); rt.add_argument("--target-fps", type=float, default=50.0)
    rt.add_argument("--body-models", type=Path, default=PROJECT_ROOT / "models/smplx"); rt.set_defaults(func=_retarget)
    motion = sub.add_parser("motion", help="import or inspect safe reference motions").add_subparsers(dest="motion_command", required=True)
    mi = motion.add_parser("import", help="import a selected 36-column SOMA CSV")
    mi.add_argument("csv", type=Path); mi.add_argument("output", type=Path); mi.add_argument("--motion-id", required=True); mi.add_argument("--source-fps", required=True, type=float)
    mi.add_argument("--source-joints", required=True, type=Path); mi.add_argument("--target-joints", required=True, type=Path); mi.add_argument("--body-names", required=True, type=Path)
    mi.add_argument("--fk", required=True, help="module:function FK callable"); mi.add_argument("--support-phase", required=True); mi.set_defaults(func=_motion_import)
    mr = motion.add_parser("import-retarget", help="compile safe GMR NPZ and JSON through named FK")
    mr.add_argument("npz", type=Path); mr.add_argument("json", type=Path); mr.add_argument("output", type=Path)
    mr.add_argument("--motion-id", required=True); mr.add_argument("--body-names", required=True, type=Path)
    mr.add_argument("--fk", required=True, help="module:function FK callable"); mr.add_argument("--support-phase", required=True)
    mr.add_argument("--demo-id", help="bind this recovered source to its authorized demo ID"); mr.set_defaults(func=_motion_import_retarget)
    ma = motion.add_parser("import-arena", help="compile official raw TWIST2 measured robot motion; paired video is optional")
    ma.add_argument("paths", type=Path, nargs="+", metavar="PATH", help="NPZ OUTPUT, or legacy NPZ VIDEO OUTPUT")
    ma.add_argument("--video", type=Path, help="optional paired official front MP4")
    ma.add_argument("--demo-id", help="required only with --video")
    ma.add_argument("--manifest-output", type=Path, help="write atlas-demo-v1 only when --video is present")
    ma.add_argument("--motion-id", required=True)
    ma.add_argument("--expected-task", default="Isaac-Move-PickPlace-Box-G129-Dex3-Wholedoby",
                    help="exact task scalar expected inside the NPZ; defaults to legacy Box task")
    ma.add_argument("--repository", default="WilliamWang16/HumanoidArena_raw")
    ma.add_argument("--repository-url", default="https://huggingface.co/datasets/WilliamWang16/HumanoidArena_raw")
    ma.add_argument("--source-artifact-path", help="repository-relative official NPZ artifact path")
    ma.add_argument("--revision", required=True, help="immutable official dataset commit")
    ma.add_argument("--expected-sha256"); ma.add_argument("--expected-video-sha256")
    ma.add_argument("--body-names", required=True, type=Path)
    ma.add_argument("--fk", default="atlas_harness.adapters.kinematics_client.process:forward_kinematics")
    ma.add_argument("--support-phase", default="unknown", help="explicit annotation; unknown does not disqualify accepted official task references")
    ma.set_defaults(func=_motion_import_arena)
    cut = motion.add_parser("slice", help="cut real 50 Hz source frames with explicit execution annotations")
    cut.add_argument("source", type=Path); cut.add_argument("definition", type=Path); cut.add_argument("output", type=Path)
    cut.set_defaults(func=_motion_slice)
    catalog = motion.add_parser("catalog", help="load and summarize configured reference paths without models")
    catalog.add_argument("config", type=Path, nargs="?", default=PROJECT_ROOT / "configs/control/references.yaml")
    catalog.set_defaults(func=_motion_catalog)
    ins = motion.add_parser("inspect", help="validate and summarize a saved ReferenceMotion")
    ins.add_argument("motion", type=Path, help="motion stem or JSON path"); ins.set_defaults(func=_motion_inspect)
    robot = sub.add_parser("robot", help="compose URDF or optionally convert it with Isaac Lab").add_subparsers(dest="robot_command", required=True)
    rb = robot.add_parser("build", help="compose and validate G1 body29 plus articulated Revo2")
    rb.add_argument("--output", type=Path, default=PROJECT_ROOT / "assets/robots/g1_revo2/g1_29dof_revo2.urdf"); rb.set_defaults(func=_robot_build)
    rc = robot.add_parser("convert-usd", help="launch Isaac Sim, then convert URDF to USD")
    rc.add_argument("input", type=Path); rc.add_argument("output", type=Path)
    rc.add_argument("--force", action="store_true", help="force USD regeneration")
    rc.add_argument("--headless", action="store_true"); rc.set_defaults(func=_robot_convert)
    compose = robot.add_parser(
        "compose-scaletrack-revo2",
        help="compose the official ScaleTrack G1 body with the articulated Revo2 donor",
    )
    compose.add_argument(
        "--official-usd",
        type=Path,
        default=PROJECT_ROOT / "third_party/ScaleBFM/ScaleTrack/source/scaletrack/scaletrack/assets/robots/g1_29dof/g1_29dof.usda",
        help="official ScaleTrack composed G1 body USD",
    )
    compose.add_argument(
        "--donor-usd",
        type=Path,
        default=PROJECT_ROOT / "assets/robots/g1_revo2/g1_29dof_revo2.usd",
        help="legacy native-mimic G1+Revo2 USD used only as the hand donor",
    )
    compose.add_argument(
        "--output",
        type=Path,
        default=PROJECT_ROOT / "assets/robots/scaletrack_g1_revo2/scaletrack_g1_29dof_revo2.usda",
        help="new output USD; existing targets are refused",
    )
    compose.add_argument(
        "--body-config", type=Path,
        default=PROJECT_ROOT / "configs/robots/g1_body.yaml",
    )
    compose.add_argument(
        "--hand-config", type=Path,
        default=PROJECT_ROOT / "configs/robots/revo2.yaml",
    )
    compose.add_argument("--headless", action="store_true")
    compose.set_defaults(func=_robot_compose_scaletrack_revo2)
    dex3_compose = robot.add_parser(
        "compose-scaletrack-dex3",
        help="compose the official ScaleTrack G1 body with the seven-joint Dex3 donor",
    )
    dex3_compose.add_argument(
        "--official-usd", type=Path,
        default=PROJECT_ROOT / "third_party/ScaleBFM/ScaleTrack/source/scaletrack/scaletrack/assets/robots/g1_29dof/g1_29dof.usda",
    )
    dex3_compose.add_argument(
        "--donor-usd", type=Path,
        default=PROJECT_ROOT / "third_party/HumanoidArena/isaaclab_twist2_g1/assets/robots/g1-29dof_wholebody_dex3/g1_29dof_with_dex3_rev_1_0.usd",
    )
    dex3_compose.add_argument(
        "--output", type=Path,
        default=PROJECT_ROOT / "assets/robots/scaletrack_g1_dex3/scaletrack_g1_29dof_dex3.usda",
        help="new output USD; existing targets are refused",
    )
    dex3_compose.add_argument("--headless", action="store_true")
    dex3_compose.set_defaults(func=_robot_compose_scaletrack_dex3)
    return p


def main() -> None:
    args = build_parser().parse_args()
    try: args.func(args)
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"atlas: {exc}", file=sys.stderr); raise SystemExit(1) from exc

if __name__ == "__main__": main()
