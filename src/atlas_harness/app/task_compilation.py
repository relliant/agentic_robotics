"""Explicit model compilation from authorized demo media or real references only."""
from __future__ import annotations

from functools import partial
from pathlib import Path
import time

from atlas_harness.core.task_definition import TaskDefinition
from atlas_harness.core.vlm_agent import AgentResult, VlmAgent
from atlas_harness.storage.demos import DemoReader, load_demo_bundle
from .agent_tools import SnapshotTools
from .composition import project_root as default_root, read_config
from .workers import BackgroundWorker, WorkTag


def create_demo_reader(*, manifest, project_root=None, **options):
    root = default_root() if project_root is None else Path(project_root).resolve()
    return DemoReader(load_demo_bundle(manifest, project_root=root), **options)


def demo_reader_factory(manifest, *, project_root=None, **options):
    return partial(create_demo_reader, manifest=manifest, project_root=project_root, **options)


class TaskCompilationHandler:
    def __init__(self, *, manifest, root, reference_sources, definition, client_factory,
                 client_options, media_scopes, initial_frames):
        self.definition = TaskDefinition.from_public_context(definition)
        sparse = self.definition.control_mode in {1, 2}
        if not sparse:
            from atlas_harness.storage.motions import load_reference_motion
            import numpy as np
        if manifest is not None and "demo" not in media_scopes:
            raise PermissionError("demo media scope is required before constructing a model client")
        self.reader = None if manifest is None else create_demo_reader(manifest=manifest, project_root=root)
        catalog = {}
        if not sparse:
            for name, source in reference_sources.items():
                motion = load_reference_motion(Path(root) / source)
                if name != motion.motion_id:
                    raise ValueError("source reference ID mismatch")
                if len(motion.timestamps) > 1 and not np.allclose(np.diff(motion.timestamps), .02, rtol=0, atol=1e-8):
                    raise ValueError("compiler source must use the actual 50 Hz clock")
                metadata = {key: motion.metadata[key] for key in
                            ("source_demo_id", "demo_phase", "source_reference_id", "source_interval_s")
                            if key in motion.metadata}
                catalog[name] = {**metadata, "frame_count": motion.frame_count,
                                 "start_s": float(motion.timestamps[0]), "end_s": float(motion.timestamps[-1] + .02),
                                 "reference_hz": 50, "support_status": "unknown",
                                 "kinematics": motion.kinematic_summary()}
            if not catalog:
                raise ValueError("TaskCompiler requires actual source references")
        self.context = {**({} if self.reader is None else self.reader.context()),
                        "task_definition": self.definition.public_context(),
                        "task_spec": self.definition.spec.public_context(),
                        "reference_catalog": catalog, "spec_version": 1,
                        "compile_mode": "sparse_semantic" if sparse else ("reference_only" if self.reader is None else "demo")}
        role = read_config(Path(root) / "configs/agents/task_compiler.yaml")
        if sparse:
            # A sparse run has no motion catalog.  An explicitly authorized demo
            # remains optional semantic media and retains its read tool when present.
            role["allowed_tools"] = [name for name in role["allowed_tools"]
                                     if name != "read_reference_metadata"]
        if self.reader is None:
            role["allowed_tools"] = [name for name in role["allowed_tools"] if name != "read_demo_segment"]
        self.roles = {"task_compiler": role}
        self.media_scopes, self.initial_frames = media_scopes, initial_frames
        self.cancel = self.progress = None
        self.client = client_factory(**client_options)

    def set_progress_callback(self, callback):
        self.progress = callback

    def set_cancel_event(self, event):
        self.cancel = event

    def __call__(self, _):
        media = () if self.reader is None else self.reader.read(
            self.reader.start_s, self.reader.end_s, count=self.initial_frames).media
        tools = SnapshotTools(self.context, demo_reader=self.reader)
        agent = VlmAgent(self.client, self.roles, tools.tools, tool_schemas=tools.schemas,
                         allowed_media_scopes=self.media_scopes, progress=self.progress)
        return agent.run("task_compiler", self.context, media=media, cancel=self.cancel)

    def close(self):
        close = getattr(self.client, "close", None)
        if callable(close):
            close()


def compile_demonstration(manifest=None, reference_sources=None, *, client_factory, client_options=None,
                          media_scopes=(), project_root=None, initial_frames=7, cancel=None,
                          definition: TaskDefinition | None = None,
                          task_config="configs/tasks/box_transport.yaml", reference_config=None,
                          model_trace_output=None, progress=None, robot_config=None,
                          control_mode: int | None = None) -> AgentResult:
    """Both compilation modes are model-driven, without usage quotas/deadlines."""
    root = default_root() if project_root is None else Path(project_root).resolve()
    if definition is None:
        from atlas_harness.storage.tasks import load_task_package
        package = load_task_package(task_config, project_root=root, manifest=manifest,
                                    source_references=reference_sources, reference_config=reference_config,
                                    robot_config=robot_config, control_mode=control_mode)
        definition, manifest, reference_sources = package.definition, package.manifest, package.source_references
    if manifest is not None and "demo" not in media_scopes:
        raise PermissionError("configure demo media scope before compilation; no model request sent")
    if type(initial_frames) is not int or initial_frames < 1:
        raise ValueError("initial_frames must be a positive sampling count")
    if cancel is not None and cancel.is_set():
        return AgentResult("cancelled", None, "compilation cancelled")
    tag = WorkTag(0, 0, 1, 0, definition.task_id, definition.definition_digest)
    worker = BackgroundWorker(TaskCompilationHandler, options={
        "manifest": None if manifest is None else str(manifest), "root": str(root),
        "definition": definition.public_context(), "reference_sources": dict(reference_sources or {}),
        "client_factory": client_factory, "client_options": dict(client_options or {}),
        "media_scopes": tuple(media_scopes), "initial_frames": initial_frames,
    }, capacity=1, trace_output=model_trace_output)
    try:
        if not worker.submit(tag, None, timeout=None):
            return AgentResult("unknown", None, "compilation worker refused job")
        while True:
            if cancel is not None and cancel.is_set():
                return AgentResult("cancelled", None, "compilation cancelled")
            identity = dict(episode=0, attempt=0, spec_version=1,
                            task_id=definition.task_id, definition_digest=definition.definition_digest)
            for event in worker.drain_progress(**identity):
                if progress is not None:
                    progress(event)
            for result in worker.poll(**identity):
                if result.error:
                    return AgentResult("unknown", None, result.error)
                if not isinstance(result.value, AgentResult):
                    return AgentResult("error", None, "invalid compiler worker response")
                return result.value
            time.sleep(.01)
    except RuntimeError as exc:
        return AgentResult("unknown", None, str(exc))
    finally:
        worker.close()
