"""Explicit offline demonstration → model TaskCompiler orchestration."""
from __future__ import annotations

from functools import partial
from pathlib import Path
import time

from atlas_harness.core.task_compiler import TASK_ID, TASK_INSTRUCTION
from atlas_harness.core.vlm_agent import AgentResult, VlmAgent
from atlas_harness.storage.demos import DemoReader, load_demo_bundle
from .agent_tools import SnapshotTools
from .composition import project_root as default_root, read_config
from .workers import BackgroundWorker, WorkTag


def create_demo_reader(*, manifest, project_root=None, **options):
    root = default_root() if project_root is None else Path(project_root).resolve()
    return DemoReader(load_demo_bundle(manifest, project_root=root), **options)


def demo_reader_factory(manifest, *, project_root=None, **options):
    """A spawn-picklable constructor for runtime's optional demo reader."""
    return partial(create_demo_reader, manifest=manifest, project_root=project_root, **options)


class TaskCompilationHandler:
    def __init__(self, *, manifest, root, reference_sources, client_factory, client_options,
                 media_scopes, initial_frames):
        if "demo" not in media_scopes:
            raise PermissionError("demo media scope is required before constructing a model client")
        from atlas_harness.storage.motions import load_reference_motion

        self.reader = create_demo_reader(manifest=manifest, project_root=root)
        catalog = {}
        for name, source in reference_sources.items():
            motion = load_reference_motion(Path(root) / source)
            if name != motion.motion_id:
                raise ValueError("source reference ID mismatch")
            # Only provenance/timing facts are exposed. Arbitrary source metadata,
            # dataset object states and recorded state/action arrays stay local.
            metadata = {key: motion.metadata[key] for key in
                        ("source_demo_id", "demo_phase", "source_reference_id", "source_interval_s")
                        if key in motion.metadata}
            catalog[name] = {**metadata, "frame_count": motion.frame_count,
                             "start_s": float(motion.timestamps[0]),
                             "end_s": float(motion.timestamps[-1] + .02)}
        if not catalog:
            raise ValueError("TaskCompiler requires actual source references")
        self.context = {**self.reader.context(), "task_spec": {"task_id": TASK_ID, "instruction": TASK_INSTRUCTION},
                        "reference_catalog": catalog, "spec_version": 1}
        self.roles = {"task_compiler": read_config(Path(root) / "configs/agents/task_compiler.yaml")}
        self.media_scopes, self.initial_frames = media_scopes, initial_frames
        # Last acquisition: earlier source/manifest errors never create a client.
        self.client = client_factory(**client_options)

    def __call__(self, _):
        frames = self.reader.read(self.reader.start_s, self.reader.end_s, count=self.initial_frames)
        tools = SnapshotTools(self.context, demo_reader=self.reader)
        agent = VlmAgent(self.client, self.roles, tools.tools, tool_schemas=tools.schemas,
                         allowed_media_scopes=self.media_scopes)
        return agent.run("task_compiler", self.context, media=frames.media)

    def close(self):
        close = getattr(self.client, "close", None)
        if callable(close):
            close()


def compile_demonstration(manifest, reference_sources, *, client_factory, client_options=None,
                          media_scopes=(), project_root=None, initial_frames=7,
                          cancel=None) -> AgentResult:
    """Compile a real configured demo until completion or explicit cancellation.

    References are explicit ID → motion stem paths, not an executable catalog.
    Neither this worker nor its media/provider calls impose usage deadlines.
    """
    if "demo" not in media_scopes:
        raise PermissionError("configure demo media scope before compilation; no model request sent")
    if type(initial_frames) is not int or initial_frames < 1:
        raise ValueError("initial_frames must be a positive sampling count")
    if cancel is not None and cancel.is_set():
        return AgentResult("cancelled", None, "compilation cancelled")
    root = default_root() if project_root is None else Path(project_root).resolve()
    tag = WorkTag(0, 0, 1, 0)
    worker = BackgroundWorker(TaskCompilationHandler, options={
        "manifest": str(manifest), "root": str(root), "reference_sources": dict(reference_sources),
        "client_factory": client_factory, "client_options": dict(client_options or {}),
        "media_scopes": tuple(media_scopes), "initial_frames": initial_frames,
    }, capacity=1)
    try:
        if not worker.submit(tag, None, timeout=None):
            return AgentResult("unknown", None, "compilation worker refused job")
        while True:
            if cancel is not None and cancel.is_set():
                return AgentResult("cancelled", None, "compilation cancelled")
            for result in worker.poll(episode=0, attempt=0, spec_version=1):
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
