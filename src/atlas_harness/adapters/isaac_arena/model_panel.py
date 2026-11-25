"""Native Isaac model-operation panel; import only after AppLauncher startup."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
from typing import Any, Mapping, Sequence


@dataclass(frozen=True)
class ModelPanelEntry:
    """Explicit public snapshot row; never accepts model conversation state."""

    episode: int
    attempt: int
    spec_version: int
    sequence: int
    order: int
    kind: str
    role: str | None = None
    request_id: str | None = None
    task_id: str = ""
    definition_digest: str = ""
    public: Any = None


class ModelOperationPanel:
    """Read-only textual activity window refreshed by Isaac's main thread."""

    def __init__(self, *, title: str = "ATLAS Model Operations", max_entries: int = 80,
                 width: int = 520, height: int = 640):
        if type(max_entries) is not int or max_entries < 1:
            raise ValueError("panel entry bound must be positive")
        # This module itself is safe to import before Isaac. Construction is the
        # explicit post-AppLauncher boundary at which native UI becomes available.
        import omni.ui as ui

        self._ui = ui
        self._entries = deque(maxlen=max_entries)
        self._window = ui.Window(title, width=width, height=height, visible=True,
                                 dock_preference=ui.DockPreference.RIGHT_TOP)
        with self._window.frame:
            with ui.VStack(spacing=4):
                ui.Label("Live model operations")
                self._status = ui.Label("Waiting for episode state", word_wrap=True)
                ui.Separator()
                with ui.ScrollingFrame():
                    self._text = ui.Label("Waiting for model activity", word_wrap=True,
                                          alignment=ui.Alignment.LEFT_TOP)

    def update_status(self, state: Mapping[str, Any]) -> None:
        """Replace current execution state, without adding tick history or controls."""
        labels = (("episode", "Episode"), ("attempt", "Attempt"),
                  ("spec_version", "Task version"), ("task_id", "Task"),
                  ("definition_digest", "Definition digest"), ("stage", "Stage"),
                  ("reference_id", "Reference"), ("hand_stages", "Hands"),
                  ("tick", "Tick"))
        if state.get("control_mode") in {1, 2}:
            labels = tuple(item for item in labels if item[0] != "reference_id") + (
                ("control_mode", "Control mode"), ("target_id", "World target"),
                ("target_state", "Target curve"))
        rows = []
        for key, label in labels:
            value = state.get(key)
            if value is None:
                text = "unknown"
            elif key == "hand_stages" and isinstance(value, Mapping):
                text = ", ".join(f"{side}: {value.get(side, 'unknown')}" for side in ("left", "right"))[:160]
            elif type(value) in {str, int}:
                text = str(value).replace("\n", " ").replace("\r", " ")[:160]
            else:
                text = "unknown"
            rows.append(f"{label}: {text}")
        if state.get("reference_waiting_for_continuation") is True:
            rows.append("Reference complete; closed-loop waiting for model continuation")
        text = "\n".join(rows)
        if self._status.text != text:
            self._status.text = text

    def refresh(self, snapshot: Sequence[ModelPanelEntry | Mapping[str, Any]]) -> None:
        """Replace the displayed public snapshot; call only on the main UI thread."""
        rows = []
        for item in snapshot:
            entry = item if isinstance(item, ModelPanelEntry) else ModelPanelEntry(**dict(item))
            rows.append(entry)
        self._entries.clear()
        self._entries.extend(rows[-self._entries.maxlen:])
        self._text.text = "\n\n".join(self._format(entry) for entry in self._entries) or "Waiting for model activity"

    def append(self, snapshot: Sequence[ModelPanelEntry | Mapping[str, Any]]) -> None:
        """Append public rows and refresh text; call only on the main UI thread."""
        for item in snapshot:
            self._entries.append(item if isinstance(item, ModelPanelEntry)
                                 else ModelPanelEntry(**dict(item)))
        self._text.text = "\n\n".join(self._format(entry) for entry in self._entries) or "Waiting for model activity"

    @staticmethod
    def _format(entry: ModelPanelEntry) -> str:
        task = entry.task_id or "unknown-task"
        digest = entry.definition_digest[:12] if entry.definition_digest else "unknown-digest"
        tag = (f"E{entry.episode} A{entry.attempt} V{entry.spec_version} S{entry.sequence} · {entry.order}"
               f" · {task}@{digest}")
        subject = " · ".join(value for value in (entry.kind, entry.role, entry.request_id) if value)
        if entry.public is None:
            return f"{tag}\n{subject}"
        summary = json.dumps(entry.public, ensure_ascii=False, sort_keys=True,
                             separators=(",", ":"), default=str)
        return f"{tag}\n{subject}\n{summary}"

    def close(self) -> None:
        if self._window is not None:
            self._window.visible = False
            self._window.destroy()
            self._window = None
