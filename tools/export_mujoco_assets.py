#!/usr/bin/env python3
"""Run only an approved project-Kit static USD inspection.

Without --launch-kit this command refuses execution, because the root venv intentionally
has no pxr.  With it, the project AppLauncher is started for static USD reads only; the
inspection never creates a task, steps simulation, requests a model, or emits formal
MJCF assets. Kit's source asset resolution is native behavior, not a promise of no
network activity. This process disables crash-reporter loading in SimulationApp and
checks that its native plugin is absent; it does not promise all-network isolation.
No persistent settings or historical dumps are changed. The report directory must be new.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path


def _inspect_after_kit_launch(report_dir: Path, *, include_visuals: bool = False) -> None:
    # AppLauncher must precede the native USD import.  This wrapper deliberately has no
    # other adapter/task imports and does not call SimulationContext or step APIs.
    if report_dir.exists():
        raise FileExistsError(f"refusing existing report directory: {report_dir}")
    from isaaclab.app import AppLauncher

    class StaticAuditLauncher(AppLauncher):
        def _config_resolution(self, launcher_args):
            super()._config_resolution(launcher_args)
            # IsaacLab filters out this supported SimulationApp option. Forward it
            # only for this tool, before SimulationApp loads native plugins.
            self._sim_app_config["enable_crashreporter"] = False

    app = StaticAuditLauncher({"headless": False, "kit_args": (
        "--/crashreporter/skipOldDumpUpload=true --/crashreporter/preserveDump=true "
        "--/crashreporter/devOnlyOverridePrivacyAndForceUpload=false "
        "--/crashreporter/enabled=false --/crashreporter/alwaysUpload=false --/privacy/performance=false"
    )}).app
    result = None
    error = None
    upload_settings = {}
    reporter_state = {}
    try:
        import carb.settings
        from atlas_harness.adapters.mujoco.asset_export import inspect_static_sources

        expected = {"/crashreporter/skipOldDumpUpload": True, "/crashreporter/preserveDump": True,
                    "/crashreporter/devOnlyOverridePrivacyAndForceUpload": False,
                    "/crashreporter/enabled": False, "/crashreporter/alwaysUpload": False}
        settings = carb.settings.get_settings()
        upload_settings = {key: settings.get(key) for key in expected}
        upload_settings["/privacy/performance"] = settings.get("/privacy/performance")
        # Consent may be loaded independently of command-line settings. Record it
        # truthfully; the crash safeguard is disabled plugin loading, not consent.
        maps = Path("/proc/self/maps").read_text()
        reporter_state = {
            "simulation_app_enable_crashreporter": app.config.get("enable_crashreporter"),
            "mapped_crashreporter_libraries": sorted({line.split()[-1] for line in maps.splitlines()
                                                     if "crashreporter" in line.lower()}),
        }
        if (any(upload_settings[key] != value for key, value in expected.items())
                or reporter_state["simulation_app_enable_crashreporter"] is not False
                or reporter_state["mapped_crashreporter_libraries"]):
            raise RuntimeError("process-local crash reporter disablement was not applied")
        result = inspect_static_sources(report_dir=report_dir, include_visuals=include_visuals)
    except Exception as exc:
        error = exc
    finally:
        # Kit shutdown may terminate Python: persist the semantic outcome first.
        report_dir.mkdir(parents=True, exist_ok=True)
        (report_dir / "inspection_outcome.json").write_text(json.dumps({
            "inspection_completed": result is not None and result.get("status") == "complete",
            "error": None if error is None else f"{type(error).__name__}: {error}",
            "physics_steps": 0, "formal_assets_written": False,
            "visual_source_capture_requested": include_visuals,
            "crash_upload_settings": upload_settings,
            "crash_reporter_state": reporter_state,
            "all_network_or_telemetry_isolation_claimed": False,
            "shutdown_requested": True, "shutdown_completion_recorded": False,
        }, indent=2) + "\n", encoding="utf-8")
        try:
            app.close()
        except Exception as close_error:
            if error is None:
                error = close_error
    if error is not None:
        raise error
    print(result["status"])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report-dir", type=Path, required=True)
    parser.add_argument("--launch-kit", action="store_true", help="explicitly launch project Kit for static stage reads")
    parser.add_argument("--capture-visuals", action="store_true", help="capture default-time UV/material source facts without evaluating MDL")
    args = parser.parse_args()
    if not args.launch_kit:
        parser.error("refusing native USD reads without explicit --launch-kit approval flag")
    if not os.environ.get("DISPLAY"):
        parser.error("static project Kit inspection requires the configured visible DISPLAY")
    _inspect_after_kit_launch(args.report_dir.resolve(), include_visuals=args.capture_visuals)


if __name__ == "__main__":
    main()
