# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Run thumbnail requests in a headless Isaac Sim worker so the user's open stage is never replaced."""

from __future__ import annotations

import asyncio
import json
import os
import signal
import subprocess
import tempfile
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import carb
import carb.settings
import carb.tokens
import omni.kit.app
from isaacsim.asset.thumbnail.impl.layout import compute_output_path
from isaacsim.asset.thumbnail.impl.models import (
    AssetReport,
    Background,
    CaptureAttempt,
    ImageCheck,
    Resolution,
    ThumbnailError,
    ThumbnailRequest,
    ThumbnailResult,
    ThumbnailStatus,
)

__all__ = [
    "WORKER_PYTHON_SETTING",
    "find_isaac_sim_python",
    "request_from_dict",
    "request_to_dict",
    "result_from_dict",
    "result_to_dict",
    "run_in_worker",
]

#: Optional override for the Isaac Sim Python launcher used to start the worker.
WORKER_PYTHON_SETTING = "/exts/isaacsim.asset.thumbnail/worker_python"
_EXTENSION_NAME = "isaacsim.asset.thumbnail"
_WORKER_SCRIPT = Path("scripts") / "thumbnail_worker.py"
_OUTPUT_TAIL_CHARS = 4000
#: Seconds a stopping worker gets to exit after SIGTERM before its process group is killed.
_STOP_GRACE_SECONDS = 5.0
_STOP_POLL_SECONDS = 0.05


def request_to_dict(request: ThumbnailRequest) -> dict[str, Any]:
    """Serialize a request for the worker job file.

    Args:
        request: Request to serialize.

    Returns:
        JSON-compatible dictionary.

    Example:

        .. code-block:: python

            from pathlib import Path
            from isaacsim.asset.thumbnail import ThumbnailRequest, request_to_dict

            payload = request_to_dict(ThumbnailRequest(Path("/data/robot.usd")))
    """
    return {
        "asset_path": str(request.asset_path),
        "width": request.resolution.width,
        "height": request.resolution.height,
        "background": request.background.value,
        "fill_percent": float(request.fill_percent),
        "setup_layer": str(request.setup_layer) if request.setup_layer else None,
        "keep_asset_lights": request.keep_asset_lights,
        "output_path": str(request.output_path) if request.output_path else None,
        "validate_image": request.validate_image,
    }


def request_from_dict(data: dict[str, Any]) -> ThumbnailRequest:
    """Rebuild a request from `request_to_dict` output.

    Args:
        data: Serialized request.

    Returns:
        The request.

    Example:

        .. code-block:: python

            from pathlib import Path
            from isaacsim.asset.thumbnail import ThumbnailRequest, request_to_dict, request_from_dict

            payload = request_to_dict(ThumbnailRequest(Path("/data/robot.usd")))
            request = request_from_dict(payload)
    """
    return ThumbnailRequest(
        asset_path=Path(data["asset_path"]),
        resolution=Resolution(int(data["width"]), int(data["height"])),
        background=Background(data["background"]),
        fill_percent=float(data["fill_percent"]),
        setup_layer=Path(data["setup_layer"]) if data.get("setup_layer") else None,
        keep_asset_lights=bool(data["keep_asset_lights"]),
        output_path=Path(data["output_path"]) if data.get("output_path") else None,
        validate_image=bool(data.get("validate_image", True)),
    )


def result_to_dict(result: ThumbnailResult) -> dict[str, Any]:
    """Serialize a result for the worker result file.

    Args:
        result: Result to serialize.

    Returns:
        JSON-compatible dictionary.

    Example:

        .. code-block:: python

            from isaacsim.asset.thumbnail import result_to_dict

            # result is returned by generate_thumbnail or run_in_worker.
            payload = result_to_dict(result)
    """
    report = result.report
    return {
        "status": result.status.value,
        "output_path": str(result.output_path),
        "message": result.message,
        "report": (
            None
            if report is None
            else {
                "default_prim": report.default_prim,
                "up_axis": report.up_axis,
                "meters_per_unit": report.meters_per_unit,
                "stray_root_prims": list(report.stray_root_prims),
                "light_prims": list(report.light_prims),
            }
        ),
        "attempts": [
            {
                "keep_asset_lights": attempt.keep_asset_lights,
                "error": attempt.error,
                "check": (
                    None
                    if attempt.check is None
                    else {
                        "passed": attempt.check.passed,
                        "coverage": attempt.check.coverage,
                        "extent": attempt.check.extent,
                    }
                ),
            }
            for attempt in result.attempts
        ],
    }


def result_from_dict(data: dict[str, Any]) -> ThumbnailResult:
    """Rebuild a result from `result_to_dict` output.

    Args:
        data: Serialized result.

    Returns:
        The result.

    Example:

        .. code-block:: python

            from isaacsim.asset.thumbnail import result_from_dict, result_to_dict

            # result is returned by generate_thumbnail or run_in_worker.
            restored = result_from_dict(result_to_dict(result))
    """
    report = data.get("report")
    return ThumbnailResult(
        status=ThumbnailStatus(data["status"]),
        output_path=Path(data["output_path"]),
        report=(
            None
            if report is None
            else AssetReport(
                default_prim=report["default_prim"],
                up_axis=report["up_axis"],
                meters_per_unit=float(report["meters_per_unit"]),
                stray_root_prims=tuple(report["stray_root_prims"]),
                light_prims=tuple(report["light_prims"]),
            )
        ),
        attempts=tuple(
            CaptureAttempt(
                keep_asset_lights=bool(attempt["keep_asset_lights"]),
                check=None if attempt["check"] is None else ImageCheck(**attempt["check"]),
                error=attempt.get("error", ""),
            )
            for attempt in data.get("attempts", [])
        ),
        message=data.get("message", ""),
    )


def find_isaac_sim_python() -> Path:
    """Locate the Isaac Sim Python launcher (`python.sh` or `python.bat`) that starts the worker.

    The `WORKER_PYTHON_SETTING` setting wins when set. Otherwise the launcher is searched in the Isaac Sim root, found
    beside the Kit folder, beside the running app's `apps` folder, or above this extension's `exts` folder.

    Returns:
        Launcher path.

    Raises:
        ThumbnailError: If no launcher is found.

    Example:

        .. code-block:: python

            from isaacsim.asset.thumbnail import find_isaac_sim_python

            print(find_isaac_sim_python())
    """
    override = carb.settings.get_settings().get_as_string(WORKER_PYTHON_SETTING)
    if override:
        candidate = Path(override)
        if not candidate.is_file():
            raise ThumbnailError(f"{WORKER_PYTHON_SETTING} points to a missing file: {candidate}")
        return candidate

    launcher = "python.bat" if os.name == "nt" else "python.sh"
    tokens = carb.tokens.get_tokens_interface()
    roots = [Path(tokens.resolve("${kit}")).parent, Path(tokens.resolve("${app}")).parent]
    extension_path = _extension_path()
    if extension_path:
        roots.extend(Path(extension_path).parents[:3])
    for root in roots:
        candidate = root / launcher
        if candidate.is_file():
            return candidate
    searched = ", ".join(str(root) for root in roots)
    raise ThumbnailError(f"Isaac Sim Python launcher {launcher} not found in {searched}; set {WORKER_PYTHON_SETTING}")


def _extension_path() -> str | None:
    # Look the extension up by name: the extension manager resolves the installed extension root.
    manager = omni.kit.app.get_app().get_extension_manager()
    extension_id = manager.get_enabled_extension_id(_EXTENSION_NAME)
    return manager.get_extension_path(extension_id) if extension_id else None


def _worker_script() -> Path:
    extension_path = _extension_path()
    if not extension_path:
        raise ThumbnailError(f"Extension {_EXTENSION_NAME} is not loaded")
    return Path(extension_path) / _WORKER_SCRIPT


def _worker_progress_args(worker_id: str) -> list[str]:
    try:
        settings = carb.settings.get_settings()
        if not settings.get_as_bool("/exts/isaacsim.asset.thumbnail/record_worker_progress"):
            return []
        output = settings.get_as_string("/exts/omni.kit.test/testOutputPath")
        if output:
            return ["--progress-log", str(Path(output) / f"{worker_id}.progress.log")]
    except Exception:
        pass
    return []


def _leader_exited(pid: int) -> bool:
    # WNOWAIT observes the exit without reaping, so the PID keeps naming this worker's process group.
    return os.waitid(os.P_PID, pid, os.WEXITED | os.WNOHANG | os.WNOWAIT) is not None


def _signal_group(pid: int, sig: signal.Signals) -> None:
    # Callers keep the leader unreaped, so its PID cannot be reused while it names the group.
    try:
        os.killpg(pid, sig)
    except ProcessLookupError:
        pass


def _drain(process: subprocess.Popen) -> str:
    """Read worker output to EOF and wait for the leader to exit, reaping it only on Windows."""
    try:
        output = process.stdout.read()
    finally:
        process.stdout.close()
    if os.name == "nt":
        # Popen holds the process handle, so the PID cannot be reused before taskkill.
        process.wait()
    else:
        os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOWAIT)
    return output


def _failed(request: ThumbnailRequest, message: str) -> ThumbnailResult:
    output = request.output_path or compute_output_path(request.asset_path, request.resolution, request.background)
    return ThumbnailResult(ThumbnailStatus.FAILED, Path(output), None, message=message)


async def run_in_worker(requests: Sequence[ThumbnailRequest], *, timeout: float = 1800.0) -> list[ThumbnailResult]:
    """Generate thumbnails in a headless Isaac Sim worker process.

    The worker starts its own Isaac Sim, opens each review stage as its main stage and captures it, so the calling
    app's stage, viewport and settings are untouched. The process exits after the batch. Cancellation and timeout
    stop its process tree (on Linux, SIGTERM and then SIGKILL after a short grace period) and wait for it to exit
    before deleting temporary job files.

    Args:
        requests: Thumbnails to generate, in order.
        timeout: Seconds to wait for the whole batch.

    Returns:
        One result per request, in order. If the worker cannot start or crashes, every result is `FAILED` with the
        worker's output in the message.

    Example:

        .. code-block:: python

            from pathlib import Path
            from isaacsim.asset.thumbnail import ThumbnailRequest, run_in_worker

            results = await run_in_worker([ThumbnailRequest(Path("/data/robot.usd"))])
            print(results[0].status)
    """
    if not requests:
        return []
    try:
        command = [str(find_isaac_sim_python()), str(_worker_script())]
    except ThumbnailError as exc:
        return [_failed(request, str(exc)) for request in requests]

    with tempfile.TemporaryDirectory(prefix="isaacsim_thumbnail_worker_") as temp_dir:
        jobs = Path(temp_dir) / "jobs.json"
        results = Path(temp_dir) / "results.json"
        jobs.write_text(json.dumps([request_to_dict(request) for request in requests]), encoding="utf-8")
        command += ["--jobs", str(jobs), "--results", str(results)]
        command += _worker_progress_args(Path(temp_dir).name)
        carb.log_info(f"Starting thumbnail worker: {' '.join(command)}")

        # A process group lets cancellation stop the launcher and its Kit/Python children.
        try:
            process = subprocess.Popen(
                command,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                start_new_session=os.name != "nt",
            )
        except OSError as exc:
            return [_failed(request, f"Cannot start thumbnail worker: {exc}") for request in requests]

        loop = asyncio.get_running_loop()
        # Unlike `communicate`, `_drain` leaves the POSIX leader unreaped until the final group signal is sent.
        drained = loop.run_in_executor(None, _drain, process)

        async def stop_worker() -> None:
            if os.name == "nt":
                # python.bat launches another process; killing only cmd.exe leaves it running.
                await loop.run_in_executor(
                    None,
                    lambda: subprocess.run(
                        ["taskkill", "/PID", str(process.pid), "/T", "/F"],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        check=False,
                    ),
                )
            else:
                # python.sh does not exec, so signal the group: the launcher shell and its Kit child both exit.
                _signal_group(process.pid, signal.SIGTERM)
                deadline = loop.time() + _STOP_GRACE_SECONDS
                while loop.time() < deadline and not _leader_exited(process.pid):
                    await asyncio.sleep(_STOP_POLL_SECONDS)
                # Children can outlive the leader, so the group is always killed after the grace period.
                _signal_group(process.pid, signal.SIGKILL)
            await asyncio.shield(drained)
            process.wait()

        async def finish_cleanup() -> bool:
            cancelled = False
            cleanup = asyncio.create_task(stop_worker())
            # Repeated cancellation must not remove files while the worker is alive.
            while not cleanup.done():
                try:
                    await asyncio.shield(cleanup)
                except asyncio.CancelledError:
                    cancelled = True
            cleanup.result()
            return cancelled

        try:
            output = await asyncio.wait_for(asyncio.shield(drained), timeout)
        except asyncio.CancelledError:
            await finish_cleanup()
            raise
        except asyncio.TimeoutError:
            if await finish_cleanup():
                raise asyncio.CancelledError
            output = drained.result()
            message = f"Thumbnail worker timed out after {timeout:g} s: {(output or '')[-_OUTPUT_TAIL_CHARS:]}"
            carb.log_warn(message)
            return [_failed(request, message) for request in requests]

        # The leader has exited and no group signal follows, so reaping it is now safe and immediate.
        process.wait()
        if process.returncode == 0 and results.is_file():
            try:
                loaded = json.loads(results.read_text(encoding="utf-8"))
                if len(loaded) == len(requests):
                    return [result_from_dict(item) for item in loaded]
            except (ValueError, TypeError, KeyError) as exc:
                output = f"{output}\nInvalid thumbnail worker results: {exc}"
        tail = (output or "")[-_OUTPUT_TAIL_CHARS:]
        carb.log_warn(f"Thumbnail worker failed (exit {process.returncode}):\n{tail}")
        return [
            _failed(request, f"Thumbnail worker failed (exit {process.returncode}): {tail}") for request in requests
        ]
