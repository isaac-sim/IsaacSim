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

"""Isolated validation of persisted USD assets and automatic JSON reports."""

from __future__ import annotations

import asyncio
import json
import os
import posixpath
import subprocess
import tempfile
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Any, BinaryIO
from urllib.parse import unquote, urlsplit

import carb.settings
import carb.tokens
import omni.kit.app
from isaacsim.asset.validation.ui._worker_process import _PosixWorkerProcess
from isaacsim.asset.validation.ui.report import build_report

_REMOTE_REPORT_SCHEMES = frozenset({"http", "https", "omniverse", "ovstorage"})


@dataclass(frozen=True)
class SavedValidationOutcome:
    """Completed validation report and independently reported persistence errors.

    Args:
        report: Structured validation report, including its run outcome.
        error: Validation error, or an empty value when validation completed.
        report_uri: Intended report destination. Check ``report_error`` before claiming a write succeeded.
        report_error: Persistence error, or an empty value when no write failed.

    Example:

        .. code-block:: python

            if outcome.error or outcome.report_error:
                print(outcome.error or outcome.report_error)
    """

    report: dict[str, Any]
    error: str = ""
    report_uri: str = ""
    report_error: str = ""


def default_report_uri(asset_uri: str) -> str:
    """Keep full asset filenames distinct when deriving the default sidecar URI.

    Args:
        asset_uri: Saved asset URI, including its complete filename and extension.

    Returns:
        Asset URI with the ``.simready-validation.json`` suffix appended.

    Example:

        .. code-block:: python

            report_uri = default_report_uri("./assets/robot.usda")
    """
    return asset_uri + ".simready-validation.json"


def _local_report_path(uri: str) -> Path:
    parsed = urlsplit(uri)
    if parsed.scheme == "file":
        path = unquote(parsed.path)
        if parsed.netloc and parsed.netloc.lower() != "localhost":
            if os.name != "nt":
                raise OSError("Remote file:// authorities require a mounted path or an omniverse:// report URI")
            return Path(f"//{parsed.netloc}{path}")
        return Path(path.lstrip("/") if os.name == "nt" else path)
    return Path(uri)


def _destination_key(uri: str) -> str:
    parsed = urlsplit(uri)
    scheme = parsed.scheme.lower()
    if scheme in _REMOTE_REPORT_SCHEMES:
        return f"{scheme}://{parsed.netloc.lower()}{posixpath.normpath(unquote(parsed.path))}"
    return os.path.normcase(str(_local_report_path(uri).resolve()))


def normalize_report_uri(uri: str, asset_uri: str = "") -> str:
    """Append a JSON suffix and refuse a report destination that aliases the saved asset.

    Args:
        uri: Intended report destination.
        asset_uri: Saved asset URI to protect. An empty value skips the alias check.

    Returns:
        Report destination with a JSON suffix.

    Raises:
        OSError: If the destination is empty, contains a query or fragment, aliases the asset,
            or uses a remote file authority unsupported by the local platform.

    Example:

        .. code-block:: python

            uri = normalize_report_uri("./reports/robot", "./assets/robot.usda")
    """
    if not uri.strip():
        raise OSError("Choose a validation report file name")
    if asset_uri and _destination_key(uri) == _destination_key(asset_uri):
        raise OSError("The validation report must not overwrite the saved asset")
    parsed = urlsplit(uri)
    if parsed.query or parsed.fragment:
        raise OSError("Validation report locations cannot contain query parameters or fragments")
    if not uri.lower().endswith(".json"):
        uri += ".json"
    if asset_uri and _destination_key(uri) == _destination_key(asset_uri):
        raise OSError("The validation report must not overwrite the saved asset")
    return uri


async def write_report_uri(uri: str, report: dict[str, Any]) -> None:
    """Atomically replace local reports or write remote reports through OmniClient.

    Args:
        uri: Report destination to replace. Normalize and check it before writing.
        report: JSON-compatible structured report to persist.

    Raises:
        OSError: If the destination is unsupported or persistence fails.
        TypeError: If the report contains values that cannot be serialized as JSON.

    Example:

        .. code-block:: python

            uri = normalize_report_uri("./reports/robot.json", "./assets/robot.usda")
            await write_report_uri(uri, report)
    """
    content = json.dumps(report, indent=2).encode("utf-8")
    parsed = urlsplit(uri)
    if parsed.scheme.lower() in _REMOTE_REPORT_SCHEMES:
        import omni.client

        result = await omni.client.write_file_async(uri, content)
        status = result[0] if isinstance(result, tuple) else result
        if status != omni.client.Result.OK:
            raise OSError(f"Could not write report to {uri}: {status}")
        return
    if parsed.scheme and parsed.scheme != "file" and len(parsed.scheme) != 1:
        raise OSError(f"Unsupported report URI scheme: {parsed.scheme}")
    path = _local_report_path(uri)
    cancelled = threading.Event()

    def replace_local() -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        descriptor, temporary = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
        try:
            with os.fdopen(descriptor, "wb") as stream:
                stream.write(content)
                stream.flush()
                os.fsync(stream.fileno())
            if not cancelled.is_set():
                os.replace(temporary, path)
        finally:
            if Path(temporary).exists():
                Path(temporary).unlink()

    try:
        await asyncio.to_thread(replace_local)
    except asyncio.CancelledError:
        # A blocked file operation must not block Kit or later replace a stale report.
        cancelled.set()
        raise


def _failure_report(asset_uri: str, profile_id: str, version: str, error: str) -> dict[str, Any]:
    report = build_report((), None, asset_uri)
    report["profile"] = {"id": profile_id, "version": version}
    report["run"] = {"status": "error", "error": error, "persisted_asset": True}
    return report


async def _spawn_worker(
    command: list[str], *, cwd: Path, stdout: BinaryIO
) -> asyncio.subprocess.Process | _PosixWorkerProcess:
    """Start a worker with platform-specific ownership and caller-owned output.

    Args:
        command: Executable and literal arguments.
        cwd: Private worker directory.
        stdout: Output file retained until shutdown finishes.

    Returns:
        Owned worker whose exit can be awaited.
    """
    if os.name != "nt":
        return _PosixWorkerProcess(command, cwd=cwd, stdout=stdout)
    return await asyncio.create_subprocess_exec(
        *command, cwd=cwd, stdout=stdout, stderr=subprocess.STDOUT, creationflags=subprocess.CREATE_NO_WINDOW
    )


async def _stop_worker(process: asyncio.subprocess.Process | _PosixWorkerProcess) -> None:
    """Stop the owned worker tree and bound each process-exit wait.

    Args:
        process: Retained child created by this module, in its own POSIX session.

    Raises:
        RuntimeError: If the child/session identity is unsafe or shutdown cannot finish within its time limit.
    """
    if isinstance(process, _PosixWorkerProcess):
        await process.stop()
        return
    if os.name != "nt":
        raise RuntimeError("Refusing to stop a validation worker without retained process ownership")
    if process.returncode is not None:
        return
    pid = process.pid
    if not isinstance(pid, int) or pid <= 1 or pid == os.getpid():
        raise RuntimeError("Refusing to stop an invalid validation worker process")
    if os.name == "nt":
        killer = await asyncio.create_subprocess_exec(
            "taskkill.exe",
            "/PID",
            str(pid),
            "/T",
            "/F",
            stdout=asyncio.subprocess.DEVNULL,
            stderr=asyncio.subprocess.DEVNULL,
            creationflags=subprocess.CREATE_NO_WINDOW,
        )
        try:
            await asyncio.wait_for(killer.wait(), timeout=10)
        except TimeoutError as exc:
            killer.kill()
            await asyncio.wait_for(killer.wait(), timeout=10)
            raise RuntimeError("Validation worker tree shutdown timed out after 10 seconds") from exc
    try:
        await asyncio.wait_for(process.wait(), timeout=10)
    except TimeoutError as exc:
        raise RuntimeError("Validation worker did not exit within 10 seconds of shutdown") from exc


async def run_saved_validation(
    asset_uri: str, profile_id: str, version: str, report_uri: str = ""
) -> SavedValidationOutcome:
    """Validate the original persisted composition in a fresh Sdf layer registry.

    This worker never serializes or reloads the live stage, its dirty layers, or its session layer.
    A bounded worker lifetime leaves time for error-report persistence before Save resumes.

    Args:
        asset_uri: Persisted USD asset URI opened by the isolated worker.
        profile_id: Exact SimReady profile ID to resolve.
        version: Exact profile version.
        report_uri: JSON destination to replace after validation. An empty value skips persistence.

    Returns:
        Structured report with separate validation and report-write errors. Worker failures and
        the 180-second validation timeout produce an explicit error outcome.

    Raises:
        asyncio.CancelledError: If the request is cancelled; the worker is stopped before propagation.
        OSError: If temporary request files cannot be created.

    Example:

        .. code-block:: python

            outcome = await run_saved_validation(
                "./assets/robot.usda", "Robot-Body", "3.1.0",
                default_report_uri("./assets/robot.usda"),
            )
    """
    process = None
    report = None
    error = ""
    parsed_asset = urlsplit(asset_uri)
    worker_asset = asset_uri
    if not parsed_asset.scheme or (os.name == "nt" and len(parsed_asset.scheme) == 1):
        worker_asset = str(Path(asset_uri).absolute())
    with tempfile.TemporaryDirectory(prefix="isaacsim-saved-validation-") as temporary:
        scratch = Path(temporary)
        request = scratch / "request.json"
        output = scratch / "report.json"
        request.write_text(
            json.dumps(
                {"asset": asset_uri, "asset_to_open": worker_asset, "profile_id": profile_id, "version": version}
            ),
            encoding="utf-8",
        )
        try:
            manager = omni.kit.app.get_app().get_extension_manager()
            backend = Path(manager.get_extension_path(manager.get_enabled_extension_id("isaacsim.asset.validation")))
            core = Path(manager.get_extension_path(manager.get_enabled_extension_id("omni.asset_validator.core")))
            extension = Path(__file__).resolve().parents[4]
            kit = Path(carb.tokens.get_tokens_interface().resolve("${kit}"))
            executable = kit / ("kit.exe" if os.name == "nt" else "kit")
            command = [
                str(executable),
                "--empty",
                "--no-window",
                "--vulkan",
                "--/exts/omni.kit.viewport.window/startup/disableWindowOnLoad=true",
                "--/app/viewport/createCameraModelRep=0",
                "--/app/settings/fabricDefaultStageFrameHistoryCount=3",
                "--ext-folder",
                str(backend.parent),
                "--ext-folder",
                str(core.parent),
                "--ext-path",
                str(backend),
                "--ext-path",
                str(core),
                "--ext-path",
                str(extension),
                "--enable",
                "isaacsim.asset.validation.ui",
                "--exec",
                str(Path(__file__).with_name("saved_validation_worker.py")),
                "--/app/settings/persistent=false",
                "--/app/enableStdoutOutput=false",
                "--/app/extensions/fsWatcherEnabled=false",
                "--/app/renderer/enabled=false",
                "--/crashreporter/enabled=false",
                f"--/log/file={scratch / 'worker.log'}",
            ]
            asset_root = carb.settings.get_settings().get("/persistent/isaac/asset_root/default")
            if asset_root:
                command.append(f"--/persistent/isaac/asset_root/default={asset_root}")
            with (scratch / "stdout.log").open("wb") as log:
                process = await _spawn_worker(command, cwd=scratch, stdout=log)
                try:
                    await asyncio.wait_for(process.wait(), timeout=180)
                finally:
                    if isinstance(process, _PosixWorkerProcess):
                        await _stop_worker(process)
            if not output.is_file():
                raise RuntimeError(f"Validation worker exited without a report (exit {process.returncode})")
            report = json.loads(output.read_text(encoding="utf-8"))
            if report.get("asset") != asset_uri or report.get("profile") != {"id": profile_id, "version": version}:
                raise RuntimeError("Validation worker returned a mismatched asset or profile")
            if process.returncode != 0:
                report["run"] = {
                    "status": "error",
                    "error": f"Validation worker exited with code {process.returncode}",
                    "persisted_asset": True,
                }
            if report.get("run", {}).get("status") != "complete":
                error = report.get("run", {}).get("error") or "Validation did not complete"
        except asyncio.CancelledError:
            if process is not None:
                await _stop_worker(process)
            raise
        except Exception as exc:
            error = (
                "Saved-asset validation timed out after 180 seconds"
                if isinstance(exc, TimeoutError)
                else str(exc) or type(exc).__name__
            )
            if process is not None:
                await _stop_worker(process)
            report = _failure_report(asset_uri, profile_id, version, error)
    report_error = ""
    if report_uri:
        try:
            report_uri = normalize_report_uri(report_uri, asset_uri)
            await asyncio.wait_for(write_report_uri(report_uri, report), timeout=30)
        except Exception as exc:
            reason = "Report persistence timed out after 30 seconds" if isinstance(exc, TimeoutError) else str(exc)
            report_error = f"Could not write validation report to {report_uri}: {reason}"
    return SavedValidationOutcome(report=report, error=error, report_uri=report_uri, report_error=report_error)
