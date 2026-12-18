# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Kit process adapter for SimReady Retrieve and Derive."""

import asyncio
import json
import os
import subprocess
import tempfile
from pathlib import Path

import carb.tokens
import omni.kit.app


async def _stop_worker(process: asyncio.subprocess.Process) -> None:
    """Terminate the owned worker, escalating to kill after five seconds.

    Args:
        process: Worker process to stop and reap.
    """
    if process.returncode is not None:
        return
    process.terminate()
    try:
        await asyncio.wait_for(process.wait(), timeout=5)
    except TimeoutError:
        process.kill()
        await process.wait()


def _log_tail(log: Path) -> str:
    """Return the end of the worker log for an error message.

    Args:
        log: Worker log file.

    Returns:
        The last 6000 characters of the log.
    """
    return log.read_text(errors="replace")[-6000:]


async def fetch(
    uri: str,
    profile: str | None = None,
    *,
    derive_cache_path: str | None = None,
    timeout: float = 1800.0,
) -> str:
    """Download an asset and optionally derive a validated, optimized copy.

    Run the bundled SimReady API in a headless Kit worker so its registry
    initialization and validation threads cannot affect the interactive app.
    Hugging Face authentication uses the worker's inherited HF_TOKEN or login.

    Args:
        uri: SimReady asset URI, preferably pinned to a dataset commit.
        profile: Optional installed target profile in ``PROFILE@VERSION`` form, such as
            ``Asset-Optimization@1.1.0``. The original download is left unchanged.
        derive_cache_path: Optional directory for reusable derived results.
        timeout: Maximum worker duration in seconds, including startup and download.

    Returns:
        Absolute path to the downloaded or derived USD file.

    Raises:
        ValueError: If the URI is empty or the timeout is not positive.
        RuntimeError: If retrieval, derivation, validation, or worker startup fails.
        TimeoutError: If the worker exceeds the requested time limit.

    Example:

        Run from the Isaac Sim Script Editor:

        .. code-block:: python

            import asyncio
            from isaacsim.asset.retrieve import fetch

            async def retrieve_asset():
                path = await fetch(
                    "hf://nvidia/simready-assets/box_cardboard_a01"
                    "@7879e0e50423290300ac20ecd6e727325f680b60",
                    profile="Asset-Optimization@1.1.0",
                )
                print(path)

            task = asyncio.ensure_future(retrieve_asset())
    """
    if not uri or timeout <= 0:
        raise ValueError("Provide an asset URI and a positive timeout.")
    kit_path = Path(carb.tokens.get_tokens_interface().resolve("${kit}"))
    executable = kit_path / ("kit.exe" if os.name == "nt" else "kit")
    manager = omni.kit.app.get_app().get_extension_manager()
    extension_path = Path(manager.get_extension_path(manager.get_enabled_extension_id("isaacsim.asset.retrieve")))
    folders = list(dict.fromkeys(folder["path"] for folder in manager.get_folders()))
    # Include this extension's siblings for source-tree and installed builds.
    folders.append(str(extension_path.parent))
    environment = os.environ.copy()
    # The worker already owns a Kit runtime; Derive must not launch another one.
    environment.pop("KIT_EXE", None)
    environment.pop("PYTHONPATH", None)
    environment.pop("PYTHONHOME", None)
    with tempfile.TemporaryDirectory(prefix="isaacsim-retrieve-") as temporary:
        work = Path(temporary)
        request = work / "request.json"
        result = work / "result.json"
        log = work / "worker.log"
        request.write_text(json.dumps({"uri": uri, "profile": profile, "derive_cache_path": derive_cache_path}))
        command = [
            str(executable),
            str(extension_path / "data/worker.kit"),
            "--no-window",
            "--/crashreporter/enabled=false",
            "--/app/extensions/registryEnabled=false",
        ]
        for folder in folders:
            command.extend(["--ext-folder", folder])
        command.extend(
            [
                f"--/exts/isaacsim.asset.retrieve/requestFile={request}",
                f"--/exts/isaacsim.asset.retrieve/resultFile={result}",
            ]
        )
        options = {"creationflags": subprocess.CREATE_NO_WINDOW} if os.name == "nt" else {"start_new_session": True}
        timed_out = False
        with log.open("w") as output:
            process = await asyncio.create_subprocess_exec(
                *command, stdout=output, stderr=asyncio.subprocess.STDOUT, env=environment, **options
            )
            try:
                await asyncio.wait_for(process.wait(), timeout=timeout)
            except TimeoutError:
                timed_out = True
            finally:
                await _stop_worker(process)
        # Read the log before the temporary directory is removed so failures keep their diagnostics.
        if timed_out:
            raise TimeoutError(f"Asset retrieval exceeded {timeout:g} seconds.\n{_log_tail(log)}")
        if not result.is_file():
            raise RuntimeError(f"Asset retrieval worker exited with code {process.returncode}.\n{_log_tail(log)}")
        response = json.loads(result.read_text())
        if response.get("error"):
            raise RuntimeError(f"Asset retrieval failed: {response['error']}")
        path = Path(response["path"])
        if process.returncode != 0 or not path.is_file():
            raise RuntimeError(f"Asset retrieval produced no usable USD file (worker exit {process.returncode}).")
        return str(path)
