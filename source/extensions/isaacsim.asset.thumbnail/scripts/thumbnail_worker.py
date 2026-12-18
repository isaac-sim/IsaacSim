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

"""Headless Isaac Sim worker that generates thumbnails from a job file.

Usage (Isaac Sim Python launcher):

    python.sh thumbnail_worker.py --jobs jobs.json --results results.json

`jobs.json` holds a list of requests serialized by `isaacsim.asset.thumbnail.impl.kit_worker.request_to_dict`. The worker
writes one serialized result per job to `results.json`, in order.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import time
from pathlib import Path
from typing import Any

#: Seconds the worker waits for the main viewport's first frame, which covers a cold shader compile.
_VIEWPORT_TIMEOUT_SECONDS = 900.0

_PHASES = frozenset(
    "app_import_begin app_import_done app_init_begin app_init_done extension_init_begin extension_init_done "
    "job_begin job_done asset_inspect_begin asset_inspect_done review_build_begin review_build_done "
    "stage_open_begin stage_open_done stage_updates_done capture_lock_wait capture_lock_acquired "
    "texture_create_begin texture_create_done frames_wait_begin frames_wait_done render_write_begin "
    "render_write_done pixels_read_done capture_cleanup_begin capture_cleanup_done output_save_begin "
    "output_save_done results_write_begin results_write_done app_close_begin app_close_done".split()
)


class _PhaseRecorder:
    """Write optional, fixed diagnostic records without affecting generation."""

    def __init__(self, path: Path | None = None) -> None:
        self.path = path
        self._started_at: float | None = None

    def __call__(self, phase: str) -> None:
        if self.path is None or phase not in _PHASES:
            return
        try:
            now = time.monotonic()
            if self._started_at is None:
                self._started_at = now
            record = {"phase": phase, "pid": os.getpid(), "elapsed_seconds": now - self._started_at}
            with self.path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(record, separators=(",", ":")) + "\n")
                stream.flush()
        except Exception:
            # Optional diagnostics must not replace the generation result or exception.
            pass


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Generate Isaac Sim asset thumbnails headlessly.")
    parser.add_argument("--jobs", type=Path, required=True, help="JSON list of serialized thumbnail requests.")
    parser.add_argument("--results", type=Path, required=True, help="Where to write the JSON list of results.")
    parser.add_argument("--progress-log", type=Path, help="Optional fixed-phase diagnostic log.")
    return parser.parse_args()


def _wait_for_viewport(simulation_app: Any, timeout: float) -> None:
    """Update the app until the main viewport has drawn its first frame.

    Return immediately if no main viewport is available.

    Args:
        simulation_app: Running `SimulationApp`.
        timeout: Seconds to wait.

    Raises:
        TimeoutError: If the viewport has not drawn a frame in time.
    """
    from omni.kit.viewport.utility import get_active_viewport

    # `SimulationApp` may finish startup before cold-cache shader compilation completes.
    # Wait for the main viewport before starting thumbnail capture.
    viewport = get_active_viewport()
    if viewport is None:
        return
    deadline = time.monotonic() + timeout
    while viewport.frame_info.get("viewport_handle") is None:
        if time.monotonic() > deadline:
            raise TimeoutError(f"The main viewport did not draw a frame within {timeout:g} s")
        simulation_app.update()
        time.sleep(0.02)


def main() -> int:
    """Run every job and write the results file.

    Returns:
        Process exit code: 0 when the results file was written.
    """
    args = _parse_args()
    record_phase = _PhaseRecorder(args.progress_log)
    record_phase("app_import_begin")
    from isaacsim import SimulationApp

    record_phase("app_import_done")
    record_phase("app_init_begin")
    simulation_app = SimulationApp({"headless": True})
    record_phase("app_init_done")
    try:
        import omni.kit.app

        record_phase("extension_init_begin")
        manager = omni.kit.app.get_app().get_extension_manager()
        manager.set_extension_enabled_immediate("isaacsim.asset.thumbnail", True)
        simulation_app.update()
        _wait_for_viewport(simulation_app, _VIEWPORT_TIMEOUT_SECONDS)

        from isaacsim.asset.thumbnail import ReviewStageCapture, generate_thumbnail
        from isaacsim.asset.thumbnail.impl import pipeline
        from isaacsim.asset.thumbnail.impl.kit_worker import request_from_dict, result_to_dict

        pipeline._set_phase_recorder(record_phase if args.progress_log is not None else None)
        record_phase("extension_init_done")

        jobs = json.loads(args.jobs.read_text(encoding="utf-8"))

        async def run_jobs() -> list[dict]:
            capture = ReviewStageCapture()
            results = []
            for job in jobs:
                record_phase("job_begin")
                result = await generate_thumbnail(request_from_dict(job), capture)
                record_phase("job_done")
                print(f"Thumbnail {result.status.value}: {result.message}", flush=True)
                results.append(result_to_dict(result))
            return results

        task = asyncio.ensure_future(run_jobs())
        while not task.done():
            simulation_app.update()
        record_phase("results_write_begin")
        args.results.write_text(json.dumps(task.result()), encoding="utf-8")
        record_phase("results_write_done")
        return 0
    finally:
        record_phase("app_close_begin")
        simulation_app.close()
        record_phase("app_close_done")


if __name__ == "__main__":
    raise SystemExit(main())
