# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Measure usable local sim_viewer HTTP responses without a model in the loop."""

from __future__ import annotations

import argparse
import http.client
import io
import json
import math
import subprocess
import sys
import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any
from urllib.parse import urlencode

import numpy as np
import psutil
from isaacsim.performance.benchmarking import benchmark
from PIL import Image

try:
    import sim_viewer
except ModuleNotFoundError as error:
    if error.name != "sim_viewer":
        raise
    raise SystemExit(
        "Prepare the host dependency with isaacsim-cli or follow the manual setup in README.md."
    ) from error

HOST = Path(sim_viewer.__file__).resolve().parent.parent / "host.py"


class HttpError(RuntimeError):
    """An HTTP failure with a status code safe to report without session credentials."""

    def __init__(self, status: int) -> None:
        super().__init__(f"Viewer returned HTTP {status}")
        self.status = status


class Host:
    """A local viewer subprocess and its operator session.

    Args:
        timeout: Request deadline in seconds, also used for frame long polls.
    """

    def __init__(self, timeout: float) -> None:
        self.timeout = timeout
        self.startup_deadline: float | None = None
        self.process: subprocess.Popen[str] | None = None
        self.session = ""
        self.port = 0
        self.ready = threading.Event()
        self.service_ready = False

    def start(self, renderer: str, scene: str, width: int, height: int, startup_timeout: float) -> None:
        """Start the host and discard launch credentials in stdout.

        Args:
            renderer: Rendering backend.
            scene: USD path, or empty for the default scene.
            width: Image width in pixels.
            height: Image height in pixels.
            startup_timeout: Service startup limit in seconds.

        Raises:
            FileNotFoundError: The workspace does not contain the declared viewer host dependency.
            RuntimeError: The service does not become ready before the deadline.
        """
        if not HOST.is_file():
            raise FileNotFoundError(
                "Missing applications.sim_viewer.host target dependency; prepare this benchmark with isaacsim-cli"
            )
        self.process = subprocess.Popen(
            [
                sys.executable,
                str(HOST),
                "--serve",
                "--port",
                "0",
                "--ui-backend",
                "web",
                "--presentation",
                "http",
                "--image-codec",
                "png",
                "--renderer",
                renderer,
                "--view-resolution",
                f"{width}x{height}",
                *(["--scene", scene] if scene else []),
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        self.reader = threading.Thread(target=self._read_output, daemon=True)
        self.reader.start()
        if not self.ready.wait(startup_timeout) or not self.service_ready or not self.port:
            raise RuntimeError("Viewer did not report SERVICE_READY before the startup deadline")
        self.session = self.json("POST", "/connect", {"role": "operator"})["session_id"]

    def _read_output(self) -> None:
        for line in self.process.stdout:
            if line.startswith("serving  http://"):
                self.port = int(line.rsplit(":", 1)[1])
            if line.strip() == "SERVICE_READY":
                self.service_ready = True
                self.ready.set()
        self.ready.set()

    def request(self, method: str, path: str, body: dict | None = None) -> tuple[dict[str, str], bytes]:
        """Read a complete response.

        Args:
            method: HTTP method.
            path: Route and query without session credentials.
            body: Optional JSON request body.

        Returns:
            Lowercase headers and complete response bytes.

        Raises:
            HttpError: The request fails or a frame wait times out.
            TimeoutError: The startup deadline expires or a socket operation times out.
        """
        if self.session:
            path += ("&" if "?" in path else "?") + urlencode({"session": self.session})
        socket_timeout = self.timeout + 1
        if self.startup_deadline is not None:
            # SERVICE_READY precedes renderer initialization. Startup calls can block on the host.
            remaining = self.startup_deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Viewer startup deadline expired")
            socket_timeout = min(60.0, remaining)
        connection = http.client.HTTPConnection("127.0.0.1", self.port, timeout=socket_timeout)
        try:
            connection.request(
                method, path, None if body is None else json.dumps(body), {"Content-Type": "application/json"}
            )
            response = connection.getresponse()
            payload = response.read()
            if response.status not in (200, 201, 202, 204) or (response.status == 204 and method == "GET"):
                raise HttpError(response.status)
            return {name.lower(): value for name, value in response.getheaders()}, payload
        except TimeoutError:
            raise TimeoutError(f"Viewer {method} {path.partition('?')[0]} timed out") from None
        finally:
            connection.close()

    def json(self, method: str, path: str, body: dict | None = None) -> Any:
        """Request and decode a JSON response."""
        return json.loads(self.request(method, path, body)[1])

    def close(self) -> None:
        """Terminate and reap the host, including failed starts."""
        if self.process is None:
            return
        try:
            self.process.terminate()
            self.process.wait(10)
        except subprocess.TimeoutExpired:
            pass
        finally:
            if self.process.poll() is None:
                self.process.kill()
                self.process.wait()
            self.reader.join(timeout=5)
            self.process.stdout.close()


def decode_rows(result: dict, paths: list[str], attributes: list[str]) -> dict:
    """Decode typed columns and require every requested path and attribute.

    Args:
        result: Typed world-state response.
        paths: Required prim paths.
        attributes: Required attributes on every prim.

    Returns:
        Decoded attribute values keyed by prim path.

    Raises:
        RuntimeError: A requested path or attribute is missing.
    """
    rows: dict[str, dict] = {}
    for group in result["result_sets"]:
        columns = {}
        for name, column in zip(group["attributes"], group["columns"], strict=True):
            kind, packed = next(iter(column.items()))
            values = packed["values"]
            if kind.startswith("packed_half") or kind in ("packed_quath", "packed_quath_array"):
                values = [np.asarray(value, dtype=np.uint16).view(np.float16).tolist() for value in values]
            columns[name] = values
        for index, path in enumerate(columns.pop("usd-path")):
            rows.setdefault(path, {}).update({name: values[index] for name, values in columns.items()})
    if any(path not in rows or any(name not in rows[path] for name in attributes) for path in paths):
        raise RuntimeError("World-state response omitted a requested path or attribute")
    return rows


class Workload:
    """One polling request, usable world-state read, or decoded fresh frame per sample.

    Args:
        operation: Polling endpoint, state read, or frame capture.
        renderer: Host rendering backend.
        scene: USD scene path; empty selects the viewer's falling cube scene.
        paths: Comma-separated prim paths for world-state reads.
        attributes: Comma-separated attribute names for world-state reads.
        width: Viewport width in pixels.
        height: Viewport height in pixels.
        timeout: Request and positive frame-wait limit in seconds.
        startup_timeout: Host and viewport readiness limit in seconds.
        warmup_operations: Excluded operations before the playback validation baseline.
        measured_operations: Measured operations before the final playback snapshot.
    """

    def __init__(
        self,
        operation: str = "state",
        renderer: str = "lite.gl",
        scene: str = "",
        paths: str = "/World/Cube",
        attributes: str = "size",
        width: int = 320,
        height: int = 240,
        timeout: float = 10.0,
        startup_timeout: float = 300.0,
        warmup_operations: int = 5,
        measured_operations: int = 100,
    ) -> None:
        self.operation, self.renderer, self.scene = operation, renderer, scene
        self.paths, self.attributes = paths.split(","), attributes.split(",")
        self.width, self.height = width, height
        self.startup_timeout = startup_timeout
        self.warmup_operations = warmup_operations
        self.total_operations = warmup_operations + measured_operations
        self.host = Host(timeout)
        self.cursor = -1
        self.samples = 0
        self.viewport_renew_at = math.inf

    def setup(self) -> None:
        """Start a fresh playing host and validate its viewport before warming up."""
        self.host.startup_deadline = time.monotonic() + self.startup_timeout
        try:
            self._start_viewer()
        finally:
            self.host.startup_deadline = None

    def _start_viewer(self) -> None:
        self.host.start(self.renderer, self.scene, self.width, self.height, self.startup_timeout)
        self._wait_for(lambda state: not state["scene"]["loading"] and not state["scene"]["error"])
        self.host.json("POST", "/managed-viewports/open", {"id": "benchmark", "source": self.renderer})
        self.host.json(
            "POST",
            "/managed-viewports/update",
            {"id": "benchmark", "visible": True, "width": self.width, "height": self.height},
        )
        self.viewport_renew_at = time.monotonic() + 20.0
        identity = self.host.json("GET", "/simulations")["simulations"][0]["simulation_id"]
        self.host.request("POST", f"/simulations/{identity}:resume", {})
        state = self._wait_for(
            lambda state: state["sim_time_ns"] > 0 and state["views"] and state["views"][0]["active"]
        )
        identity = self.host.json("GET", "/simulations")["simulations"][0]["simulation_id"]
        self.route = f"/simulations/{identity}/world-state"
        self.stream = state["views"][0]["stream_id"]
        self._renew_viewport()
        self._read_frame()
        self.host_process = psutil.Process(self.host.process.pid)

    def _wait_for(self, predicate: Callable[[dict], bool]) -> dict:
        deadline = time.monotonic() + self.startup_timeout
        while time.monotonic() < deadline:
            self._renew_viewport()
            state = self.host.json("GET", "/state")
            if state["scene"]["error"]:
                raise RuntimeError("Viewer scene initialization failed")
            if predicate(state):
                return state
            time.sleep(0.05)
        raise RuntimeError("Viewer readiness or playback progress deadline expired")

    def _renew_viewport(self) -> None:
        now = time.monotonic()
        if now < self.viewport_renew_at:
            return
        panes = self.host.json("GET", "/managed-viewports")["viewports"]
        if not any(pane["id"] == "benchmark" for pane in panes):
            raise RuntimeError("Benchmark viewport expired or closed")
        self.viewport_renew_at = now + 20.0

    def prepare_sample(self) -> None:
        """Renew the viewport outside call timing and snapshot playback and CPU counters."""
        self._renew_viewport()
        if self.samples == self.warmup_operations:
            self.initial_sim_time = self.host.json("GET", "/state")["sim_time_ns"]
            self.measured_started = time.perf_counter()
        times = self.host_process.cpu_times()
        self.cpu_before = times.user + times.system

    def _read_state(self) -> None:
        # A latest read can still answer 416 before the first sealed step; retry the read, never a control.
        deadline, retries = time.monotonic() + self.host.timeout, 0
        while True:
            try:
                self._read_state_once()
                benchmark.record("state.retention_retries", retries, "count")
                return
            except HttpError as error:
                if error.status != 416 or time.monotonic() >= deadline:
                    raise
                retries += 1

    def _read_state_once(self) -> None:
        # Omitting the time range reads the latest sealed time in one request, so no publication can expire it.
        result = self.host.json(
            "POST",
            self.route + ":read",
            {
                "read": {
                    "select": ["usd-path", *self.attributes],
                    "filter": {
                        "predicates": [
                            {"attribute": "usd-path", "op": "IN", "values": {"packed_string": {"values": self.paths}}}
                        ]
                    },
                }
            },
        )
        decode_rows(result, self.paths, self.attributes)

    def _read_frame(self) -> None:
        query = urlencode({"id": self.stream, "newer_than": self.cursor, "timeout_s": self.host.timeout})
        headers, payload = self.host.request("GET", "/frame?" + query)
        cursor = int(headers["x-frame-frame-id"])
        with Image.open(io.BytesIO(payload)) as image:
            image.load()
            if image.size != (self.width, self.height) or cursor <= self.cursor:
                raise RuntimeError("Frame dimensions or freshness are invalid")
        benchmark.record("frame.skipped_publications", cursor - self.cursor - 1, "count")
        benchmark.record("response.bytes", len(payload), "bytes")
        self.cursor = cursor

    def run(self) -> None:
        """Complete one usable operation.

        Raises:
            RuntimeError: A polling response is invalid.
        """
        started = time.perf_counter()
        if self.operation == "state":
            self._read_state()
        elif self.operation == "frame":
            self._read_frame()
        else:
            route = "state" if self.operation == "state-poll" else self.operation
            result = self.host.json("GET", "/" + route)
            if not result or (self.operation == "health" and result != {"ok": True}):
                raise RuntimeError("Invalid polling response")
        elapsed = time.perf_counter() - started
        benchmark.record("operation.latency", elapsed * 1000, "ms")
        times = self.host_process.cpu_times()
        benchmark.record("host.cpu_time", (times.user + times.system - self.cpu_before) * 1000, "ms")
        benchmark.record("host.rss", self.host_process.memory_info().rss, "bytes")
        self.samples += 1
        if self.samples == self.total_operations:
            benchmark.record(
                "operation.throughput",
                (self.total_operations - self.warmup_operations) / (time.perf_counter() - self.measured_started),
                "operations/s",
            )
            self.final_sim_time = self.host.json("GET", "/state")["sim_time_ns"]

    def validate(self) -> bool:
        """Require measured operations and physics progress across the measurement window.

        Returns:
            Whether all requested operations completed with physics progress.

        Raises:
            RuntimeError: Physics did not advance during the measured operations.
        """
        if self.samples != self.total_operations:
            return False
        if self.final_sim_time <= self.initial_sim_time:
            raise RuntimeError(
                f"Physics did not advance during {self.total_operations - self.warmup_operations} measured calls: "
                f"simulation time {self.initial_sim_time} -> {self.final_sim_time} ns"
            )
        return True

    def teardown(self) -> None:
        """Always reap the viewer subprocess."""
        self.host.close()


def main() -> None:
    """Run one standard benchmark workflow.

    Raises:
        RuntimeError: The completed benchmark result is invalid.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--operation", choices=("health", "state-poll", "capabilities", "state", "frame"), default="state"
    )
    parser.add_argument("--renderer", choices=("lite.gl", "full.rtx"), default="lite.gl")
    parser.add_argument("--scene", default="")
    parser.add_argument("--paths", default="/World/Cube")
    parser.add_argument("--attributes", default="size")
    parser.add_argument("--width", type=int, default=320)
    parser.add_argument("--height", type=int, default=240)
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--startup-timeout", type=float, default=300.0)
    parser.add_argument("--warmup-frames", type=int, default=5)
    parser.add_argument("--measured-frames", type=int, default=100)
    parser.add_argument("--output")
    args = parser.parse_args()
    if min(args.width, args.height, args.measured_frames) <= 0 or args.warmup_frames < 0:
        parser.error("Dimensions and measured frames must be positive; warmup frames must be nonnegative")
    if not (math.isfinite(args.timeout) and 0 < args.timeout <= 30):
        parser.error("--timeout must be finite and in (0, 30] seconds")
    if not math.isfinite(args.startup_timeout) or args.startup_timeout <= 0:
        parser.error("--startup-timeout must be finite and positive")
    if not all(args.paths.split(",")) or not all(args.attributes.split(",")):
        parser.error("Paths and attributes must not contain empty entries")
    parameters = vars(args).copy()
    for name in ("output", "warmup_frames", "measured_frames"):
        del parameters[name]
    parameters["warmup_operations"] = args.warmup_frames
    parameters["measured_operations"] = args.measured_frames
    workload = benchmark.workflow(
        "benchmarks.agent.http",
        resources=("cpu", "gpu"),
        warmup_frames=args.warmup_frames,
        measured_frames=args.measured_frames,
        completion="synchronous",
    )(Workload)
    result = benchmark.run(workload, parameters=parameters, output=args.output)
    if not result["status"]["valid"]:
        raise RuntimeError(f"Agent HTTP benchmark failed: {result['status']['errors']}")


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130) from None
