# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test HTTP measurement contracts and smoke-test both renderer backends."""

from __future__ import annotations

import argparse
import io
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from isaacsim.performance.benchmarking import benchmark
from main import Host, HttpError, Workload, decode_rows
from PIL import Image


def image_bytes() -> bytes:
    """Create a small valid PNG for frame contract tests."""
    output = io.BytesIO()
    Image.new("RGB", (4, 3), color="red").save(output, format="PNG")
    return output.getvalue()


class ContractTests(unittest.TestCase):
    """Check measurement failures without launching a GPU process."""

    def test_start_requires_host_dependency(self) -> None:
        """Fail before launching a subprocess when the application source is absent."""
        host = Host(1.0)
        with patch("main.HOST") as script:
            script.is_file.return_value = False
            with self.assertRaisesRegex(FileNotFoundError, "target dependency"):
                host.start("lite.gl", "", 4, 3, 1.0)
        self.assertIsNone(host.process)

    def test_read_requires_all_paths_and_attributes(self) -> None:
        """Reject omitted data rather than timing it as a usable read."""
        result = {
            "result_sets": [
                {
                    "attributes": ["usd-path", "size"],
                    "columns": [
                        {"packed_string": {"values": ["/World/Cube"]}},
                        {"packed_double": {"values": [1.0]}},
                    ],
                }
            ]
        }
        self.assertEqual(decode_rows(result, ["/World/Cube"], ["size"])["/World/Cube"]["size"], 1.0)
        for paths, attributes in [(["/Missing"], ["size"]), (["/World/Cube"], ["missing"])]:
            with self.assertRaises(RuntimeError):
                decode_rows(result, paths, attributes)

    def test_half_values_decode_from_bits_without_losing_array_shapes(self) -> None:
        """Decode half scalars, vectors, quaternion values, and ragged arrays."""
        for kind, values, expected in (
            ("half", [15360], [1.0]),
            ("half2", [[15360, 16384]], [[1.0, 2.0]]),
            ("quath", [[15360, 0, 0, 0]], [[1.0, 0.0, 0.0, 0.0]]),
            ("half_array", [[15360], [15360, 16384]], [[1.0], [1.0, 2.0]]),
            ("quath_array", [[[15360, 0, 0, 0]]], [[[1.0, 0.0, 0.0, 0.0]]]),
        ):
            paths = [f"/Cube{index}" for index in range(len(values))]
            result = {
                "result_sets": [
                    {
                        "attributes": ["usd-path", "value"],
                        "columns": [
                            {"packed_string": {"values": paths}},
                            {f"packed_{kind}": {"values": values}},
                        ],
                    }
                ]
            }
            rows = decode_rows(result, paths, ["value"])
            self.assertEqual([rows[path]["value"] for path in paths], expected)

    def test_setup_socket_budget_is_separate_from_measured_calls(self) -> None:
        """Allow slow local startup without changing the request limit after setup."""
        workload = Workload(timeout=2.0, startup_timeout=90.0)
        host = workload.host
        clock = [10.0]

        def start(*args: object) -> None:
            host.request("POST", "/connect")
            clock[0] += 85.0
            host.request("GET", "/state")
            clock[0] += 5.0
            host.request("POST", "/managed-viewports/open")

        with (
            patch("main.time.monotonic", side_effect=lambda: clock[0]),
            patch.object(host, "start", side_effect=start),
            patch("main.http.client.HTTPConnection") as connect,
        ):
            connect.return_value.getresponse.return_value.status = 200
            with self.assertRaisesRegex(TimeoutError, "startup"):
                workload.setup()
            host.request("GET", "/health")
            self.assertEqual([call.kwargs["timeout"] for call in connect.call_args_list], [60.0, 5.0, 3.0])

    def test_setup_timeout_reports_route_without_session_or_retry(self) -> None:
        """A timed-out control must never be repeated or logged with credentials."""
        host = Host(2.0)
        host.session = "secret"
        with patch("main.http.client.HTTPConnection") as connect:
            connection = connect.return_value
            connection.getresponse.side_effect = TimeoutError("timed out")
            with self.assertRaisesRegex(TimeoutError, "^Viewer POST /connect timed out$"):
                host.request("POST", "/connect?key=private")
            connection.request.assert_called_once()
            connection.close.assert_called_once()

    def test_readiness_waits_are_bounded_and_scene_errors_fail(self) -> None:
        """Stop waiting when a scene fails or its readiness deadline expires."""
        workload = Workload(startup_timeout=0.01)
        workload.host.json = Mock(return_value={"scene": {"loading": True, "error": None}})
        with self.assertRaisesRegex(RuntimeError, "deadline expired"):
            workload._wait_for(lambda state: not state["scene"]["loading"])
        workload.host.json.return_value["scene"]["error"] = "Cannot load"
        with self.assertRaisesRegex(RuntimeError, "initialization failed"):
            workload._wait_for(lambda state: True)

    def test_viewport_renewal_uses_elapsed_time_for_every_workload(self) -> None:
        """Maintain the viewport during warmup and measurement, regardless of call rate."""
        for operation in ("health", "state-poll", "capabilities", "state", "frame"):
            with self.subTest(operation=operation):
                workload = Workload(operation=operation, warmup_operations=2)
                workload.viewport_renew_at = 20.0
                workload.host_process = Mock()
                workload.host_process.cpu_times.return_value = Mock(user=0, system=0)
                workload.host.json = Mock(return_value={"viewports": [{"id": "benchmark"}], "sim_time_ns": 10})
                for sample, now in enumerate((0, 20, 21, 39, 40)):
                    workload.samples = sample
                    with patch("main.time.monotonic", return_value=now):
                        workload.prepare_sample()
                renewals = [call for call in workload.host.json.call_args_list if call.args[1] == "/managed-viewports"]
                self.assertEqual(len(renewals), 2)
                self.assertEqual(workload.viewport_renew_at, 60.0)

    def test_viewport_renewal_fails_without_reopening_a_missing_pane(self) -> None:
        """Propagate renewal failures and reject a retired viewport instead of replacing it."""
        for result in ({"viewports": []}, {"viewports": [{"id": "other"}]}, HttpError(404)):
            with self.subTest(result=result):
                workload = Workload()
                workload.viewport_renew_at = 0.0
                workload.host.json = Mock()
                if isinstance(result, Exception):
                    workload.host.json.side_effect = result
                else:
                    workload.host.json.return_value = result
                with self.assertRaises(RuntimeError):
                    workload.prepare_sample()
                workload.host.json.assert_called_once_with("GET", "/managed-viewports")

    def test_readiness_renews_only_after_the_viewport_is_open(self) -> None:
        """Keep the opened viewport alive while waiting for rendering or playback."""
        workload = Workload()
        workload.host.json = Mock(return_value={"scene": {"error": None}})
        workload._wait_for(lambda state: True)
        workload.host.json.assert_called_once_with("GET", "/state")
        workload.viewport_renew_at = 0.0
        workload.host.json.side_effect = [
            {"viewports": [{"id": "benchmark"}]},
            {"scene": {"error": None}},
        ]
        workload._wait_for(lambda state: True)
        self.assertEqual(workload.host.json.call_args_list[-2].args, ("GET", "/managed-viewports"))

    def test_renewal_is_outside_latency_but_inside_batch_throughput(self) -> None:
        """Exclude maintenance from individual calls, not from elapsed batch time."""
        workload = Workload(operation="health", warmup_operations=0, measured_operations=2)
        workload.host_process = Mock()
        workload.host_process.cpu_times.return_value = Mock(user=0, system=0)
        workload.host_process.memory_info.return_value = Mock(rss=1024)
        clock = [0.0]

        def renew() -> None:
            clock[0] += 5.0

        def response(method: str, path: str) -> dict:
            if path == "/health":
                clock[0] += 0.1
                return {"ok": True}
            return {"sim_time_ns": clock[0]}

        workload._renew_viewport = Mock(side_effect=renew)
        workload.host.json = Mock(side_effect=response)
        with patch("main.time.perf_counter", side_effect=lambda: clock[0]), patch.object(benchmark, "record") as record:
            for _ in range(2):
                workload.prepare_sample()
                workload.run()
        latencies = [call.args[1] for call in record.call_args_list if call.args[0] == "operation.latency"]
        self.assertEqual(len(latencies), 2)
        for latency in latencies:
            self.assertAlmostEqual(latency, 100.0)
        rate = next(call.args[1] for call in record.call_args_list if call.args[0] == "operation.throughput")
        self.assertAlmostEqual(rate, 2 / 5.2)

    def test_playback_baseline_is_reset_after_warmup(self) -> None:
        """Do not count setup or warmup progress as measured playback progress."""
        workload = Workload(warmup_operations=2)
        workload.host_process = Mock()
        workload.host_process.cpu_times.return_value = Mock(user=0, system=0)
        workload.host.json = Mock(return_value={"sim_time_ns": 10})
        workload.samples = 1
        workload.prepare_sample()
        workload.host.json.assert_not_called()
        workload.samples = 2
        workload.prepare_sample()
        self.assertEqual(workload.initial_sim_time, 10)

    def test_validation_rejects_stall_without_waiting_for_later_progress(self) -> None:
        """Progress after the measurement window cannot rescue a stalled run."""

        def setup(workload: Workload) -> None:
            workload.host_process = Mock()
            workload.host_process.cpu_times.return_value = Mock(user=0, system=0)
            workload.host_process.memory_info.return_value = Mock(rss=1024)
            workload.host.json = Mock(
                side_effect=[
                    {"sim_time_ns": 10},
                    {"ok": True},
                    {"sim_time_ns": 10},
                    {"sim_time_ns": 20},
                ]
            )

        workflow = benchmark.workflow("benchmarks.agent.http.stall", warmup_frames=0, measured_frames=1)(Workload)
        with patch.object(Workload, "setup", setup), patch.object(Host, "close"):
            result = benchmark.run(
                workflow,
                parameters={
                    "operation": "health",
                    "warmup_operations": 0,
                    "measured_operations": 1,
                },
                save=False,
            )
        self.assertFalse(result["status"]["valid"])
        self.assertIn("simulation time 10 -> 10 ns", " ".join(result["status"]["errors"]))

    def test_polling_smoke_tests_cover_longer_batches(self) -> None:
        """Give fast polling batches enough calls to overlap contended playback, each within the startup limit."""
        observed = {}
        startup_timeouts = set()

        def run(command: list[str], *, check: bool) -> None:
            operation = command[command.index("--operation") + 1]
            count = int(command[command.index("--measured-frames") + 1])
            observed[operation] = count
            startup_timeouts.add(command[command.index("--startup-timeout") + 1])
            output = Path(command[command.index("--output") + 1])
            output.write_text(
                json.dumps(
                    {
                        "status": {"valid": True},
                        "metrics": {
                            "duration_ms": {"samples": [{}] * count},
                            "operation.latency": {"samples": [{}] * count},
                            "operation.throughput": {"samples": [{"value": 1}]},
                        },
                    }
                )
            )

        with patch.object(subprocess, "run", side_effect=run):
            smoke_test("lite.gl", 600.0)
        self.assertEqual(
            observed,
            {"health": 2000, "state-poll": 2000, "capabilities": 2000, "state": 100, "frame": 100},
        )
        self.assertEqual(startup_timeouts, {"600.0"})

    def test_frame_decodes_and_requires_new_id_and_dimensions(self) -> None:
        """Reject stale IDs, wrong dimensions, and undecodable images."""
        workload = Workload(width=4, height=3)
        workload.stream = "stream"
        workload.host.request = Mock(return_value=({"x-frame-frame-id": "1"}, image_bytes()))
        workload._read_frame()
        self.assertEqual(workload.cursor, 1)
        self.assertIn("timeout_s=10.0", workload.host.request.call_args.args[1])
        with self.assertRaises(RuntimeError):
            workload._read_frame()
        workload.width = 5
        workload.host.request.return_value = ({"x-frame-frame-id": "2"}, image_bytes())
        with self.assertRaises(RuntimeError):
            workload._read_frame()
        workload.host.request.return_value = ({"x-frame-frame-id": "2"}, b"not an image")
        with self.assertRaises(OSError):
            workload._read_frame()

    def test_retention_retries_are_bounded_and_other_failures_propagate(self) -> None:
        """Retry only expired reads until the operation deadline."""
        workload = Workload()
        workload._read_state_once = Mock(side_effect=[HttpError(416), None])
        workload._read_state()
        self.assertEqual(workload._read_state_once.call_count, 2)
        for status, calls in [(416, 3), (504, 1)]:
            workload._read_state_once = Mock(side_effect=HttpError(status))
            with patch("main.time.monotonic", side_effect=[0, 0, 0, 10]), self.assertRaises(HttpError):
                workload._read_state()
            self.assertEqual(workload._read_state_once.call_count, calls)

    def test_state_poll_uses_lifecycle_route(self) -> None:
        """Keep host polling distinct from the typed world-state workload."""
        workload = Workload(operation="state-poll")
        workload.host.json = Mock(return_value={"sim_time_ns": 1})
        workload.host_process = Mock()
        workload.host_process.cpu_times.return_value = Mock(user=0, system=0)
        workload.host_process.memory_info.return_value = Mock(rss=1024)
        workload.prepare_sample()
        workload.run()
        workload.host.json.assert_called_once_with("GET", "/state")

    def test_timeout_response_closes_connection_and_does_not_leak_session(self) -> None:
        """Reject frame timeouts without including the session in the error."""
        host = Host(1.0)
        host.session = "private-session"
        with patch("main.http.client.HTTPConnection") as connect:
            connection = connect.return_value
            connection.getresponse.return_value = Mock(status=204)
            with self.assertRaises(HttpError) as caught:
                host.request("GET", "/frame?id=a")
            self.assertNotIn(host.session, str(caught.exception))
            connection.close.assert_called_once()

    def test_close_escalates_and_reaps(self) -> None:
        """Kill and reap a host that ignores graceful termination."""
        host = Host(1.0)
        host.process, host.reader = Mock(), Mock()
        host.process.poll.return_value = None
        for error in (subprocess.TimeoutExpired("host", 10), KeyboardInterrupt()):
            host.process.wait.side_effect = [error, None]
            try:
                host.close()
            except KeyboardInterrupt:
                pass
            host.process.kill.assert_called_once()
            self.assertEqual(host.process.wait.call_count, 2)
            host.reader.join.assert_called_once()
            host.process.stdout.close.assert_called_once()
            host.process.reset_mock()
            host.reader.reset_mock()

    def test_failed_start_still_runs_teardown(self) -> None:
        """Let the standard lifecycle close the process after a failed setup."""
        workload = benchmark.workflow("benchmarks.agent.http.test", warmup_frames=0, measured_frames=1)(Workload)
        with (
            patch.object(Host, "start", side_effect=RuntimeError("Startup failed")),
            patch.object(Host, "close") as close,
        ):
            result = benchmark.run(workload, save=False)
        self.assertFalse(result["status"]["valid"])
        close.assert_called_once()


def smoke_test(renderer: str, startup_timeout: float = 300.0) -> None:
    """Run every operation through the production lifecycle and saved JSON schema.

    Args:
        renderer: Rendering backend of the host.
        startup_timeout: Host and viewport readiness limit of each run, in seconds.
    """
    with tempfile.TemporaryDirectory() as directory:
        for operation in ("health", "state-poll", "capabilities", "state", "frame"):
            output = Path(directory) / f"{operation}.json"
            measured_frames = 2000 if operation in ("health", "state-poll", "capabilities") else 100
            subprocess.run(
                [
                    sys.executable,
                    str(Path(__file__).with_name("main.py")),
                    "--renderer",
                    renderer,
                    "--operation",
                    operation,
                    "--warmup-frames",
                    "5",
                    "--measured-frames",
                    str(measured_frames),
                    "--startup-timeout",
                    str(startup_timeout),
                    "--output",
                    str(output),
                ],
                check=True,
            )
            result = json.loads(output.read_text())
            assert result["status"]["valid"], result["status"]
            assert len(result["metrics"]["duration_ms"]["samples"]) == measured_frames
            assert len(result["metrics"]["operation.latency"]["samples"]) == measured_frames
            throughput = result["metrics"]["operation.throughput"]["samples"]
            assert len(throughput) == 1 and throughput[0]["value"] > 0


def main() -> None:
    """Select CPU-only contract tests or GPU smoke tests.

    Raises:
        SystemExit: A contract test fails.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--unit", action="store_true")
    parser.add_argument("--renderer", choices=("lite.gl", "full.rtx"), default="lite.gl")
    parser.add_argument("--startup-timeout", type=float, default=300.0)
    args = parser.parse_args()
    if args.unit:
        result = unittest.TextTestRunner(verbosity=2).run(
            unittest.defaultTestLoader.loadTestsFromTestCase(ContractTests)
        )
        if not result.wasSuccessful():
            raise SystemExit(1)
        print("Agent HTTP unit tests passed.")
    else:
        smoke_test(args.renderer, args.startup_timeout)
        print("Agent HTTP smoke tests passed.")


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130) from None
