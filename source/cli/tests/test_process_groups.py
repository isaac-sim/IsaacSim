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

"""Exercise POSIX group ownership and real subprocess cleanup."""

from __future__ import annotations

import asyncio
import os
import signal
import subprocess
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from typing import Any
from unittest import mock

from isaacsim_cli.core import backend as module
from isaacsim_cli.core import process as processes


@unittest.skipIf(os.name == "nt", "POSIX process-group ownership")
class TestProcessGroups(unittest.IsolatedAsyncioTestCase):
    """Check cleanup without permitting a group ID to outlive ownership."""

    async def asyncSetUp(self) -> None:
        """Create a minimal checkout for real subprocess tests."""
        self.temporary = tempfile.TemporaryDirectory(prefix="installer-process-test-")
        self.root = Path(self.temporary.name)
        worker = self.root / "source/cli/core/_worker.py"
        worker.parent.mkdir(parents=True)
        worker.write_text("", encoding="utf-8")
        self.backend = module.LocalBackend(self.root)
        self.processes: list[processes.PosixProcess] = []

    async def asyncTearDown(self) -> None:
        """Reap every owned subprocess even if an assertion fails."""
        for process in self.processes:
            if not process._reaped:
                process.signal_group(signal.SIGKILL)
                await process.wait()
                process.reap()
        self.temporary.cleanup()

    async def start(self, source: str) -> processes.PosixProcess:
        """Launch a short Python program in its own owned group.

        Args:
            source: Source file path.

        Returns:
            The started process.
        """
        process = await self.backend._start([sys.executable, "-u", "-c", source])
        self.processes.append(process)
        return process

    async def test_exit_keeps_leader_waitable_until_last_signal(self) -> None:
        """Observe exit without allowing group-ID reuse before cleanup."""
        process = await self.start("raise SystemExit(7)")
        self.assertEqual(await asyncio.wait_for(process.wait(), 3), 7)
        real_killpg = os.killpg
        observed = []

        def checked_signal(pid: int, sig: signal.Signals) -> None:
            status = os.waitid(os.P_PID, pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
            self.assertEqual(status.si_pid, process.pid)
            observed.append(sig)
            real_killpg(pid, sig)

        with mock.patch.object(processes.os, "killpg", side_effect=checked_signal):
            await processes.stop_process(process)
        self.assertEqual(observed, [signal.SIGINT, signal.SIGKILL])
        process.reap()
        with self.assertRaises(ChildProcessError):
            os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
        with mock.patch.object(processes.os, "killpg") as killpg:
            with self.assertRaises(RuntimeError):
                process.signal_group(signal.SIGKILL)
            killpg.assert_not_called()

    async def test_reaped_elsewhere_refuses_group_signal(self) -> None:
        """Fail closed if an external reaper breaks exclusive child ownership."""
        process = await self.start("pass")
        await asyncio.wait_for(process.wait(), 3)
        process._process.wait()
        try:
            with mock.patch.object(processes.os, "killpg") as killpg:
                with self.assertRaises(ChildProcessError):
                    process.signal_group(signal.SIGINT)
                killpg.assert_not_called()
        finally:
            process.reap()

    async def test_timeout_escalates_to_owned_group(self) -> None:
        """Kill an unresponsive group after the graceful shutdown timeout."""
        process = await self.start(
            "import signal, time; signal.signal(signal.SIGINT, signal.SIG_IGN); "
            "print('ready', flush=True); time.sleep(30)"
        )
        await asyncio.wait_for(process.stdout.readline(), 3)
        with mock.patch.object(processes, "_PROCESS_SHUTDOWN_SECONDS", 0.05):
            await asyncio.wait_for(processes.stop_process(process), 3)
        self.assertEqual(process.returncode, -signal.SIGKILL)
        process.reap()

    async def test_exited_leader_still_cleans_surviving_child(self) -> None:
        """Retain ownership when descendants outlive their session leader."""
        child = (
            "import signal, time; from pathlib import Path; "
            "signal.signal(signal.SIGINT, signal.SIG_IGN); "
            "print('child ready', flush=True); time.sleep(2); Path('leaked').touch()"
        )
        process = await self.start(f"import subprocess, sys; subprocess.Popen([sys.executable, '-u', '-c', {child!r}])")
        self.assertEqual(await asyncio.wait_for(process.stdout.readline(), 3), b"child ready\n")
        self.assertEqual(await asyncio.wait_for(process.wait(), 3), 0)
        await asyncio.wait_for(processes.stop_process(process), 1)
        self.assertEqual(await asyncio.wait_for(process.stdout.read(), 1), b"")
        self.assertFalse((self.root / "leaked").exists())
        process.reap()

    async def test_repeated_cancellation_finishes_cleanup(self) -> None:
        """Do not release group ownership when cancellation repeats."""
        process = await self.start(
            "import signal, time; signal.signal(signal.SIGINT, signal.SIG_IGN); "
            "print('ready', flush=True); time.sleep(30)"
        )
        await asyncio.wait_for(process.stdout.readline(), 3)
        with mock.patch.object(processes, "_PROCESS_SHUTDOWN_SECONDS", 0.1):
            cleanup = asyncio.create_task(processes.stop_process(process))
            await asyncio.sleep(0.02)
            cleanup.cancel()
            await asyncio.sleep(0.02)
            cleanup.cancel()
            with self.assertRaises(asyncio.CancelledError):
                await cleanup
        self.assertEqual(process.returncode, -signal.SIGKILL)
        process.reap()

    async def test_normal_command_returns_output_and_reaps(self) -> None:
        """Preserve streamed output and return status on normal completion."""
        output = []
        original_start = self.backend._start

        async def capture(command: list[str], **kwargs: Any) -> processes.PosixProcess:
            process = await original_start(command, **kwargs)
            self.processes.append(process)
            return process

        with mock.patch.object(self.backend, "_start", side_effect=capture):
            result = await self.backend._stream_command(
                [sys.executable, "-c", "print('complete'); raise SystemExit(4)"],
                output.append,
            )
        self.assertEqual(result, 4)
        self.assertEqual("".join(output), "complete\n")
        self.assertTrue(self.processes[-1]._reaped)

    async def test_inherited_output_cancellation_reaps(self) -> None:
        """Cancel an owned process without requiring an output pipe."""
        process = await self.backend._start([sys.executable, "-c", "import time; time.sleep(30)"], capture=False)
        self.processes.append(process)
        self.assertIsNone(process.stdout)
        task = asyncio.create_task(processes.stream_process(process, module.emit_terminal))
        await asyncio.sleep(0)
        task.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await asyncio.wait_for(task, 15)
        self.assertTrue(process._reaped)

    async def test_output_callback_failure_cleans_and_reaps(self) -> None:
        """Keep cleanup effective when an output callback raises."""
        original_start = self.backend._start

        async def capture(command: list[str], **kwargs: Any) -> processes.PosixProcess:
            process = await original_start(command, **kwargs)
            self.processes.append(process)
            return process

        def fail(text: str) -> None:
            raise ValueError("callback failed")

        with mock.patch.object(self.backend, "_start", side_effect=capture):
            with self.assertRaisesRegex(ValueError, "callback failed"):
                await self.backend._stream_command(
                    [
                        sys.executable,
                        "-u",
                        "-c",
                        "import time; print('ready'); time.sleep(30)",
                    ],
                    fail,
                )
        self.assertTrue(self.processes[-1]._reaped)

    async def test_output_connection_error_cleans_and_reaps(self) -> None:
        """Do not leak subprocess if pipe registration fails or is cancelled."""
        for exception, expected in [
            (OSError("pipe registration failed"), processes.BackendError),
            (asyncio.CancelledError(), asyncio.CancelledError),
        ]:
            with self.subTest(exception=type(exception).__name__):
                captured = []

                async def raise_exception(process: processes.PosixProcess) -> None:
                    captured.append(process)
                    raise exception

                with mock.patch.object(processes.PosixProcess, "connect_output", raise_exception):
                    with self.assertRaises(expected):
                        await self.backend._start([sys.executable, "-c", "import time; time.sleep(30)"])
                self.assertTrue(captured[0]._reaped)

    async def test_ignored_child_status_refuses_to_spawn(self) -> None:
        """Do not create a group if the OS would automatically reap its leader."""
        with (
            mock.patch.object(processes.signal, "getsignal", return_value=signal.SIG_IGN),
            mock.patch.object(processes.subprocess, "Popen") as popen,
        ):
            with self.assertRaises(processes.BackendError):
                await self.backend._start([sys.executable, "-c", "pass"])
            popen.assert_not_called()

    def test_slow_exit_after_kill_reports_test_timeout_and_reaps(self) -> None:
        """Keep the test deadline in the error when the OS takes longer to reap the killed process."""
        child = mock.Mock(spec=subprocess.Popen, pid=100, returncode=None, stdout=mock.Mock(), stderr=mock.Mock())
        reaped = threading.Event()
        child.stderr.close.side_effect = reaped.set

        def wait(timeout: float | None = None) -> int:
            if timeout is not None:
                raise subprocess.TimeoutExpired("example", timeout)
            return -signal.SIGKILL

        child.wait.side_effect = wait
        with (
            mock.patch.object(processes.subprocess, "Popen", return_value=child),
            mock.patch.object(processes.os, "killpg") as kill_group,
            mock.patch.object(processes.os, "waitid", return_value=object()),
            self.assertRaisesRegex(processes.ProcessStillExitingError, "timed out after 0 seconds"),
        ):
            processes._run_captured(["example"], self.root, {}, 0)

        self.assertEqual(
            kill_group.call_args_list, [mock.call(child.pid, signal.SIGTERM), mock.call(child.pid, signal.SIGKILL)]
        )
        self.assertTrue(reaped.wait(timeout=5))
        child.stdout.close.assert_called_once_with()
        child.stderr.close.assert_called_once_with()

    async def test_cancel_setup_preserves_frontend_group_and_graceful_shutdown(
        self,
    ) -> None:
        """Deliver frontend interruption to an inherited setup child and reap both."""
        cli_dir = Path(__file__).resolve().parents[1]
        child = (
            "import os, signal, time\n"
            "from pathlib import Path\n"
            "def stop(signum, frame):\n"
            "    Path('received-signal').write_text(str(signum))\n"
            "    print('Cooperative setup stopped', flush=True)\n"
            "    raise SystemExit(130)\n"
            "signal.signal(signal.SIGINT, stop)\n"
            "Path('child.pid').write_text(str(os.getpid()))\n"
            "Path('child.pgid').write_text(str(os.getpgrp()))\n"
            "Path('ready').touch()\n"
            "time.sleep(30)\n"
        )
        source = (
            "import os, sys\n"
            "from pathlib import Path\n"
            "from types import ModuleType\n"
            "sys.modules['cli'] = ModuleType('cli')\n"
            f"sys.modules['cli'].__path__ = [{str(cli_dir)!r}]\n"
            "from cli.core.output import BuildOutput\n"
            "try:\n"
            "    with BuildOutput(Path('logs'), mode='plain') as output:\n"
            "        output.stage('Build fixture')\n"
            f"        output.run([sys.executable, '-u', '-c', {child!r}], Path.cwd(), os.environ.copy())\n"
            "except KeyboardInterrupt:\n"
            "    raise SystemExit(130)\n"
        )
        original_start = self.backend._start

        async def capture(command: list[str], **kwargs: Any) -> processes.PosixProcess:
            process = await original_start(command, **kwargs)
            self.processes.append(process)
            return process

        output: list[str] = []
        with mock.patch.object(self.backend, "_start", side_effect=capture):
            task = asyncio.create_task(
                self.backend._stream_command([sys.executable, "-u", "-c", source], output.append)
            )

            async def wait_ready() -> None:
                while not (self.root / "ready").exists():
                    if task.done():
                        self.fail(f"Setup exited before its child was ready: {task.result()}; {''.join(output)}")
                    await asyncio.sleep(0.02)

            try:
                await asyncio.wait_for(wait_ready(), 3)
                self.assertEqual(int((self.root / "child.pgid").read_text()), self.processes[-1].pid)
            finally:
                if not task.done():
                    task.cancel()
                    with self.assertRaises(asyncio.CancelledError):
                        await asyncio.wait_for(task, 15)
        self.assertTrue(self.processes[-1]._reaped)
        self.assertEqual(self.processes[-1].returncode, 130)
        self.assertEqual(int((self.root / "received-signal").read_text()), signal.SIGINT)
        with self.assertRaises(ProcessLookupError):
            os.kill(int((self.root / "child.pid").read_text()), 0)
        logs = list((self.root / "logs").glob("setup-*.log"))
        self.assertEqual(len(logs), 1)
        self.assertIn("\nCooperative setup stopped\n", logs[0].read_text())
