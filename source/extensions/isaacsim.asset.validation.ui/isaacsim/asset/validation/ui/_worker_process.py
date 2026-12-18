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

"""Retained POSIX ownership for isolated validation workers."""

from __future__ import annotations

import asyncio
import os
import signal
import subprocess
from pathlib import Path
from typing import BinaryIO


class _PosixWorkerProcess:
    """Keep a session leader unreaped until the last group signal.

    This object exclusively owns child waits. It is never registered with an
    asyncio child watcher, and its Popen must not be polled or waited elsewhere.

    Args:
        command: Executable and literal arguments for the worker.
        cwd: Private working directory.
        stdout: Caller-owned output file, kept open through cleanup.

    Raises:
        RuntimeError: If retained child-exit observation is unavailable.
        OSError: If the worker cannot be started.
    """

    def __init__(self, command: list[str], *, cwd: Path, stdout: BinaryIO) -> None:
        if not all(hasattr(os, name) for name in ("waitid", "WNOWAIT", "P_PID")) or (
            signal.getsignal(signal.SIGCHLD) == signal.SIG_IGN
        ):
            raise RuntimeError("Validation worker cleanup requires retained child exit status")
        self._process = subprocess.Popen(
            command,
            cwd=cwd,
            stdin=subprocess.DEVNULL,
            stdout=stdout,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        self._returncode: int | None = None
        self._reaped = False
        self._cleanup_task: asyncio.Task[None] | None = None

    @property
    def pid(self) -> int:
        """Return the session leader owned by this object.

        Returns:
            The process identifier used to signal and observe the worker group.

        Example:

        .. code-block:: python

            >>> self.pid  # doctest: +NO_CHECK
            12345
        """
        return self._process.pid

    @property
    def returncode(self) -> int | None:
        """Observe exit without releasing the leader's numeric identity.

        Returns:
            The exit code, the negative terminating signal number, or ``None``
            while the worker has not exited.

        Example:

        .. code-block:: python

            >>> self.returncode  # doctest: +NO_CHECK
            0
        """
        if not self._reaped and self._returncode is None:
            result = os.waitid(os.P_PID, self.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
            if result is not None:
                self._returncode = result.si_status if result.si_code == os.CLD_EXITED else -result.si_status
        return self._returncode

    async def wait(self) -> int:
        """Wait asynchronously without reaping the owned leader.

        Returns:
            The worker exit code, or the negative terminating signal number.

        Example:

        .. code-block:: python

            >>> asyncio.run(self.wait())  # doctest: +NO_CHECK
            0
        """
        while (returncode := self.returncode) is None:
            await asyncio.sleep(0.02)
        return returncode

    async def stop(self) -> None:
        """Kill the owned group and reap, completing cleanup through cancellation.

        Raises:
            RuntimeError: If the worker does not exit within ten seconds.
            ChildProcessError: If another owner has already reaped the child.
            asyncio.CancelledError: After cleanup, if this call was cancelled.

        Example:

        .. code-block:: python

            >>> asyncio.run(self.stop())  # doctest: +NO_CHECK
            None
        """
        if self._cleanup_task is None:
            # Verify retained ownership and send the final signal before yielding.
            # Never use `Popen.poll`, `Popen.wait`, or `Popen.send_signal` before this group signal.
            os.waitid(os.P_PID, self.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
            try:
                os.killpg(self.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            self._cleanup_task = asyncio.create_task(self._wait_and_reap())
        cancelled = False
        while not self._cleanup_task.done():
            try:
                await asyncio.shield(self._cleanup_task)
            except asyncio.CancelledError:
                cancelled = True
        self._cleanup_task.result()
        if cancelled:
            raise asyncio.CancelledError

    async def _wait_and_reap(self) -> None:
        """Release the exited leader only after the final group signal."""
        try:
            await asyncio.wait_for(self.wait(), timeout=10)
        except TimeoutError as exc:
            raise RuntimeError("Validation worker did not exit within 10 seconds of shutdown") from exc
        self._process.wait()
        self._reaped = True
