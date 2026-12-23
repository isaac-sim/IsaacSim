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

"""Owned subprocess lifecycle: POSIX process groups with retained exit status, and Windows process trees."""

from __future__ import annotations

import asyncio
import codecs
import contextlib
import functools
import os
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import IO

from .models import (
    GPU_PROBE_TIMEOUT_SECONDS,
    PROCESS_TERMINATION_TIMEOUT_SECONDS,
    BackendError,
    ExampleError,
    ProcessStillExitingError,
    _CommandResult,
)
from .output import _BUILD_OUTPUT

_PROCESS_SHUTDOWN_SECONDS = 12
_REMOVAL_RETRY_SECONDS = 10
_WINDOWS = os.name == "nt"


class PosixProcess:
    """Own a POSIX process group until explicit reaping after cleanup.

    Args:
        command: Executable and literal arguments for the owned session leader.
        cwd: Working directory for the command.
        env: Environment for the command.
        capture: Pipe output instead of inheriting the caller's streams.
        stderr: File receiving standard error instead of merging it into captured output.
    """

    def __init__(
        self,
        command: list[str],
        *,
        cwd: Path,
        env: dict[str, str],
        capture: bool = True,
        stderr: IO[bytes] | None = None,
    ) -> None:
        if not hasattr(os, "WNOWAIT") or signal.getsignal(signal.SIGCHLD) == signal.SIG_IGN:
            raise BackendError("Process cleanup requires waitid with retained child exit status")
        self._process = subprocess.Popen(
            command,
            cwd=cwd,
            env=env,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE if capture else None,
            stderr=(stderr if stderr is not None else subprocess.STDOUT) if capture else None,
            start_new_session=True,
        )
        self.pid = self._process.pid
        self.stdout = asyncio.StreamReader() if capture else None
        self._transport: asyncio.ReadTransport | None = None
        self._returncode: int | None = None
        self._reaped = False

    @property
    def returncode(self) -> int | None:
        """Observe exit without releasing the leader's process-group identity.

        Returns:
            Exit code, or None while the subprocess is running.
        """
        if not self._reaped and self._returncode is None:
            result = os.waitid(os.P_PID, self.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
            if result is not None:
                self._returncode = result.si_status if result.si_code == os.CLD_EXITED else -result.si_status
        return self._returncode

    async def connect_output(self) -> None:
        """Attach bounded asynchronous reading to the command's output pipe."""
        if self.stdout is None:
            return
        self._transport, _ = await asyncio.get_running_loop().connect_read_pipe(
            lambda: asyncio.StreamReaderProtocol(self.stdout), self._process.stdout
        )

    async def wait(self) -> int:
        """Wait for exit while retaining the leader until reap is called.

        Returns:
            Subprocess exit code.
        """
        while (returncode := self.returncode) is None:
            await asyncio.sleep(0.02)
        return returncode

    async def communicate(self) -> tuple[bytes, None]:
        """Drain output and observe exit without releasing process ownership.

        Returns:
            Captured output and the unused separate stderr value.
        """
        output = await self.stdout.read() if self.stdout is not None else b""
        await self.wait()
        return output, None

    def signal_group(self, sig: signal.Signals) -> None:
        """Signal only the group whose unreaped leader this object owns.

        Args:
            sig: Signal to send to the owned process group.

        Raises:
            RuntimeError: The process group leader was already released.
        """
        if self._reaped:
            raise RuntimeError("Cannot signal a process group after releasing its leader")
        # No asyncio child watcher owns this `Popen`. Do not call its `poll`,
        # `wait`, or `send_signal` methods before the final group signal: they
        # may reap the leader and permit its numeric group ID to be reused.
        os.waitid(os.P_PID, self.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
        os.killpg(self.pid, sig)

    def reap(self) -> None:
        """Release an exited leader and its pipe after the last group signal.

        Raises:
            RuntimeError: The command is still running.
        """
        if self._reaped:
            return
        if self.returncode is None:
            raise RuntimeError("Cannot reap a running command")
        self._process.wait()
        self._reaped = True
        if self._transport is not None:
            self._transport.close()
        elif self._process.stdout is not None:
            self._process.stdout.close()


Process = asyncio.subprocess.Process | PosixProcess


async def stop_process(process: Process) -> None:
    """Finish owned cleanup even if cancellation is requested repeatedly.

    Args:
        process: Owned subprocess to observe and clean up.

    Raises:
        asyncio.CancelledError: Cancellation was requested while cleanup ran; raised once cleanup completes.
    """
    cleanup = asyncio.create_task(_drain_and_terminate_process(process))
    cancelled = False
    while not cleanup.done():
        try:
            await asyncio.shield(cleanup)
        except asyncio.CancelledError:
            cancelled = True
    cleanup.result()
    if cancelled:
        raise asyncio.CancelledError


async def _drain_and_terminate_process(process: Process) -> None:
    """Drain shutdown output while terminating the runner."""

    async def drain_output() -> None:
        """Discard shutdown output in bounded chunks until the pipe closes."""
        while process.stdout is not None and await process.stdout.read(8192):
            pass

    # The streaming/JSON reader has stopped. Without a replacement reader,
    # shutdown output can fill the pipe and block wait() even after SIGKILL.
    drainer = asyncio.create_task(drain_output())
    try:
        await _terminate_process(process)
    finally:
        drainer.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await drainer


async def _terminate_process(process: Process) -> None:
    """Terminate the owned process group, escalate, and observe runner exit.

    Args:
        process: Owned subprocess to observe and clean up.

    Raises:
        BackendError: The process is not an owned POSIX group leader.
    """
    if os.name == "nt":
        # Kill the tree while the root still exists; CTRL_BREAK can otherwise
        # remove the root before taskkill has enumerated detached test children.
        killer = await asyncio.create_subprocess_exec(
            "taskkill",
            "/PID",
            str(process.pid),
            "/T",
            "/F",
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        await killer.wait()
        if isinstance(process, asyncio.subprocess.Process) and process.returncode is None:
            process.kill()
        await process.wait()
        return
    if not isinstance(process, PosixProcess):
        raise BackendError("POSIX group cleanup requires an owned, unreaped leader")
    try:
        process.signal_group(signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        # Allow the runner's own detached-test cleanup to finish first.
        await asyncio.wait_for(process.wait(), timeout=_PROCESS_SHUTDOWN_SECONDS)
    except asyncio.TimeoutError:
        pass
    finally:
        try:
            process.signal_group(signal.SIGKILL)
        except ProcessLookupError:
            pass
        await process.wait()


async def start_process(
    command: list[str],
    root: Path,
    environment: dict[str, str],
    *,
    capture: bool = True,
    stderr: IO[bytes] | None = None,
) -> Process:
    """Start an owned process group with optional output capture and no interactive input.

    Args:
        command: Executable and literal subprocess arguments.
        root: Checkout or workspace root.
        environment: Environment variables for the subprocess.
        capture: Whether to capture combined subprocess output.
        stderr: File receiving standard error instead of merging it into captured output.

    Returns:
        Owned subprocess with captured or inherited output.

    Raises:
        BackendError: The command cannot be started.
    """
    try:
        if os.name != "nt":
            process = PosixProcess(command, cwd=root, env=environment, capture=capture, stderr=stderr)
            try:
                await process.connect_output()
            except BaseException:
                try:
                    await stop_process(process)
                finally:
                    process.reap()
                raise
            return process
        return await asyncio.create_subprocess_exec(
            *command,
            cwd=root,
            env=environment,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE if capture else None,
            stderr=(stderr if stderr is not None else subprocess.STDOUT) if capture else None,
            creationflags=subprocess.CREATE_NEW_PROCESS_GROUP,
        )
    except OSError as error:
        raise BackendError(f"Cannot start {command[0]}: {error}") from error


async def stream_process(process: Process, emit: Callable[[str], None]) -> int:
    """Decode owned process output and reap its process tree on cancellation or callback failure.

    Args:
        process: Owned subprocess to observe and clean up.
        emit: Callback receiving literal output chunks.

    Returns:
        Subprocess exit code.
    """
    decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")
    try:
        if process.stdout is None:
            return await process.wait()
        while chunk := await process.stdout.read(8192):
            if text := decoder.decode(chunk):
                emit(text)
        if text := decoder.decode(b"", final=True):
            emit(text)
        return await process.wait()
    except BaseException:
        await stop_process(process)
        raise
    finally:
        if isinstance(process, PosixProcess):
            process.reap()


@contextlib.contextmanager
def staging_directory(prefix: str, parent: Path) -> Iterator[str]:
    """Create a temporary directory and remove it once stopped processes release its files.

    On Windows, the descendants of a process tree that stop_process killed can hold files open after the root has
    exited, so removal retries for a bounded time. Retries block the event loop so that cancellation cannot leave the
    directory behind; if removal still fails, its error replaces any error raised in the block.

    Args:
        prefix: Prefix of the directory name.
        parent: Directory that holds the temporary directory.

    Yields:
        Path of the temporary directory.

    Raises:
        OSError: The directory cannot be removed.
        RecursionError: Removal of a held directory failed on a CPython release without the gh-79325 fix.
    """
    directory = tempfile.TemporaryDirectory(prefix=prefix, dir=parent)
    try:
        yield directory.name
    finally:
        deadline = time.monotonic() + _REMOVAL_RETRY_SECONDS
        while True:
            try:
                # Each attempt resumes removal and makes read-only files, such as Git packs, writable.
                directory.cleanup()
                break
            # Before CPython 3.11.7 and 3.12.1 (gh-79325), cleanup recursed without bound on a held directory.
            except (OSError, RecursionError):
                if not _WINDOWS or time.monotonic() >= deadline:
                    raise
                time.sleep(0.1)


@functools.cache
def _has_gpu() -> bool:
    """Report whether this host exposes an NVIDIA GPU.

    Unlike the toolchain requirements, which the developer environment installs, a GPU is a property of the machine
    the tests happen to run on. The driver utility is asked rather than the device files so the answer also covers
    Windows and reflects a driver that is present but unusable.
    """
    executable = shutil.which("nvidia-smi")
    if executable is None:
        return False
    try:
        result = subprocess.run(
            [executable, "--list-gpus"],
            capture_output=True,
            text=True,
            timeout=GPU_PROBE_TIMEOUT_SECONDS,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return False
    return result.returncode == 0 and result.stdout.startswith("GPU ")


@contextlib.contextmanager
def _path_lock(lock_path: Path, *, exclusive: bool) -> Iterator[None]:
    """Hold a cross-platform advisory lock on one filesystem path.

    Args:
        lock_path: Lock file path.
        exclusive: Whether to acquire an exclusive rather than shared lock.

    Yields:
        Control while the lock is held.

    Raises:
        OSError: Locking or unlocking the file fails on Windows.
    """  # noqa: DOC501
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    with lock_path.open("a+b") as lock_file:
        if sys.platform == "win32":
            import ctypes
            import msvcrt
            from ctypes import wintypes

            class Overlapped(ctypes.Structure):
                _fields_ = (
                    ("internal", ctypes.c_size_t),
                    ("internal_high", ctypes.c_size_t),
                    ("offset", wintypes.DWORD),
                    ("offset_high", wintypes.DWORD),
                    ("event", wintypes.HANDLE),
                )

            lock_file.seek(0, os.SEEK_END)
            if lock_file.tell() == 0:
                lock_file.write(b"\0")
                lock_file.flush()

            kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
            lock_file_ex = kernel32.LockFileEx
            lock_file_ex.argtypes = (
                wintypes.HANDLE,
                wintypes.DWORD,
                wintypes.DWORD,
                wintypes.DWORD,
                wintypes.DWORD,
                ctypes.POINTER(Overlapped),
            )
            lock_file_ex.restype = wintypes.BOOL
            unlock_file_ex = kernel32.UnlockFileEx
            unlock_file_ex.argtypes = (
                wintypes.HANDLE,
                wintypes.DWORD,
                wintypes.DWORD,
                wintypes.DWORD,
                ctypes.POINTER(Overlapped),
            )
            unlock_file_ex.restype = wintypes.BOOL

            overlapped = Overlapped()
            flags = 0x2 if exclusive else 0  # `LOCKFILE_EXCLUSIVE_LOCK`.
            handle = msvcrt.get_osfhandle(lock_file.fileno())
            if not lock_file_ex(handle, flags, 0, 1, 0, ctypes.byref(overlapped)):
                raise ctypes.WinError(ctypes.get_last_error())
            try:
                yield
            finally:
                if not unlock_file_ex(handle, 0, 1, 0, ctypes.byref(overlapped)):
                    raise ctypes.WinError(ctypes.get_last_error())
        else:
            import fcntl

            mode = fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH
            fcntl.flock(lock_file.fileno(), mode)
            try:
                yield
            finally:
                fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)


def _render_command(command: list[str]) -> str:
    """Render a command for user-facing output."""
    return subprocess.list2cmdline(command) if os.name == "nt" else shlex.join(command)


def _run_checked(
    command: list[str],
    working_directory: Path,
    environment: dict[str, str],
    *,
    allowed_returncodes: tuple[int, ...] = (0,),
) -> int:
    """Run a build command and raise an actionable error when it fails.

    Args:
        command: Executable and literal arguments.
        working_directory: Child working directory.
        environment: Child environment variables.
        allowed_returncodes: Accepted exit statuses.

    Returns:
        Accepted process exit status.

    Raises:
        ExampleError: The command exits with a code that is not allowed.
    """
    output = _BUILD_OUTPUT.get()
    if output is None:
        print(f"Running: {_render_command(command)}", flush=True)
        status = subprocess.run(command, cwd=working_directory, env=environment, check=False).returncode
    else:
        status = output.run(command, cwd=working_directory, env=environment)
    if status not in allowed_returncodes:
        raise ExampleError(f"Command failed with exit code {status}: {_render_command(command)}")
    return status


def _is_redirected_directory(path: Path) -> bool:
    """Return whether a path is a symlink or Windows junction."""
    is_junction = getattr(path, "is_junction", None)
    return path.is_symlink() or (is_junction is not None and is_junction())


def _restart_in_environment(
    executable: Path, environment: dict[str, str], worker_path: Path, request_path: Path
) -> int:
    """Restart the request worker with a prepared execution environment.

    Run the Windows replacement as a child so the invoking terminal waits for
    the example and receives its exit code. Unix can replace the current
    process directly. The parent that wrote the request file keeps it until the restarted worker exits.
    """
    command = [str(executable), str(worker_path), str(request_path)]
    if os.name == "nt":
        return subprocess.run(command, env=environment, check=False).returncode
    os.execve(executable, command, environment)


def _prepend_environment_path(environment: dict[str, str], name: str, paths: list[Path]) -> None:
    """Prepend existing paths to an environment path variable."""
    values = [str(path) for path in paths if path.is_dir()]
    current = environment.get(name)
    if current:
        values.append(current)
    if values:
        environment[name] = os.pathsep.join(values)


def _prefix_native_runtime_paths(prefix: Path) -> list[Path]:
    """Return native runtime search paths rooted at an installed prefix."""
    paths = [prefix / "bin"]
    if os.name == "nt":
        plugins = prefix / "bin" / "plugins"
        paths.extend(
            (
                prefix / "plugins",
                plugins,
                plugins / "omni.client.lib",
                plugins / "omni.usd_resolver",
            )
        )
    return paths


_CANCEL_POLL_SECONDS = 0.2
# Set when a test run is aborted. Each test's owner thread watches it and ends its own child.
_TESTS_CANCELLED = threading.Event()


def _terminate_process_tree(process: subprocess.Popen[str]) -> None:
    """Terminate a process and its descendants, then reap it.

    Only the thread that owns ``process`` may call this, and it may call it again after the process was reaped.
    On POSIX the leader stays unreaped until the last group signal, because reaping it could release the
    group ID for reuse. A zombie leader still keeps the group ID, so descendants that outlive the leader's
    exit get a final ``SIGKILL``. The caller owns reaping until the final signal. If the operating system still
    has not released the child after both bounded waits, a background thread completes the wait and closes its pipes.

    Args:
        process: Child process whose process group the caller owns.

    Raises:
        subprocess.TimeoutExpired: The child did not exit within the final wait after forced termination.
    """
    if process.returncode is not None:
        return
    if os.name == "nt":
        subprocess.run(
            ["taskkill", "/PID", str(process.pid), "/T", "/F"],
            capture_output=True,
            check=False,
            text=True,
        )
    else:
        os.killpg(process.pid, signal.SIGTERM)
        deadline = time.monotonic() + PROCESS_TERMINATION_TIMEOUT_SECONDS
        # Observe the leader's exit without reaping it.
        while (
            time.monotonic() < deadline
            and os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT) is None
        ):
            time.sleep(0.05)
        os.killpg(process.pid, signal.SIGKILL)
    try:
        process.wait(timeout=PROCESS_TERMINATION_TIMEOUT_SECONDS)
    except subprocess.TimeoutExpired:
        process.kill()
        try:
            process.wait(timeout=PROCESS_TERMINATION_TIMEOUT_SECONDS)
        except subprocess.TimeoutExpired:
            # A driver can delay exit even after a hard kill. The group has received its last signal.
            def reap() -> None:
                try:
                    process.wait()
                finally:
                    for stream in (process.stdout, process.stderr):
                        if stream is not None:
                            stream.close()

            threading.Thread(target=reap, name="reap-test-process", daemon=True).start()
            raise


def _run_captured(
    command: list[str],
    working_directory: Path,
    environment: dict[str, str],
    timeout_seconds: int,
) -> _CommandResult:
    """Run and capture a command with process-tree timeout handling.

    The calling thread owns the child through its last signal. A concurrent abort only sets ``_TESTS_CANCELLED``,
    which this thread observes within ``_CANCEL_POLL_SECONDS`` and answers by ending its own child.

    Args:
        command: Command to run.
        working_directory: Directory to run it in.
        environment: Child environment.
        timeout_seconds: Seconds before the process tree is terminated.

    Returns:
        The exit code and output, flagged when the timeout ended the child.

    Raises:
        ExampleError: POSIX cannot retain the leader's exit status.
        ProcessStillExitingError: The child is still exiting after a hard kill.
    """
    if os.name != "nt" and (not hasattr(os, "WNOWAIT") or signal.getsignal(signal.SIGCHLD) == signal.SIG_IGN):
        # An ignored SIGCHLD reaps the leader at exit: its group could not be signaled and a failing test would report 0.
        raise ExampleError("Test process cleanup requires waitid with retained child exit status")
    creation_flags = int(getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)) if os.name == "nt" else 0
    process = subprocess.Popen(
        command,
        cwd=working_directory,
        env=environment,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        start_new_session=os.name != "nt",
        creationflags=creation_flags,
    )
    try:
        deadline = time.monotonic() + timeout_seconds
        while not _TESTS_CANCELLED.is_set() and (remaining := deadline - time.monotonic()) > 0:
            try:
                stdout, stderr = process.communicate(timeout=min(remaining, _CANCEL_POLL_SECONDS))
            except subprocess.TimeoutExpired:
                continue
            return _CommandResult(process.returncode, stdout, stderr)
        timed_out = not _TESTS_CANCELLED.is_set()
        _terminate_process_tree(process)
        try:
            stdout, stderr = process.communicate(timeout=PROCESS_TERMINATION_TIMEOUT_SECONDS)
        except subprocess.TimeoutExpired:
            if process.stdout is not None:
                process.stdout.close()
            if process.stderr is not None:
                process.stderr.close()
            stdout, stderr = (
                "",
                "Timed-out descendants did not close their output streams.",
            )
        return _CommandResult(process.returncode, stdout, stderr, timed_out=timed_out)
    except subprocess.TimeoutExpired as error:
        # The polling and pipe-drain timeouts are handled above. Only the final wait after killing the child escapes.
        reason = f"timed out after {timeout_seconds} seconds" if timed_out else "was cancelled"
        raise ProcessStillExitingError(
            f"Test command {reason}. The process is still exiting after forced termination; stopping the test run."
        ) from error
    except BaseException:
        # Test children own a separate process group. Reap them if the caller
        # interrupts the runner, including cancellation from a frontend.
        with contextlib.suppress(subprocess.TimeoutExpired):
            _terminate_process_tree(process)
        raise


def _interrupt_on_termination() -> None:
    """Raise KeyboardInterrupt on SIGTERM and, on POSIX, SIGHUP so child process trees are reaped."""

    def interrupt(signal_number: int, frame: object) -> None:
        raise KeyboardInterrupt

    for name in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), interrupt)
