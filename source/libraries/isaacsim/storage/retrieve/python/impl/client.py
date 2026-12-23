# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run SimReady retrieval without importing its runtime into the calling process."""

from __future__ import annotations

import asyncio
import contextlib
import ctypes
import errno
import json
import logging
import math
import os
import signal
import subprocess
import sys
import tempfile
from collections.abc import Callable
from functools import cache
from pathlib import Path
from typing import BinaryIO

_LOGGER = logging.getLogger(__name__)

_TERMINATE_GRACE = 5.0
"""Seconds the worker and the processes it started may take to exit before they are killed."""

_KILL_REAP_TIMEOUT = 1.0
"""Seconds to wait for remaining group members to stop after escalation."""

_LOG_TAIL_BYTES = 6000
"""Maximum worker output included in a diagnostic message."""

_PROCESS_SNAPSHOT_TIMEOUT = 0.5
"""Seconds to wait for macOS process information during shutdown."""

# Loader and interpreter state of the calling process, which a separate worker environment must not inherit.
_CALLER_RUNTIME_VARIABLES = ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH", "DYLD_LIBRARY_PATH", "VIRTUAL_ENV")


class _DarwinSignalInfo(ctypes.Structure):
    """Darwin's siginfo_t as defined in the SDK's sys/signal.h."""

    _fields_ = [
        ("si_signo", ctypes.c_int),
        ("si_errno", ctypes.c_int),
        ("si_code", ctypes.c_int),
        ("si_pid", ctypes.c_int32),
        ("si_uid", ctypes.c_uint32),
        ("si_status", ctypes.c_int),
        ("si_addr", ctypes.c_void_p),
        ("si_value", ctypes.c_void_p),  # sigval contains an int or a pointer.
        ("si_band", ctypes.c_long),
        ("reserved", ctypes.c_ulong * 7),
    ]


@cache
def _load_darwin_waitid() -> Callable[..., int]:
    """Load the Darwin waitid function missing from Python 3.12's os module."""
    waitid = ctypes.CDLL("/usr/lib/libSystem.B.dylib", use_errno=True).waitid
    waitid.argtypes = (ctypes.c_int, ctypes.c_uint32, ctypes.POINTER(_DarwinSignalInfo), ctypes.c_int)
    waitid.restype = ctypes.c_int
    return waitid


class _PosixWorker:
    """Own an unreaped session leader without an asyncio child watcher.

    Args:
        command: Worker executable and its arguments.
        env: Environment for the worker.
        log: File receiving worker output.

    Raises:
        RuntimeError: The platform or caller cannot retain ownership of the child status.
        OSError: The worker could not be started.
    """

    def __init__(self, command: list[str], *, env: dict[str, str], log: BinaryIO) -> None:
        if signal.getsignal(signal.SIGCHLD) != signal.SIG_DFL:
            raise RuntimeError("Retrieve process-group cleanup requires default SIGCHLD handling")
        self._native_waitid = None
        if not hasattr(os, "waitid"):
            if sys.platform != "darwin":
                raise RuntimeError("Retrieve process-group cleanup requires waitid on this platform")
            self._native_waitid = _load_darwin_waitid()
        self.adopted_reap_error: str | None = None
        self._process = subprocess.Popen(
            command, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True
        )
        self.pid: int = self._process.pid

    @property
    def returncode(self) -> int | None:
        """Return the exit status once cleanup has reaped the worker."""
        return self._process.returncode

    async def wait(self) -> None:
        """Observe the worker exiting without releasing the session leader's PID."""
        while self.returncode is None and not self._has_exited():
            await asyncio.sleep(0.02)

    def signal_group(self, sig: signal.Signals) -> None:
        """Signal the owned session group while the leader still reserves its PID.

        Args:
            sig: Signal to deliver.

        Raises:
            RuntimeError: The leader's child status has already been collected.
            OSError: The kernel could not verify that the leader is still this process's child.
        """
        if self.returncode is not None:
            raise RuntimeError("Cannot signal a process group after reaping its leader")
        if signal.getsignal(signal.SIGCHLD) != signal.SIG_DFL:
            raise RuntimeError("Cannot signal a process group without exclusive child ownership")
        # The session leader cannot change its process group. Keep its child status
        # until the final signal, even when the worker exited before cleanup began.
        self._has_exited()  # Raises if the leader is no longer our child.
        with contextlib.suppress(ProcessLookupError, PermissionError):
            os.killpg(self.pid, sig)

    async def reap(self) -> None:
        """Close the caller-lifetime pipe and release the exited worker.

        Raises:
            RuntimeError: The worker did not exit within the reap timeout.
        """
        assert self._process.stdin is not None
        self._process.stdin.close()
        try:
            await asyncio.to_thread(self._process.wait, timeout=_KILL_REAP_TIMEOUT)
        except subprocess.TimeoutExpired as error:
            raise RuntimeError("Could not stop the Retrieve worker") from error

    def _has_exited(self) -> bool:
        """Check whether the child exited without consuming the child status.

        Returns:
            Whether the kernel reported a terminal state for the worker.

        Raises:
            OSError: The kernel could not read the retained child status.
        """
        if self._native_waitid is None:
            status = os.waitid(os.P_PID, self.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
            return status is not None and status.si_code in (os.CLD_EXITED, os.CLD_KILLED, os.CLD_DUMPED)
        # Darwin: P_PID, WEXITED | WNOHANG | WNOWAIT, and terminal SIGCHLD codes.
        while True:
            status = _DarwinSignalInfo()
            if not self._native_waitid(1, self.pid, ctypes.byref(status), 0x04 | 0x01 | 0x20):
                break
            error = ctypes.get_errno()
            if error != errno.EINTR:
                raise OSError(error, os.strerror(error))
        # A successful WNOHANG call can leave the zero-initialized status untouched.
        return status.si_pid == self.pid and status.si_code in (1, 2, 3)


_WorkerProcess = asyncio.subprocess.Process | _PosixWorker


async def _start_worker(command: list[str], *, env: dict[str, str], log: BinaryIO) -> _WorkerProcess:
    """Start a worker whose caller-lifetime pipe stays open during retrieval.

    Args:
        command: Worker executable and its arguments.
        env: Environment for the worker.
        log: File receiving worker output.

    Returns:
        Process handle used for platform-specific cleanup.
    """
    if sys.platform == "win32":
        return await asyncio.create_subprocess_exec(
            *command,
            stdin=asyncio.subprocess.PIPE,
            stdout=log,
            stderr=asyncio.subprocess.STDOUT,
            env=env,
            creationflags=subprocess.CREATE_NEW_PROCESS_GROUP,
        )
    return _PosixWorker(command, env=env, log=log)


def _macos_ps(*arguments: str) -> str | None:
    """Read process information from the system ps program.

    Args:
        *arguments: Arguments to the system ps program.

    Returns:
        Command output, or None when a snapshot could not be obtained.
    """
    try:
        return subprocess.run(
            ["/bin/ps", *arguments],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            encoding="ascii",
            check=True,
            timeout=_PROCESS_SNAPSHOT_TIMEOUT,
        ).stdout
    except (OSError, subprocess.SubprocessError):
        return None


@cache
def _load_linux_pidfd_open() -> Callable[..., int]:
    """Load libc's pidfd_open when the Python build omits the binding.

    Returns:
        Native function that opens a process descriptor by PID.

    Raises:
        OSError: The runtime libc does not export pidfd_open.
    """
    try:
        pidfd_open = ctypes.CDLL(None, use_errno=True).pidfd_open
    except AttributeError as error:
        raise OSError(errno.ENOSYS, "pidfd_open is unavailable in libc") from error
    pidfd_open.argtypes = (ctypes.c_int, ctypes.c_uint)
    pidfd_open.restype = ctypes.c_int
    return pidfd_open


def _open_linux_pidfd(pid: int) -> int:
    """Open a stable descriptor for a Linux process.

    Args:
        pid: Process to open.

    Returns:
        Process descriptor owned by the caller.

    Raises:
        OSError: The process descriptor could not be opened.
    """
    if hasattr(os, "pidfd_open"):
        return os.pidfd_open(pid)
    fd = _load_linux_pidfd_open()(pid, 0)
    if fd < 0:
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error))
    return fd


def _reap_adopted_descendant(pid: int, pgid: int) -> None:
    """Reap an adopted Linux descendant through a stable process handle.

    Args:
        pid: Candidate exited descendant from the procfs snapshot.
        pgid: Process group whose leader remains owned by the caller.

    Raises:
        OSError: The OS could not verify or reap the descendant through its process handle.
    """
    with contextlib.suppress(ProcessLookupError, ChildProcessError):
        fd = _open_linux_pidfd(pid)
        try:
            # Revalidate group membership after opening the handle. waitid then
            # applies strictly to that child even if the numeric PID is recycled.
            if os.getpgid(pid) == pgid:
                # P_PIDFD is 3 in the Linux waitid UAPI even when Python omits it.
                os.waitid(getattr(os, "P_PIDFD", 3), fd, os.WEXITED | os.WNOHANG)
        finally:
            os.close(fd)


async def _group_has_live_descendants(process: _PosixWorker) -> bool:
    """Check for live group members other than the retained leader and reap adopted zombies.

    Args:
        process: Unreaped session leader owning the group.

    Returns:
        Whether descendants are still running or process visibility is unavailable.
    """
    pgid = process.pid
    if sys.platform == "darwin":
        snapshot = await asyncio.to_thread(_macos_ps, "-ax", "-o", "pid=", "-o", "pgid=", "-o", "state=")
        if snapshot is None:
            return True
        group_id = str(pgid)
        for line in snapshot.splitlines():
            fields = line.split()
            if fields and len(fields) != 3:
                return True
            if fields and fields[0] != group_id and fields[1] == group_id and not fields[2].startswith("Z"):
                return True
        return False
    if sys.platform != "linux":
        return True
    try:
        if os.readlink("/proc/self") != str(os.getpid()):
            return True
        entries = os.scandir("/proc")
    except OSError:
        return True
    found_live = False
    reap_error = None
    parent_pid = str(os.getpid())
    group_id = str(pgid)
    with entries:
        for entry in entries:
            if not entry.name.isdecimal() or entry.name == group_id:
                continue
            try:
                # The executable name in parentheses can itself contain spaces or parentheses.
                stat = Path(entry.path, "stat").read_text(encoding="ascii", errors="replace")
            except (FileNotFoundError, ProcessLookupError):
                continue
            except OSError:
                try:
                    found_live |= os.getpgid(int(entry.name)) == pgid
                except ProcessLookupError:
                    pass
                except OSError:
                    found_live = True
                continue
            fields = stat.rpartition(")")[2].split(maxsplit=3)
            if len(fields) < 3 or fields[2] != group_id:
                continue
            state, parent = fields[:2]
            if state not in ("Z", "X"):
                found_live = True
            elif parent == parent_pid:
                # A subreaper or a container init may adopt the worker's descendants.
                try:
                    _reap_adopted_descendant(int(entry.name), pgid)
                except OSError as error:
                    reap_error = str(error)
    process.adopted_reap_error = reap_error
    return found_live


async def _wait_for_descendants(process: _PosixWorker) -> None:
    """Wait for the owned group to stop while the leader remains unreaped.

    Args:
        process: Unreaped session leader owning the group.
    """
    while await _group_has_live_descendants(process):
        await asyncio.sleep(0.05)


async def _stop_worker(process: _WorkerProcess) -> None:
    """Stop the worker and the processes it started, then reap the worker.

    Args:
        process: Worker created for this request.
    """
    if not isinstance(process, _PosixWorker):
        if process.returncode is None:
            # Windows finds descendants only through a live parent, so stop the tree before the worker.
            with contextlib.suppress(OSError):
                killer = await asyncio.create_subprocess_exec(
                    "taskkill",
                    "/F",
                    "/T",
                    "/PID",
                    str(process.pid),
                    stdout=asyncio.subprocess.DEVNULL,
                    stderr=asyncio.subprocess.DEVNULL,
                )
                await killer.wait()
            with contextlib.suppress(ProcessLookupError):
                process.kill()
        await process.wait()
        return
    try:
        # Descendants can outlive a successful worker. Give all members a shared grace period.
        process.signal_group(signal.SIGTERM)
        with contextlib.suppress(TimeoutError):
            async with asyncio.timeout(_TERMINATE_GRACE):
                await process.wait()
                await _wait_for_descendants(process)
        # A procfs scan is a snapshot. Stop any remaining members before releasing the group ID.
        process.signal_group(signal.SIGKILL)
        with contextlib.suppress(TimeoutError):
            async with asyncio.timeout(_KILL_REAP_TIMEOUT):
                await process.wait()
                await _wait_for_descendants(process)
    finally:
        try:
            await process.reap()
        finally:
            if process.adopted_reap_error is not None:
                _LOGGER.warning("Could not reap an adopted Retrieve descendant: %s", process.adopted_reap_error)


def _log_tail(log: Path) -> str:
    """Read a bounded diagnostic tail from the worker log.

    Args:
        log: Captured worker output.

    Returns:
        The last ``_LOG_TAIL_BYTES`` bytes decoded with replacement for incomplete characters.
    """
    with log.open("rb") as stream:
        stream.seek(0, os.SEEK_END)
        stream.seek(max(0, stream.tell() - _LOG_TAIL_BYTES))
        return stream.read().decode("utf-8", errors="replace")


async def fetch(
    uri: str,
    profile: str | None = None,
    *,
    derive_cache_path: str | None = None,
    timeout: float = 1800.0,
    python_executable: str | None = None,
) -> str:
    """Download an asset and optionally derive a validated copy for an installed profile.

    Run SimReady in a separate Python process. The worker environment must already contain
    ``simready-retrieve`` and its runtime dependencies, plus the tiers supplying the requested
    profile; the ``isaacsim-storage[retrieve]`` extra installs them on Linux x86-64 and Windows x64.
    No packages are installed automatically. The downloaded source remains unchanged
    when deriving a copy. Cancellation, timeout, and completion stop the worker before returning
    to the caller. On POSIX, they also stop the processes it started that remain in its process
    group. On Windows, they stop the worker's process tree while the worker runs; processes that
    outlive a finished worker are not stopped. The worker also exits once the calling process,
    and any process it forked without starting a new program after starting the request (for
    example, a ``multiprocessing`` fork worker), has exited.

    POSIX cleanup requires default SIGCHLD handling. The caller must let this client reap its worker.

    Args:
        uri: SimReady asset URI, preferably pinned to a dataset commit.
        profile: Exact installed profile reference, such as ``Asset-Optimization@1.1.0``.
            Omit to download without deriving a copy.
        derive_cache_path: Optional directory for reusable derived results.
        timeout: Finite, positive worker time limit in seconds. Worker shutdown may take additional time.
        python_executable: Python executable in the worker environment. Defaults to the
            current interpreter, which inherits the caller's environment. An explicit interpreter
            runs without the caller's ``PYTHONPATH``, ``PYTHONHOME``, ``LD_LIBRARY_PATH``,
            ``DYLD_LIBRARY_PATH``, ``VIRTUAL_ENV``, and user site-packages. Use a separate
            environment to isolate SimReady and its dependencies from the caller.

    Returns:
        Absolute path to the downloaded or derived local USD file.

    Raises:
        ValueError: The URI is blank, the timeout is not finite and positive, or an explicit
            Python executable is blank.
        RuntimeError: Worker startup, retrieval, derivation, validation, or the result protocol fails.
        TimeoutError: The worker exceeds the time limit.
        asyncio.CancelledError: The request is cancelled; the worker has stopped before propagation.
        OSError: Temporary request or log files cannot be created or read.

    Example:

        .. code-block:: python

            import asyncio
            from isaacsim.storage.retrieve import fetch

            path = asyncio.run(fetch(
                "hf://nvidia/simready-assets/box_cardboard_a01"
                "@7879e0e50423290300ac20ecd6e727325f680b60",
                profile="Asset-Optimization@1.1.0",
            ))
            print(path)
    """
    if not uri.strip():
        raise ValueError("Provide a non-empty asset URI.")
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("Provide a finite, positive timeout.")
    if python_executable is not None and not python_executable.strip():
        raise ValueError("Provide a non-empty Python executable.")
    environment = os.environ.copy()
    # Use the standalone pipeline instead of launching Kit.
    environment.pop("KIT_EXE", None)
    if python_executable is None:
        # The current interpreter needs the caller's package and loader paths to start.
        executable = sys.executable
    else:
        executable = os.path.expanduser(python_executable)
        for key in _CALLER_RUNTIME_VARIABLES:
            environment.pop(key, None)
        environment["PYTHONNOUSERSITE"] = "1"
    with tempfile.TemporaryDirectory(prefix="isaacsim-retrieve-") as temporary:
        work = Path(temporary)
        request, result, log = (work / name for name in ("request.json", "result.json", "worker.log"))
        request.write_text(
            json.dumps({"uri": uri, "profile": profile, "derive_cache_path": derive_cache_path}), encoding="utf-8"
        )
        process = None
        timeout_error = None
        with log.open("wb") as output:
            try:
                async with asyncio.timeout(timeout):
                    try:
                        process = await _start_worker(
                            [executable, str(Path(__file__).with_name("_worker.py")), str(request), str(result)],
                            env=environment,
                            log=output,
                        )
                    except OSError as error:
                        raise RuntimeError(
                            f"Could not start asset retrieval worker using {executable!r}: {error}"
                        ) from error
                    await process.wait()
            except TimeoutError as error:
                timeout_error = error
            finally:
                if process is not None:
                    # A surrounding timeout can cancel us again during graceful shutdown.
                    # Retain and finish cleanup before letting any cancellation escape.
                    cleanup = asyncio.create_task(_stop_worker(process))
                    cancelled = False
                    while not cleanup.done():
                        try:
                            await asyncio.shield(cleanup)
                        except asyncio.CancelledError:
                            cancelled = True
                    cleanup.result()
                    if cancelled:
                        raise asyncio.CancelledError
        # Read the log after cleanup so it includes output written while the worker stopped.
        if timeout_error is not None:
            raise TimeoutError(f"Asset retrieval exceeded {timeout:g} seconds.\n{_log_tail(log)}") from timeout_error
        # Startup failures raised above, so the worker ran.
        assert process is not None
        if not result.is_file():
            raise RuntimeError(
                f"Asset retrieval worker exited without a result ({process.returncode}).\n{_log_tail(log)}"
            )
        try:
            response = json.loads(result.read_text(encoding="utf-8"))
        except (ValueError, UnicodeError) as error:
            raise RuntimeError(f"Asset retrieval worker returned invalid JSON.\n{_log_tail(log)}") from error
        if not isinstance(response, dict):
            raise RuntimeError("Asset retrieval worker returned an invalid result object.")
        if response.get("error"):
            raise RuntimeError(f"Asset retrieval failed: {response['error']}\n{_log_tail(log)}")
        path = response.get("path")
        if not isinstance(path, str) or not path or not Path(path).is_absolute():
            raise RuntimeError("Asset retrieval worker returned no absolute USD path.")
        if process.returncode != 0 or not Path(path).is_file():
            raise RuntimeError(f"Asset retrieval produced no usable USD file ({process.returncode}).\n{_log_tail(log)}")
        return path
