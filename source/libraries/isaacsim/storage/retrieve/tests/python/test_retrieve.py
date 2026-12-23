# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test standalone retrieval transport and worker delegation without network access."""

from __future__ import annotations

import asyncio
import contextlib
import ctypes
import errno
import json
import os
import signal
import subprocess
import sys
import textwrap
import time
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import BinaryIO

import pytest
from isaacsim.storage.retrieve import fetch
from isaacsim.storage.retrieve.impl import _worker, client

_RUNTIME_VARIABLES = ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH", "DYLD_LIBRARY_PATH", "VIRTUAL_ENV")


def _is_running(pid: int) -> bool:
    """Report whether a process exists and has not become a zombie.

    Args:
        pid: Process to inspect.

    Returns:
        Whether the process is still executing.
    """
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    with contextlib.suppress(OSError):
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"
    return True


def _wait_until_stopped(pid: int) -> bool:
    """Wait briefly for a process that was signalled to finish exiting.

    Args:
        pid: Process expected to stop.

    Returns:
        Whether the process stopped within five seconds.
    """
    deadline = time.monotonic() + 5.0
    while _is_running(pid):
        if time.monotonic() > deadline:
            return False
        time.sleep(0.05)
    return True


@pytest.fixture
def worker_processes(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> tuple[list[client._WorkerProcess], list[tuple[str, ...]]]:
    """Run a synthetic worker through the real subprocess and file transport.

    Args:
        monkeypatch: Fixture for replacing the worker script at process creation.
        tmp_path: Independent directory for worker scripts and durable assets.

    Returns:
        Started processes and their original command arguments.
    """
    (tmp_path / "child.py").write_text(
        """import signal
import sys
import time
from pathlib import Path

directory = Path(sys.argv[1])


def stop(*_):
    time.sleep(0.3)
    (directory / "graceful").write_text("", encoding="utf-8")
    raise SystemExit(0)


if sys.argv[2] == "graceful":
    signal.signal(signal.SIGTERM, stop)
if sys.argv[2] == "stubborn":
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
(directory / "child-ready").write_text("", encoding="utf-8")
time.sleep(60)
""",
        encoding="utf-8",
    )
    script = tmp_path / "worker with spaces.py"
    script.write_text(
        """import signal
import sys


def report_termination(*_):
    print("Worker received termination", flush=True)
    raise SystemExit(143)


signal.signal(signal.SIGTERM, report_termination)

import json
import os
import subprocess
import time
from pathlib import Path

request_file, result_file = map(Path, sys.argv[1:])
request = json.loads(request_file.read_text(encoding="utf-8"))
mode = request["uri"]
if mode == "hang":
    time.sleep(60)
if mode == "ignore-terminate":
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    (Path(__file__).parent / "ready").write_text("", encoding="utf-8")
    time.sleep(60)
if mode.startswith("spawn-"):
    directory = Path(__file__).parent
    behavior = next((name for name in ("graceful", "stubborn") if name in mode), "plain")
    child = subprocess.Popen([sys.executable, str(directory / "child.py"), str(directory), behavior])
    while not (directory / "child-ready").exists():
        time.sleep(0.01)
    if behavior == "stubborn":
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
    (directory / "child.pid").write_text(str(child.pid), encoding="utf-8")
    if mode.endswith("-hang"):
        time.sleep(60)
if mode == "missing-result":
    print("Worker stopped before writing its result", flush=True)
    raise SystemExit(3)
if mode == "invalid-json":
    result_file.write_text("{", encoding="utf-8")
    raise SystemExit(0)
if mode == "invalid-object":
    result_file.write_text("[]", encoding="utf-8")
    raise SystemExit(0)
if mode == "error":
    result_file.write_text(json.dumps({"error": "Optimization failed"}), encoding="utf-8")
    raise SystemExit(1)
if mode == "relative-path":
    result_file.write_text(json.dumps({"path": "asset.usd"}), encoding="utf-8")
    raise SystemExit(0)
asset = Path(__file__).parent / (request_file.parent.name + ".usd")
if mode != "missing-asset":
    asset.write_text("#usda 1.0\\n", encoding="utf-8")
observed = {
    "request": request,
    "environment": {key: os.environ.get(key) for key in (
        "KIT_EXE", "PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH", "DYLD_LIBRARY_PATH", "VIRTUAL_ENV",
        "HF_TOKEN", "PYTHONNOUSERSITE"
    )},
}
asset.with_suffix(".json").write_text(json.dumps(observed), encoding="utf-8")
result_file.write_text(json.dumps({"path": str(asset)}), encoding="utf-8")
raise SystemExit(2 if mode == "nonzero" else 0)
""",
        encoding="utf-8",
    )
    processes = []
    commands = []
    start_worker = client._start_worker

    async def launch(command: list[str], *, env: dict[str, str], log: BinaryIO) -> client._WorkerProcess:
        """Substitute only the script while retaining the actual worker transport."""
        commands.append(tuple(command))
        process = await start_worker([command[0], str(script), *command[2:]], env=env, log=log)
        processes.append(process)
        return process

    monkeypatch.setattr(client, "_start_worker", launch)
    return processes, commands


@pytest.mark.parametrize("explicit_interpreter", [False, True])
def test_fetch_preserves_request_and_isolates_environment(
    monkeypatch: pytest.MonkeyPatch,
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
    explicit_interpreter: bool,
) -> None:
    """Forward exact request values and isolate only an explicitly selected worker environment.

    Args:
        monkeypatch: Fixture for controlling inherited environment variables.
        worker_processes: Real subprocess harness and recorded commands.
        explicit_interpreter: Whether the caller selects the worker interpreter.
    """
    monkeypatch.setenv("KIT_EXE", "/unrelated runtime")
    for key in ("PYTHONPATH", "LD_LIBRARY_PATH", "DYLD_LIBRARY_PATH", "VIRTUAL_ENV"):
        # Extend rather than replace so the current interpreter can still start.
        monkeypatch.setenv(key, os.pathsep.join(filter(None, [os.environ.get(key), "/unrelated runtime"])))
    if explicit_interpreter:
        monkeypatch.setenv("PYTHONHOME", "/unrelated runtime")
    monkeypatch.setenv("HF_TOKEN", "test-authentication-value")
    inherited = {key: os.environ.get(key) for key in (*_RUNTIME_VARIABLES, "PYTHONNOUSERSITE")}
    uri = 'hf://example/assets/box with spaces@revision?literal="$()`é'
    cache = "/cache with spaces/é"
    profile = "Asset-Optimization@1.1.0"
    path = Path(
        asyncio.run(
            fetch(
                uri,
                profile,
                derive_cache_path=cache,
                python_executable=sys.executable if explicit_interpreter else None,
            )
        )
    )
    observed = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert observed["request"] == {"uri": uri, "profile": profile, "derive_cache_path": cache}
    expected = {**dict.fromkeys(_RUNTIME_VARIABLES), "PYTHONNOUSERSITE": "1"} if explicit_interpreter else inherited
    assert observed["environment"] == {**expected, "KIT_EXE": None, "HF_TOKEN": "test-authentication-value"}
    processes, commands = worker_processes
    assert commands[0][0] == sys.executable
    assert processes[0].returncode == 0
    assert not Path(commands[0][2]).parent.exists()


@pytest.mark.parametrize(
    ("mode", "message"),
    [
        ("missing-result", "Worker stopped before writing its result"),
        ("invalid-json", "invalid JSON"),
        ("invalid-object", "invalid result object"),
        ("error", "Optimization failed"),
        ("relative-path", "no absolute USD path"),
        ("missing-asset", "no usable USD file"),
        ("nonzero", "no usable USD file"),
    ],
)
def test_fetch_reports_worker_failure(
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]], mode: str, message: str
) -> None:
    """Reject unsuccessful workers and unusable result files with useful diagnostics.

    Args:
        worker_processes: Real subprocess harness and recorded commands.
        mode: Synthetic worker failure to exercise.
        message: Diagnostic that identifies the failure.
    """
    with pytest.raises(RuntimeError, match=message):
        asyncio.run(fetch(mode))
    assert worker_processes[0][0].returncode is not None
    assert not Path(worker_processes[1][0][2]).parent.exists()


def test_fetch_expands_home_in_interpreter(
    monkeypatch: pytest.MonkeyPatch,
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
) -> None:
    """Resolve a home-relative worker interpreter before starting it.

    Args:
        monkeypatch: Fixture for pointing the home directory at the interpreter's directory.
        worker_processes: Real subprocess harness and recorded commands.
    """
    interpreter = Path(sys.executable)
    for key in ("HOME", "USERPROFILE"):
        monkeypatch.setenv(key, str(interpreter.parent))
    asyncio.run(fetch("first", python_executable=f"~/{interpreter.name}"))
    assert Path(worker_processes[1][0][0]) == interpreter


def test_fetch_reports_interpreter_startup_failure(tmp_path: Path) -> None:
    """Explain which interpreter could not start.

    Args:
        tmp_path: Directory containing no worker interpreter.
    """
    interpreter = tmp_path / "missing python"
    with pytest.raises(RuntimeError, match="Could not start asset retrieval worker") as raised:
        asyncio.run(fetch("hf://example/assets/box", python_executable=str(interpreter)))
    assert repr(str(interpreter)) in str(raised.value)


@pytest.mark.parametrize(
    "arguments",
    [
        {"uri": " \t"},
        {"uri": "asset", "timeout": 0},
        {"uri": "asset", "timeout": -1},
        {"uri": "asset", "timeout": float("inf")},
        {"uri": "asset", "timeout": float("nan")},
        {"uri": "asset", "python_executable": " "},
    ],
)
def test_fetch_rejects_invalid_arguments(arguments: dict) -> None:
    """Validate invalid requests before starting a worker.

    Args:
        arguments: Invalid public API request.
    """
    with pytest.raises(ValueError):
        asyncio.run(fetch(**arguments))


def test_fetch_timeout_reaps_worker(
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
) -> None:
    """Stop a stalled process before raising its timeout.

    Args:
        worker_processes: Real subprocess harness and recorded commands.
    """
    with pytest.raises(TimeoutError, match="Asset retrieval exceeded"):
        asyncio.run(fetch("hang", timeout=0.2))
    processes, commands = worker_processes
    assert len(processes) == 1
    assert processes[0].returncode is not None
    assert not Path(commands[0][2]).parent.exists()


@pytest.mark.skipif(sys.platform == "win32", reason="Windows stops the worker without a signal it can handle")
def test_fetch_timeout_reports_output_written_while_stopping(
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
) -> None:
    """Include output the worker writes while handling termination in the timeout message.

    Args:
        worker_processes: Real subprocess harness and recorded commands.
    """
    with pytest.raises(TimeoutError, match="Worker received termination"):
        asyncio.run(fetch("hang", timeout=2.0))


def test_fetch_outer_timeout_is_not_reported_as_retrieval_timeout(
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
) -> None:
    """Leave the caller's own timeout unchanged while still stopping the worker.

    Args:
        worker_processes: Real subprocess harness and recorded commands.
    """

    async def retrieve_with_outer_timeout() -> None:
        """Expire the caller's deadline before the retrieval's own timeout."""
        async with asyncio.timeout(0.5):
            await fetch("hang", timeout=60.0)

    with pytest.raises(TimeoutError) as raised:
        asyncio.run(retrieve_with_outer_timeout())
    assert "Asset retrieval exceeded" not in str(raised.value)
    assert worker_processes[0][0].returncode is not None


def test_fetch_cancellation_reaps_worker(
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
) -> None:
    """Await cancellation only after the request's worker has stopped.

    Args:
        worker_processes: Real subprocess harness and recorded commands.
    """
    processes, commands = worker_processes

    async def cancel_started_request() -> None:
        """Cancel after the subprocess has actually started."""
        task = asyncio.create_task(fetch("hang"))
        async with asyncio.timeout(5):
            while not processes:
                await asyncio.sleep(0.01)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(cancel_started_request())
    assert processes[0].returncode is not None
    assert not Path(commands[0][2]).parent.exists()


def test_fetch_repeated_cancellation_waits_for_worker_cleanup(
    monkeypatch: pytest.MonkeyPatch,
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
) -> None:
    """Finish stopping the worker when cancellation repeats during cleanup.

    Args:
        monkeypatch: Fixture for pausing cleanup until another cancellation arrives.
        worker_processes: Real subprocess harness and recorded commands.
    """
    processes, commands = worker_processes
    stop_worker = client._stop_worker

    async def cancel_during_cleanup() -> None:
        """Issue a second cancellation while the worker cleanup is suspended."""
        cleanup_started = asyncio.Event()
        allow_cleanup = asyncio.Event()

        async def delayed_cleanup(process: client._WorkerProcess) -> None:
            """Keep cleanup pending until the second cancellation is delivered."""
            cleanup_started.set()
            await allow_cleanup.wait()
            await stop_worker(process)

        monkeypatch.setattr(client, "_stop_worker", delayed_cleanup)
        task = asyncio.create_task(fetch("hang"))
        try:
            async with asyncio.timeout(5):
                while not processes:
                    await asyncio.sleep(0.01)
                task.cancel()
                await cleanup_started.wait()
                task.cancel()
                allow_cleanup.set()
                with pytest.raises(asyncio.CancelledError):
                    await task
            assert processes[0].returncode is not None
            assert not Path(commands[0][2]).parent.exists()
        finally:
            allow_cleanup.set()
            if processes and processes[0].returncode is None:
                await stop_worker(processes[0])
            if not task.done():
                task.cancel()
                with pytest.raises(asyncio.CancelledError):
                    await task

    asyncio.run(cancel_during_cleanup())


@pytest.mark.skipif(sys.platform == "win32", reason="POSIX signal handling")
def test_fetch_kills_worker_that_ignores_termination(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
) -> None:
    """Kill a worker that survives the termination grace period.

    Args:
        monkeypatch: Fixture for shortening the termination grace period.
        tmp_path: Directory where the worker signals that it ignores termination.
        worker_processes: Real subprocess harness and recorded commands.
    """
    monkeypatch.setattr(client, "_TERMINATE_GRACE", 0.2)
    processes, commands = worker_processes

    async def cancel_when_ready() -> None:
        """Cancel only after the worker has installed its signal handler."""
        task = asyncio.create_task(fetch("ignore-terminate"))
        async with asyncio.timeout(5):
            while not (tmp_path / "ready").exists():
                await asyncio.sleep(0.01)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(cancel_when_ready())
    assert processes[0].returncode == -signal.SIGKILL
    assert not Path(commands[0][2]).parent.exists()


@pytest.mark.skipif(sys.platform == "win32", reason="descendants of a finished worker are stopped only on POSIX")
@pytest.mark.parametrize(
    "mode", ["spawn-child-hang", "spawn-child-exit", "spawn-graceful-child-hang", "spawn-stubborn-child-exit"]
)
def test_fetch_stops_processes_started_by_worker(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
    mode: str,
) -> None:
    """Stop descendants of the worker on cancellation and after the worker finishes.

    Args:
        monkeypatch: Fixture for shortening the termination grace period.
        tmp_path: Directory where the worker records its child process ID.
        worker_processes: Real subprocess harness and recorded commands.
        mode: Whether the worker stalls or finishes, and how its child handles termination.
    """
    # The process that adopts each orphaned child is assumed to reap it; if it does not, the other
    # modes still pass but wait out the full grace period and post-kill drain.
    if "stubborn" in mode:
        # A child that ignores termination is killed only when the grace period ends.
        monkeypatch.setattr(client, "_TERMINATE_GRACE", 0.5)
    pid_file = tmp_path / "child.pid"

    async def run_request() -> None:
        """Cancel a stalled worker once its child is running, or let a finishing worker complete."""
        task = asyncio.create_task(fetch(mode))
        if mode.endswith("-hang"):
            async with asyncio.timeout(10):
                while not pid_file.exists():
                    await asyncio.sleep(0.01)
            task.cancel()
            with pytest.raises(asyncio.CancelledError):
                await task
        else:
            await task

    stopped = False
    try:
        asyncio.run(run_request())
        stopped = _wait_until_stopped(int(pid_file.read_text(encoding="utf-8")))
        assert stopped
        # A child that handles termination finishes its cleanup within the grace period.
        assert (tmp_path / "graceful").exists() == ("graceful" in mode)
    finally:
        if pid_file.exists() and not stopped:
            with contextlib.suppress(ProcessLookupError):
                os.kill(int(pid_file.read_text(encoding="utf-8")), signal.SIGKILL)


def _install_simready_stand_in(monkeypatch: pytest.MonkeyPatch, site: Path, body: str) -> None:
    """Expose a SimReady stand-in, and a top-level ``client`` module, through ``PYTHONPATH``.

    Args:
        monkeypatch: Fixture for extending ``PYTHONPATH``.
        site: Directory to create the stand-in packages in.
        body: Body of the stand-in ``simready.retrieve.fetch`` coroutine.
    """
    (site / "simready").mkdir(parents=True)
    (site / "simready" / "__init__.py").write_text("", encoding="utf-8")
    (site / "client.py").write_text('MARKER = "worker environment"\n', encoding="utf-8")
    (site / "simready" / "retrieve.py").write_text(
        f"""import os
import subprocess
import sys
import time
from pathlib import Path


async def fetch(uri, profile, *, derive_cache_path):
    {body}
""",
        encoding="utf-8",
    )
    monkeypatch.setenv("PYTHONPATH", os.pathsep.join(filter(None, [str(site), os.environ.get("PYTHONPATH")])))


@pytest.mark.skipif(sys.platform == "win32", reason="POSIX process groups")
def test_fetch_grace_period_is_shared_by_worker_group(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
) -> None:
    """Kill a worker and its child that both ignore termination after one grace period, not two.

    Args:
        monkeypatch: Fixture for setting the termination grace period.
        tmp_path: Directory where the worker records its child process ID.
        worker_processes: Real subprocess harness and recorded commands.
    """
    grace = 1.0
    monkeypatch.setattr(client, "_TERMINATE_GRACE", grace)
    pid_file = tmp_path / "child.pid"

    async def cancel_when_ready() -> float:
        """Cancel once both processes ignore termination, and time the cleanup."""
        task = asyncio.create_task(fetch("spawn-stubborn-child-hang"))
        async with asyncio.timeout(10):
            while not pid_file.exists():
                await asyncio.sleep(0.01)
        started = time.monotonic()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        return time.monotonic() - started

    stopped = False
    try:
        elapsed = asyncio.run(cancel_when_ready())
        stopped = _wait_until_stopped(int(pid_file.read_text(encoding="utf-8")))
        assert stopped
        assert worker_processes[0][0].returncode == -signal.SIGKILL
        # Assumes the process that adopts the orphaned child reaps it, as init and common container
        # init processes do; an unreaped zombie keeps the group alive until the post-kill drain ends.
        assert grace <= elapsed < 1.9 * grace
    finally:
        if pid_file.exists() and not stopped:
            with contextlib.suppress(ProcessLookupError):
                os.kill(int(pid_file.read_text(encoding="utf-8")), signal.SIGKILL)


def _run_caller(tmp_path: Path, code: str) -> subprocess.Popen[str]:
    """Start a separate Python process that calls ``fetch`` with ``tmp_path`` as its argument.

    Args:
        tmp_path: Directory passed to the caller, which also holds its temporary files.
        code: Caller program.

    Returns:
        The running caller, with captured output.
    """
    return subprocess.Popen(
        [sys.executable, "-c", code, str(tmp_path)],
        env={**os.environ, "TMPDIR": str(tmp_path)},
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )


def _interpreter_has_simready(executable: str) -> bool:
    """Report whether an explicit worker interpreter, which runs without the caller's paths, finds SimReady.

    Args:
        executable: Python interpreter to probe.

    Returns:
        Whether ``simready`` is importable in that interpreter's own environment.
    """
    environment = {key: value for key, value in os.environ.items() if key not in _RUNTIME_VARIABLES}
    environment["PYTHONNOUSERSITE"] = "1"
    probe = "import importlib.util, sys; sys.exit(importlib.util.find_spec('simready') is None)"
    return subprocess.run([executable, "-c", probe], env=environment, check=False).returncode == 0


@pytest.mark.parametrize("explicit_interpreter", [False, True])
def test_fetch_runs_packaged_worker(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, explicit_interpreter: bool
) -> None:
    """Run the shipped worker script against a SimReady stand-in on the caller's import path.

    Args:
        monkeypatch: Fixture for exposing the stand-in through ``PYTHONPATH``.
        tmp_path: Directory for the stand-in packages and derived results.
        explicit_interpreter: Whether the caller selects the worker interpreter.
    """
    if explicit_interpreter and _interpreter_has_simready(sys.executable):
        pytest.skip("an installed SimReady runtime would perform a real retrieval")
    # A top-level module named like the client implementation must not be shadowed by it.
    _install_simready_stand_in(
        monkeypatch,
        tmp_path / "site",
        """import client
    assert client.MARKER == "worker environment"
    # Standard input is empty rather than the client's pipe, so a prompt cannot stall retrieval.
    assert os.read(0, 1) == b""
    asset = Path(derive_cache_path) / "asset.usd"
    asset.parent.mkdir(parents=True, exist_ok=True)
    asset.write_text("#usda 1.0\\n", encoding="utf-8")
    return str(asset)""",
    )
    cache = tmp_path / "cache"
    request = fetch(
        "hf://example/assets/box",
        "Test@1",
        derive_cache_path=str(cache),
        timeout=30.0,
        python_executable=sys.executable if explicit_interpreter else None,
    )
    if explicit_interpreter:
        # The caller's import path, and therefore the stand-in, is unavailable to an explicit interpreter.
        with pytest.raises(RuntimeError, match=r"SimReady Retrieve is not installed.*isaacsim-storage\[retrieve\]"):
            asyncio.run(request)
    else:
        assert asyncio.run(request) == str(cache / "asset.usd")


@pytest.mark.skipif(sys.platform == "win32", reason="POSIX process inspection")
def test_packaged_worker_exits_with_its_caller(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Stop the shipped worker and its child when the calling process is killed without cleaning up.

    Args:
        monkeypatch: Fixture for exposing the stand-in through ``PYTHONPATH``.
        tmp_path: Directory for the stand-in packages and the recorded process IDs.
    """
    _install_simready_stand_in(
        monkeypatch,
        tmp_path / "site",
        """child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
    Path(derive_cache_path, "pids").write_text(f"{os.getpid()} {child.pid}", encoding="utf-8")
    time.sleep(60)""",
    )
    pid_file = tmp_path / "pids"
    caller = _run_caller(
        tmp_path,
        "import asyncio, sys; from isaacsim.storage.retrieve import fetch; "
        "asyncio.run(fetch('hf://example/assets/box', derive_cache_path=sys.argv[1]))",
    )
    pids: list[int] = []
    try:
        deadline = time.monotonic() + 30.0
        while not pid_file.exists() and caller.poll() is None and time.monotonic() < deadline:
            time.sleep(0.05)
        assert caller.poll() is None, caller.communicate()[0]
        assert pid_file.exists(), "the worker did not start within 30 seconds"
        pids = [int(pid) for pid in pid_file.read_text(encoding="utf-8").split()]
        caller.kill()
        caller.wait()
        assert all(_wait_until_stopped(pid) for pid in pids)
        pids = []
    finally:
        caller.kill()
        caller.communicate()
        for pid in pids:
            with contextlib.suppress(ProcessLookupError):
                os.kill(pid, signal.SIGKILL)


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="Linux child subreaper")
@pytest.mark.parametrize(
    ("child_ignores_termination", "pidfd_mode"),
    [(False, "available"), (True, "available"), (False, "denied"), (False, "libc")],
)
def test_fetch_reaps_orphans_adopted_by_caller(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, child_ignores_termination: bool, pidfd_mode: str
) -> None:
    """Stop promptly and either reap or report the adopted child the worker left running.

    Args:
        monkeypatch: Fixture for exposing the stand-in through ``PYTHONPATH``.
        tmp_path: Directory for the stand-in packages, derived results, and timing records.
        child_ignores_termination: Whether the child survives until the grace period ends.
        pidfd_mode: Availability of Python and kernel pidfd operations to the caller.
    """
    ignore = "signal.signal(signal.SIGTERM, signal.SIG_IGN); " if child_ignores_termination else ""
    child_code = f"import pathlib, signal, sys, time; {ignore}pathlib.Path(sys.argv[1]).touch(); time.sleep(60)"
    # The stand-in returns only once its child is ready, and records when cleanup can begin.
    _install_simready_stand_in(
        monkeypatch,
        tmp_path / "site",
        f"""ready = Path(derive_cache_path) / "child-ready"
    subprocess.Popen([sys.executable, "-c", {child_code!r}, str(ready)])
    while not ready.exists():
        time.sleep(0.01)
    asset = Path(derive_cache_path) / "asset.usd"
    asset.write_text("#usda 1.0\\n", encoding="utf-8")
    Path(derive_cache_path, "returned").write_text(str(time.monotonic()), encoding="utf-8")
    return str(asset)""",
    )
    grace = 1.0
    # A child subreaper adopts orphans as a container's init process does. Afterwards, any child left
    # to the caller, running or a zombie, is reported.
    caller = _run_caller(
        tmp_path,
        textwrap.dedent(f"""\
            import asyncio, ctypes, os, sys, time
            from pathlib import Path

            libc = ctypes.CDLL(None, use_errno=True)
            assert libc.prctl(36, 1, 0, 0, 0) == 0, ctypes.get_errno()  # PR_SET_CHILD_SUBREAPER
            from isaacsim.storage.retrieve.impl import client

            if {pidfd_mode!r} == "denied":
                def deny_pidfd_open(*_):
                    raise PermissionError("pidfd denied by test policy")
                client.os.pidfd_open = deny_pidfd_open
            elif {pidfd_mode!r} == "libc":
                for name in ("pidfd_open", "P_PIDFD"):
                    if hasattr(os, name):
                        delattr(os, name)

            client._TERMINATE_GRACE = {grace}
            asyncio.run(client.fetch("hf://example/assets/box", derive_cache_path=sys.argv[1]))
            elapsed = time.monotonic() - float(Path(sys.argv[1], "returned").read_text())
            try:
                left = os.waitpid(-1, os.WNOHANG)
            except ChildProcessError:
                left = None
            print(left, elapsed)
            """),
    )
    try:
        output, _ = caller.communicate(timeout=60)
    except subprocess.TimeoutExpired:
        caller.kill()
        pytest.fail(f"the caller did not finish within 60 seconds:\n{caller.communicate()[0]}")
    assert caller.returncode == 0, output
    left, elapsed = output.splitlines()[-1].rsplit(" ", 1)
    if pidfd_mode == "denied":
        assert left.startswith("("), output
        assert "Could not reap an adopted Retrieve descendant: pidfd denied by test policy" in output
    else:
        assert left == "None", output
    if child_ignores_termination:
        assert grace <= float(elapsed) < grace + client._KILL_REAP_TIMEOUT + 1.0
    else:
        assert float(elapsed) < grace


@pytest.mark.skipif(sys.platform == "win32", reason="POSIX signal handling")
@pytest.mark.parametrize(
    ("child_code", "owned", "exited"), [(0, True, False), (1, True, True), (5, True, False), (0, False, False)]
)
def test_macos_group_signal_checks_child_ownership(
    monkeypatch: pytest.MonkeyPatch, child_code: int, owned: bool, exited: bool
) -> None:
    """Use the kernel's retained status on macOS and refuse to signal a group without its leader.

    Args:
        monkeypatch: Fixture for replacing signal delivery.
        child_code: Darwin's child status code, or zero when no status is available.
        owned: Whether the worker still belongs to this process.
        exited: Whether the result describes a terminal status.
    """
    worker = client._PosixWorker.__new__(client._PosixWorker)
    worker._process = SimpleNamespace(returncode=None)
    worker.pid = 123
    sent: list[tuple[int, int]] = []
    attempts = 0

    def waitid(id_type: int, pid: int, status_pointer: object, options: int) -> int:
        """Simulate interrupted Darwin waitid, retained status or a non-child."""
        nonlocal attempts
        attempts += 1
        assert (id_type, pid, options) == (1, worker.pid, 0x25)
        if not owned:
            ctypes.set_errno(errno.ECHILD)
            return -1
        if attempts == 1:
            ctypes.set_errno(errno.EINTR)
            return -1
        if child_code:
            status = ctypes.cast(status_pointer, ctypes.POINTER(client._DarwinSignalInfo)).contents
            status.si_pid = pid
            status.si_code = child_code
        return 0

    def record_signal(pgid: int, sig: int) -> None:
        """Record a signal without delivering it."""
        sent.append((pgid, sig))

    worker._native_waitid = waitid
    monkeypatch.setattr(os, "killpg", record_signal)
    if owned:
        assert worker._has_exited() == exited
        worker.signal_group(signal.SIGTERM)
        assert attempts == 3
        assert sent == [(worker.pid, signal.SIGTERM)]
    else:
        with pytest.raises(ChildProcessError):
            worker.signal_group(signal.SIGTERM)
        assert not sent


@pytest.mark.skipif(sys.platform == "win32", reason="POSIX process groups")
@pytest.mark.parametrize("mode", ["first", "spawn-graceful-child-exit"])
def test_fetch_retains_exited_leader_through_group_signals(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
    mode: str,
) -> None:
    """Retain the exited leader until group signaling finishes and reap it before returning.

    Args:
        monkeypatch: Fixture for recording process group signals.
        tmp_path: Directory where a child records that it finished handling termination.
        worker_processes: Real subprocess harness and recorded commands.
        mode: Whether a graceful child remains after the worker completes.
    """
    sent: list[int] = []
    killpg = os.killpg

    def record(pgid: int, signal_number: int) -> None:
        """Verify the leader still reserves its PID when receiving the group signal."""
        assert pgid == worker_processes[0][0].pid
        if sys.platform == "darwin":
            status = subprocess.check_output(
                ["/bin/ps", "-x", "-p", str(pgid), "-o", "ppid=", "-o", "state="], encoding="ascii"
            )
            parent, state = status.split()
            assert parent == str(os.getpid()) and state.startswith("Z")
        else:
            assert os.waitid(os.P_PID, pgid, os.WEXITED | os.WNOHANG | os.WNOWAIT) is not None
        sent.append(signal_number)
        killpg(pgid, signal_number)

    monkeypatch.setattr(os, "killpg", record)
    asyncio.run(fetch(mode))
    assert sent == [signal.SIGTERM, signal.SIGKILL]
    assert (tmp_path / "graceful").exists() == (mode == "spawn-graceful-child-exit")
    assert worker_processes[0][0].returncode == 0
    with pytest.raises(ChildProcessError):
        os.waitpid(worker_processes[0][0].pid, os.WNOHANG)


def test_fetch_concurrent_requests_keep_independent_results(
    worker_processes: tuple[list[client._WorkerProcess], list[tuple[str, ...]]],
) -> None:
    """Keep request files and returned assets distinct for simultaneous retrievals.

    Args:
        worker_processes: Real subprocess harness and recorded commands.
    """

    async def retrieve_both() -> list[str]:
        """Retrieve different requests on one event loop."""
        return await asyncio.gather(fetch("first"), fetch("second"))

    paths = asyncio.run(retrieve_both())
    assert len(set(paths)) == 2
    assert [json.loads(Path(path).with_suffix(".json").read_text())["request"]["uri"] for path in paths] == [
        "first",
        "second",
    ]
    assert all(process.returncode == 0 for process in worker_processes[0])


@pytest.mark.parametrize("fail", [False, True])
def test_worker_delegates_to_simready_and_serializes_result(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, fail: bool
) -> None:
    """Pass the profile to SimReady and serialize successful paths or upstream errors.

    Args:
        monkeypatch: Fixture for injecting an isolated SimReady implementation.
        tmp_path: Directory for request and result files.
        fail: Whether the upstream API raises an optimization failure.
    """
    calls = []
    (tmp_path / "cache").mkdir()
    try:
        (tmp_path / "linked cache").symlink_to(tmp_path / "cache", target_is_directory=True)
    except OSError:
        pytest.skip("symbolic links are unavailable")
    # The worker must report the path SimReady returned, not the symlink's target.
    asset = tmp_path / "linked cache" / "downloaded asset.usd"

    async def upstream_fetch(uri: str, profile: str | None, *, derive_cache_path: str | None) -> str:
        """Record the request without importing an upstream native runtime."""
        calls.append((uri, profile, derive_cache_path))
        if fail:
            raise ValueError("Requested profile is unavailable")
        return str(asset)

    package = ModuleType("simready")
    module = ModuleType("simready.retrieve")
    module.fetch = upstream_fetch
    monkeypatch.setitem(sys.modules, "simready", package)
    monkeypatch.setitem(sys.modules, "simready.retrieve", module)
    request, result = tmp_path / "request.json", tmp_path / "result.json"
    request.write_text(
        json.dumps({"uri": "hf://example/assets/box", "profile": "Test@1", "derive_cache_path": "cache"})
    )
    status = _worker.main(str(request), str(result))
    assert calls == [("hf://example/assets/box", "Test@1", "cache")]
    response = json.loads(result.read_text())
    if fail:
        assert status == 1
        assert response == {"error": "ValueError: Requested profile is unavailable"}
    else:
        assert status == 0
        assert response == {"path": str(asset)}


@pytest.mark.parametrize("missing", ["simready", "simready.retrieve", "simready.derive"])
def test_worker_reports_missing_simready_with_install_guidance(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, missing: str
) -> None:
    """Explain how to install a missing SimReady Retrieve, but keep SimReady's own import failures intact.

    Args:
        monkeypatch: Fixture for replacing the importable SimReady package.
        tmp_path: Directory for the stand-in package and request files.
        missing: Module that cannot be imported.
    """
    # Restore, at teardown, whichever SimReady modules exist now and drop those the worker imports.
    for name in {"simready", "simready.retrieve", "simready.derive"}.union(
        name for name in sys.modules if name.startswith("simready.")
    ):
        monkeypatch.setitem(sys.modules, name, None)
        monkeypatch.delitem(sys.modules, name)
    if missing == "simready":
        # A None entry makes the import fail as if no SimReady package were installed.
        monkeypatch.setitem(sys.modules, "simready", None)
    else:
        # Other SimReady distributions can provide the namespace without Retrieve.
        site = tmp_path / "site"
        (site / "simready").mkdir(parents=True)
        if missing == "simready.derive":
            # Retrieve is installed, but one of its own SimReady imports is missing.
            (site / "simready" / "retrieve.py").write_text("import simready.derive\n", encoding="utf-8")
        monkeypatch.setattr(sys, "path", [str(site), *(entry for entry in sys.path if "site-packages" not in entry)])
    request, result = tmp_path / "request.json", tmp_path / "result.json"
    request.write_text(json.dumps({"uri": "hf://example/assets/box", "profile": None, "derive_cache_path": None}))
    assert _worker.main(str(request), str(result)) == 1
    error = json.loads(result.read_text())["error"]
    if missing == "simready.derive":
        assert error == "ModuleNotFoundError: No module named 'simready.derive'"
    else:
        assert error.startswith("ModuleNotFoundError: SimReady Retrieve is not installed")
        assert "isaacsim-storage[retrieve]" in error
