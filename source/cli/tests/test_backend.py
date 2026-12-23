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

"""Check real subprocess discovery, argument transport, and cancellation."""

from __future__ import annotations

import asyncio
import json
import os
import signal
import sys
import threading
from pathlib import Path
from typing import Any

import pytest
from isaacsim_cli.core.backend import WORKER, BackendError, LocalBackend, emit_terminal, run_in_checkout
from isaacsim_cli.core.models import ExampleRequest

ROOT = Path(__file__).resolve().parents[3]


def create_worker(root: Path, script: str) -> LocalBackend:
    """Create a checkout-shaped subprocess fixture.

    Args:
        root: Checkout root for the fixture.
        script: Request worker script contents.

    Returns:
        The created LocalBackend instance.
    """
    path = root / WORKER
    path.parent.mkdir(parents=True)
    path.write_text(script, encoding="utf-8")
    return LocalBackend(root)


async def test_discovery_reports_old_worker(tmp_path: Path) -> None:
    """Give an actionable error for older checkouts that print a table instead of JSON.

    Args:
        tmp_path: Temporary test directory.
    """
    backend = create_worker(tmp_path, 'print("ID | TITLE")\n')
    with pytest.raises(BackendError, match="Update the selected checkout"):
        await backend.discover()


@pytest.mark.parametrize("schema", [1, 2, 3, None])
async def test_requirements_responses_use_the_extras_schema(tmp_path: Path, schema: int | None) -> None:
    """Accept only the requirements schema that carries package extras.

    Args:
        tmp_path: Temporary checkout root.
        schema: Schema returned by the worker.
    """
    backend = create_worker(tmp_path, f"import json\nprint(json.dumps({{'schema_version': {schema!r}}}))\n")
    request = backend._request("requirements", ["demo"])
    if schema == 2:
        assert await backend._read_json(request) == {"schema_version": schema}
    else:
        with pytest.raises(BackendError, match="Unsupported requirements response"):
            await backend._read_json(request)


async def test_check_ready_rejects_incomplete_worker_response(tmp_path: Path) -> None:
    """Report an actionable error when the worker omits readiness fields.

    Args:
        tmp_path: Temporary test directory.
    """
    backend = create_worker(tmp_path, 'print(\'{"schema_version": 1, "ready": true}\')\n')
    with pytest.raises(BackendError, match="Invalid readiness response"):
        await backend.check_ready()
    document = {"schema_version": 1, "ready": True, "message": "", "instructions": "", "details": ""}
    backend.worker.write_text(f"print({json.dumps(json.dumps(document))})\n")
    with pytest.raises(BackendError, match="Invalid runnable examples"):
        await backend.check_ready()


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("ready", "false"),
        ("message", None),
        ("instructions", False),
        ("details", 1),
        ("runnable_examples", "demo"),
        ("runnable_examples", [1]),
    ],
)
async def test_check_ready_rejects_malformed_fields(tmp_path: Path, field: str, value: object) -> None:
    """Reject invalid readiness field types from the selected worker.

    Args:
        tmp_path: Temporary checkout root.
        field: Response field to replace.
        value: Invalid field value.
    """
    document = {
        "schema_version": 1,
        "ready": True,
        "message": "",
        "instructions": "",
        "details": "",
        "runnable_examples": [],
    }
    document[field] = value
    backend = create_worker(tmp_path, f"print({json.dumps(json.dumps(document))})\n")
    with pytest.raises(BackendError, match="Invalid .*readiness response"):
        await backend.check_ready()


async def test_discovery_timeout_stops_worker(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Bound discovery time and report which worker operation stalled.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    backend = create_worker(tmp_path, "import time\ntime.sleep(60)\n")
    process: asyncio.subprocess.Process | None = None
    start = backend._start

    async def capture_process(command: list[str], **kwargs: Any) -> asyncio.subprocess.Process:
        nonlocal process
        process = await start(command, **kwargs)
        return process

    monkeypatch.setattr(backend, "_start", capture_process)
    monkeypatch.setattr("isaacsim_cli.core.backend._JSON_TIMEOUT_SECONDS", 0.05)
    with pytest.raises(BackendError, match="Examples list timed out"):
        await backend.discover()
    assert process is not None and process.returncode is not None
    if os.name != "nt":
        assert process._reaped


@pytest.mark.parametrize("terminal", [False, True])
async def test_streamed_run_preserves_argv_and_exit_status(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capfd: pytest.CaptureFixture[str],
    terminal: bool,
) -> None:
    """Round-trip spaces, option-looking strings, and empty arguments through Python.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        capfd: Captured file descriptors.
        terminal: Whether to stream output to the terminal.
    """
    monkeypatch.setenv("PYTHONIOENCODING", "ascii")
    backend = create_worker(
        tmp_path,
        "import json, os, sys\nfrom pathlib import Path\n"
        'Path("run.json").write_text(json.dumps({"request": json.loads(Path(sys.argv[1]).read_text()), "dont_write_bytecode": '
        'os.environ.get("PYTHONDONTWRITEBYTECODE")}))\nprint("[red]café ✓[/red]", flush=True)\nprint("diagnostic", file=sys.stderr)\nsys.exit(6)\n',
    )
    args = ("--", "--name", "two words", "", "$(literal)")
    output: list[str] = []
    assert await backend.run("demo", args, emit_terminal if terminal else output.append) == 6
    captured = capfd.readouterr()
    assert "[red]café ✓[/red]" in (captured.out if terminal else "".join(output))
    assert "diagnostic" in (captured.err if terminal else "".join(output))
    assert not output if terminal else captured == ("", "")
    run = json.loads((tmp_path / "run.json").read_text())
    request = run["request"]
    assert (request["operation"], request["config"], request["environment"]) == ("run", "Release", "dev")
    assert request["no_build"]
    assert request["selectors"] == ["demo"]
    assert request["arguments"] == list(args)
    assert run["dont_write_bytecode"] == "1"


async def test_cancel_reaps_child_process(tmp_path: Path) -> None:
    """Cancel after a child starts and ensure it cannot continue writing.

    Args:
        tmp_path: Temporary test directory.
    """
    backend = create_worker(
        tmp_path,
        """import subprocess, sys, time
child = subprocess.Popen(
    [sys.executable, "-c", "import time; from pathlib import Path; time.sleep(1); Path('leaked').touch()"]
)
print("ready", flush=True)
try:
    time.sleep(60)
finally:
    child.wait()
""",
    )
    ready = asyncio.Event()
    emit = lambda text: ready.set() if "ready" in text else None
    task = asyncio.create_task(backend.run("demo", (), emit))
    await asyncio.wait_for(ready.wait(), timeout=5)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    await asyncio.sleep(1.1)
    assert not (tmp_path / "leaked").exists()


@pytest.mark.skipif(os.name == "nt", reason="POSIX worker interrupt probe")
async def test_cancel_drains_noisy_shutdown(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Finish cancellation even when graceful shutdown exceeds the pipe capacity.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    backend = create_worker(
        tmp_path,
        """import signal, sys, time
from pathlib import Path
def shutdown(*args):
    sys.stdout.write("x" * 1_000_000)
    sys.stdout.flush()
    Path("shutdown-finished").touch()
    sys.exit(0)
signal.signal(signal.SIGINT, shutdown)
print("ready", flush=True)
time.sleep(60)
""",
    )
    process: asyncio.subprocess.Process | None = None
    start = backend._start

    async def capture_process(command: list[str], **kwargs: Any) -> asyncio.subprocess.Process:
        nonlocal process
        process = await start(command, **kwargs)
        return process

    monkeypatch.setattr(backend, "_start", capture_process)
    ready = asyncio.Event()
    task = asyncio.create_task(backend.run("demo", (), lambda text: ready.set()))
    try:
        await asyncio.wait_for(ready.wait(), timeout=5)
        task.cancel()
        done, _ = await asyncio.wait({task}, timeout=5)
        assert done, "Cancellation blocked on shutdown output"
        with pytest.raises(asyncio.CancelledError):
            await task
        assert process is not None and process.returncode == 0
        assert (tmp_path / "shutdown-finished").exists()
    finally:
        if not task.done():
            # Reap a broken implementation without leaving the regression hung.
            if process is not None:
                if process.returncode is None:
                    process.signal_group(signal.SIGKILL)
                await process.communicate()
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)


@pytest.mark.skipif(os.name == "nt", reason="POSIX worker interrupt probe")
async def test_cancel_reaps_worker_test_in_separate_session(tmp_path: Path) -> None:
    """Interrupt the real test-capture helper, whose child owns another session.

    Args:
        tmp_path: Temporary test directory.
    """
    script = f"""import importlib, os, sys
from pathlib import Path
from types import ModuleType
sys.dont_write_bytecode = True
sys.modules['cli'] = ModuleType('cli')
sys.modules['cli'].__path__ = [{str(ROOT / "source/cli")!r}]
importlib.import_module('cli.core.process')._run_captured(
    [sys.executable, '-c',
     "from pathlib import Path; import os, time; Path('child.pid').write_text(str(os.getpid())); "
     "Path('ready').touch(); time.sleep(2); Path('leaked').touch()"],
    Path.cwd(), os.environ.copy(), 60,
)
"""
    backend = create_worker(tmp_path, script)
    task = asyncio.create_task(backend.execute("test", "demo", lambda text: None))

    async def wait_for_child() -> None:
        while not (tmp_path / "ready").exists():
            await asyncio.sleep(0.02)

    try:
        await asyncio.wait_for(wait_for_child(), timeout=5)
    finally:
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
    child_pid = int((tmp_path / "child.pid").read_text())
    with pytest.raises(ProcessLookupError):
        os.kill(child_pid, 0)
    assert not (tmp_path / "leaked").exists()


async def test_missing_developer_build_has_actionable_readiness(tmp_path: Path) -> None:
    """A checkout without a configured SDK reports setup before execution.

    Args:
        tmp_path: Temporary test directory.
    """
    import shutil

    shutil.copytree(
        ROOT / "source/cli/core", tmp_path / "source/cli/core", ignore=shutil.ignore_patterns("__pycache__")
    )
    readiness = await LocalBackend(tmp_path).check_ready()
    assert not readiness.ready
    assert "Release" in readiness.message
    assert ("build.bat libraries -r" if os.name == "nt" else "build.sh libraries -r") in readiness.instructions
    assert str(tmp_path) in readiness.instructions


@pytest.mark.parametrize("config,flag", [("Release", "-r"), ("Debug", "-d")])
async def test_prepare_uses_repository_build_driver(tmp_path: Path, config: str, flag: str) -> None:
    """Forward SDK configuration to the standard build driver and stream its output.

    Args:
        tmp_path: Temporary test directory.
        config: Build configuration.
        flag: Configuration flag.
    """
    backend = create_worker(tmp_path, "")
    backend.config = config
    driver = tmp_path / "tools/pixi_run.py"
    driver.parent.mkdir()
    driver.write_text(
        "import sys, json; from pathlib import Path; "
        "Path('build-args.json').write_text(json.dumps(sys.argv[1:])); print('SDK build output'); sys.exit(4)"
    )
    output: list[str] = []
    assert await backend.prepare(output.append) == 4
    assert json.loads((tmp_path / "build-args.json").read_text()) == [
        "libraries",
        "--",
        flag,
    ]
    assert "SDK build output" in "".join(output)


@pytest.mark.parametrize("use_relative_path", [True, False], ids=["relative-path", "path-command"])
async def test_interpreter_resolution_is_independent_of_checkout(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, use_relative_path: bool
) -> None:
    """Resolve interpreter paths from the caller while retaining PATH command lookup.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        use_relative_path: Whether to use a relative interpreter path.
    """
    checkout = tmp_path / "checkout"
    create_worker(checkout, "import json; print(json.dumps(dict(schema_version=3, examples=[], series=[])))")
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv(
        "PATH",
        str(Path(sys.executable).parent) + os.pathsep + os.environ.get("PATH", ""),
    )
    interpreter = os.path.relpath(sys.executable, tmp_path) if use_relative_path else Path(sys.executable).name
    catalog = await LocalBackend(checkout, python=interpreter).discover()
    assert catalog.examples == () and catalog.series == ()


async def test_json_read_ignores_stderr_on_success_and_reports_it_on_failure(tmp_path: Path) -> None:
    """Keep diagnostics out of the JSON document without losing them on failure.

    Args:
        tmp_path: Temporary test directory.
    """
    backend = create_worker(
        tmp_path,
        "import sys\nsys.stderr.write('warning: noisy site\\n')\n" "print('{\"schema_version\": 1}')\nsys.exit(0)\n",
    )
    assert await backend._read_json(backend._request("list")) == {"schema_version": 1}
    backend.worker.write_text("import sys\nsys.stderr.write('fatal: broken\\n')\nsys.exit(3)\n")
    with pytest.raises(BackendError, match="fatal: broken"):
        await backend._read_json(backend._request("list"))


@pytest.mark.skipif(os.name == "nt", reason="POSIX signals")
@pytest.mark.parametrize("name", ["SIGTERM", "SIGHUP"])
def test_run_in_checkout_forwards_termination_to_the_worker(tmp_path: Path, name: str) -> None:
    """Deliver the signal to a worker in the caller's group and report 128 plus the signal.

    Args:
        tmp_path: Temporary test directory.
        name: Termination signal sent to the caller; Windows lacks SIGHUP, so it is looked up by name.
    """
    signum = getattr(signal, name)
    group, ready = tmp_path / "group", tmp_path / "ready"
    create_worker(tmp_path, "")
    driver = tmp_path / "tools/pixi.sh"
    driver.parent.mkdir()
    driver.write_text(
        f"#!{sys.executable}\nimport os, time\nopen({str(group)!r}, 'w').write(str(os.getpgrp()))\n"
        f"open({str(ready)!r}, 'w').close()\ntime.sleep(60)\n"
    )
    driver.chmod(0o755)

    stopped = threading.Event()

    def terminate() -> None:
        while not ready.exists():
            if stopped.wait(0.01):
                return
        if not stopped.is_set():
            os.kill(os.getpid(), signum)

    before = signal.getsignal(signum)
    sender = threading.Thread(target=terminate)
    sender.start()
    try:
        assert run_in_checkout(tmp_path, ExampleRequest("build", str(tmp_path), selectors=("demo",))) == 128 + signum
    finally:
        stopped.set()
        sender.join(timeout=5)
        assert not sender.is_alive()
    assert int(group.read_text()) == os.getpgrp()
    assert signal.getsignal(signum) == before


@pytest.mark.skipif(os.name == "nt", reason="POSIX signals")
@pytest.mark.parametrize(
    ("body", "expected"),
    [("sys.exit(7)", 7), ("os.kill(os.getpid(), signal.SIGINT)", 130), ("os.kill(os.getpid(), signal.SIGKILL)", 137)],
)
def test_run_in_checkout_maps_worker_exit_status(tmp_path: Path, body: str, expected: int) -> None:
    """Return the exit code, or 128 plus the number of the signal that ended the worker.

    Args:
        tmp_path: Temporary test directory.
        body: Runner statement that ends the process.
        expected: Expected return value.
    """
    create_worker(tmp_path, "")
    driver = tmp_path / "tools/pixi.sh"
    driver.parent.mkdir()
    driver.write_text(
        f"#!{sys.executable}\nimport os, signal, sys\nsignal.signal(signal.SIGINT, signal.SIG_DFL)\n{body}\n"
    )
    driver.chmod(0o755)
    assert run_in_checkout(tmp_path, ExampleRequest("build", str(tmp_path), selectors=("demo",))) == expected
