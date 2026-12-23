# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise the managed browser launcher without installing a renderer or browser."""

from __future__ import annotations

import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import run_viewer_browser_tests as launcher  # noqa: E402

pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="Linux process supervision")
_TOOLS = Path(__file__).resolve().parents[1]

_HOST = """
import os, socket, time
from pathlib import Path
server = socket.socket()
server.bind(("127.0.0.1", 0))
server.listen()
port = server.getsockname()[1]
token = os.environ["ISAACSIM_APP_TOKEN"]
Path("port").write_text(str(port))
if os.environ["CASE"] == "exit":
    print("x" * 131072 + "host traceback " + token, end="", flush=True)
    raise SystemExit(0)
if os.environ["CASE"] == "invalid":
    token = "unexpected"
print(f"client   http://127.0.0.1:{port}/index.html?entry=index.js&token={token}", flush=True)
if os.environ["CASE"] == "startup":
    time.sleep(15)
time.sleep(0.15)
Path("ready").touch()
print("SERVICE_READY", flush=True)
if os.environ["CASE"] == "late_exit":
    deadline = time.monotonic() + 5
    while not Path("finished").exists() and time.monotonic() < deadline:
        time.sleep(0.01)
    time.sleep(0.2)
    raise SystemExit(5)
time.sleep(15)
"""
_CHILD = """
import os, signal, time
from pathlib import Path
signal.signal(signal.SIGTERM, signal.SIG_IGN)
Path("detached").write_text(str(os.getpid()))
time.sleep(15)
"""
_BROWSER = """
import os, subprocess, sys, time
from pathlib import Path
assert Path("ready").exists()
assert os.environ["SIM_VIEWER_TEST_URL"].startswith(f"http://127.0.0.1:{Path('port').read_text()}/")
print(os.environ["SIM_VIEWER_TEST_URL"], flush=True)
case = os.environ["CASE"]
if case == "late_exit":
    Path("finished").touch()
if case == "interrupt":
    subprocess.Popen([sys.executable, "-c", _CHILD], start_new_session=True)
    time.sleep(15)
if case == "timeout":
    time.sleep(15)
if case.startswith("stalled"):
    Path("writing").touch()
    print("x" * 131072, flush=True)
    time.sleep(15)
if case == "failure":
    print("x" * 131072, end="", flush=True)
    # Write the last partial line after the test leader exits, without closing the inherited descriptor.
    report = (
        "import os, time; time.sleep(0.1); "
        "print('browser assertion ' + os.environ['SIM_VIEWER_TEST_URL'], end='', flush=True); time.sleep(15)"
    )
    subprocess.Popen([sys.executable, "-c", report], start_new_session=True)
    sys.exit(7)
"""


@pytest.mark.parametrize(
    ("case", "status"),
    [
        ("ready", 0),
        ("failure", 7),
        ("interrupt", 143),
        ("stalled", 143),
        ("stalled_timeout", 1),
        ("startup", 1),
        ("timeout", 1),
        ("exit", 1),
        ("late_exit", 1),
        ("invalid", 1),
        ("build_failure", 6),
    ],
)
def test_manage_viewer(case: str, status: int, tmp_path: Path) -> None:
    """Wait for readiness and release the listener and detached children on every exit path."""
    command = f"""
import os, sys
from pathlib import Path
sys.path.insert(0, {str(_TOOLS)!r})
import run_viewer_browser_tests as suite
suite._ROOT = Path.cwd()
suite._STARTUP_SECONDS = {0.5 if case == "startup" else 5}
suite._BROWSER_SECONDS = {0.5 if case in ("timeout", "stalled_timeout") else 5}
suite._GRACE_SECONDS = 0.1
browser = {_BROWSER.replace("_CHILD", repr(_CHILD))!r}
build = [sys.executable, "-c", "raise SystemExit(6)"] if {case!r} == "build_failure" else None
if os.environ["CASE"] == "stalled_timeout":
    # Fill the merged log pipe completely before startup, including the space for an exception message.
    os.write(1, b"x" * 4096)
suite.main = lambda: suite._run([sys.executable, "-c", {_HOST!r}], [sys.executable, "-c", browser], build)
sys.exit(suite._entrypoint())
"""
    with subprocess.Popen(
        [sys.executable, "-c", command],
        cwd=tmp_path,
        env={**os.environ, "CASE": case},
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        pipesize=4096 if case.startswith("stalled") else -1,
        text=True,
    ) as process:
        try:
            if case in ("interrupt", "stalled", "stalled_timeout"):
                marker = tmp_path / ("writing" if case.startswith("stalled") else "detached")
                deadline = time.monotonic() + 5
                while not marker.exists() and time.monotonic() < deadline:
                    time.sleep(0.05)
                assert marker.exists()
                # Withhold the reader until the supervisor stops, even after its output pipe fills.
                if case == "stalled":
                    time.sleep(0.25)
                if case != "stalled_timeout":
                    process.send_signal(signal.SIGTERM)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.communicate(timeout=5)
                    raise
            output, _ = process.communicate(timeout=10)
        finally:
            if process.poll() is None:
                process.kill()
    assert process.returncode == status, output
    if case == "build_failure":
        assert not (tmp_path / "port").exists()
        return
    if case == "interrupt":
        pid = int((tmp_path / "detached").read_text())
        assert not Path(f"/proc/{pid}").exists()
    if case in ("ready", "failure", "timeout"):
        assert "token=[redacted]" in output
    if case == "failure":
        assert "browser assertion" in output
        assert output.rstrip().endswith("token=[redacted]")
    if case == "exit":
        assert "host traceback [redacted]" in output
        assert "Viewer exited early" in output
    if case == "invalid":
        assert "Unexpected viewer client URL" in output
        assert "token=unexpected" not in output
    if case == "startup":
        assert "Viewer startup timed out" in output
    if case == "late_exit":
        assert "Viewer exited early with status 5" in output
    if case == "timeout":
        assert "Browser tests timed out" in output
    with socket.socket() as check:
        check.settimeout(1)
        assert check.connect_ex(("127.0.0.1", int((tmp_path / "port").read_text()))) != 0


def test_manage_separate_worlds(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Prepare once and start each test file with the original writable scene."""
    tests = tmp_path / "client/tests/browser"
    tests.mkdir(parents=True)
    for file in ("editing.test.ts", "picking.test.ts", "helpers.ts"):
        (tests / file).touch()
    scene = tmp_path / "sample.usda"
    scene.write_text("fresh")
    monkeypatch.setattr(launcher, "_VIEWER", tmp_path)
    monkeypatch.setattr(launcher, "_SCENE", scene)
    monkeypatch.setattr(sys, "argv", ["launcher", "--managed"])
    seen = []

    def test_file(host: list[str], browser: list[str], build: list[str] | None) -> int:
        assert bool(build) == (not seen)
        target = Path(host[host.index("--scene") + 1])
        assert target != scene and target.read_text() == "fresh"
        target.write_text("changed")
        seen.append((Path(browser[-1]).name, target))
        return 0

    monkeypatch.setattr(launcher, "_run", test_file)
    assert launcher.main() == 0
    assert [name for name, _ in seen] == ["editing.test.ts", "picking.test.ts"]
    assert all(not target.exists() for _, target in seen)
    assert scene.read_text() == "fresh"


def test_manual_viewer(monkeypatch: pytest.MonkeyPatch) -> None:
    """Preserve the supplied URL and test order in manual mode."""
    monkeypatch.setenv("SIM_VIEWER_TEST_URL", "http://127.0.0.1:1234")
    monkeypatch.setattr(sys, "argv", ["launcher"])

    def run_node(command: list[str | Path], cwd: Path) -> int:
        assert os.environ["SIM_VIEWER_TEST_URL"] == "http://127.0.0.1:1234"
        assert command[:3] == ["node", "--test", "--test-concurrency=1"]
        assert list(command[3:]) == sorted((launcher._VIEWER / "client/tests/browser").glob("*.test.*"))
        assert cwd == _TOOLS.parent
        return 17

    monkeypatch.setattr(subprocess, "call", run_node)
    assert launcher.main() == 17
