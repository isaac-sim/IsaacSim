# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run the browser suite against the supplied viewer or disposable Linux hosts."""

from __future__ import annotations

import ctypes
import os
import re
import secrets
import select
import selectors
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
_VIEWER = _ROOT / "source/applications/apps/sim_viewer"
_SCENE = _VIEWER / "host/scenes/falling_cube.usda"
_BUILD_SECONDS = 900
_STARTUP_SECONDS = 300
_BROWSER_SECONDS = 600
_GRACE_SECONDS = 10
_DRAIN_SECONDS = 0.4
_interrupted = 0


def _interrupt(number: int, _frame: object) -> None:
    """Defer interruption until owned children can be stopped."""
    global _interrupted
    _interrupted = number


def _stop(processes: list[subprocess.Popen[bytes]]) -> None:
    """Stop the two sessions and reap detached descendants, including Chromium.

    Args:
        processes: Session leaders started by this launcher.

    Raises:
        RuntimeError: A child survived forced cleanup.
        OSError: Linux refused process inspection or termination.
    """
    for child in processes:
        if child.poll() is None:
            try:
                os.killpg(child.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        if child.stdout:
            child.stdout.close()
    # This single-threaded process is a dedicated Linux subreaper. Orphans come here even if
    # they started new sessions. Signal only direct children whose PIDs we have not reaped.
    children = Path("/proc/thread-self/children")
    deadline = time.monotonic() + _GRACE_SECONDS
    while time.monotonic() < deadline + 5:
        if all(child.poll() is not None for child in processes):
            try:
                pid, _ = os.waitpid(-1, os.WNOHANG)
            except ChildProcessError:
                return
            if pid:
                continue
        if time.monotonic() >= deadline:
            for value in children.read_text().split():
                os.kill(int(value), signal.SIGKILL)
        time.sleep(0.05)
    raise RuntimeError("Viewer test processes did not terminate")


def _forward(output: bytes, descriptor: int = 1) -> None:
    """Forward a redacted chunk, dropping excess output when the log reader stalls.

    Args:
        output: Encoded child logs or launcher diagnostics.
        descriptor: Standard output or standard error.

    Raises:
        OSError: The output descriptor could not be configured or written.
    """
    blocking = os.get_blocking(descriptor)
    os.set_blocking(descriptor, False)
    try:
        deadline = time.monotonic() + 0.05
        remaining = memoryview(output)
        while remaining and (descriptor == 2 or not _interrupted) and time.monotonic() < deadline:
            try:
                remaining = remaining[os.write(descriptor, remaining) :]
            except BlockingIOError:
                select.select([], [descriptor], [], 0.01)
            except BrokenPipeError:
                break
    finally:
        os.set_blocking(descriptor, blocking)


def _run(host: list[str], browser: list[str], build: list[str] | None = None) -> int:
    """Wait for the viewer announcement, run the browser tests and stop all children on exit.

    Run in a dedicated launcher process. The launcher handles termination signals and
    adopts orphaned descendants until it exits.

    Args:
        host: Command that serves the viewer.
        browser: Command that tests the announced URL.
        build: Optional CLI command to prepare the viewer before launch.

    Returns:
        Build or browser exit status, or 128 plus the signal number on interruption.

    Raises:
        OSError: Process supervision, launch or I/O failed.
        RuntimeError: The host exited early, its output was invalid, or cleanup failed.
        TimeoutError: Preparation, startup or the browser tests exceeded their deadline.
    """
    # Playwright launches Chromium in a separate process group. Reap it even if Node is killed.
    if ctypes.CDLL(None, use_errno=True).prctl(36, 1, 0, 0, 0) != 0:  # PR_SET_CHILD_SUBREAPER
        raise OSError(ctypes.get_errno(), "Cannot supervise viewer test processes")

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, _interrupt)

    token = secrets.token_hex(32)
    processes: list[subprocess.Popen[bytes]] = []
    selector = selectors.DefaultSelector()

    def start(command: list[str], **variables: str) -> subprocess.Popen[bytes]:
        child = subprocess.Popen(
            command,
            cwd=_ROOT,
            env={**os.environ, **variables},
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        processes.append(child)
        assert child.stdout
        selector.register(child.stdout, selectors.EVENT_READ, child)
        return child

    client = ""
    port = 0
    try:
        if build:
            prepare = subprocess.Popen(build, cwd=_ROOT, start_new_session=True)
            processes.append(prepare)
            deadline = time.monotonic() + _BUILD_SECONDS
            while prepare.poll() is None and not _interrupted:
                if time.monotonic() >= deadline:
                    raise TimeoutError("Viewer preparation timed out")
                time.sleep(0.1)
            if _interrupted:
                return 128 + _interrupted
            if prepare.returncode:
                return prepare.returncode
        service = start(host, ISAACSIM_APP_TOKEN=token)
        tests = None
        pending: dict[int, bytes] = {}
        deadline = time.monotonic() + _STARTUP_SECONDS
        drain_until = None
        while not _interrupted:
            if drain_until is not None:
                if not selector.get_map() or time.monotonic() >= drain_until:
                    for tail in pending.values():
                        if tail:
                            _forward(tail.replace(token.encode(), b"[redacted]") + b"\n")
                    if service.poll() is not None:
                        raise RuntimeError(f"Viewer exited early with status {service.returncode}")
                    assert tests and tests.returncode is not None
                    return tests.returncode
            elif time.monotonic() >= deadline:
                raise TimeoutError("Browser tests timed out" if tests else "Viewer startup timed out")
            for key, _ in selector.select(0.1):
                chunk = os.read(key.fd, 65536)
                lines = (pending.pop(key.fd, b"") + chunk).split(b"\n")
                if chunk:
                    pending[key.fd] = lines.pop()
                    if len(pending[key.fd]) > 1024 * 1024:
                        raise RuntimeError("Viewer test output line exceeds one MiB")
                else:
                    selector.unregister(key.fd)
                output = bytearray()
                for data in lines:
                    line = data.decode(errors="replace").rstrip()
                    if key.data is service and line.startswith("client "):
                        client = line.split(maxsplit=1)[-1]
                        match = re.fullmatch(
                            r"http://127\.0\.0\.1:(\d+)/index\.html\?entry=index.js&token=" + token, client
                        )
                        if not match:
                            raise RuntimeError("Unexpected viewer client URL")
                        port = int(match[1])
                        continue
                    if key.data is service and line == "SERVICE_READY" and not tests and drain_until is None:
                        if not client:
                            raise RuntimeError("Viewer did not announce a browser URL")
                        tests = start(
                            browser,
                            SIM_VIEWER_TEST_URL=client,
                            SIM_VIEWER_TEST_MANAGED="1",
                            SIM_VIEWER_TEST_ELECTRON="0",
                            SIM_VIEWER_TEST_PRESENTATION="http",
                            SIM_VIEWER_TEST_FAILURE_DIR=str(_ROOT / "_build/viewer-browser"),
                        )
                        deadline = time.monotonic() + _BROWSER_SECONDS
                    if line:
                        output.extend(line.replace(token, "[redacted]").encode() + b"\n")
                if output:
                    _forward(bytes(output))
            # Read final diagnostics even when poll() wins the race against the last pipe write.
            # A descendant may inherit a pipe, so never depend on EOF to finish the run.
            if drain_until is None and (service.poll() is not None or (tests and tests.poll() is not None)):
                drain_until = time.monotonic() + _DRAIN_SECONDS
        return 128 + _interrupted
    finally:
        selector.close()
        _stop(processes)
        if port:
            with socket.socket() as probe:
                probe.settimeout(1)
                if probe.connect_ex(("127.0.0.1", port)) == 0:
                    raise RuntimeError("Viewer port is still accepting connections")


def main() -> int:
    """Use a supplied viewer URL or launch a disposable viewer for each browser test file.

    Returns:
        Build, browser or interruption status from the launcher.

    Raises:
        SystemExit: Managed mode is unsupported, arguments were invalid, or no browser tests were found.
        OSError: The workspace or a child process could not be managed.
        RuntimeError: Viewer startup, supervision or cleanup failed.
        TimeoutError: Preparation, startup or the browser tests exceeded their deadline.
    """
    files = sorted((_VIEWER / "client/tests/browser").glob("*.test.*"))
    if not files:
        raise SystemExit("No viewer browser tests found")
    node = ["node", "--test", "--test-concurrency=1"]
    if "--managed" not in sys.argv[1:]:
        return subprocess.call([*node, *files, *sys.argv[1:]], cwd=_ROOT)
    if sys.platform != "linux":
        raise SystemExit("Managed viewer tests require Linux")
    if sys.argv[1:] != ["--managed"]:
        raise SystemExit("Managed mode does not accept additional arguments")
    with tempfile.TemporaryDirectory(prefix="viewer-browser-") as temporary:
        scene = Path(temporary) / _SCENE.name
        target = ["--build-root", str(Path(temporary) / "build"), "applications.sim_viewer"]
        build = ["./isaacsim-cli.sh", "build", *target]
        host = [
            "./isaacsim-cli.sh",
            "run",
            *target,
            "--",
            "--ui-backend",
            "web",
            "--renderer",
            "full.rtx",
            "--presentation",
            "http",
            "--content-writes",
            "--port",
            "0",
            "--scene",
            str(scene),
        ]
        # A failed edit can leave a paused world and turn subsequent tests into unrelated failures.
        # Share only the prepared dependencies. Each file starts with an untouched falling cube.
        for index, file in enumerate(files):
            shutil.copyfile(_SCENE, scene)
            status = _run(host, [*node, str(file)], build if index == 0 else None)
            if _interrupted:
                return 128 + _interrupted
            if status:
                return status
        return 0


def _entrypoint() -> int:
    """Report launcher failures without blocking on a full CI log pipe.

    Returns:
        Launcher status, or one on a supervision failure.
    """
    try:
        return main()
    except (OSError, RuntimeError) as error:
        # CI can merge stderr and stdout. Even an uncaught traceback could hang after cleanup.
        try:
            _forward(f"Viewer browser tests: {error}\n".encode(), descriptor=2)
        except OSError:
            pass
        return 1


if __name__ == "__main__":
    raise SystemExit(_entrypoint())
