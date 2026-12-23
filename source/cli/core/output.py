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

"""Example build output, test reports, and the output context of one examples operation.

This module imports only the standard library, so source launchers can load it before Pixi is available.
"""

from __future__ import annotations

import collections
import contextlib
import os
import re
import shlex
import signal
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
from collections.abc import Iterator
from contextvars import ContextVar
from pathlib import Path
from typing import Any, BinaryIO, TextIO

_ESCAPE = re.compile(r"\x1b(?:\[[0-?]*[ -/]*[@-~]|\][^\x07]*(?:\x07|\x1b\\))")
_DIAGNOSTIC = re.compile(r"\b(?:warning|error|fatal|failed|deprecated)\b", re.IGNORECASE)
_BUILD_STEP = re.compile(r"\[\s*\d+(?:/\d+|%)\]|ninja: no work to do\.")


class BuildOutput:
    """Render setup progress and retain full logs without taking ownership of runtime IO.

    Use as a context manager and finish before launching the example. Setup output is
    retained in a log; ordering between stdout and stderr is approximate.

    Args:
        log_dir: Directory for complete setup logs.
        mode: Output mode, one of ``auto``, ``plain``, or ``verbose``.
        show_steps: Keep stage labels and build-step messages visible after setup.

    Raises:
        ValueError: If the output mode is unknown.
    """

    def __init__(self, log_dir: Path, mode: str = "auto", *, show_steps: bool = False) -> None:
        if mode not in {"auto", "plain", "verbose"}:
            raise ValueError(f"Unknown build output mode: {mode}")
        self.log_dir = Path(log_dir)
        self.mode = mode
        self.show_steps = show_steps
        self.log_path: Path | None = None
        self._log_announced = False
        self._log: BinaryIO | None = None
        self._stderr = sys.stderr
        self._stdout = sys.stdout
        self._live: Any = None
        self._console: Any = None
        self._spinner: Any = None
        self._transient = (
            mode == "auto"
            and self._stderr.isatty()
            and os.environ.get("TERM", "" if os.name != "nt" else "windows") not in {"", "dumb"}
            and "NO_COLOR" not in os.environ
            and not os.environ.get("CI")
            and self._supports_cursor_controls(self._stderr)
        )
        if self._transient:
            try:
                from rich.console import Console
                from rich.spinner import Spinner
            except ModuleNotFoundError as error:
                if error.name != "rich":
                    raise
                # Python without site packages, such as python -S, has no Rich.
                self._transient = False
            else:
                self._console = Console(file=self._stderr, highlight=False, markup=False)
                try:
                    "⠋".encode(self._stderr.encoding or "utf-8")
                    spinner = "dots"
                except UnicodeEncodeError:
                    spinner = "line"
                self._spinner = Spinner(spinner, style="cyan")
        self._width = 0
        self._message = "Preparing examples"
        self._started = time.monotonic()
        self._last_update = 0.0
        self._tail: collections.deque[str] = collections.deque(maxlen=40)
        self._pending = [b"", b""]
        self._warning_context = [0, 0]
        self._failed = False
        self._finished = False
        self._lock = threading.RLock()
        self._stop_ticker = threading.Event()
        self._ticker: threading.Thread | None = None
        self._signal_active = False
        self._previous_signal: object = None

    def __enter__(self) -> BuildOutput:
        """Exit with status 128 plus the signal number on SIGTERM in the main thread."""
        if (
            threading.current_thread() is threading.main_thread()
            and not self._signal_active
            and signal.getsignal(signal.SIGTERM) != signal.SIG_IGN
        ):
            self._previous_signal = signal.signal(signal.SIGTERM, self._terminate)
            self._signal_active = True
        return self

    @staticmethod
    def _terminate(signum: int, frame: object) -> None:
        raise SystemExit(128 + signum)

    def __exit__(self, exception_type: object, exception: object, traceback: object) -> None:
        """Report an interrupted or failed setup, then stop progress and restore the SIGTERM handler."""
        if exception is not None and not self._failed and self.log_path is not None:
            self._failure(
                "Setup interrupted" if isinstance(exception, (KeyboardInterrupt, SystemExit)) else "Setup failed"
            )
        self.finish()

    @staticmethod
    def _supports_cursor_controls(stream: TextIO) -> bool:
        if os.name != "nt":
            return True
        # Use an existing Windows VT mode, without changing shared console state.
        import ctypes
        import msvcrt

        try:
            mode = ctypes.c_ulong()
            console = ctypes.WinDLL("kernel32", use_last_error=True).GetConsoleMode
            console.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_ulong)]
            console.restype = ctypes.c_int
            handle = msvcrt.get_osfhandle(stream.fileno())
            return bool(console(handle, ctypes.byref(mode)) and mode.value & 0x0004)
        except (AttributeError, OSError, ValueError):
            return False

    @staticmethod
    def _clean(message: str) -> str:
        message = _ESCAPE.sub("", message)
        return "".join(character if character.isprintable() else " " for character in message)

    def _terminal_width(self) -> int:
        try:
            return os.get_terminal_size(self._stderr.fileno()).columns or 80
        except (AttributeError, OSError, ValueError):
            return 80

    def _clear(self) -> None:
        with self._lock:
            if self._live is not None:
                # After terminal reflow, stop transient updates rather than guessing
                # which additional rows belonged to the previous display.
                if self._terminal_width() < self._width:
                    self._transient = False
                self._live.stop()
                self._live = None

    def _durable(self, message: str) -> None:
        with self._lock:
            self._clear()
            message = self._clean(message)
            if self._console is not None:
                style = "dim" if message.startswith(("Setup log:", "Full setup log:")) else None
                if _DIAGNOSTIC.search(message):
                    style = "yellow" if "warn" in message.lower() else "red"
                self._console.print(message, style=style, soft_wrap=True)
            else:
                self._stderr.write(message + "\n")
                self._stderr.flush()

    def _refresh_rich(self, elapsed: float) -> bool:
        """Draw one row, switching to plain output if the terminal shrinks."""
        from rich.live import Live
        from rich.table import Table
        from rich.text import Text

        width = self._terminal_width()
        if self._live is not None and width < self._width:
            self._clear()
            return False
        self._width = width
        self._console.width = max(1, width - 1)
        table = Table.grid(padding=(0, 1), expand=True)
        table.width = max(1, min(width - 1, 96))
        table.add_column(width=1, no_wrap=True)
        table.add_column(ratio=1, no_wrap=True, overflow="ellipsis")
        if width >= 32:
            table.add_column(justify="right", no_wrap=True)
        action, _, detail = self._message.partition(" ")
        action = {
            "Build": "Building",
            "Configure": "Configuring",
            "Check": "Checking",
            "Prepare": "Preparing",
        }.get(action, action)
        description = Text(no_wrap=True, overflow="ellipsis")
        description.append(action, style="bold")
        if detail:
            description.append("  " + detail, style="dim")
        cells = [self._spinner, description]
        if width >= 32:
            cells.append(Text(f"{elapsed:.1f}s", style="dim"))
        table.add_row(*cells)
        if self._live is None:
            self._live = Live(
                table,
                console=self._console,
                transient=True,
                auto_refresh=False,
                redirect_stdout=False,
                redirect_stderr=False,
                vertical_overflow="crop",
            )
            self._live.start(refresh=True)
        else:
            self._live.update(table, refresh=True)
        return True

    def stage(self, message: str) -> None:
        """Show the current setup stage on stderr; do nothing after finishing.

        Args:
            message: Stage label to display.
        """
        with self._lock:
            if self._finished:
                return
            if self._ticker is None:
                self._ticker = threading.Thread(target=self._tick, name="example-setup-progress", daemon=True)
                self._ticker.start()
            self._message = self._clean(message)
            if self._log is not None:
                self._log.write(("\n# " + self._message + "\n").encode("utf-8"))
            self._started = time.monotonic()
            self._last_update = self._started
            if self.show_steps or self.mode == "verbose":
                self._durable(self._message)
            if self._transient:
                self._last_update = 0.0
                self._refresh()

    def _tick(self) -> None:
        while not self._stop_ticker.wait(0.1):
            try:
                self._refresh()
            except (OSError, ValueError):
                return

    def _refresh(self) -> None:
        with self._lock:
            if self._finished or self._failed:
                return
            now = time.monotonic()
            interval = 0.1 if self._transient else 30.0
            if now - self._last_update < interval:
                return
            elapsed = now - self._started
            if self._transient and self._refresh_rich(elapsed):
                self._last_update = now
                return
            self._clear()
            message = f"{self._message} ({int(elapsed)}s)"
            self._durable(message)
            self._last_update = now

    def _open_log(self) -> None:
        if self._log is not None:
            return
        self.log_dir.mkdir(parents=True, exist_ok=True)
        descriptor, name = tempfile.mkstemp(prefix="setup-", suffix=".log", dir=self.log_dir)
        self.log_path = Path(name)
        self._log = os.fdopen(descriptor, "wb", buffering=0)
        self._log.write(("# " + self._message + "\n").encode("utf-8"))
        if self.mode == "verbose":
            self._announce_log()

    def _announce_log(self) -> None:
        if self.log_path is not None and not self._log_announced:
            self._durable(f"Setup log: {self.log_path}")
            self._log_announced = True

    def diagnostic(self, message: str) -> None:
        """Save and display a setup diagnostic and its log location.

        Args:
            message: Diagnostic text, including any continuation lines.

        Raises:
            OSError: If the log cannot be created or written.
            RuntimeError: If the setup log is not open.
        """
        self._open_log()
        if self._log is None:
            raise RuntimeError("Setup log is not open")
        self._log.write(message.encode("utf-8"))
        self._announce_log()
        for line in message.splitlines():
            self._durable(line)

    @staticmethod
    def _tee(stream: TextIO, data: bytes) -> None:
        binary = getattr(stream, "buffer", None)
        if binary is not None:
            binary.write(data)
            binary.flush()
        else:
            stream.write(data.decode("utf-8", errors="replace"))
            stream.flush()

    def _line(self, index: int, line: bytes) -> None:
        message = self._clean(line.decode("utf-8", errors="replace").rstrip("\r\n"))
        self._tail.append(message)
        if self.mode == "verbose":
            return
        if _DIAGNOSTIC.search(message):
            self._warning_context[index] = 20
        elif message.startswith("-- ") or _BUILD_STEP.match(message):
            self._warning_context[index] = 0
        if self._warning_context[index]:
            self._announce_log()
            self._durable(message)
            self._warning_context[index] -= 1
        elif self.show_steps and _BUILD_STEP.match(message):
            self._durable("  " + message)

    def _consume(self, index: int, data: bytes) -> None:
        if self.mode == "verbose":
            self._tee(self._stdout if index == 0 else self._stderr, data)
        pending = self._pending[index] + data
        while b"\n" in pending or len(pending) >= 16384:
            newline = pending.find(b"\n")
            end = newline + 1 if 0 <= newline < 16384 else 16384
            self._line(index, pending[:end])
            pending = pending[end:]
        self._pending[index] = pending

    @staticmethod
    def _stop(process: subprocess.Popen[bytes], *, interrupted: bool) -> None:
        """Reap our direct child, allowing terminal interruption to finish first."""
        if interrupted:
            try:
                process.wait(timeout=0.25)
                return
            except subprocess.TimeoutExpired:
                pass
        if process.poll() is not None:
            return
        process.terminate()
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=2)

    def fail(self, message: str) -> bool:
        """Retain a setup validation error and show its log before runtime handoff.

        Args:
            message: Diagnostic describing the failed setup validation.

        Returns:
            Whether a new setup failure was reported.
        """
        if self._finished or self._failed or self._log is None:
            return False
        try:
            self._log.write((message + "\n").encode("utf-8"))
        except OSError:
            # Preserve the original diagnostic if logging itself failed.
            return False
        self._failure(message)
        return True

    def _failure(self, message: str) -> None:
        self._failed = True
        self._durable(message)
        if self.mode != "verbose":
            for line in self._tail:
                self._durable(line[:500] + (" ... [see full log]" if len(line) > 500 else ""))
        if self.log_path is not None:
            self._durable(f"Full setup log: {self.log_path}")

    def run(self, command: list[str], cwd: Path, env: dict[str, str]) -> int:
        """Run a setup command with inherited stdin and retained output.

        Args:
            command: Executable and arguments to launch.
            cwd: Working directory for the command.
            env: Complete environment for the command.

        Returns:
            Child exit status, negative for termination by signal on POSIX.

        Raises:
            RuntimeError: If setup has finished or its log is not open.
            OSError: If the command cannot start or setup output cannot be saved.
        """
        if self._finished:
            raise RuntimeError("BuildOutput is already finished")
        self._open_log()
        if self._log is None:
            raise RuntimeError("Setup log is not open")
        self._log.write((f"\n# cwd: {cwd}\n$ " + shlex.join(command) + "\n").encode("utf-8"))
        self._tail.clear()
        self._warning_context = [0, 0]
        self._pending = [b"", b""]
        cancelled: int | None = None
        defer_cancellation = True

        def record_cancellation(signum: int, frame: object) -> None:
            nonlocal cancelled
            if cancelled is None:
                cancelled = signum
                if not defer_cancellation:
                    raise_cancellation()

        def raise_cancellation() -> None:
            if cancelled == signal.SIGINT:
                raise KeyboardInterrupt
            if cancelled is not None:
                raise SystemExit(128 + cancelled)

        with contextlib.ExitStack() as resources:
            capture_dir = Path(resources.enter_context(tempfile.TemporaryDirectory(prefix="example-setup-")))
            stdout = resources.enter_context((capture_dir / "stdout").open("wb"))
            stderr = resources.enter_context((capture_dir / "stderr").open("wb"))
            readers = [resources.enter_context((capture_dir / name).open("rb")) for name in ("stdout", "stderr")]

            def drain(*, log_only: bool = False) -> None:
                nonlocal defer_cancellation
                for index, capture in enumerate(readers):
                    remaining = os.fstat(capture.fileno()).st_size - capture.tell()
                    while remaining > 0:
                        # Keep the capture position and log in sync across cancellation.
                        # Deliver pending signals before touching a potentially blocked terminal.
                        defer_cancellation = True
                        data = capture.read(min(65536, remaining))
                        if data:
                            self._log.write(data)
                        if not log_only:
                            defer_cancellation = False
                            raise_cancellation()
                        if not data:
                            break
                        remaining -= len(data)
                        if not log_only:
                            self._consume(index, data)

            process = None
            waiter: threading.Thread | None = None
            completed = threading.Event()
            wait_failure: BaseException | None = None
            failure: BaseException | None = None
            previous_handlers = {}
            cleanup_timeout = False

            def wait_for_exit(child: subprocess.Popen[bytes]) -> None:
                nonlocal wait_failure
                try:
                    child.wait()
                except BaseException as error:
                    wait_failure = error
                finally:
                    completed.set()

            try:
                # Record cancellation through spawn and cleanup; raising inside Popen
                # can lose the child before its handle has been assigned to us.
                if threading.current_thread() is threading.main_thread():
                    for sig in (signal.SIGINT, signal.SIGTERM):
                        if signal.getsignal(sig) != signal.SIG_IGN:
                            previous_handlers[sig] = signal.signal(sig, record_cancellation)
                process = subprocess.Popen(
                    command,
                    cwd=cwd,
                    env=env,
                    stdout=stdout,
                    stderr=stderr,
                )
                # A blocking wait wakes immediately on exit. Keep periodic output
                # draining without adding a polling interval to short commands.
                waiter = threading.Thread(
                    target=wait_for_exit,
                    args=(process,),
                    name="example-setup-wait",
                    daemon=True,
                )
                waiter.start()
                defer_cancellation = False
                raise_cancellation()
                while not completed.wait(0.1):
                    drain()
                if wait_failure is not None:
                    raise wait_failure
                drain()
            except BaseException as error:
                failure = error
                defer_cancellation = True
                if process is not None:
                    try:
                        self._stop(process, interrupted=isinstance(error, KeyboardInterrupt))
                    except subprocess.TimeoutExpired:
                        cleanup_timeout = True
            finally:
                # Cleanup has already reaped the child or reported its bounded
                # timeout. Never turn an unkillable child into an unbounded join.
                if waiter is not None and waiter.ident is not None:
                    waiter.join(timeout=0.1)
                for sig, handler in previous_handlers.items():
                    signal.signal(sig, handler)
            # Cleanup owns only the child, not slow log files or terminal consumers.
            if failure is not None:
                drain(log_only=True)
            for index, pending in enumerate(self._pending):
                if pending:
                    self._line(index, pending)
            self._pending = [b"", b""]
            if process is None or process.returncode != 0:
                self._clear()
            if failure is not None:
                message = (
                    "Setup interrupted" if isinstance(failure, (KeyboardInterrupt, SystemExit)) else "Setup failed"
                )
                if cleanup_timeout:
                    message += f"; setup process {process.pid} did not exit after being killed"
                self._failure(message)
                raise failure
            if cancelled is not None:
                self._failure("Setup interrupted")
                raise_cancellation()
            if process.returncode:
                self._failure(f"Setup command failed (exit {process.returncode}): {shlex.join(command)}")
            return process.returncode

    def built(self, label: str, *, running: bool = False) -> None:
        """Finish setup and print a completion message on stdout.

        Args:
            label: Example or selection that finished building.
            running: Whether the example will run next.
        """
        self.finish()
        message = f"Built {label}"
        if self._console is not None and self._stdout.isatty():
            from rich.console import Console
            from rich.text import Text

            try:
                "✓ ·".encode(self._stdout.encoding or "utf-8")
                mark, separator = "✓ ", " · "
            except UnicodeEncodeError:
                mark, separator = "[OK] ", " - "
            text = Text.assemble((mark, "green"), message)
            if running:
                text.append(separator + "Running example")
            Console(file=self._stdout, highlight=False, markup=False).print(text, soft_wrap=True)
        else:
            print(
                message + (" - Running example" if running else ""),
                file=self._stdout,
                flush=True,
            )

    def finish(self) -> None:
        """Stop progress and close the setup log before runtime; safe to repeat."""
        if self._signal_active:
            signal.signal(signal.SIGTERM, self._previous_signal)
            self._signal_active = False
        with self._lock:
            self._finished = True
        self._stop_ticker.set()
        if self._ticker is not None:
            self._ticker.join()
        self._clear()
        if self._log is not None:
            self._log.close()
            self._log = None


class _JUnitReport:
    """Write incremental JUnit results and show elapsed time for each operation."""

    def __init__(self, path: Path | None, suite: str = "examples") -> None:
        self._lock = threading.RLock()
        self.path = path
        self.suite = ET.Element("testsuite", name=suite)
        self._write()

    def _write(self) -> None:
        """Replace the report atomically so completed results survive interrupted runs."""
        if self.path is None:
            return
        cases = list(self.suite)
        self.suite.set("tests", str(len(cases)))
        for tag in ("failure", "error", "skipped"):
            self.suite.set(
                "failures" if tag == "failure" else "errors" if tag == "error" else tag,
                str(sum(case.find(tag) is not None for case in cases)),
            )
        self.suite.set("time", f"{sum(float(case.get('time', '0')) for case in cases):.6f}")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=self.path.parent) as staging:
            temporary = Path(staging) / "report.xml"
            ET.ElementTree(self.suite).write(temporary, encoding="utf-8", xml_declaration=True)
            temporary.replace(self.path)

    @contextlib.contextmanager
    def case(self, classname: str, name: str, output: _BufferedOutput | None = None) -> Iterator[None]:
        """Measure an operation, publishing its progress and any failure."""
        with self._lock:
            case = ET.SubElement(self.suite, "testcase", classname=classname, name=name, time="0")
            unfinished = ET.SubElement(case, "error", message="Interrupted before completion")
            self._write()
        started = time.perf_counter()
        if output is None:
            print(f"Starting {classname}:{name}", flush=True)
        else:
            output.announce(f"Starting {classname}:{name}")
        status = "passed"
        try:
            yield
        except BaseException as error:
            status = "failed"
            message = re.sub(r"[\x00-\x08\x0b\x0c\x0e-\x1f]", "", str(error))
            with self._lock:
                returncode = getattr(error, "returncode", None)
                if returncode is not None:
                    case.set("process_exit_code", str(returncode))
                ET.SubElement(case, "failure", message=message).text = message
            raise
        finally:
            elapsed = time.perf_counter() - started
            with self._lock:
                case.remove(unfinished)
                case.set("time", f"{elapsed:.6f}")
                self._write()
            if output is None:
                print(
                    f"Finished {classname}:{name}: {status} ({elapsed:.2f}s)",
                    flush=True,
                )
            else:
                output.print(f"Finished {classname}:{name}: {status} ({elapsed:.2f}s)")

    def skip(self, classname: str, name: str, reason: str) -> None:
        """Publish a skipped test."""
        case = ET.SubElement(self.suite, "testcase", classname=classname, name=name, time="0")
        ET.SubElement(case, "skipped", message=reason)
        self._write()


class _BufferedOutput:
    """Hold one test's console output so that it prints as a single block, in order, when the test finishes."""

    _lock = threading.Lock()

    def __init__(self) -> None:
        self._parts: list[tuple[TextIO | None, str]] = []

    def print(self, text: str = "", *, file: TextIO | None = None, end: str = "\n") -> None:
        """Record text for the standard output stream, or for ``file`` when given."""
        self._parts.append((file, text + end))

    def announce(self, text: str) -> None:
        """Write one line to standard output immediately, so a long test shows progress before its block."""
        with self._lock:
            sys.stdout.write(text + "\n")
            sys.stdout.flush()

    def flush(self) -> None:
        """Write the recorded text in order, without interleaving with other flushed blocks."""
        with self._lock:
            for stream, text in self._parts:
                (sys.stdout if stream is None else stream).write(text)
            sys.stdout.flush()
            sys.stderr.flush()
        self._parts.clear()


_BUILD_OUTPUT: ContextVar[Any] = ContextVar("example_build_output", default=None)


def _report_build_stage(message: str) -> None:
    """Report launcher setup without changing output for direct API consumers."""
    output = _BUILD_OUTPUT.get()
    if output is None:
        print(message, flush=True)
    else:
        output.stage(message)
