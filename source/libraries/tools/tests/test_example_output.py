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

"""Exercise launcher setup output with bounded real subprocesses and terminals."""

from __future__ import annotations

import importlib.util
import json
import os
import re
import select
import shutil
import signal
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest
from pathlib import Path

CLI_DIRECTORY = Path(__file__).resolve().parents[3] / "cli"
PRELUDE = """
import os, runpy, sys, time
from pathlib import Path
runpy.run_path(str(Path(sys.argv[1]) / '_run.py'))['load_package']()
from isaacsim_cli.core.output import BuildOutput
root = Path(sys.argv[2])
"""


def _terminal_lines(data: bytes) -> list[str]:
    """Replay the small ANSI subset used by the single-row live display.

    Args:
        data: Captured terminal output.

    Returns:
        Visible terminal rows after replaying cursor updates.
    """
    rows = [[]]
    row = column = 0
    for part in re.split(r"(\x1b\[[0-?]*[ -/]*[@-~])", data.decode("utf-8")):
        if part.startswith("\x1b["):
            if part.endswith("A"):
                row = max(0, row - int(part[2:-1] or "1"))
            elif part == "\x1b[2K":
                rows[row] = []
            continue
        for character in part:
            if character == "\r":
                column = 0
            elif character == "\n":
                row += 1
                column = 0
                if row == len(rows):
                    rows.append([])
            else:
                while len(rows[row]) <= column:
                    rows[row].append(" ")
                rows[row][column] = character
                column += 1
    return ["".join(line).rstrip() for line in rows if "".join(line).strip()]


class BuildOutputTests(unittest.TestCase):
    """Check log retention and setup-to-runtime ownership using real children."""

    def setUp(self) -> None:
        """Give each invocation a private log directory."""
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)

    def command(self, body: str) -> list[str]:
        """Construct a standalone Python fixture.

        Args:
            body: Python statements executed by the fixture.

        Returns:
            Fixture executable and arguments.
        """
        return [
            sys.executable,
            *(["-S"] if sys.flags.no_site else []),
            "-B",
            "-u",
            "-c",
            PRELUDE + textwrap.dedent(body),
            str(CLI_DIRECTORY),
            str(self.root),
        ]

    def run_fixture(self, body: str, **kwargs: object) -> subprocess.CompletedProcess[bytes]:
        """Bound all fixtures so a pipe regression cannot hang the test suite.

        Args:
            body: Python statements executed by the fixture.
            **kwargs: Additional subprocess.run options.

        Returns:
            Captured fixture process result.
        """
        return subprocess.run(self.command(body), capture_output=True, timeout=12, check=False, **kwargs)

    def logs(self) -> bytes:
        """Read retained log files without depending on their generated names.

        Returns:
            Combined retained setup logs.
        """
        return b"\n".join(path.read_bytes() for path in self.root.rglob("*") if path.is_file())

    def test_direct_catalog_does_not_generate_source_bytecode(self) -> None:
        """Run the docs entrypoint without shell wrappers or bytecode suppression."""
        (self.root / "source" / "examples").mkdir(parents=True)
        cli = self.root / "source" / "cli"
        shutil.copytree(CLI_DIRECTORY / "core", cli / "core", ignore=shutil.ignore_patterns("__pycache__"))
        for name in ("__init__.py", "__main__.py", "_run.py", "main.py"):
            shutil.copy2(CLI_DIRECTORY / name, cli / name)
        libraries = self.root / "source" / "libraries"
        libraries.mkdir()
        shutil.copy2(CLI_DIRECTORY.parent / "libraries/VERSION", libraries / "VERSION")
        catalog = self.root / "libraries.json"
        catalog.write_text(json.dumps({"schema_version": 1, "release_version": "test", "distributions": []}))
        environment = os.environ.copy()
        environment.pop("PYTHONDONTWRITEBYTECODE", None)
        result = subprocess.run(
            [
                sys.executable,
                str(cli / "_run.py"),
                "catalog",
                "--library-catalog",
                str(catalog),
                "--output",
                str(self.root / "examples.json"),
            ],
            env=environment,
            capture_output=True,
            timeout=12,
            check=False,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse(list(cli.rglob("__pycache__")))

    def test_command_exit_wakes_output_drain_without_sleeping(self) -> None:
        """Finish on the blocking wait notification and retain the command's final output."""
        result = self.run_fixture("""
            import threading
            from unittest import mock
            import isaacsim_cli.core.output as module
            waits = []
            class Process:
                def __init__(self, command, *, cwd, env, stdout, stderr):
                    self.stdout = stdout
                    self.returncode = None
                def wait(self, timeout=None):
                    assert timeout is None, 'The exit waiter must block rather than poll'
                    waits.append(threading.current_thread().name)
                    self.stdout.write(b'final command output\\n')
                    self.stdout.flush()
                    self.returncode = 0
                    return 0
                def poll(self):
                    return self.returncode
                def terminate(self):
                    raise AssertionError('A successful command must not be terminated')
            with mock.patch.object(module.subprocess, 'Popen', Process), mock.patch.object(
                module.time, 'sleep', side_effect=AssertionError('Command completion must not poll with sleep')
            ):
                with BuildOutput(root, mode='plain') as output:
                    assert output.run(['fixture'], root, os.environ.copy()) == 0
            assert waits == ['example-setup-wait'], waits
            assert not any(thread.name == 'example-setup-wait' for thread in threading.enumerate())
        """)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(b"final command output", self.logs())

    def test_waiter_error_stops_child_and_reaches_owner(self) -> None:
        """Propagate an exit-wait failure after cleaning up the still-running command."""
        result = self.run_fixture("""
            import threading
            from unittest import mock
            import isaacsim_cli.core.output as module
            real_popen = module.subprocess.Popen
            children = []
            def capture(*args, **kwargs):
                process = real_popen(*args, **kwargs)
                children.append(process)
                original_wait = process.wait
                def wait(timeout=None):
                    if threading.current_thread().name == 'example-setup-wait':
                        raise OSError('exit wait failed')
                    return original_wait(timeout=timeout)
                process.wait = wait
                return process
            try:
                with mock.patch.object(module.subprocess, 'Popen', side_effect=capture):
                    try:
                        with BuildOutput(root, mode='plain') as output:
                            output.run([sys.executable, '-c', 'import time; time.sleep(30)'],
                                root, os.environ.copy())
                    except OSError as error:
                        assert str(error) == 'exit wait failed', error
                    else:
                        raise AssertionError('The waiter failure did not reach the owner')
                assert children[0].poll() is not None, 'The failed wait left its command running'
                assert not any(thread.name == 'example-setup-wait' for thread in threading.enumerate())
            finally:
                for process in children:
                    if process.poll() is None:
                        process.kill()
                    process.wait(timeout=3)
        """)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_success_keeps_complete_logs_and_durable_warning(self) -> None:
        """Hide routine setup lines while preserving actionable diagnostics."""
        result = self.run_fixture("""
            with BuildOutput(root, mode='plain') as output:
                output.stage('Configure fixture')
                code = output.run([sys.executable, '-c',
                    "import sys; print('ordinary build detail'); "
                    "print('CMake Warning: use a newer compiler', file=sys.stderr); "
                    "print(file=sys.stderr); print('  Set COMPILER_PATH to fix this.', file=sys.stderr)"],
                    root, os.environ.copy())
            print('RUNTIME', flush=True)
            sys.exit(code)
        """)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, ("RUNTIME" + os.linesep).encode())
        self.assertIn(b"Warning: use a newer compiler", result.stderr)
        self.assertIn(b"Set COMPILER_PATH to fix this.", result.stderr)
        self.assertNotIn(b"ordinary build detail", result.stderr)
        self.assertNotIn(b"\x1b", result.stderr)
        self.assertIn(b"ordinary build detail", self.logs())
        self.assertIn(b"Warning: use a newer compiler", self.logs())

    def test_build_steps_are_visible_only_when_requested(self) -> None:
        """Show useful compiler steps and cached builds without dumping configure chatter."""
        for mode in ("auto", "plain", "verbose"):
            for show_steps in (False, True):
                with self.subTest(mode=mode, show_steps=show_steps):
                    result = self.run_fixture(f"""
                        with BuildOutput(root, mode={mode!r}, show_steps={show_steps!r}) as output:
                            output.stage('Build fixture')
                            code = output.run([sys.executable, '-c',
                                "print('[1/2] Building CXX object fixture.o'); "
                                "print('[100%] Linking executable fixture'); "
                                "print('ninja: no work to do.'); print('-- Hidden configure detail')"],
                                root, os.environ.copy())
                            output.built('fixture')
                        sys.exit(code)
                    """)
                    self.assertEqual(result.returncode, 0, result.stderr)
                    combined = result.stdout + result.stderr
                    for step in (b"[1/2]", b"[100%]", b"ninja: no work to do."):
                        self.assertEqual(step in combined, show_steps or mode == "verbose")
                    self.assertEqual(b"Build fixture" in combined, show_steps or mode == "verbose")
                    self.assertEqual(b"Hidden configure detail" in combined, mode == "verbose")
                    self.assertIn(b"Hidden configure detail", self.logs())
                    self.assertNotIn(b"\x1b", combined)

    def test_failure_reports_tail_and_retained_log(self) -> None:
        """A failing build exposes its useful tail and original exit code."""
        result = self.run_fixture("""
            with BuildOutput(root, mode='plain') as output:
                output.stage('Compile fixture')
                code = output.run([sys.executable, '-c',
                    "import sys; print('compiler context'); "
                    "print('fatal error: missing header',file=sys.stderr); sys.exit(17)"],
                    root, os.environ.copy())
            sys.exit(code)
        """)
        self.assertEqual(result.returncode, 17, result.stderr)
        self.assertIn(b"missing header", result.stderr)
        self.assertIn(str(self.root).encode(), result.stderr)
        self.assertIn(b"compiler context", self.logs())

    def test_windows_toolchain_warnings_are_durable_and_logged(self) -> None:
        """Keep in-process MSVC fallback warnings out of the transient row."""
        result = self.run_fixture("""
            import runpy
            from isaacsim_cli.core import build, output as output_context
            from unittest import mock
            def initialize():
                print('Warning: MSVC fallback selected')
            with BuildOutput(root, mode='plain') as output:
                token = output_context._BUILD_OUTPUT.set(output)
                try:
                    with mock.patch.object(sys, 'platform', 'win32'), mock.patch.object(
                        runpy, 'run_path', return_value={'ensure_windows_msvc_environment': initialize}
                    ):
                        build._initialize_windows_native_toolchain()
                finally:
                    output_context._BUILD_OUTPUT.reset(token)
            print('runtime')
        """)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, ("runtime" + os.linesep).encode())
        self.assertIn(b"Warning: MSVC fallback selected", result.stderr)
        self.assertIn(b"Warning: MSVC fallback selected", self.logs())

    def test_verbose_exposes_full_setup_output(self) -> None:
        """Verbose users can inspect every build line without cursor controls."""
        result = self.run_fixture("""
            with BuildOutput(root, mode='verbose') as output:
                code = output.run([sys.executable, '-c', "print('verbose build detail')"], root, os.environ.copy())
            sys.exit(code)
        """)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(b"verbose build detail", result.stdout + result.stderr)
        self.assertNotIn(b"\x1b", result.stdout + result.stderr)
        self.assertIn(b"verbose build detail", self.logs())

    def test_noop_finish_is_idempotent(self) -> None:
        """Cached or Python-only work can finish without starting a child."""
        result = self.run_fixture("""
            with BuildOutput(root) as output:
                output.stage('Already built')
                output.finish()
                output.finish()
            print('runtime')
        """)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, ("runtime" + os.linesep).encode())
        self.assertEqual(result.stderr, b"")

    def test_compact_checks_report_only_slow_progress(self) -> None:
        """Keep quick checks quiet and retain the existing slow-check heartbeat."""
        result = self.run_fixture("""
            from unittest.mock import patch
            with BuildOutput(root, mode='plain') as output:
                with patch('isaacsim_cli.core.output.threading.Thread'), patch('isaacsim_cli.core.output.time.monotonic', return_value=100) as clock:
                    output.stage('Check fixture')
                    clock.return_value = 129
                    output._refresh()
                    clock.return_value = 130
                    output._refresh()
                    clock.return_value = 131
                    output._refresh()
        """)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stderr.strip(), b"Check fixture (30s)")

    def test_large_unterminated_output_does_not_deadlock(self) -> None:
        """Drain both setup streams even when neither contains a newline."""
        result = self.run_fixture("""
            with BuildOutput(root, mode='plain') as output:
                code = output.run([sys.executable, '-c',
                    "import os; os.write(1,b'A'*131072); os.write(2,b'B'*131072)"], root, os.environ.copy())
            sys.exit(code)
        """)
        self.assertEqual(result.returncode, 0, result.stderr[-1000:])
        logs = self.logs()
        self.assertIn(b"A" * 131072, logs)
        self.assertIn(b"B" * 131072, logs)

    def test_main_finishes_setup_before_runtime_and_preserves_exit(self) -> None:
        """Exercise the actual CLI transition with synthetic environment metadata."""
        body = """
            from types import SimpleNamespace
            from isaacsim_cli import main
            from isaacsim_cli.core import actions, build, catalog, dependencies, execution, manifest, process
            example = SimpleNamespace(id='fixture', root=root, run=SimpleNamespace(arguments=()),
                requirements=SimpleNamespace(platforms=(), depends=(), cpp_packages=(), python_packages=()),
                build=SimpleNamespace(adapter='none'))
            manifest._load_system_requirements = lambda *args: None
            manifest._validate_python_version = lambda *args: None
            manifest._load_collection = lambda *args, **kwargs: ((example,), ())
            catalog._select_run_example = lambda *args: example
            dependencies._require_python_dependencies = lambda *args, **kwargs: None
            dependencies._require_cpp_dependencies = lambda *args: None
            def compile_example(*args, **kwargs):
                process._run_checked([sys.executable, '-c', "print('private compiler detail')"],
                    root, os.environ.copy())
            build._build_example = compile_example
            build._find_runnable_examples = lambda *args, **kwargs: ['fixture']
            execution._create_run_command = lambda *args, **kwargs: [sys.executable, '-c',
                "import os,sys; os.write(1,b'EXAMPLE'); os.write(2,b'EXAMPLE STDERR'); sys.exit(19)"]
            execution._create_runtime_environment = lambda *args, **kwargs: os.environ.copy()
            def in_process(implementation, request, python):
                return actions.execute_request(request, worker_path=implementation / 'source/cli/core/_worker.py',
                    request_path=root / 'request.json')
            main.run_in_checkout = in_process
            argv = ['run', '--installed', '--build-root', str(root / 'build'), 'fixture']
            sys.exit(main.main(argv, _data_root=root, _python=sys.executable))
        """
        result = self.run_fixture(body)
        self.assertEqual(result.returncode, 19, result.stderr)
        self.assertEqual(result.stdout, ("Built fixture - Running example" + os.linesep).encode() + b"EXAMPLE")
        self.assertTrue(result.stderr.endswith(b"EXAMPLE STDERR"), result.stderr)
        self.assertNotIn(b"private compiler detail", result.stdout + result.stderr)
        self.assertIn(b"private compiler detail", self.logs())
        self.assertNotIn(b"Setup log:", result.stderr)
        self.assertNotIn(b"Run fixture:", result.stderr)
        no_build = self.run_fixture(body.replace("'run', '--installed'", "'run', '--no-build', '--installed'"))
        self.assertEqual(no_build.returncode, 19, no_build.stderr)
        self.assertEqual(no_build.stdout, b"EXAMPLE")
        self.assertNotIn(b"private compiler detail", no_build.stderr)
        verbose = self.run_fixture(body.replace("'--installed',", "'--installed', '--verbose',"))
        self.assertEqual(verbose.returncode, 19, verbose.stderr)
        self.assertIn(b"Setup log:", verbose.stderr)
        self.assertIn(b"Run fixture:", verbose.stderr)
        self.assertIn(b"private compiler detail", verbose.stdout)

    @unittest.skipIf(os.name == "nt" or importlib.util.find_spec("rich") is None, "Requires Rich and POSIX PTYs")
    def test_rich_display_clears_only_owned_row_and_restores_cursor(self) -> None:
        """Exercise real Rich rendering, diagnostics, cancellation, and clean handoff."""
        import fcntl
        import pty
        import struct
        import termios

        for interrupt, warning, show_steps in (
            (False, False, False),
            (True, False, False),
            (False, True, False),
            (False, False, True),
        ):
            with self.subTest(interrupt=interrupt, warning=warning, show_steps=show_steps):
                master, slave = pty.openpty()
                try:
                    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", 24, 80, 0, 0))
                    environment = {key: value for key, value in os.environ.items() if key not in {"NO_COLOR", "CI"}}
                    environment["TERM"] = "xterm-256color"
                    body = (
                        """
                        sys.stderr.write('PREEXISTING\\n'); sys.stderr.flush()
                        before = (sys.stdout, sys.stderr)
                        try:
                            with BuildOutput(root, show_steps=SHOW_STEPS) as output:
                                output.stage('Build hello_world.cpp')
                                assert output._live is not None
                                assert before == (sys.stdout, sys.stderr)
                                time.sleep(.25)
                                WARNING
                                INTERRUPT
                                output.built('hello_world.cpp', running=True)
                        except KeyboardInterrupt:
                            pass
                        assert output._ticker is None or not output._ticker.is_alive()
                        assert before == (sys.stdout, sys.stderr)
                        sys.stderr.write('RUNTIME\\n'); sys.stderr.flush()
                    """.replace("SHOW_STEPS", repr(show_steps))
                        .replace("INTERRUPT", "raise KeyboardInterrupt" if interrupt else "pass")
                        .replace("WARNING", "output.diagnostic('Warning: keep this diagnostic')" if warning else "pass")
                    )
                    result = subprocess.run(
                        self.command(body),
                        stdout=slave,
                        stderr=slave,
                        env=environment,
                        timeout=8,
                    )
                    os.close(slave)
                    slave = -1
                    terminal = b""
                    while True:
                        try:
                            chunk = os.read(master, 8192)
                        except OSError:
                            break
                        if not chunk:
                            break
                        terminal += chunk
                    self.assertEqual(result.returncode, 0, terminal)
                    self.assertIn(b"Building", terminal)
                    self.assertIn(b"hello_world.cpp", terminal)
                    self.assertIn(b"\x1b[?25h", terminal)
                    lines = [line for line in _terminal_lines(terminal) if not line.startswith("Setup log:")]
                    expected = ["PREEXISTING"]
                    if show_steps:
                        expected.append("Build hello_world.cpp")
                    if warning:
                        expected.append("Warning: keep this diagnostic")
                    if not interrupt:
                        expected.append("✓ Built hello_world.cpp · Running example")
                    self.assertEqual(lines, [*expected, "RUNTIME"])
                finally:
                    os.close(master)
                    if slave >= 0:
                        os.close(slave)

    @unittest.skipIf(os.name == "nt", "POSIX pipe readiness and signals")
    def test_runtime_streams_bytes_and_stdin_before_exit(self) -> None:
        """Runtime inherits streams and immediately prompts for interactive input."""
        body = """
            from types import SimpleNamespace
            from isaacsim_cli.core import execution
            with BuildOutput(root, mode='plain') as output:
                output.stage('Build fixture')
                output.run([sys.executable, '-c', "print('hidden setup')"], root, os.environ.copy())
            runtime = ("import os,sys; os.write(1,b'READY\\\\x00\\\\xff'); data=os.read(0,16); "
                "os.write(1,data); os.write(2,b'ERR\\\\r\\\\n\\\\xff'); sys.exit(23)")
            execution._create_run_command = lambda *args, **kwargs: [sys.executable, '-u', '-c', runtime]
            execution._create_runtime_environment = lambda *args, **kwargs: os.environ.copy()
            example = SimpleNamespace(id='fixture', root=root, run=SimpleNamespace(arguments=()),
                requirements=SimpleNamespace(platforms=(), cpp_packages=()))
            sys.exit(execution._run_example(example, root, ()))
        """
        process = subprocess.Popen(
            self.command(body), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE
        )
        self.addCleanup(lambda: process.poll() is None and process.kill())
        received = b""
        while b"READY\x00\xff" not in received:
            readable, _, _ = select.select([process.stdout], [], [], 8)
            self.assertTrue(readable, "Runtime output was buffered before its stdin prompt")
            chunk = os.read(process.stdout.fileno(), 8192)
            self.assertTrue(chunk, received)
            received += chunk
        stdout, stderr = process.communicate(b"answer\n", timeout=8)
        self.assertEqual(process.returncode, 23, stderr)
        self.assertTrue((received + stdout).endswith(b"READY\x00\xffanswer\n"), received + stdout)
        self.assertTrue(stderr.endswith(b"ERR\r\n\xff"), stderr)
        self.assertNotIn(b"hidden setup", received + stdout + stderr)

    @unittest.skipIf(os.name == "nt", "POSIX controlling terminal and foreground group")
    def test_terminal_interrupt_reaches_setup_tree_with_inherited_stdin(self) -> None:
        """Deliver real terminal Ctrl+C to a cooperative build tool and its child."""
        import pty
        import termios

        descendant = textwrap.dedent("""
            import signal, time
            from pathlib import Path
            def interrupt(signum, frame):
                Path('descendant-interrupted').touch()
                raise SystemExit(0)
            signal.signal(signal.SIGINT, interrupt)
            Path('ready').touch()
            time.sleep(5)
        """)
        command = textwrap.dedent("""
            import subprocess, sys
            from pathlib import Path
            line = sys.stdin.readline()
            assert line == 'answer\\n', repr(line)
            Path('stdin-received').write_text(line)
            child = subprocess.Popen([sys.executable, '-c', sys.argv[1]])
            try:
                Path('command-ready').touch()
                child.wait()
            except KeyboardInterrupt:
                assert child.wait(timeout=1) == 0
                Path('command-cleaned-up').touch()
        """)
        body = f"""
            import fcntl, termios
            fcntl.ioctl(0, termios.TIOCSCTTY, 0)
            os.tcsetpgrp(0, os.getpgrp())
            try:
                with BuildOutput(root, mode='plain') as output:
                    output.run([sys.executable, '-c', {command!r}, {descendant!r}], root, os.environ.copy())
            except KeyboardInterrupt:
                sys.exit(130)
        """
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        attributes = termios.tcgetattr(slave)
        attributes[3] |= termios.ISIG | termios.ICANON
        attributes[6][termios.VINTR] = b"\x03"
        termios.tcsetattr(slave, termios.TCSANOW, attributes)
        try:
            process = subprocess.Popen(
                self.command(body),
                stdin=slave,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                start_new_session=True,
            )
        finally:
            os.close(slave)

        def stop_fixture() -> None:
            if process.poll() is None:
                process.kill()
            process.communicate(timeout=7)

        self.addCleanup(stop_fixture)
        os.write(master, b"answer\n")
        deadline = time.monotonic() + 3
        ready_files = [self.root / name for name in ("ready", "command-ready")]
        while not all(path.exists() for path in ready_files) and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(all(path.exists() for path in ready_files), "Setup did not become ready for interruption")
        os.write(master, b"\x03")
        _, stderr = process.communicate(timeout=5)
        self.assertEqual(process.returncode, 130, stderr)
        self.assertEqual((self.root / "stdin-received").read_text(), "answer\n")
        self.assertTrue((self.root / "descendant-interrupted").exists(), stderr)
        self.assertTrue((self.root / "command-cleaned-up").exists(), stderr)

    def test_output_error_stops_immediate_child(self) -> None:
        """A failed output sink still cleans up the immediate setup command."""
        result = self.run_fixture("""
            from unittest import mock
            import isaacsim_cli.core.output as module
            real_popen = module.subprocess.Popen
            children = []
            def capture(*args, **kwargs):
                process = real_popen(*args, **kwargs)
                children.append(process)
                return process
            class BrokenOutput(BuildOutput):
                def _consume(self, index, data):
                    raise OSError('Fixture output sink failed')
            try:
                with mock.patch.object(module.subprocess, 'Popen', side_effect=capture):
                    try:
                        with BrokenOutput(root, mode='plain') as output:
                            output.run([sys.executable, '-u', '-c',
                                "import time; print('ready'); time.sleep(6)"], root, os.environ.copy())
                    except OSError as error:
                        assert str(error) == 'Fixture output sink failed', repr(error)
                    else:
                        raise AssertionError('Expected the output failure')
                assert children[0].poll() is not None, 'Setup child survived output failure'
            finally:
                for process in children:
                    if process.poll() is None:
                        process.kill()
                    process.wait(timeout=3)
        """)
        self.assertEqual(result.returncode, 0, result.stderr)

    @unittest.skipIf(os.name == "nt", "POSIX repeated setup interruption")
    def test_repeated_signals_finish_immediate_child_cleanup(self) -> None:
        """A second request cannot interrupt escalation for a TERM-ignoring child."""
        result = self.run_fixture("""
            import signal, threading
            from unittest import mock
            import isaacsim_cli.core.output as module
            real_popen = module.subprocess.Popen
            children = []
            def capture(*args, **kwargs):
                process = real_popen(*args, **kwargs)
                children.append(process)
                return process
            command = (
                "import signal,time; from pathlib import Path; "
                "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                "Path('ready').touch(); time.sleep(6)"
            )
            def interrupt_twice():
                deadline = time.monotonic() + 3
                while not (root / 'ready').exists():
                    if time.monotonic() >= deadline:
                        return
                    time.sleep(.01)
                os.kill(os.getpid(), signal.SIGINT)
                time.sleep(.1)
                os.kill(os.getpid(), signal.SIGTERM)
            sender = threading.Thread(target=interrupt_twice, daemon=True)
            interrupted = None
            try:
                with mock.patch.object(module.subprocess, 'Popen', side_effect=capture):
                    try:
                        with BuildOutput(root, mode='plain') as output:
                            sender.start()
                            output.run([sys.executable, '-c', command], root, os.environ.copy())
                    except (KeyboardInterrupt, SystemExit) as error:
                        interrupted = error
                sender.join(timeout=3)
                assert (root / 'ready').exists(), 'Setup child did not become ready'
                assert children[0].poll() is not None, 'Setup child survived repeated cancellation'
                assert isinstance(interrupted, KeyboardInterrupt), repr(interrupted)
            finally:
                for process in children:
                    if process.poll() is None:
                        process.kill()
                    process.wait(timeout=3)
        """)
        self.assertEqual(result.returncode, 0, result.stderr)

    @unittest.skipIf(os.name == "nt", "POSIX interruption during subprocess creation")
    def test_spawn_boundary_defers_signal_until_child_is_owned(self) -> None:
        """Keep a cancellation between OS spawn and Popen return from losing the child."""
        result = self.run_fixture("""
            import signal
            from unittest import mock
            import isaacsim_cli.core.output as module
            real_popen = module.subprocess.Popen
            children = []
            def interrupt_spawn(*args, **kwargs):
                process = real_popen(*args, **kwargs)
                children.append(process)
                os.kill(os.getpid(), signal.SIGINT)
                return process
            try:
                with mock.patch.object(module.subprocess, 'Popen', side_effect=interrupt_spawn):
                    try:
                        with BuildOutput(root, mode='plain') as output:
                            output.run([sys.executable, '-c', 'import time; time.sleep(30)'],
                                root, os.environ.copy())
                    except KeyboardInterrupt:
                        pass
                    else:
                        raise AssertionError('Expected cancellation after spawning')
                assert children[0].poll() is not None, 'Spawned setup child escaped cancellation'
            finally:
                for process in children:
                    if process.poll() is None:
                        process.kill()
                    process.wait(timeout=3)
        """)
        self.assertEqual(result.returncode, 0, result.stderr)

    @unittest.skipIf(os.name == "nt", "POSIX setup interruption")
    def test_interrupt_during_log_write_retains_each_chunk_once(self) -> None:
        """Retain the entire capture when SIGINT arrives just before the first chunk is logged."""
        result = self.run_fixture("""
            import signal
            from unittest import mock
            with BuildOutput(root, mode='verbose') as output:
                output._open_log()
                write = output._log.write
                def interrupt_write(data: bytes) -> int:
                    if data.startswith(b'BEGIN'):
                        signal.raise_signal(signal.SIGINT)
                    return write(data)
                with mock.patch.object(output._log, 'write', side_effect=interrupt_write):
                    try:
                        output.run([sys.executable, '-c', "import os; os.write(1, b'BEGIN' + b'x' * 100000)"],
                                   root, os.environ.copy())
                    except KeyboardInterrupt:
                        sys.exit(130)
        """)
        self.assertEqual(result.returncode, 130, result.stderr)
        self.assertEqual(result.stdout, b"")
        logs = self.logs()
        self.assertEqual(logs.count(b"BEGINx"), 1)
        self.assertEqual([len(chunk) for chunk in re.findall(b"x{64,}", logs)], [100000])

    @unittest.skipIf(os.name == "nt", "POSIX interruption of blocked stdout writes")
    def test_verbose_blocked_stdout_still_cancels_setup(self) -> None:
        """Cancel without requiring a verbose-output consumer to resume reading."""
        body = """
            try:
                with BuildOutput(root, mode='verbose') as output:
                    output.run([sys.executable, '-c',
                        "import os,time; from pathlib import Path; "
                        "Path('child.pid').write_text(str(os.getpid())); "
                        "os.write(1,b'x'*300000); Path('output-ready').touch(); time.sleep(6)"], root, os.environ.copy())
            except KeyboardInterrupt:
                sys.exit(130)
        """
        process = subprocess.Popen(self.command(body), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)

        def stop_fixture() -> None:
            if process.poll() is None:
                process.kill()
            process.wait(timeout=3)
            process.stdout.close()

        self.addCleanup(stop_fixture)
        pid_file = self.root / "child.pid"
        deadline = time.monotonic() + 3
        ready_file = self.root / "output-ready"
        while not ready_file.exists() and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(ready_file.exists(), "Setup child did not finish writing its output")
        time.sleep(0.25)
        child_pid = int(pid_file.read_text())
        os.kill(process.pid, signal.SIGINT)
        # Intentionally leave stdout unread, including while waiting for exit.
        self.assertEqual(process.wait(timeout=4), 130)
        with self.assertRaises(ProcessLookupError):
            os.kill(child_pid, 0)
        self.assertIn(b"x" * 300000, self.logs())

    @unittest.skipIf(os.name == "nt", "POSIX interruption with merged blocked output")
    def test_merged_blocked_output_cleans_child_before_diagnostics(self) -> None:
        """Reap the child before waiting for a blocked diagnostic sink to drain."""
        body = """
            try:
                with BuildOutput(root, mode='verbose') as output:
                    output.run([sys.executable, '-c',
                        "import os,time; from pathlib import Path; "
                        "Path('child.pid').write_text(str(os.getpid())); "
                        "os.write(1,b'x'*300000); Path('output-ready').touch(); time.sleep(6)"], root, os.environ.copy())
            except KeyboardInterrupt:
                sys.exit(130)
        """
        process = subprocess.Popen(self.command(body), stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

        def stop_fixture() -> None:
            if process.poll() is None:
                process.kill()
            process.communicate(timeout=3)

        self.addCleanup(stop_fixture)
        pid_file = self.root / "child.pid"
        deadline = time.monotonic() + 3
        ready_file = self.root / "output-ready"
        while not ready_file.exists() and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(ready_file.exists(), "Setup child did not finish writing its output")
        time.sleep(0.25)
        child_pid = int(pid_file.read_text())
        os.kill(process.pid, signal.SIGINT)
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            try:
                os.kill(child_pid, 0)
            except ProcessLookupError:
                break
            time.sleep(0.02)
        else:
            self.fail("Setup child was not reaped while the diagnostic sink was blocked")
        # Process cleanup is bounded; only now allow diagnostics to reach their sink.
        output, _ = process.communicate(timeout=4)
        self.assertEqual(process.returncode, 130, output[-1000:])
        self.assertIn(b"Full setup log:", output)
        self.assertIn(b"x" * 300000, self.logs())

    @unittest.skipIf(os.name == "nt", "POSIX inherited signal dispositions")
    def test_ignored_cancellation_signals_stay_ignored(self) -> None:
        """Do not replace dispositions selected by the launcher or its frontend."""
        result = self.run_fixture("""
            import signal
            for sig in (signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, signal.SIG_IGN)
            with BuildOutput(root, mode='plain') as output:
                for sig in (signal.SIGINT, signal.SIGTERM):
                    assert signal.getsignal(sig) == signal.SIG_IGN
                status = output.run([sys.executable, '-c',
                    "import os,signal; "
                    "assert signal.getsignal(signal.SIGINT) == signal.SIG_IGN; "
                    "assert signal.getsignal(signal.SIGTERM) == signal.SIG_IGN; "
                    "os.kill(os.getppid(),signal.SIGINT); os.kill(os.getppid(),signal.SIGTERM)"],
                    root, os.environ.copy())
                assert status == 0, status
            for sig in (signal.SIGINT, signal.SIGTERM):
                assert signal.getsignal(sig) == signal.SIG_IGN
        """)
        self.assertEqual(result.returncode, 0, result.stderr)

    @unittest.skipIf(os.name == "nt", "POSIX signal exit status")
    def test_runtime_preserves_negative_signal_returncode(self) -> None:
        """The shared runtime API retains the child signal for its CLI caller."""
        result = self.run_fixture("""
            from types import SimpleNamespace
            from isaacsim_cli.core import execution
            execution._create_run_command = lambda *args, **kwargs: [sys.executable, '-c',
                "import os,signal; os.kill(os.getpid(),signal.SIGTERM)"]
            execution._create_runtime_environment = lambda *args, **kwargs: os.environ.copy()
            example = SimpleNamespace(id='fixture', root=root, run=SimpleNamespace(arguments=()),
                requirements=SimpleNamespace(platforms=(), cpp_packages=()))
            result = execution._run_example(example, root, ())
            assert result == -15, result
        """)
        self.assertEqual(result.returncode, 0, result.stderr)

    @unittest.skipIf(os.name == "nt", "POSIX SIGTERM handling")
    def test_termination_preserves_signal_exit_status(self) -> None:
        """A terminated launcher closes setup output and preserves signal status."""
        result = self.run_fixture("""
            with BuildOutput(root, mode='plain') as output:
                output.run([sys.executable, '-u', '-c',
                    "import os,signal,time; signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                    "open('child.pid','w').write(str(os.getpid())); print('terminating setup',flush=True); "
                    "os.kill(os.getppid(),signal.SIGTERM); time.sleep(30)"], root, os.environ.copy())
        """)
        self.assertEqual(result.returncode, 143, result.stderr)
        self.assertIn(b"terminating setup", self.logs())
        self.assertIn(str(self.root).encode(), result.stderr)
        child_pid = int((self.root / "child.pid").read_text())
        with self.assertRaises(ProcessLookupError):
            os.kill(child_pid, 0)

    @unittest.skipIf(os.name == "nt", "POSIX PTY support")
    def test_terminal_capabilities_and_owned_line_cleanup(self) -> None:
        """Render only on stderr terminals, respecting plain terminal settings."""
        import fcntl
        import pty
        import struct
        import termios

        has_rich = importlib.util.find_spec("rich") is not None
        for terminal_stream, overrides, no_site, interactive in (
            ("stderr", {"TERM": "xterm"}, False, has_rich),
            ("stdout", {"TERM": "xterm"}, False, False),
            ("stderr", {"TERM": "dumb"}, False, False),
            ("stderr", {"TERM": "xterm", "NO_COLOR": "1"}, False, False),
            ("stderr", {"TERM": "xterm", "CI": "true"}, False, False),
            ("stderr", {"TERM": "xterm"}, True, False),
        ):
            with self.subTest(stream=terminal_stream, environment=overrides, no_site=no_site):
                master, slave = pty.openpty()
                try:
                    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", 24, 18, 0, 0))
                    environment = {key: value for key, value in os.environ.items() if key not in {"NO_COLOR", "CI"}}
                    environment.update(overrides)
                    body = """
                        sys.stderr.write('PREEXISTING\\n'); sys.stderr.flush()
                        with BuildOutput(root) as output:
                            output.stage('A deliberately long setup stage for narrow terminals')
                            output.run([sys.executable, '-c', 'import time; time.sleep(0.15)'], root, os.environ.copy())
                            if sys.stderr.isatty():
                                import fcntl, termios, struct
                                fcntl.ioctl(2, termios.TIOCSWINSZ, struct.pack('HHHH',24,9,0,0))
                            output.stage('Resized terminal')
                        sys.stderr.write('RUNTIME\\n'); sys.stderr.flush()
                    """
                    command = self.command(body)
                    if no_site:
                        command.insert(1, "-S")
                    result = subprocess.run(
                        command,
                        stdout=slave if terminal_stream == "stdout" else subprocess.PIPE,
                        stderr=slave if terminal_stream == "stderr" else subprocess.PIPE,
                        env=environment,
                        timeout=8,
                        check=False,
                    )
                    os.close(slave)
                    slave = -1
                    terminal = b""
                    while True:
                        try:
                            chunk = os.read(master, 8192)
                        except OSError:
                            break
                        if not chunk:
                            break
                        terminal += chunk
                    stderr = terminal if terminal_stream == "stderr" else result.stderr
                    self.assertEqual(result.returncode, 0, stderr)
                    self.assertIn(b"PREEXISTING", stderr)
                    self.assertIn(b"RUNTIME", stderr)
                    self.assertNotIn(b"Setup log:", stderr)
                    self.assertNotIn(b"\x1b[2J", stderr)
                    self.assertNotIn(b"\x1b[3J", stderr)
                    self.assertEqual(b"\x1b" in stderr, interactive, stderr)
                    self.assertNotIn(b"\x1b", stderr.split(b"RUNTIME", 1)[1])
                finally:
                    os.close(master)
                    if slave >= 0:
                        os.close(slave)


if __name__ == "__main__":
    unittest.main()
