# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""AppHost.serve: signal-driven cleanup, verified on stand-in hosts without a physics or rendering runtime."""

from __future__ import annotations

import os
import signal
import socket
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from importlib.machinery import ExtensionFileLoader, ModuleSpec
from pathlib import Path
from types import ModuleType
from unittest.mock import Mock, patch

import pytest
from isaacsim.application.host import AppHost
from isaacsim.application.host.impl import service


class StartupHost:
    """Stand-in host with :meth:`AppHost.start`'s shape: startup that cleans up after its own error."""

    simulation = Mock()

    def __init__(self) -> None:
        self.stops = 0

    def start(self, *, on_listening: object) -> None:
        """Start the stand-in, cleaning up after an error as :meth:`AppHost.start` does.

        Args:
            on_listening: Unused readiness callback.
        """
        try:
            self.starting()
        except BaseException:
            self.stop()
            raise

    def starting(self) -> None:
        """Run the stand-in's startup."""

    def stop(self) -> None:
        """Count the stop, then run the stand-in's cleanup."""
        self.stops += 1
        self.stopping()

    def stopping(self) -> None:
        """Run the stand-in's cleanup."""


#: Signals that stop ``serve``.
STOP_SIGNALS = (signal.SIGTERM, signal.SIGINT)
STOP_SIGNAL_NAMES = [stop.name for stop in STOP_SIGNALS]
#: Status ``serve`` returns after each signal, as a shell reports a process the signal ended.
STOP_STATUS = {signal.SIGTERM: 128 + signal.SIGTERM, signal.SIGINT: 128 + signal.SIGINT}


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("startup_delay", [0, 8])
def test_sigterm_stops_the_host_and_releases_its_port(tmp_path: Path, startup_delay: int) -> None:
    """Terminate during startup or serving and verify prompt cleanup, port release and signal restoration.

    Args:
        tmp_path: Temporary directory for child readiness and cleanup receipts.
        startup_delay: Simulated renderer startup time after the listening socket opens.
    """
    code = """
import os, signal, socket, sys, time
from pathlib import Path
from unittest.mock import Mock
from isaacsim.application.host import AppHost
root = Path(sys.argv[1])
previous = signal.getsignal(signal.SIGTERM)
class Host:
    simulation = Mock()
    def start(self, *, on_listening):
        self.socket = socket.socket()
        self.socket.bind(('127.0.0.1', 0))
        self.socket.listen()
        (root / 'port.tmp').write_text(str(self.socket.getsockname()[1]))
        (root / 'port.tmp').replace(root / 'port')
        time.sleep(float(sys.argv[2]))
    def stop(self):
        # A repeated termination must not interrupt normal resource cleanup.
        os.kill(os.getpid(), signal.SIGTERM)
        self.socket.close()
        (root / 'stopped').touch()
status = AppHost.serve(Host(), seconds=0)
assert status == 143
assert signal.getsignal(signal.SIGTERM) == previous
sys.exit(status)
"""
    process = subprocess.Popen(
        [sys.executable, "-B", "-c", code, str(tmp_path), str(startup_delay)],
        env={**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)},
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        deadline = time.monotonic() + 10
        port_file = tmp_path / "port"
        while not port_file.exists() and process.poll() is None and time.monotonic() < deadline:
            time.sleep(0.01)
        if not port_file.exists():
            process.kill()
            stdout, stderr = process.communicate(timeout=5)
            pytest.fail(f"Host fixture did not start: {stdout}\n{stderr}")
        port = int(port_file.read_text())
        stopped_at = time.monotonic()
        process.send_signal(signal.SIGTERM)
        stdout, stderr = process.communicate(timeout=3)
        assert time.monotonic() - stopped_at < 3
        assert process.returncode == 143, stdout + stderr
        assert (tmp_path / "stopped").exists()
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", port))
    finally:
        if process.poll() is None:
            process.kill()
        process.communicate(timeout=5)


@pytest.mark.parametrize("failure", ["start", "stop"])
def test_serve_restores_signal_handlers_after_failure(failure: str) -> None:
    """Restore the caller's handlers even when startup or cleanup raises.

    Args:
        failure: Lifecycle operation that fails.
    """
    host = Mock()
    getattr(host, failure).side_effect = RuntimeError(failure)
    previous = {stop: signal.getsignal(stop) for stop in STOP_SIGNALS}
    with pytest.raises(RuntimeError, match=failure):
        AppHost.serve(host, seconds=0.001)
    assert {stop: signal.getsignal(stop) for stop in STOP_SIGNALS} == previous
    host.stop.assert_called_once()


@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
def test_stop_signal_during_startup_error_cleanup_preserves_the_error(signum: signal.Signals) -> None:
    """A first SIGTERM or SIGINT must not interrupt cleanup already handling a startup error.

    Args:
        signum: Signal delivered during cleanup.
    """
    cleanup = []

    class Host(StartupHost):
        def starting(self) -> None:
            raise RuntimeError("startup failed")

        def stopping(self) -> None:
            cleanup.append("begin")
            signal.raise_signal(signum)
            cleanup.append("end")

    previous = {stop: signal.getsignal(stop) for stop in STOP_SIGNALS}
    with pytest.raises(RuntimeError, match="startup failed"):
        AppHost.serve(Host(), seconds=0.001)
    assert cleanup == ["begin", "end", "begin", "end"]
    assert {stop: signal.getsignal(stop) for stop in STOP_SIGNALS} == previous


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
def test_stop_signal_converted_by_startup_still_stops(signum: signal.Signals) -> None:
    """A SIGTERM or SIGINT that startup turns into another error stops the host without that error.

    A native module import converts the interruption into ``ImportError``, and scene loading reports that as its own
    failure, as ``_replace_world`` and ``RunLoop.start`` do.

    Args:
        signum: Signal delivered during startup.
    """
    stops = []

    class Host:
        simulation = Mock()

        def start(self, *, on_listening: object) -> None:
            try:
                try:
                    signal.raise_signal(signum)
                except KeyboardInterrupt as error:
                    raise ImportError("Encountered an error while initializing the extension.") from error
            except Exception as error:
                raise RuntimeError(f"could not open scene.usda: {error}") from error

        def stop(self) -> None:
            stops.append(True)

    previous = {stop: signal.getsignal(stop) for stop in STOP_SIGNALS}
    assert AppHost.serve(Host(), seconds=0.001) == STOP_STATUS[signum]
    assert stops == [True]
    # The run loop learns of the stop before the converted error reaches its scene open.
    Host.simulation.request_stop.assert_called_once_with()
    assert {stop: signal.getsignal(stop) for stop in STOP_SIGNALS} == previous


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
def test_stop_signal_absorbed_by_startup_still_stops(signum: signal.Signals) -> None:
    """A signal that startup absorbs, as a fallback scene load does, still stops the host instead of serving.

    Args:
        signum: Signal delivered during startup.
    """
    stops = []

    class Host:
        simulation = Mock()

        def start(self, *, on_listening: object) -> None:
            try:
                signal.raise_signal(signum)
            except KeyboardInterrupt:
                pass  # A fallback path that reports the failure and continues.

        def stop(self) -> None:
            stops.append(True)

    started = time.monotonic()
    assert AppHost.serve(Host(), seconds=5) == STOP_STATUS[signum]
    assert time.monotonic() - started < 2
    assert stops == [True]


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
def test_startup_error_before_stop_signal_still_propagates(signum: signal.Signals) -> None:
    """An error that startup raised before the signal arrived keeps its traceback.

    Args:
        signum: Signal delivered during cleanup.
    """

    class Host:
        simulation = Mock()

        def start(self, *, on_listening: object) -> None:
            raise RuntimeError("scene is broken")

        def stop(self) -> None:
            signal.raise_signal(signum)

    with pytest.raises(RuntimeError, match="scene is broken"):
        AppHost.serve(Host(), seconds=0.001)


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
def test_stop_signal_interrupts_startup_inside_a_callers_except_block(signum: signal.Signals) -> None:
    """A caller's handled exception does not keep the signal from interrupting startup.

    Args:
        signum: Signal delivered during startup.
    """
    progress = []

    class Host(StartupHost):
        def starting(self) -> None:
            signal.raise_signal(signum)
            progress.append("startup continued")

    try:
        raise ValueError("the caller's own handled error")
    except ValueError:
        assert AppHost.serve(Host(), seconds=5) == STOP_STATUS[signum]
    assert progress == []


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
def test_cleanup_failure_after_a_startup_signal_propagates(signum: signal.Signals) -> None:
    """A stop that fails after the signal interrupted startup, such as a failed world close, is not hidden.

    Args:
        signum: Signal delivered during startup.
    """
    closes = []

    class Host(StartupHost):
        def starting(self) -> None:
            signal.raise_signal(signum)

        def stopping(self) -> None:
            closes.append(True)
            if len(closes) == 1:
                raise OSError("world close failed")

    with pytest.raises(OSError, match="world close failed"):
        AppHost.serve(Host(), seconds=5)
    assert closes == [True, True]


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
def test_a_signal_while_a_startup_error_unwinds_keeps_that_error(signum: signal.Signals) -> None:
    """A signal in a ``finally`` block that a propagating startup error runs does not replace the error.

    Args:
        signum: Signal delivered while the error unwinds.
    """

    class Host(StartupHost):
        def starting(self) -> None:
            try:
                raise RuntimeError("scene is broken")
            finally:
                signal.raise_signal(signum)  # A with-block exit releasing resources while the error unwinds.

    host = Host()
    with pytest.raises(RuntimeError, match="scene is broken"):
        AppHost.serve(host, seconds=5)
    assert host.stops == 2


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
def test_a_signal_after_startup_cleanup_before_its_error_is_raised_keeps_that_error(signum: signal.Signals) -> None:
    """A signal between startup's cleanup and re-raising its error does not replace the error.

    Args:
        signum: Signal delivered after the cleanup stop returned.
    """

    class Host(StartupHost):
        def starting(self) -> None:
            raise RuntimeError("scene is broken")

        def stop(self) -> None:
            super().stop()
            if self.stops == 1:
                signal.raise_signal(signum)  # The bytecodes between the cleanup and ``raise``.

    with pytest.raises(RuntimeError, match="scene is broken"):
        AppHost.serve(Host(), seconds=5)


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
def test_a_signal_during_partial_world_cleanup_finishes_it_and_keeps_the_open_error(signum: signal.Signals) -> None:
    """A signal while a failed world open closes what it opened lets that cleanup finish and keeps the open error.

    Args:
        signum: Signal delivered during the partial cleanup.
    """
    closed = []

    class Host(StartupHost):
        def starting(self) -> None:
            try:
                raise RuntimeError("World.open failed")
            except BaseException:
                signal.raise_signal(signum)  # Inside simulation.stop(), before the remaining closes.
                closed.append("simulation")
                closed.append("context")
                raise

    with pytest.raises(RuntimeError, match="World.open failed"):
        AppHost.serve(Host(), seconds=5)
    assert closed == ["simulation", "context"]


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
def test_a_failed_partial_world_cleanup_after_a_signal_propagates(signum: signal.Signals) -> None:
    """A failed world open's own cleanup that fails after the signal interrupted the open is reported.

    Args:
        signum: Signal that interrupts the open.
    """

    class Host(StartupHost):
        def starting(self) -> None:
            try:
                signal.raise_signal(signum)  # Interrupts World.open.
            except BaseException:
                raise OSError("simulation close failed")  # noqa: B904 - the cleanup fails while handling it

    with pytest.raises(OSError, match="simulation close failed"):
        AppHost.serve(Host(), seconds=5)


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
def test_a_signal_inside_shutdowns_event_lock_does_not_deadlock() -> None:
    """A signal that lands while shutdown holds its stop event's lock still lets serve() return.

    The handler runs on the main thread inside that locked region, so it must not take the same lock. A subprocess
    bounds the run: a deadlock fails the test instead of hanging the suite.
    """
    code = """
import signal, threading
from isaacsim.application.host import AppHost
from isaacsim.application.host.impl.run_loop import SimulationHost

class WindowEvent(threading.Event):
    armed = False
    def set(self):
        with self._cond:  # threading.Event.set, with the signal landing while its lock is held
            if WindowEvent.armed:
                WindowEvent.armed = False
                signal.raise_signal(signal.SIGTERM)
            self._flag = True
            self._cond.notify_all()

simulation = SimulationHost(lambda *args, **kwargs: None, "unused.usda")
simulation._stopping = WindowEvent()

class Host:
    simulation = simulation
    def start(self, *, on_listening):
        pass
    def stop(self):
        WindowEvent.armed = True
        self.simulation.shutdown()

print("status", AppHost.serve(Host(), seconds=0.01), flush=True)
"""
    try:
        result = subprocess.run(
            [sys.executable, "-B", "-c", code],
            env={**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)},
            capture_output=True,
            text=True,
            timeout=30,
        )
    except subprocess.TimeoutExpired:
        pytest.fail("serve() deadlocked in the signal handler")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "status 143" in result.stdout


@pytest.mark.parametrize("disposition", [None, signal.SIG_IGN], ids=["unreadable", "ignored"])
def test_unreadable_or_ignored_sigint_is_left_alone(disposition: object) -> None:
    """A SIGINT handler that cannot be restored, or an ignored SIGINT, is not replaced; SIGTERM still is.

    Args:
        disposition: What ``signal.getsignal`` reports for SIGINT.
    """
    previous_sigterm = signal.getsignal(signal.SIGTERM)

    def getsignal(signum: int) -> object:
        return disposition if signum == signal.SIGINT else previous_sigterm

    host = Mock()
    with (
        patch.object(service.signal, "getsignal", side_effect=getsignal),
        patch.object(service.signal, "signal") as install,
    ):
        assert AppHost.serve(host, seconds=0.001) == 0
    installed = [call.args[0] for call in install.call_args_list]
    assert signal.SIGINT not in installed
    assert installed == [signal.SIGTERM, signal.SIGTERM]
    assert install.call_args_list[-1].args == (signal.SIGTERM, previous_sigterm)


@pytest.mark.parametrize("interrupted", [False, True])
def test_timed_shutdown_succeeds_and_a_keyboard_interrupt_reports_ctrl_c(interrupted: bool) -> None:
    """Report zero after the time limit, and ``128 + SIGINT`` for an interruption raised without the handler.

    Args:
        interrupted: Whether startup raises ``KeyboardInterrupt`` itself.
    """
    host = Mock()
    if interrupted:
        host.start.side_effect = KeyboardInterrupt
    previous = signal.getsignal(signal.SIGTERM)
    assert AppHost.serve(host, seconds=0.001) == (128 + signal.SIGINT if interrupted else 0)
    assert signal.getsignal(signal.SIGTERM) == previous
    host.stop.assert_called_once()


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
def test_stop_signal_while_serving_returns_its_status(signum: signal.Signals) -> None:
    """A signal delivered while serving stops the host once, with SIGTERM's status or Ctrl+C's success.

    Args:
        signum: Signal delivered after startup.
    """
    host = Mock()
    timer = threading.Timer(0.2, signal.raise_signal, (signum,))
    host.start.side_effect = lambda **_: timer.start()
    started = time.monotonic()
    try:
        assert AppHost.serve(host, seconds=5) == STOP_STATUS[signum]
    finally:
        timer.cancel()
    assert time.monotonic() - started < 2
    host.stop.assert_called_once()


def test_serve_in_worker_thread_does_not_install_signal_handlers() -> None:
    """Preserve embedded callers that run a time-limited host off the main thread."""
    host = Mock()
    with patch.object(service.signal, "signal") as install, ThreadPoolExecutor(max_workers=1) as executor:
        assert executor.submit(AppHost.serve, host, seconds=0.001).result(timeout=5) == 0
    install.assert_not_called()
    host.stop.assert_called_once()


@pytest.mark.parametrize("seconds", [-1.0, float("nan"), float("inf")])
def test_serve_rejects_an_invalid_time_limit(seconds: float) -> None:
    """An invalid limit fails before the host starts or a handler is installed.

    Args:
        seconds: Invalid time limit.
    """
    host = Mock()
    previous = signal.getsignal(signal.SIGTERM)
    with pytest.raises(ValueError, match="seconds"):
        AppHost.serve(host, seconds=seconds)
    host.start.assert_not_called()
    assert signal.getsignal(signal.SIGTERM) == previous


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("signum", STOP_SIGNALS, ids=STOP_SIGNAL_NAMES)
@pytest.mark.parametrize("phase", ["create", "exec"])
def test_signal_during_native_import(signum: signal.Signals, phase: str) -> None:
    """Allow native registration to finish before closing the startup host.

    Args:
        signum: Stop signal delivered inside the loader.
        phase: Extension initialization step.
    """
    completed = []

    class Host(StartupHost):
        def starting(self) -> None:
            loader = ExtensionFileLoader("probe", "probe.so")

            def register(*args: object) -> None:
                signal.raise_signal(signum)
                completed.append(phase)

            with patch(f"_imp.{phase}_dynamic", register):
                if phase == "create":
                    loader.create_module(ModuleSpec("probe", loader))
                else:
                    loader.exec_module(ModuleType("probe"))

    host = Host()
    assert AppHost.serve(host, seconds=0.001) == STOP_STATUS[signum]
    assert completed == [phase]
    assert host.stops == 1


@pytest.mark.skipif(os.name == "nt", reason="Windows terminate bypasses Python signal handlers")
@pytest.mark.parametrize("repeat", [False, True])
def test_deferred_stop_skips_world_start(repeat: bool) -> None:
    """Stop at the end of the listening callback or on the next signal after an import.

    Args:
        repeat: Send a second stop before the listening callback returns.
    """
    completed = []

    def register(*args: object) -> None:
        signal.raise_signal(signal.SIGTERM)
        completed.append("registered")

    def listening() -> None:
        with patch("_imp.exec_dynamic", register):
            ExtensionFileLoader("probe", "probe.so").exec_module(ModuleType("probe"))
        if repeat:
            signal.raise_signal(signal.SIGINT)
            pytest.fail("Repeated stop ignored after registration")

    class Host(StartupHost):
        def start(self, *, on_listening: object) -> None:
            on_listening()
            pytest.fail("Started a world after cancellation")

    host = Host()
    assert AppHost.serve(host, on_listening=listening) == 143
    assert completed == ["registered"]
    assert host.stops == 1
