# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Installed client resources and process-launch contract."""

from __future__ import annotations

import json
import signal
import subprocess
import sys
from pathlib import Path
from types import ModuleType
from typing import NoReturn
from unittest.mock import patch

import pytest
from isaacsim.application.client import (
    client_directory,
    launch_desktop,
    renderer_directory,
)


def test_runtime_assets_are_installed() -> None:
    """Browser and desktop entry points must ship with the Python client."""
    assert (client_directory() / "electron" / "main.cjs").is_file()
    assert (client_directory() / "electron" / "index.cjs").is_file()
    assert (client_directory() / "electron" / "desktop-main.cjs").is_file()
    assert (renderer_directory() / "index.html").is_file()
    assert (renderer_directory() / "index.js").is_file()
    assert (renderer_directory() / "panes" / "viewports.js").is_file()


def test_client_import_does_not_load_simulation() -> None:
    """Desktop startup must remain lightweight in a fresh process."""
    subprocess.run(
        [
            sys.executable,
            "-c",
            """
import sys
from isaacsim.application.client import launch_desktop, renderer_directory
assert renderer_directory().is_dir()
assert not any(n.startswith(('isaacsim.viewports', 'isaacsim.simulation', 'isaacsim.rendering')) for n in sys.modules)
""",
        ],
        check=True,
    )


@pytest.fixture
def runtime(monkeypatch: pytest.MonkeyPatch) -> ModuleType:
    """Supply a runtime without invoking a graphical process.

    Args:
        monkeypatch: Fixture for temporary environment and module overrides.

    Returns:
        Fake runtime module.
    """
    module = ModuleType("isaacsim.application_runtime.runtime")
    module.executable = lambda: Path("/runtime with spaces/electron")
    module.texture_transport = lambda: Path("/runtime with spaces/texture_transport.node")
    monkeypatch.setitem(sys.modules, module.__name__, module)
    return module


def test_launch_uses_current_python_and_preserves_manifest(runtime: ModuleType) -> None:
    """Host modules and arguments cross the process boundary without shell expansion.

    Args:
        runtime: Fake desktop runtime fixture.
    """
    manifest = {"title": "Test", "rendererDir": "/app with spaces", "envPrefix": "TEST"}
    with patch("isaacsim.application.client.impl.launch.subprocess.Popen") as spawn:
        spawn.return_value.wait.return_value = 7
        assert (
            launch_desktop(
                manifest,
                host_module="my_app.host",
                host_arguments=["--scene", "a b.usda"],
            )
            == 7
        )
    assert "host" not in manifest
    command = spawn.call_args.args[0]
    assert command[0] == str(runtime.executable())
    assert Path(command[1]).name == "launch.cjs"
    env = spawn.call_args.kwargs["env"]
    assert env["ELECTRON_RUN_AS_NODE"] == "1"
    settings = json.loads(env["ISAACSIM_APPLICATION_MANIFEST"])
    assert settings["host"] == {
        "command": sys.executable,
        "launcher": ["-m", "my_app.host"],
        "extraArgs": ["--scene", "a b.usda"],
    }


def test_launch_script_uses_installed_framework(runtime: ModuleType, tmp_path: Path) -> None:
    """Application entry scripts receive a resource path instead of needing npm resolution.

    Args:
        runtime: Fake desktop runtime fixture.
        tmp_path: Temporary directory for the test.
    """
    main = tmp_path / "main.cjs"
    with patch("isaacsim.application.client.impl.launch.subprocess.Popen") as spawn:
        launch_desktop(main, environment={"APPLICATION_OPTION": "value"})
    assert spawn.call_args.args[0][-1] == str(main)
    env = spawn.call_args.kwargs["env"]
    assert env["APPLICATION_OPTION"] == "value"
    assert env["ISAACSIM_APPLICATION_CLIENT"] == str(client_directory())


def test_environment_can_remove_inherited_attach_settings(runtime: ModuleType, monkeypatch: pytest.MonkeyPatch) -> None:
    """A new desktop launch must not accidentally attach to an old session.

    Args:
        runtime: Fake desktop runtime fixture.
        monkeypatch: Fixture for temporary environment and module overrides.
    """
    monkeypatch.setenv("TEST_ATTACH_URL", "http://old-session")
    with patch("isaacsim.application.client.impl.launch.subprocess.Popen") as spawn:
        launch_desktop({}, environment={"TEST_ATTACH_URL": None})
    assert "TEST_ATTACH_URL" not in spawn.call_args.kwargs["env"]


def test_launch_forwards_termination_and_restores_handlers(runtime: ModuleType) -> None:
    """Stopping the Python caller must also allow Electron to clean up its host.

    Args:
        runtime: Fake desktop runtime fixture.
    """
    previous = signal.getsignal(signal.SIGTERM)
    with (
        patch("isaacsim.application.client.impl.launch.sys.platform", "linux"),
        patch("isaacsim.application.client.impl.launch.subprocess.Popen") as spawn,
    ):

        def wait(timeout: float | None = None) -> int:
            """Provide wait for the test.

            Args:
                timeout: Requested wait deadline.

            Returns:
                Value supplied by the test helper.
            """
            if spawn.return_value.wait.call_count == 1:
                signal.getsignal(signal.SIGTERM)(signal.SIGTERM, None)
            return 143

        spawn.return_value.poll.return_value = None
        spawn.return_value.wait.side_effect = wait
        assert launch_desktop({}) == 143
        spawn.return_value.send_signal.assert_called_once_with(signal.SIGTERM)
    assert signal.getsignal(signal.SIGTERM) == previous


def test_missing_runtime_has_actionable_error(monkeypatch: pytest.MonkeyPatch) -> None:
    """An incomplete installation must explain how to restore its required runtime.

    Args:
        monkeypatch: Fixture for temporary environment and module overrides.
    """
    monkeypatch.setitem(sys.modules, "isaacsim.application_runtime.runtime", None)
    with pytest.raises(RuntimeError, match=r"required isaacsim-application-runtime package is missing"):
        launch_desktop({})


def test_unrelated_missing_module_is_not_reported_as_missing_runtime(monkeypatch: pytest.MonkeyPatch) -> None:
    """A runtime that fails on another missing module reports that module, not a missing runtime.

    Args:
        monkeypatch: Fixture for temporary environment and module overrides.
    """
    module = ModuleType("isaacsim.application_runtime.runtime")

    def missing(name: str) -> NoReturn:
        """Fail like a runtime whose own import of another module failed.

        Args:
            name: Attribute requested from the runtime.

        Raises:
            ModuleNotFoundError: Always, naming a module other than the runtime.
        """
        raise ModuleNotFoundError("No module named 'runtime_dependency'", name="runtime_dependency")

    module.__getattr__ = missing
    monkeypatch.setitem(sys.modules, module.__name__, module)
    with pytest.raises(ModuleNotFoundError) as raised:
        launch_desktop({})
    assert raised.value.name == "runtime_dependency"


def test_conflicting_host_settings_are_rejected(runtime: ModuleType) -> None:
    """Do not silently discard an application's host command.

    Args:
        runtime: Fake desktop runtime fixture.
    """
    with pytest.raises(ValueError, match="not both"):
        launch_desktop({"host": {}}, host_module="my_app")
    with pytest.raises(ValueError, match="requires host_module"):
        launch_desktop({}, host_arguments=["--scene", "x"])
    with pytest.raises(ValueError, match="application script supplies its own host settings"):
        launch_desktop(Path("main.cjs"), host_module="my_app")


def test_windows_shutdown_uses_control_pipe(runtime: ModuleType) -> None:
    """Windows termination requests graceful teardown instead of unsupported POSIX signals.

    Args:
        runtime: Fake desktop runtime fixture.
    """
    with (
        patch("isaacsim.application.client.impl.launch.sys.platform", "win32"),
        patch("isaacsim.application.client.impl.launch.subprocess.Popen") as spawn,
    ):

        def wait(timeout: float | None = None) -> int:
            if spawn.return_value.wait.call_count == 1:
                signal.getsignal(signal.SIGTERM)(signal.SIGTERM, None)
            return 0

        spawn.return_value.poll.return_value = None
        spawn.return_value.wait.side_effect = wait
        assert launch_desktop({}) == 0
        spawn.return_value.stdin.write.assert_called_once_with(b"shutdown\n")
        spawn.return_value.send_signal.assert_not_called()


def test_invalid_arguments_take_precedence_over_missing_runtime(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Caller errors do not ask the user to install an unrelated optional dependency.

    Args:
        monkeypatch: Temporary runtime-module override.
    """
    monkeypatch.setitem(sys.modules, "isaacsim.application_runtime.runtime", None)
    with pytest.raises(ValueError, match="requires host_module"):
        launch_desktop({}, host_arguments=["bad"])


def test_module_entry_point_passes_manifest_and_host_arguments(tmp_path: Path) -> None:
    """The module command forwards application JSON and unknown host options.

    Args:
        tmp_path: Directory for the application manifest.
    """
    from isaacsim.application.client import __main__ as entry

    manifest = tmp_path / "application.json"
    manifest.write_text('{"title": "Example"}', encoding="utf-8")
    with (
        patch.object(
            sys,
            "argv",
            [
                "application",
                str(manifest),
                "--host-module",
                "demo",
                "--scene",
                "a b.usda",
            ],
        ),
        patch.object(entry, "launch_desktop", return_value=7) as launch,
    ):
        assert entry.main() == 7
    launch.assert_called_once_with({"title": "Example"}, host_module="demo", host_arguments=["--scene", "a b.usda"])


@pytest.mark.parametrize("error", [OSError("pipe closed"), ValueError("closed stream")])
@pytest.mark.parametrize("operation", ["write", "flush"])
def test_windows_interrupt_after_electron_exits(runtime: ModuleType, error: Exception, operation: str) -> None:
    """A late Ctrl+C tolerates both closed handles and closed Python streams.

    Args:
        runtime: Fake desktop runtime fixture.
        error: Pipe failure to simulate.
        operation: Stream operation that fails.
    """
    with (
        patch("isaacsim.application.client.impl.launch.sys.platform", "win32"),
        patch("isaacsim.application.client.impl.launch.subprocess.Popen") as spawn,
    ):
        getattr(spawn.return_value.stdin, operation).side_effect = error

        def wait(timeout: float | None = None) -> int:
            if spawn.return_value.wait.call_count == 1:
                signal.getsignal(signal.SIGINT)(signal.SIGINT, None)
            return 0

        spawn.return_value.poll.return_value = None
        spawn.return_value.wait.side_effect = wait
        assert launch_desktop({}) == 0


@pytest.mark.parametrize("platform", ["linux", "win32"])
def test_nonblocking_launch_owns_only_the_desktop(
    runtime: ModuleType, monkeypatch: pytest.MonkeyPatch, platform: str
) -> None:
    """Starting a desktop returns before exit and close waits for graceful shutdown.

    Args:
        runtime: Installed-runtime substitute.
        monkeypatch: Temporary platform override.
        platform: Platform-specific shutdown transport to exercise.
    """
    from isaacsim.application.client import start_desktop

    monkeypatch.setattr(sys, "platform", platform)
    with patch("isaacsim.application.client.impl.launch.subprocess.Popen") as spawn:
        process = spawn.return_value
        process.poll.return_value = None
        if platform != "win32":
            process.stdin = None
        desktop = start_desktop({"title": "Attached", "rendererDir": "/renderer"})
        assert spawn.call_args.kwargs["stdin"] == (subprocess.PIPE if platform == "win32" else None)
        process.wait.assert_not_called()
        assert desktop.returncode is None
        desktop.close()
        if platform == "win32":
            process.stdin.write.assert_called_once_with(b"shutdown\n")
            process.stdin.flush.assert_called_once()
            process.stdin.close.assert_called_once()
            process.send_signal.assert_not_called()
        else:
            process.send_signal.assert_called_once_with(signal.SIGTERM)
        process.wait.assert_called_once_with(timeout=15)
        process.poll.return_value = 0
        desktop.close()
        process.kill.assert_not_called()


@pytest.mark.parametrize("platform", ["linux", "win32"])
def test_nonblocking_close_bounds_a_stuck_desktop(monkeypatch: pytest.MonkeyPatch, platform: str) -> None:
    """A hung desktop cannot keep producer shutdown waiting indefinitely.

    Args:
        monkeypatch: Temporary platform override.
        platform: Platform-specific shutdown transport to exercise.
    """
    from unittest.mock import Mock

    from isaacsim.application.client import DesktopProcess

    monkeypatch.setattr(sys, "platform", platform)
    process = Mock(stdin=Mock() if platform == "win32" else None)
    process.poll.return_value = None
    process.wait.side_effect = [subprocess.TimeoutExpired("electron", 15), 0]
    DesktopProcess(process).close()
    process.kill.assert_called_once()


def test_desktop_close_tolerates_a_dead_windows_pipe(monkeypatch: pytest.MonkeyPatch) -> None:
    """Shutdown tolerates pipe failures both while writing and closing.

    Args:
        monkeypatch: Temporary platform override.
    """
    from unittest.mock import Mock

    from isaacsim.application.client import DesktopProcess

    monkeypatch.setattr(sys, "platform", "win32")
    process = Mock()
    process.poll.return_value = None
    process.stdin.write.side_effect = OSError("The pipe has closed")
    process.stdin.close.side_effect = OSError("The pipe has closed")
    DesktopProcess(process).close()
    process.wait.assert_called_once_with(timeout=15)


@pytest.mark.parametrize("platform", ["linux", "win32"])
@pytest.mark.parametrize("interrupt", [signal.SIGINT, signal.SIGTERM])
def test_wait_bounds_cancellation_and_ignores_repeated_signals(
    monkeypatch: pytest.MonkeyPatch, platform: str, interrupt: int
) -> None:
    """An unresponsive supervisor cannot trap cancellation in an indefinite wait.

    Args:
        monkeypatch: Temporary platform override.
        platform: Platform-specific shutdown transport to exercise.
        interrupt: Initial shutdown signal sent to the waiting Python owner.
    """
    from unittest.mock import Mock

    from isaacsim.application.client import DesktopProcess

    monkeypatch.setattr(sys, "platform", platform)
    process = Mock(stdin=Mock() if platform == "win32" else None)
    process.poll.return_value = None
    previous = {signum: signal.getsignal(signum) for signum in (signal.SIGINT, signal.SIGTERM)}

    def wait(timeout: float | None = None) -> int:
        """Simulate a supervisor that exits only after forced termination.

        Args:
            timeout: Requested wait deadline.

        Returns:
            Forced termination status.
        """
        if process.wait.call_count == 1:
            assert timeout is None
            signal.getsignal(interrupt)(interrupt, None)
            raise AssertionError("Cancellation left the owner in its indefinite wait")
        if timeout is not None:
            assert timeout == 15
            for signum in (signal.SIGTERM, signal.SIGINT, signal.SIGTERM):
                signal.getsignal(signum)(signum, None)
            raise subprocess.TimeoutExpired("supervisor", timeout)
        assert process.kill.called
        return -9

    process.wait.side_effect = wait
    assert DesktopProcess(process).wait() == -9
    process.kill.assert_called_once()
    if platform == "win32":
        process.stdin.write.assert_called_once_with(b"shutdown\n")
        process.stdin.close.assert_called_once()
    else:
        process.send_signal.assert_called_once_with(interrupt)
    for signum, handler in previous.items():
        assert signal.getsignal(signum) == handler


def test_wait_reraises_an_interrupt_it_did_not_request(monkeypatch: pytest.MonkeyPatch) -> None:
    """An interrupt raised outside the wait's own handlers propagates after Electron is stopped.

    Args:
        monkeypatch: Temporary platform override.
    """
    from unittest.mock import Mock

    from isaacsim.application.client import DesktopProcess

    monkeypatch.setattr(sys, "platform", "linux")
    process = Mock(stdin=None)
    process.poll.return_value = None
    process.wait.side_effect = [KeyboardInterrupt, 0]
    previous = {signum: signal.getsignal(signum) for signum in (signal.SIGINT, signal.SIGTERM)}
    with pytest.raises(KeyboardInterrupt):
        DesktopProcess(process).wait()
    process.send_signal.assert_called_once_with(signal.SIGTERM)
    process.wait.assert_called_with(timeout=15)
    for signum, handler in previous.items():
        assert signal.getsignal(signum) == handler
