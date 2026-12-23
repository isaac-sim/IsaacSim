# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Installed-resource lookup and Electron process launch."""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import threading
from collections.abc import Mapping, Sequence
from importlib.resources import files
from pathlib import Path

from isaacsim.common.profiling import ovpc


def client_directory() -> Path:
    """Return the installed client resource directory, which holds ``electron/`` and ``renderer/``.

    Returns:
        Installed client resource directory.
    """
    return Path(str(files("isaacsim.application.client"))) / "resources"


def renderer_directory() -> Path:
    """Return the installed browser renderer assets.

    Returns:
        Installed browser renderer directory.
    """
    return client_directory() / "renderer"


@ovpc.profile(name="launch.start_desktop", category="isaacsim.application.client", modes=ovpc.InstrumentationMode.NVTX)
def start_desktop(
    manifest: Mapping[str, object] | Path,
    *,
    host_module: str | None = None,
    host_arguments: Sequence[str] = (),
    environment: Mapping[str, str | None] | None = None,
) -> DesktopProcess:
    """Start an Electron application without blocking its producer.

    Args:
        manifest: Main-process manifest with title, rendererDir, rendererEntry,
            envPrefix, and optional menus or host settings; or an application main
            script path. Manifest paths must be absolute.
        host_module: Importable Python module to run as the host in this interpreter.
            Omit for attach-only clients or when the manifest provides a host command.
        host_arguments: Additional host options after the framework's serve options.
        environment: Environment overrides for the desktop process. A ``None`` value
            removes an inherited variable.

    Returns:
        Owned desktop process. Close it before releasing its host.

    Raises:
        ModuleNotFoundError: If the desktop runtime package fails to import because another module is missing.
        RuntimeError: If the required desktop runtime is missing or incomplete.
        ValueError: If conflicting host launch settings were supplied.
    """
    settings = dict(manifest) if not isinstance(manifest, Path) else {}
    if isinstance(manifest, Path) and host_module is not None:
        raise ValueError("An application script supplies its own host settings")
    if host_module is not None:
        if "host" in settings:
            raise ValueError("Specify host_module or manifest host settings, not both")
        settings["host"] = {
            "command": sys.executable,
            "launcher": ["-m", host_module],
            "extraArgs": list(host_arguments),
        }
    elif host_arguments:
        raise ValueError("host_arguments requires host_module")
    try:
        from isaacsim.application_runtime.runtime import executable, texture_transport
    except ModuleNotFoundError as error:
        if error.name not in {"isaacsim.application_runtime", "isaacsim.application_runtime.runtime"}:
            raise
        raise RuntimeError(
            "The required isaacsim-application-runtime package is missing. "
            'Reinstall "isaacsim-application" with dependencies to repair the installation.'
        ) from error
    env = dict(os.environ)
    for name, value in (environment or {}).items():
        if value is None:
            env.pop(name, None)
        else:
            env[name] = value
    env["ISAACSIM_APPLICATION_MANIFEST"] = json.dumps(settings)
    env["ISAACSIM_APPLICATION_CLIENT"] = str(client_directory())
    electron = str(executable())
    env["ISAACSIM_ELECTRON_EXECUTABLE"] = electron
    env["ISAACSIM_TEXTURE_TRANSPORT"] = str(texture_transport())
    # Use Electron's embedded Node to apply graphics setup and supervise the GUI.
    env["ELECTRON_RUN_AS_NODE"] = "1"
    command = [
        electron,
        str(client_directory() / "electron" / "launch.cjs"),
        str(manifest.resolve() if isinstance(manifest, Path) else client_directory() / "electron" / "desktop-main.cjs"),
    ]
    process = subprocess.Popen(command, env=env, stdin=subprocess.PIPE if sys.platform == "win32" else None)
    return DesktopProcess(process)


class DesktopProcess:
    """A desktop process owned independently of the simulation.

    Args:
        process: Child process created by :func:`start_desktop`.
    """

    def __init__(self, process: subprocess.Popen) -> None:
        self._process = process
        self._shutdown_signal = signal.SIGTERM

    @property
    def returncode(self) -> int | None:
        """Exit status, or None while the desktop is running."""
        return self._process.poll()

    def close(self) -> None:
        """Ask Electron to shut down gracefully, then bound the wait for exit."""
        if self._process.poll() is None:
            try:
                if sys.platform == "win32":
                    self._process.stdin.write(b"shutdown\n")
                    self._process.stdin.flush()
                else:
                    self._process.send_signal(self._shutdown_signal)
            except (OSError, ValueError):
                pass
            try:
                # The launch.cjs watchdog and forced host drain finish within
                # fourteen seconds; leave one second before this last resort.
                self._process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait()
        if self._process.stdin is not None:
            try:
                self._process.stdin.close()
            except (OSError, ValueError):
                pass

    def wait(self) -> int:
        """Wait for exit, with bounded shutdown after terminal cancellation.

        Returns:
            Electron's exit status.

        Raises:
            KeyboardInterrupt: If a SIGINT arrives before this method installs its signal handlers.
        """
        previous_handlers = {}
        shutdown_requested = False

        def request_shutdown(signum: int, _frame: object) -> None:
            """Leave the blocking wait once and let normal cleanup stop Electron.

            Args:
                signum: Signal number received by the Python caller.
                _frame: Interrupted Python frame, unused.

            Raises:
                KeyboardInterrupt: On the first signal, to unwind the blocking wait.
            """
            nonlocal shutdown_requested
            # The terminal and this owner can both deliver the same signal to
            # the launcher. Repeats must not cut short its bounded host cleanup.
            if not shutdown_requested:
                shutdown_requested = True
                self._shutdown_signal = signum
                # Unwind `Popen.wait()` before calling it again during cleanup;
                # waiting recursively inside this handler can hold its wait lock.
                raise KeyboardInterrupt

        try:
            if threading.current_thread() is threading.main_thread():
                for signum in (signal.SIGINT, signal.SIGTERM):
                    previous_handlers[signum] = signal.getsignal(signum)
                    signal.signal(signum, request_shutdown)
            return self._process.wait()
        except KeyboardInterrupt:
            if not shutdown_requested:
                raise
        finally:
            shutdown_requested = True
            try:
                self.close()
            finally:
                for signum, handler in previous_handlers.items():
                    signal.signal(signum, handler)
        # `close()` has reaped the supervisor; this returns its cached status.
        return self._process.wait()


def launch_desktop(
    manifest: Mapping[str, object] | Path,
    *,
    host_module: str | None = None,
    host_arguments: Sequence[str] = (),
    environment: Mapping[str, str | None] | None = None,
) -> int:
    """Run a desktop application until it closes.

    Args:
        manifest: Application manifest or main script, as accepted by :func:`start_desktop`.
        host_module: Optional Python host module.
        host_arguments: Host command-line arguments.
        environment: Child environment overrides.

    Returns:
        Electron's exit status.
    """
    return start_desktop(
        manifest, host_module=host_module, host_arguments=host_arguments, environment=environment
    ).wait()
