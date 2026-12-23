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

"""Download, build, run, and test Isaac Sim examples."""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import functools
import importlib.util
import os
import signal
import sys
import threading
from collections.abc import Awaitable, Callable, Iterable
from pathlib import Path
from textwrap import indent
from typing import TYPE_CHECKING

from isaacsim_cli import __version__
from isaacsim_cli.core.actions import ActionIO, perform
from isaacsim_cli.core.arguments import ACTIONS, create_parser, example_request, parse_arguments
from isaacsim_cli.core.backend import LocalBackend, emit_terminal, find_checkout_root, run_in_checkout
from isaacsim_cli.core.models import DEFAULT_PYTHON, BackendError

if TYPE_CHECKING:
    from isaacsim_cli.core.selection import Resolution
    from isaacsim_cli.core.wheels import WheelBackend
    from rich.console import Console


@functools.cache
def _console() -> Console:
    """Create the terminal console on first use, so noninteractive commands do not import Rich."""
    from rich.console import Console

    return Console(markup=False, highlight=False, emoji=False)


def _emit(text: str) -> None:
    """Stream literal subprocess output to the terminal."""
    _console().print(text, end="", soft_wrap=True)


def _print_catalog(rows: Iterable[tuple[str, str]]) -> None:
    """Display example and series IDs with their titles."""
    from rich.table import Table
    from rich.text import Text

    table = Table("ID", "TITLE")
    for example_id, title in rows:
        table.add_row(Text(example_id), Text(title))
    _console().print(table)


def _confirm_workspace(destination: Path, yes: bool) -> bool:
    """Confirm initialization, preserving files in a nonempty directory.

    Args:
        destination: Workspace directory to open or initialize.
        yes: Whether initialization is already confirmed.

    Returns:
        Whether to continue with the workspace.

    Raises:
        BackendError: Confirmation is required and standard input is not interactive.
    """
    from isaacsim_cli.core.workspace import check_destination
    from rich.prompt import Confirm

    if check_destination(destination, allow_nonempty=True) or yes:
        return True
    if not sys.stdin.isatty():
        raise BackendError("Workspace initialization requires confirmation; rerun with --yes.")
    if not Confirm.ask(f"Initialize an Isaac Sim workspace in {destination}?", default=False):
        return False
    if destination.exists() and any(destination.iterdir()):
        return Confirm.ask(
            "This directory contains files. Initialize here while preserving existing files?", default=False
        )
    return True


class _Progress(contextlib.ExitStack):
    """Show one spinner for checks, downloads, and builds, and print each stage heading once."""

    def __init__(self) -> None:
        super().__init__()
        self._status = None
        self._headings: set[str] = set()

    def __call__(self, stage: str, message: str) -> None:
        """Print a stage heading the first time and show its message while work continues.

        Args:
            stage: Progress stage: Check, Download, Build, Run, or Test.
            message: Progress description.
        """
        if stage in {"Run", "Test"}:
            self.close()
            message = ""
        if stage != "Check" and stage not in self._headings:
            _console().print(stage, style="bold cyan")
            self._headings.add(stage)
        if message and self._status is None:
            self._status = self.enter_context(_console().status(message))
            self.callback(setattr, self, "_status", None)
        elif message:
            self._status.update(message)


async def _create_workspace(destination: Path, command: str, selector: str, yes: bool, progress: _Progress) -> bool:
    """Download one published example into a new workspace after confirmation.

    Args:
        destination: New workspace directory.
        command: CLI action that needs the example.
        selector: Example or series selector.
        yes: Whether workspace initialization is already confirmed.
        progress: Progress sink for the download.

    Returns:
        Whether the workspace was created; False when the user declined.

    Raises:
        BackendError: The selection is not a published example or series.
    """
    from isaacsim_cli.core import workspace
    from isaacsim_cli.core.release import load_release, release_selections

    release = await load_release()
    example_id = selector.partition(":")[0]
    if example_id not in release_selections(release, series=command != "run"):
        raise BackendError(f"Unknown published selection: {example_id}")
    if not _confirm_workspace(destination, yes):
        return False
    with progress:
        progress("Check", "Checking workspace")
        await workspace.add_examples(
            destination,
            [example_id],
            expected_release=release,
            allow_nonempty=True,
            emit=_emit,
            on_phase=lambda message: progress("Download", message),
        )
    return True


async def _run_command(
    backend: WheelBackend | Path,
    command: str,
    selector: str,
    arguments: tuple[str, ...] = (),
    python: str = DEFAULT_PYTHON,
    *,
    overrides: tuple[str, ...] = (),
    allow_incompatible: bool = False,
    sdk_prefixes: list[Path] | None = None,
    yes: bool = False,
) -> int:
    """Prepare one wheel selection and use the same environment for every operation."""
    progress = _Progress()
    if isinstance(backend, Path):
        from isaacsim_cli.core.wheels import WheelBackend

        destination = backend.expanduser().resolve()
        if not (destination / "workspace.json").is_file() and not await _create_workspace(
            destination, command, selector, yes, progress
        ):
            return 1
        backend = WheelBackend.from_workspace(destination, python)
    backend.overrides = overrides
    backend.allow_incompatible = allow_incompatible
    if sdk_prefixes is not None:
        backend.sdk_prefixes = [str(path.expanduser().resolve()) for path in sdk_prefixes]
    with progress:
        io = ActionIO(_emit, emit_terminal, progress)
        code = await perform(backend, command, selector, arguments, io)
        if code == 0 and command == "build":
            _console().print("Build complete", style="bold green")
    return code


def _print_selection(result: "Resolution", packages: dict, name: str, template: str) -> None:
    """Show chosen and required libraries, warnings, and the command that repeats the selection."""
    from isaacsim_cli.core.project import command_line
    from isaacsim_cli.core.selection import descriptions
    from rich.table import Table
    from rich.text import Text

    table, text = Table("LIBRARY", "WHY", "DESCRIPTION"), descriptions(packages)
    for item in result.closure:
        why = "chosen" if item in result.explicit else "needed by " + ", ".join(result.required_by[item])
        table.add_row(Text(item), Text(why, style="" if item in result.explicit else "dim"), text[item])
    _console().print(table)
    for warning in result.warnings:
        _console().print(Text.assemble(("Warning", "bold yellow"), " — ", warning), soft_wrap=True)
    _console().print(Text(f"Equivalent command: {command_line(name, template, result.explicit)}"), soft_wrap=True)


def _create(options: argparse.Namespace) -> int:
    """Validate a library selection, then write or preview the project.

    Args:
        options: Parsed CLI options.

    Returns:
        Process exit code.

    Raises:
        UsageError: The library selection or project request is invalid.
    """
    from isaacsim_cli.core import project, selection, workspace
    from isaacsim_cli.core.release import load_release
    from rich.text import Text

    destination = (options.workspace or Path.cwd()).expanduser().resolve()
    exists = (destination / "workspace.json").is_file()
    release = workspace.load_saved_release(destination) if exists else asyncio.run(load_release(options.release_url))
    result = selection.resolve(options.lib, release["packages"])
    errors = [*result.errors, *project.template_errors(options.template, result.explicit, release)]
    if errors:
        raise UsageError("\n".join(errors))
    try:
        project.validate_name(options.name, project.release_ids(release))
    except BackendError as error:
        raise UsageError(str(error)) from None
    if options.dry_run:
        _print_selection(result, release["packages"], options.name, options.template)
        return 0
    if not exists:
        if not _confirm_workspace(destination, options.yes):
            return 1
        asyncio.run(
            workspace.add_examples(
                destination,
                [],
                release_url=options.release_url,
                expected_release=release,
                allow_nonempty=True,
                emit=_emit,
            )
        )
    target, result = asyncio.run(
        project.create_project(destination, options.name, options.template, options.lib, _emit)
    )
    _console().print(Text(f"Created {target}", style="bold green"), soft_wrap=True)
    _print_selection(result, release["packages"], options.name, options.template)
    _console().print(Text(f"Next: cd {destination} && isaacsim-cli run {options.name}"), soft_wrap=True)
    return 0


def _print_doctor(rows: list[tuple[str, str, str]], selector: str | None) -> None:
    """Show styled diagnostic findings with problems first."""
    from rich.text import Text

    _console().print(f"Doctor: {selector or 'system'}\n", style="bold", soft_wrap=True)
    for status, label, style in (
        ("Fail", "Failed", "red"),
        ("Warning", "Warning", "yellow"),
        ("Not prepared", "Not prepared", "cyan"),
        ("Not checked", "Not checked", "dim"),
        ("Pass", "Passed", "green"),
    ):
        for result, name, detail in rows:
            if result != status or name == "Coverage":
                continue
            first, _, remaining = detail.partition("\n")
            text = Text.assemble((label, f"bold {style}"), " — ", (f"{name}: ", "bold"), first)
            if remaining:
                text.append("\n" + indent(remaining, "    "))
            _console().print(text, soft_wrap=True)
    for _, name, detail in rows:
        if name == "Coverage":
            _console().print(f"\nScope: {detail}", style="dim", soft_wrap=True)
    _console().print()


def _interrupt(signum: int, _frame: object) -> None:
    """Treat a termination signal as Ctrl-C.

    Deliver SIGINT so an active asyncio loop or the TUI shuts down through its own handler.
    Raise directly when SIGINT is ignored, because the signal would be lost.

    Args:
        signum: Termination signal number.
        _frame: Interrupted stack frame, unused.

    Raises:
        KeyboardInterrupt: SIGINT is ignored.
    """
    if signal.getsignal(signal.SIGINT) in (signal.SIG_IGN, signal.SIG_DFL):
        raise KeyboardInterrupt
    os.kill(os.getpid(), signal.SIGINT)


def main(argv: list[str] | None = None, *, _data_root: Path | None = None, _python: str | None = None) -> int:
    """Run a CLI command, reporting backend failures and treating termination signals as interrupts.

    Args:
        argv: CLI arguments, or None to use the process arguments.
        _data_root: Private test-harness override: example data that the checkout worker reads instead of the
            selected checkout's own examples.
        _python: Private test-harness override: interpreter that already provides the checkout worker environment.

    Returns:
        Process exit code.
    """
    previous = {}
    try:
        if os.name != "nt" and threading.current_thread() is threading.main_thread():
            previous = {sig: signal.signal(sig, _interrupt) for sig in (signal.SIGTERM, signal.SIGHUP)}
        return _dispatch(argv, _data_root, _python)
    except BackendError as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


class UsageError(Exception):
    """Invalid command-line combination; reported with the usage text and exit code 2."""


# Request options that only a source checkout or example data root accepts; a workspace selects its own.
_CHECKOUT_OPTIONS = (
    "output_mode",
    "environment",
    "active_python_dependencies",
    "refresh_python_dependencies",
    "cmake",
    "generator",
    "generator_platform",
    "generator_toolset",
    "make_program",
    "no_build",
    "prepare_only",
    "junit_output",
    "test_jobs",
    "nsys_scope",
)


def _report_download(operation: Callable[[Callable[[str], None]], Awaitable[None]]) -> int:
    """Run a workspace download with a spinner and a one-time Download heading."""
    with _console().status("Checking workspace") as status:
        announced = False

        def report_phase(message: str) -> None:
            nonlocal announced
            if not announced:
                _console().print("Download", style="bold cyan")
                announced = True
            status.update(message)

        asyncio.run(operation(report_phase))
    return 0


def _download(options: argparse.Namespace) -> int:
    """Download catalog examples into a workspace.

    Args:
        options: Parsed CLI options.

    Returns:
        Process exit code.

    Raises:
        UsageError: No example or series IDs are given without --all.
    """
    from isaacsim_cli.core import workspace

    if bool(options.selectors) == options.all_examples:
        raise UsageError("Choose example or series IDs, or --all.")
    destination = options.output or Path.cwd()
    if options.output is None and not _confirm_workspace(destination, options.yes):
        return 1
    return _report_download(
        lambda on_phase: workspace.add_examples(
            destination,
            options.selectors,
            release_url=options.release_url,
            all_examples=options.all_examples,
            allow_nonempty=options.output is None,
            emit=_emit,
            on_phase=on_phase,
        )
    )


def _init(options: argparse.Namespace) -> int:
    """Create a development workspace."""
    from isaacsim_cli.core import workspace

    destination = options.workspace or Path.cwd()
    if options.workspace is None and not _confirm_workspace(destination, options.yes):
        return 1
    return _report_download(
        lambda on_phase: workspace.init_development_workspace(
            destination,
            source_root=options.source_root,
            wheels=options.wheels,
            release_url=options.release_url,
            allow_nonempty=options.workspace is None,
            emit=_emit,
        )
    )


def _example_directory(selector: str, checkout: Path | None) -> Path | None:
    """Return the example directory that a ``run`` path selector names.

    Only an absolute path or one that starts with ``.`` or ``~`` selects a directory, so example IDs and
    checkout-relative selectors keep their meaning. A directory inside the CLI checkout also keeps its checkout meaning.

    Args:
        selector: Run selector.
        checkout: Checkout owning the running CLI, or None for an installed CLI.

    Returns:
        The resolved example directory, or None for any other selector.

    Raises:
        UsageError: The selector names a home directory that cannot be resolved.
    """
    try:
        path = Path(selector).expanduser()
    except RuntimeError as error:
        raise UsageError(f"Cannot expand the home directory in {selector!r}: {error}") from error
    if not (path.is_absolute() or selector.startswith(".")) or not (path / "isaacsim.toml").is_file():
        return None
    path = path.resolve()
    return None if checkout and path.is_relative_to(checkout.resolve()) else path


def _bind_example_directory(example: Path, options: argparse.Namespace) -> None:
    """Validate an example directory, then create or check its workspace and select the example's ID.

    Args:
        example: Example directory to run in place.
        options: Parsed run options with the selected workspace; updated with the example ID.

    Raises:
        BackendError: The example or workspace is invalid, or the destination is in a managed collection.
        UsageError: The workspace path cannot be resolved, or the selected workspace uses another source.
    """
    from isaacsim_cli.core import workspace
    from isaacsim_cli.core.manifest import _load_example
    from isaacsim_cli.core.models import ExampleError

    try:
        options.selectors = [_load_example(example).id]
    except ExampleError as error:
        raise BackendError(str(error)) from None
    try:
        requested = options.workspace.expanduser()
        destination = requested.resolve()
    except (OSError, RuntimeError) as error:
        raise UsageError(f"Cannot resolve --workspace {str(options.workspace)!r}: {error}") from error
    options.workspace = destination
    if not (destination / "workspace.json").is_file():
        asyncio.run(
            workspace.init_development_workspace(
                requested, source_root=example, standalone=True, allow_nonempty=destination == example, emit=_emit
            )
        )
        return
    binding = workspace.load_workspace(destination).get("source") or {}
    if binding.get("standalone") is not True:
        raise UsageError(
            f"Workspace {destination} uses an example collection, not {example}. Choose another --workspace."
        )
    source = binding.get("path")
    if not isinstance(source, str) or Path(source) != example:
        raise UsageError(
            f"Workspace {destination} uses {source}, not {example}. Choose another "
            "--workspace, or delete its workspace.json, release.json, and .isaacsim to reset it."
        )
    workspace.check_collection_destination(requested, destination)


def _locate(options: argparse.Namespace, source_root: Path | None) -> None:
    """Validate the location options and select the default workspace.

    Without --workspace or --source-root, a workspace in the current directory wins. Otherwise a CLI running from a
    checkout uses that checkout, and an installed CLI builds, runs, and tests in the current directory.

    Args:
        options: Parsed CLI options, updated with the selected workspace or checkout.
        source_root: Checkout owning the running CLI, or None for an installed CLI.

    Raises:
        UsageError: Build options try to override a workspace's saved release configuration.
    """
    if (
        options.workspace is None
        and options.source_root is None
        and ((Path.cwd() / "workspace.json").is_file() or (options.command in ACTIONS and source_root is None))
    ):
        options.workspace = Path.cwd()
    if options.workspace is not None and options.config != "Release":
        raise UsageError("A workspace uses its saved release configuration; build options cannot override it.")


def open_backend(options: argparse.Namespace, source_root: Path | None) -> WheelBackend | LocalBackend | None:
    """Open the backend selected by validated location options.

    Args:
        options: Parsed command options after ``_locate``.
        source_root: Explicit or detected checkout root.

    Returns:
        A workspace or local backend, or None for a terminal checkout or the TUI workspace chooser.
    """
    if options.workspace is not None:
        from isaacsim_cli.core.wheels import WheelBackend

        return WheelBackend.from_workspace(options.workspace, options.python or DEFAULT_PYTHON)
    if options.command == "tui" and options.source_root is not None:
        return LocalBackend(source_root.expanduser().resolve(), options.python or sys.executable, options.config)
    return None


def _prepare_checkout(backend: LocalBackend, selectors: tuple[str, ...]) -> int:
    """Build missing or stale native libraries of a checkout with its library build driver.

    The worker's readiness check owns freshness, configuration, and interpreter validation. Its failures stop the
    command instead of starting a native build. The worker first loads the example collection, so unreadable
    manifests and unknown or duplicate selectors stop the command. The driver receives only the build configuration.

    Args:
        backend: Source checkout backend.
        selectors: Example or series selectors to validate before preparing libraries.

    Returns:
        Preparation exit code.

    Raises:
        BackendError: The worker reports an invalid build instead of missing or stale prerequisites.
    """
    readiness = asyncio.run(backend.check_ready())
    if not readiness.ready:
        if selectors:
            asyncio.run(backend._read_json(backend._request("requirements", selectors, requirements_action="build")))
        else:
            asyncio.run(backend.discover())
        if status := asyncio.run(backend.prepare(emit_terminal)):
            return status
        readiness = asyncio.run(backend.check_ready())
    if not readiness.ready:
        raise BackendError(readiness.details or readiness.message)
    return 0


def _run_in_checkout(options: argparse.Namespace, source_root: Path | None = None) -> int:
    """Execute a command with the worker of a checkout and inherited terminal streams.

    Checkout actions use the developer environment unless the command selects one. The installed environment runs
    the worker with the active interpreter and does not prepare libraries. With a private data root, the worker reads
    that example data, and the command neither selects a default environment nor prepares libraries.

    Args:
        options: Parsed CLI options.
        source_root: Checkout providing the worker; defaults to the selected checkout or the CLI's checkout.

    Returns:
        Worker exit code.

    Raises:
        UsageError: No checkout is selected, the request is invalid, or the command requests workspace-only options.
    """
    source_root = source_root or options.source_root or find_checkout_root(Path(__file__).resolve().parent)
    if source_root is None:
        raise UsageError("Specify --workspace PATH or --source-root PATH.")
    if getattr(options, "sdk_prefix", None):
        raise UsageError("--sdk-prefix requires a workspace or wheel mode.")
    root = source_root.expanduser().resolve()
    if options.command in ACTIONS and options.data_root is None and options.environment is None:
        options.environment = "dev"
    try:
        request = example_request(options, options.data_root or root)
    except ValueError as error:
        raise UsageError(str(error)) from None
    if request.environment == "installed":
        return run_in_checkout(root, request, options.worker_python or sys.executable)
    if request.operation == "build" and options.data_root is None:
        backend = LocalBackend(
            root,
            sys.executable,
            request.config,
            build_root=request.build_root and Path(request.build_root),
            overrides=request.python_overrides,
            allow_incompatible=request.allow_incompatible_dependencies,
        )
        if status := _prepare_checkout(backend, request.selectors):
            return status
    return run_in_checkout(root, request, options.worker_python)


def _list(options: argparse.Namespace) -> int:
    """List the published catalog, a workspace, or a checkout.

    Args:
        options: Parsed CLI options.

    Returns:
        Process exit code.

    Raises:
        UsageError: Available catalog listing is combined with a workspace or source root.
    """
    source_root = options.source_root or find_checkout_root(Path(__file__).resolve().parent)
    if not (options.workspace or source_root or options.release_url or (Path.cwd() / "workspace.json").is_file()):
        options.available = True
    if options.available or options.release_url:
        if not options.available or options.workspace or options.source_root:
            raise UsageError("Use list --available [--release-url URL] without --workspace or --source-root.")
        from isaacsim_cli.core.release import load_release

        catalog = asyncio.run(load_release(options.release_url))
        _print_catalog((item["id"], item["title"]) for item in (*catalog["examples"], *catalog["series"]))
        return 0
    if options.data_root is None:
        _locate(options, source_root)
    backend = open_backend(options, source_root)
    if backend is None:
        return _run_in_checkout(options, source_root)
    catalog = asyncio.run(backend.discover())
    _print_catalog((item.id, item.title) for item in (*catalog.examples, *catalog.series))
    return 0


def _action(options: argparse.Namespace) -> int:
    """Build, run, or test in a workspace, wheel environment, or checkout.

    Args:
        options: Parsed CLI options.

    Returns:
        Process exit code.

    Raises:
        UsageError: Dependency override, build, or selector options are incompatible with the selected mode.
    """
    if options.allow_incompatible_dependencies and not options.python_overrides:
        raise UsageError("--allow-incompatible-dependencies requires --python-override.")
    source_root = options.source_root or find_checkout_root(Path(__file__).resolve().parent)
    example = None
    if options.command == "run" and options.source_root is None and options.data_root is None:
        if example := _example_directory(options.selectors[0], source_root):
            options.workspace = options.workspace or Path(options.selectors[0])
    if options.data_root is None:
        _locate(options, source_root)
    if options.workspace is None:
        return _run_in_checkout(options, source_root)
    if options.build_root or options.build_jobs is not None or options.compile_jobs is not None:
        raise UsageError("--build-root, --build-jobs, and --compile-jobs require a source checkout.")
    if any(getattr(options, name, None) not in (None, False) for name in _CHECKOUT_OPTIONS):
        raise UsageError("Output, environment, build tool, profiler, and test options require a source checkout.")
    if len(options.selectors) != 1:
        raise UsageError("Select one example or series ID in a workspace.")
    if example:
        _bind_example_directory(example, options)
    arguments = getattr(options, "arguments", [])
    return asyncio.run(
        _run_command(
            options.workspace,
            options.command,
            options.selectors[0],
            tuple(arguments[1:] if arguments[:1] == ["--"] else arguments),
            options.python or DEFAULT_PYTHON,
            overrides=tuple(options.python_overrides),
            allow_incompatible=options.allow_incompatible_dependencies,
            sdk_prefixes=options.sdk_prefix,
            yes=options.yes,
        )
    )


def _tui(options: argparse.Namespace) -> int:
    """Open the interactive frontend.

    Args:
        options: Parsed CLI options.

    Returns:
        Process exit code.

    Raises:
        UsageError: Optional dependencies or an interactive terminal are unavailable.
    """
    if importlib.util.find_spec("textual") is None:
        raise UsageError("The TUI requires optional dependencies: pip install 'isaacsim-cli[tui]'.")
    if not (sys.stdin.isatty() and sys.stdout.isatty()):
        raise UsageError("The frontend requires an interactive terminal.")
    source_root = options.source_root or find_checkout_root(Path(__file__).resolve().parent)
    _locate(options, source_root)
    if options.workspace is not None and not (options.workspace / "workspace.json").is_file():
        from isaacsim_cli.core import workspace

        if not _confirm_workspace(options.workspace.expanduser().resolve(), False):
            return 1
        asyncio.run(workspace.add_examples(options.workspace, [], allow_nonempty=True))
    from isaacsim_cli.tui.app import ExamplesApp

    ExamplesApp(open_backend(options, source_root), python=options.python or DEFAULT_PYTHON).run()
    return 0


def _doctor(options: argparse.Namespace) -> int:
    """Report system and example readiness diagnostics.

    Args:
        options: Parsed CLI options.

    Returns:
        Process exit code.

    Raises:
        BackendError: System diagnostics fail.
        UsageError: The doctor selection or option combination is invalid.
    """
    from isaacsim_cli.core.doctor import DoctorUsageError, diagnose

    try:
        rows = asyncio.run(
            diagnose(
                workspace=options.workspace,
                source_root=options.source_root,
                selector=options.selector,
                config=options.config,
                python=options.python,
                verbose=options.verbose,
            )
        )
    except DoctorUsageError as error:
        raise UsageError(str(error)) from error
    except OSError as error:
        raise BackendError(str(error)) from error
    _print_doctor(rows, options.selector)
    return int(any(status == "Fail" for status, _, _ in rows))


def _completion(options: argparse.Namespace) -> int:
    """Print a completion adapter, or install or uninstall the shared completion files.

    Args:
        options: Parsed completion action and placement options.

    Returns:
        Process exit code.

    Raises:
        UsageError: A placement option accompanies an action other than install, or the profile is ambiguous.
        BackendError: Completion files or profiles cannot be changed.
    """
    from isaacsim_cli.completion_install import emit, install, uninstall

    if options.action != "install" and (options.shell or options.shell_profile):
        raise UsageError("--shell and --shell-profile apply only to completion install")
    try:
        if options.action == "install":
            return install(options.shell, options.shell_profile)
        if options.action == "uninstall":
            return uninstall()
        print(emit(options.action), end="")
        return 0
    except ValueError as error:
        raise UsageError(str(error)) from None
    except OSError as error:
        raise BackendError(str(error)) from error


_HANDLERS = {
    "download": _download,
    "init": _init,
    "create": _create,
    "doctor": _doctor,
    "list": _list,
    "tui": _tui,
    "completion": _completion,
    **dict.fromkeys(ACTIONS, _action),
    **dict.fromkeys(("requirements", "packaging", "check", "catalog"), _run_in_checkout),
}


def _dispatch(argv: list[str] | None, data_root: Path | None, python: str | None) -> int:
    """Parse the command line and run the selected command without loading optional dependencies early.

    Args:
        argv: CLI arguments, or None to use the process arguments.
        data_root: Private example data root for checkout commands, or None.
        python: Private interpreter for the checkout worker, or None to select one.

    Returns:
        Process exit code.
    """  # noqa: DOC501
    parser = create_parser(__version__)
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ["_complete"]:
        from isaacsim_cli.completion import complete_ids

        for candidate in complete_ids(parser, argv[1:]):
            print(candidate)
        return 0
    options = parse_arguments(parser, argv)
    options.data_root, options.worker_python = data_root, python
    try:
        return _HANDLERS[options.command](options)
    except UsageError as error:
        parser.error(str(error))
