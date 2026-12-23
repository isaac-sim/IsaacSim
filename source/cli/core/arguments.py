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


"""Parse the command line and validate example requests."""

from __future__ import annotations

import argparse
import re
from dataclasses import fields
from pathlib import Path

from .models import TEMPLATES, ExampleRequest

ACTIONS = ("build", "run", "test")
EXAMPLE_OPERATIONS = frozenset({"list", "requirements", "packaging", "check", "catalog", *ACTIONS})
_ASSUME_YES = "Confirm new workspace initialization"


def create_parser(version: str) -> argparse.ArgumentParser:
    """Create the complete command-line parser without handlers.

    Args:
        version: CLI version reported by ``--version``.

    Returns:
        Parser whose ``command`` destination names the selected command.
    """
    parser = argparse.ArgumentParser(
        prog="isaacsim-cli", description="Download, build, run, and test Isaac Sim examples.", allow_abbrev=False
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {version}")
    _add_output_options(parser)
    subparsers = parser.add_subparsers(dest="command", required=True, title="commands", metavar="COMMAND")
    download = subparsers.add_parser(
        "download",
        help="Download catalog examples into a workspace.",
        description="Download example or series IDs, or use --all for every catalog example.",
        usage="%(prog)s (ID [ID ...] | --all) [OPTIONS]",
        epilog="Example: isaacsim-cli download hello_world.python",
        allow_abbrev=False,
    )
    download.add_argument("--release-url", help="Published release manifest URL")
    download.add_argument("--output", type=Path, help="Workspace destination (default: current directory)")
    download.add_argument("--yes", action="store_true", help=_ASSUME_YES)
    download.add_argument("--all", dest="all_examples", action="store_true", help="Download all catalog examples")
    download.add_argument("selectors", nargs="*", metavar="ID", help="Example or series IDs")
    init = subparsers.add_parser(
        "init",
        help="Create a development workspace.",
        description="Create a workspace over the examples of a source checkout.",
        usage="%(prog)s --source-root PATH [--workspace PATH] [--wheels DIR] [OPTIONS]",
        epilog="Example: isaacsim-cli init --source-root . --workspace ../dev",
        allow_abbrev=False,
    )
    init.add_argument("--source-root", required=True, type=Path, help="Isaac Sim checkout containing examples")
    init.add_argument("--workspace", type=Path, help="New workspace destination (default: current directory)")
    init.add_argument(
        "--wheels", type=Path, help="Library wheels to install (default: the checkout's Release wheels, when built)"
    )
    init.add_argument("--release-url", help="Release manifest providing pinned library wheels")
    init.add_argument("--yes", action="store_true", help=_ASSUME_YES)
    create_help = "Create a project that uses chosen Isaac Sim libraries."
    create_parser = subparsers.add_parser(
        "create",
        help=create_help,
        description=(
            f"{create_help} Required libraries are added automatically. The project is written to "
            "source/examples/libraries/projects/NAME in the workspace and runs with isaacsim-cli run NAME."
        ),
        usage="%(prog)s NAME --template TEMPLATE --libs ID [ID ...] [OPTIONS]",
        epilog="Example: isaacsim-cli create my_sim --template cpp --libs isaacsim_physics",
        allow_abbrev=False,
    )
    create_parser.add_argument("name", metavar="NAME", help="Project name: lowercase letters, digits, underscores")
    create_parser.add_argument(
        "--template",
        required=True,
        choices=TEMPLATES,
        help="Project type; each copies the matching hello_world example",
    )
    create_parser.add_argument(
        "--libs",
        "--lib",
        dest="lib",
        action="extend",
        nargs="+",
        default=[],
        metavar="ID",
        help="Libraries to depend on, such as isaacsim_client; repeatable",
    )
    create_parser.add_argument("--dry-run", action="store_true", help="Show the libraries and warnings; write nothing")
    create_parser.add_argument("--release-url", help="Release manifest URL for a new workspace or --dry-run")
    create_location = create_parser.add_argument_group("Workspace")
    create_location.add_argument(
        "--workspace", type=Path, help="Workspace to write to (default: current directory; created if missing)"
    )
    create_location.add_argument("--yes", action="store_true", help=_ASSUME_YES)
    doctor_help = "Check system compatibility and example requirements."
    doctor = subparsers.add_parser(
        "doctor",
        help=doctor_help,
        description=doctor_help,
        usage="%(prog)s [OPTIONS] [EXAMPLE_ID]",
        epilog="Example: isaacsim-cli doctor hello_world.cpp",
        add_help=False,
    )
    doctor.add_argument(
        "selector", nargs="?", metavar="EXAMPLE_ID", help="Example ID to check; omit for general system checks"
    )
    general = doctor.add_argument_group("Options")
    general.add_argument("-h", "--help", action="help", help="Show this help message and exit")
    general.add_argument("-v", "--verbose", action="store_true", help="Show check paths and diagnostic details")
    location = doctor.add_argument_group("Workspace or source checkout")
    locations = location.add_mutually_exclusive_group()
    locations.add_argument("--workspace", type=Path, help="Examples workspace directory to check")
    locations.add_argument("--source-root", type=Path, help="Isaac Sim source checkout to check")
    location.add_argument(
        "--config",
        choices=("Release", "Debug"),
        default="Release",
        help="Existing source build to inspect (default: Release); does not build or change configuration",
    )
    location.add_argument(
        "--python",
        help="Python for the source runner or an unprepared workspace; prepared workspaces use their saved Python",
    )
    commands = {
        "list": (
            "List examples and series in a workspace or checkout. Without either, list the bundled catalog.",
            "%(prog)s [OPTIONS]",
            "Example: isaacsim-cli list --available",
        ),
        "build": (
            "Build examples. A workspace in the current directory is the default, then the CLI checkout, "
            "then the current directory; select one example or series in a workspace. "
            "A checkout accepts multiple IDs and defaults to all.",
            "%(prog)s [OPTIONS] [ID ...]",
            "Example: isaacsim-cli build hello_world.python",
        ),
        "run": (
            "Run one example. A workspace in the current directory is the default, then the CLI checkout, "
            "then the current directory.",
            "%(prog)s [OPTIONS] EXAMPLE_ID [-- EXAMPLE_ARGS...]",
            "Use -- to separate example arguments from CLI options. Example: isaacsim-cli run hello_world.python. "
            "Profile with: run [OPTIONS] nsys [PROFILER_OPTIONS] EXAMPLE_ID [-- EXAMPLE_ARGS...]; "
            "use 'run nsys --help' for profiler options.",
        ),
        "test": (
            "Test examples. A workspace in the current directory is the default, then the CLI checkout, "
            "then the current directory; select one example or series in a workspace. "
            "A checkout accepts multiple IDs and defaults to all. "
            "Use EXAMPLE_ID:TEST_NAME to select a test.",
            "%(prog)s [OPTIONS] [EXAMPLE_ID[:TEST_NAME] ...]",
            "Example: isaacsim-cli test hello_world.python",
        ),
        "tui": (
            "Open the interactive examples frontend, optionally with a workspace or checkout.",
            "%(prog)s [OPTIONS]",
            "Example: isaacsim-cli tui --workspace ./examples",
        ),
    }
    for command, (description, usage, example) in commands.items():
        subparser = subparsers.add_parser(
            command,
            help=description.split(".")[0] + ".",
            description=description,
            usage=usage,
            epilog=example,
            allow_abbrev=False,
        )
        _add_location_options(subparser, command, version)
    completion = subparsers.add_parser(
        "completion",
        help="Print, install, or uninstall shell completion.",
        usage="%(prog)s {bash,zsh,fish,powershell,install,uninstall} [--shell SHELL | --shell-profile PATH]",
        epilog="Print a shell's adapter to eval it, or install it once for every checkout. "
        "Without --shell or --shell-profile, install edits no startup file.",
        allow_abbrev=False,
    )
    completion.add_argument("action", choices=("bash", "zsh", "fish", "powershell", "install", "uninstall"))
    placement = completion.add_mutually_exclusive_group()
    placement.add_argument(
        "--shell",
        choices=("bash", "zsh", "fish", "powershell"),
        help="With install: add a block to this shell's standard startup file",
    )
    placement.add_argument("--shell-profile", type=Path, help="With install: add a block to this startup file")

    # Automation commands of a source checkout or example snapshot; registered without help, so usage omits them.
    for command in ("requirements", "packaging", "check", "catalog"):
        subparser = subparsers.add_parser(command, allow_abbrev=False)
        subparser.add_argument("--source-root", type=Path, help="Checkout or snapshot containing source/examples")
        subparser.add_argument("--config", choices=("Release", "Debug"), default="Release")
    requirements = subparsers.choices["requirements"]
    requirements.add_argument("--action", dest="requirements_action", choices=ACTIONS)
    requirements.add_argument("selectors", nargs="+", metavar="EXAMPLE_OR_SERIES_ID")
    check = subparsers.choices["check"]
    check.add_argument("--diagnostics", action="store_true", help="Include source requirements and tool paths.")
    check.add_argument("selectors", nargs="*", metavar="EXAMPLE_ID")
    catalog = subparsers.choices["catalog"]
    catalog.add_argument("--output", dest="catalog_output", type=Path, required=True, help="Output catalog file")
    catalog.add_argument(
        "--library-catalog",
        type=Path,
        required=True,
        help="Library catalog to check example owners and required distributions.",
    )
    return parser


def _add_location_options(parser: argparse.ArgumentParser, command: str, version: str) -> None:
    """Add the workspace, checkout, wheel, override, and execution options of one command."""
    location = parser.add_argument_group("Workspace or source checkout")
    locations = location.add_mutually_exclusive_group()
    if command == "list":
        parser.add_argument(
            "--available", action="store_true", help="List the published catalog, even in a workspace or checkout"
        )
        parser.add_argument("--release-url", help="Catalog release manifest URL; requires --available")
        parser.add_argument(
            "--format", dest="output_format", choices=("table", "json"), default="table", help="Checkout listing format"
        )
    locations.add_argument(
        "--workspace",
        type=Path,
        help="Existing examples workspace" if command == "list" else "Create or reopen an examples workspace",
    )
    locations.add_argument("--source-root", type=Path, help="Isaac Sim checkout containing examples")
    if command == "list":
        parser.set_defaults(config="Release", python=None, build_root=None, build_jobs=None, compile_jobs=None)
        return
    location.add_argument(
        "--config",
        choices=("Release", "Debug"),
        default="Release",
        help="Build config for a checkout (default: Release; saved workspaces use Release)",
    )
    parser.add_argument("--python", help="Interpreter for a workspace or TUI; ignored by direct source commands")
    if command == "tui":
        parser.add_argument("--version", action="version", version=f"%(prog)s {version}")
        return
    checkout = parser.add_argument_group("Source checkout")
    checkout.add_argument("--build-root", type=Path, help="Example build directory (default: _build/examples)")
    checkout.add_argument("--build-jobs", type=int, help="Maximum simultaneous example builds")
    checkout.add_argument("--compile-jobs", type=int, help="Maximum compiler processes per example")
    _add_output_options(checkout)
    environment = checkout.add_mutually_exclusive_group()
    environment.add_argument(
        "--dev", dest="environment", action="store_const", const="dev", help="Use the configured source library build"
    )
    environment.add_argument(
        "--installed",
        dest="environment",
        action="store_const",
        const="installed",
        help="Use only the currently active environment, without preparing libraries",
    )
    checkout.add_argument(
        "--active-python-dependencies",
        action="store_true",
        help="With --installed, require external Python packages in the active environment",
    )
    checkout.add_argument(
        "--refresh-python-dependencies", action="store_true", help="Reinstall external Python dependencies"
    )
    checkout.add_argument("--cmake", help="CMake executable (default: CMAKE_COMMAND or cmake)")
    checkout.add_argument("--generator", help="CMake generator")
    checkout.add_argument("--generator-platform", help="Target platform for the CMake generator")
    checkout.add_argument("--generator-toolset", help="Toolset for the CMake generator")
    checkout.add_argument("--make-program", help="Build tool executable, such as Ninja")
    if command == "build":
        parser.add_argument("selectors", nargs="*", metavar="ID", help="Example or series IDs")
    elif command == "run":
        checkout.add_argument("--no-build", action="store_true", help="Run the existing example build")
        parser.add_argument(
            "selectors", nargs=1, metavar="EXAMPLE_ID", help="Example ID, root path, script path, or example directory"
        )
        parser.add_argument("arguments", nargs="*", metavar="EXAMPLE_ARG", help=argparse.SUPPRESS)
    else:
        preparation = checkout.add_mutually_exclusive_group()
        preparation.add_argument(
            "--prepare-only",
            action="store_true",
            help="Prepare dependencies and build selected tests without running them",
        )
        preparation.add_argument(
            "--no-build", action="store_true", help="Test current successful example builds under --build-root"
        )
        checkout.add_argument(
            "--junit-output", type=Path, help="Save test results and build/test durations as JUnit XML"
        )
        checkout.add_argument(
            "--test-jobs",
            type=int,
            help=(
                "Maximum simultaneous tests that do not use full.rtx, including lite.gl renderer tests. Above one, "
                "tests that may use full.rtx run one at a time on a separate thread alongside them, and the tests of "
                "one example never overlap. Default: 1, every test runs in order"
            ),
        )
        parser.add_argument("selectors", nargs="*", metavar="EXAMPLE_ID[:TEST_NAME]", help="Example or test IDs")
    parser.add_argument("--yes", action="store_true", help=_ASSUME_YES)
    dependencies = parser.add_argument_group("Dependency overrides")
    dependencies.add_argument(
        "--python-override",
        dest="python_overrides",
        action="append",
        default=[],
        metavar="REQUIREMENT",
        help="Override an external Python dependency (exact version or named wheel URL); repeatable",
    )
    dependencies.add_argument(
        "--allow-incompatible-dependencies",
        action="store_true",
        help="Allow metadata conflicts; requires --python-override",
    )
    dependencies.add_argument(
        "--sdk-prefix",
        action="append",
        type=Path,
        metavar="PATH",
        help="Use this SDK prefix instead of CMAKE_PREFIX_PATH in wheel mode; repeatable",
    )


def _add_output_options(parser: argparse.ArgumentParser | argparse._ArgumentGroup) -> None:
    """Define presentation options without replacing a value parsed before the command.

    Args:
        parser: Root parser or checkout group receiving the shared presentation options.
    """
    output = parser.add_mutually_exclusive_group()
    output.add_argument(
        "-v",
        "--verbose",
        dest="output_mode",
        action="store_const",
        const="verbose",
        default=argparse.SUPPRESS,
        help="Show full setup and build output and save a log",
    )
    output.add_argument(
        "--plain",
        dest="output_mode",
        action="store_const",
        const="plain",
        default=argparse.SUPPRESS,
        help="Show plain setup and build output",
    )


def _workload_start(parser: argparse.ArgumentParser, argv: list[str]) -> int:
    """Locate literal run arguments while allowing frontend options after the selector.

    Source and workspace options retain their public placement before an implicit workload tail. An explicit
    ``--`` protects every following token. An ``nsys`` selector starts profiler parsing immediately.

    Args:
        parser: Shared command parser from :func:`create_parser`.
        argv: Command-line tokens without the program name.

    Returns:
        Index of the literal run tail, or the argument count for other commands.
    """
    index = 0
    while index < len(argv) and argv[index] in parser._option_string_actions:
        option = parser._option_string_actions[argv[index]]
        index += 2 if option.nargs != 0 else 1
    if argv[index : index + 1] != ["run"]:
        return len(argv)
    commands = next(action for action in parser._actions if isinstance(action, argparse._SubParsersAction)).choices
    options = commands["run"]._option_string_actions
    frontend = {
        "source_root",
        "workspace",
        "config",
        "python",
        "build_root",
        "build_jobs",
        "compile_jobs",
        "yes",
        "python_overrides",
        "allow_incompatible_dependencies",
        "sdk_prefix",
        "help",
    }
    index += 1
    selected = False
    while index < len(argv) and argv[index] != "--":
        token = argv[index]
        option = options.get(token.partition("=")[0])
        if selected and (option is None or option.dest not in frontend):
            return index
        if option is None and not token.startswith("-"):
            if token == "nsys":
                return index + 1
            selected = True
        index += 2 if option is not None and option.nargs != 0 and "=" not in token else 1
    return index


def parse_arguments(parser: argparse.ArgumentParser, argv: list[str]) -> argparse.Namespace:
    """Parse a command line, keeping the profiler and workload arguments of ``run`` literal.

    Args:
        parser: Parser from :func:`create_parser`.
        argv: Command-line arguments without the program name.

    Returns:
        Parsed options. ``run`` stores its example in ``selectors`` and literal arguments in ``arguments``.
    """
    start = _workload_start(parser, argv)
    options, unknown = parser.parse_known_args(argv[:start])
    if unknown:
        parser.error(f"Unrecognized arguments: {' '.join(unknown)}")
    if options.command != "run":
        return options
    options.arguments += argv[start:]
    if options.selectors != ["nsys"]:
        return options
    profiler = _nsys_parser(parser)
    profiler_arguments = []
    options.nsys_options = []
    tokens = iter(options.arguments)
    for token in tokens:
        name = token.partition("=")[0]
        if name in {"--scope", "--output"}:
            profiler_arguments.append(token)
            if "=" not in token:
                value = next(tokens, None)
                if value is not None:
                    profiler_arguments.append(value)
        elif name in {"-h", "--help"}:
            profiler_arguments.append(token)
        elif token.startswith("-") and token != "--":
            if not token.startswith("--") or "=" not in token:
                profiler.error(f"Expected a long Nsight option in --NAME=VALUE form: {token!r}")
            options.nsys_options.append(token[2:])
        else:
            profiler_arguments.extend([token, *tokens])
            break
    vars(options).update(vars(profiler.parse_args(profiler_arguments)))
    try:
        _validate_nsys_options(options.nsys_options, options.nsys_scope)
    except ValueError as error:
        profiler.error(str(error))
    return options


def _nsys_parser(parser: argparse.ArgumentParser) -> argparse.ArgumentParser:
    """Create the parser for the run profiler tail."""
    profiler = argparse.ArgumentParser(
        prog=f"{parser.prog} run nsys",
        allow_abbrev=False,
        description="Run one example under Nsight Systems. CLI options must precede nsys.",
        epilog=(
            "Forward Nsight options as --NAME=VALUE before EXAMPLE. "
            "Example: run nsys --output profile --sample=none EXAMPLE -- --output results.json. "
            "Everything after EXAMPLE belongs to the workload. Use --scope full for ordinary examples "
            "or platforms without measured NVTX capture."
        ),
    )
    profiler.add_argument(
        "--scope",
        dest="nsys_scope",
        choices=("benchmark", "full"),
        default="benchmark",
        help="Capture the measured benchmark phase (default) or full process.",
    )
    profiler.add_argument(
        "--output",
        dest="nsys_output",
        type=Path,
        metavar="PATH",
        help="Report path or prefix (default: a fresh directory under the build root).",
    )
    profiler.add_argument("selectors", nargs=1, metavar="EXAMPLE_ID_OR_PATH")
    profiler.add_argument("arguments", nargs=argparse.REMAINDER, metavar="EXAMPLE_ARGUMENT")
    return profiler


def example_request(options: argparse.Namespace, source_root: Path) -> ExampleRequest:
    """Create the validated request of a parsed examples command.

    Option destinations share the request field names. The build root resolves against the current directory;
    other paths stay literal.

    Args:
        options: Options from :func:`parse_arguments`.
        source_root: Resolved checkout or workspace root.

    Returns:
        Validated example request.
    """
    values = {"operation": options.command, "source_root": str(source_root)}
    for field in fields(ExampleRequest)[2:]:
        value = getattr(options, field.name, None)
        if value is None or value is False or value == []:
            continue
        if field.name == "arguments" and value[:1] == ["--"]:
            value = value[1:]
        if field.name == "build_root":
            value = value.expanduser().resolve()
        values[field.name] = (
            tuple(value) if isinstance(value, list) else str(value) if isinstance(value, Path) else value
        )
    request = ExampleRequest(**values)
    validate_request(request)
    return request


def validate_request(request: ExampleRequest) -> None:
    """Reject an example request that the command line cannot express.

    Args:
        request: Request from the command line or a request file.

    Raises:
        ValueError: The operation, environment, selectors, limits, or profiler options are invalid.
    """
    if request.operation not in EXAMPLE_OPERATIONS:
        raise ValueError(f"Unsupported example operation: {request.operation}")
    if request.environment not in {None, "dev", "installed"} or request.output_mode not in {None, "verbose", "plain"}:
        raise ValueError("Unsupported example environment or output mode")
    if request.config not in {"Release", "Debug"} or request.output_format not in {"table", "json"}:
        raise ValueError("Unsupported example configuration or listing format")
    if request.requirements_action not in {None, *ACTIONS}:
        raise ValueError("Unsupported requirements action")
    if request.nsys_scope not in {None, "benchmark", "full"}:
        raise ValueError("Unsupported Nsight scope")
    if request.operation == "catalog" and not (request.catalog_output and request.library_catalog):
        raise ValueError("Catalog requires output and library catalog paths")
    if request.operation == "requirements" and not request.selectors:
        raise ValueError("Requirements requires example or series IDs")
    if request.active_python_dependencies and request.environment == "dev":
        raise ValueError("--active-python-dependencies requires --installed")
    if any(not selector or selector.startswith("-") for selector in request.selectors):
        raise ValueError("Unsupported example action or ID")
    if request.operation == "run" and len(request.selectors) != 1:
        raise ValueError("Run requires one example ID")
    if min(request.build_jobs, request.test_jobs, 1 if request.compile_jobs is None else request.compile_jobs) < 1:
        raise ValueError("Job limits must be positive integers")
    if request.allow_incompatible_dependencies and not request.python_overrides:
        raise ValueError("--allow-incompatible-dependencies requires --python-override.")
    if request.nsys_scope is not None:
        _validate_nsys_options(list(request.nsys_options), request.nsys_scope)


def _validate_nsys_options(options: list[str], scope: str) -> None:
    """Validate forwarded long options without preparing a capture.

    Args:
        options: Profiler options in ``NAME=VALUE`` form.
        scope: Selected capture scope.

    Raises:
        ValueError: An option is malformed or conflicts with CLI-owned settings.
    """
    trace = None
    for option in options:
        name, separator, value = option.partition("=")
        if not separator or not re.fullmatch(r"[a-z][a-z0-9-]+", name):
            raise ValueError(f"Expected a long Nsight option in NAME=VALUE form: {option!r}")
        if name in {"output", "force-overwrite", "capture-range", "capture-range-end", "nvtx-capture"}:
            raise ValueError(f"Nsight option {name!r} is CLI-owned; use the report output and scope options.")
        if name == "trace":
            if trace is not None:
                raise ValueError("Specify trace only once.")
            trace = value
    if scope == "benchmark" and trace is not None and "nvtx" not in trace.split(","):
        raise ValueError("Benchmark capture requires nvtx in the trace selection; otherwise choose full scope.")
