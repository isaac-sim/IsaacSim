# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Collect coverage in existing library CI tests and aggregate their artifacts."""

from __future__ import annotations

import argparse
import configparser
import copy
import datetime
import html
import json
import os
import platform
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
BUILD_ROOT = ROOT / "_build"
OUTPUT = BUILD_ROOT / "ci" / "coverage"
TOOLS = BUILD_ROOT / "library-coverage-tools"
INPUTS = BUILD_ROOT / "ci" / "coverage-inputs"
WHEELS = BUILD_ROOT / "isaacsim-libraries-artifacts/coverage"
SUITES = (
    "unit-native",
    "unit-python",
    "examples-asset",
    "examples-simulation",
    "examples-robot_motion",
    "examples-rendering",
    "examples-other",
    "examples-integration",
    "wheels",
    "cpp-tests",
    "newton-xpbd",
    "newton-mujoco-warp-cpu",
    "newton-mujoco-warp-gpu",
    "newton-mujoco-cpu",
    "newton-featherstone",
)
# Pre-merge native traces in at most this many parallel gcovr processes, each handling at least this many traces.
PREMERGE_MAX_GROUPS = 4
PREMERGE_MIN_GROUP_SIZE = 3
PROFILES = {"standard": "isaacsim-libraries-release", "cpp-tests": "isaacsim-libraries-cpp-tests"}


def get_source_commit() -> str:
    """Identify coverage inputs using the CI commit or the local checkout's HEAD.

    Returns:
        Commit hash the coverage inputs belong to.

    Raises:
        RuntimeError: The coverage commit cannot be determined or is empty.
    """
    if commit := os.environ.get("CI_COMMIT_SHA", "").strip():
        return commit
    try:
        result = subprocess.run(
            ["git", "rev-parse", "--verify", "HEAD"], cwd=ROOT, check=True, capture_output=True, text=True
        )
    except (OSError, subprocess.CalledProcessError) as error:
        raise RuntimeError("Cannot determine the coverage commit; run from a Git checkout with a valid HEAD") from error
    commit = result.stdout.strip()
    if not commit:
        raise RuntimeError("Git returned an empty coverage commit")
    return commit


def run(command: list[str | Path], *, env: dict[str, str], check: bool = True) -> int:
    """Run a coverage build or reporting command from the source checkout."""
    print("Running: " + " ".join(map(str, command)), flush=True)
    return subprocess.run(list(map(str, command)), cwd=ROOT, env=env, check=check).returncode


def read_python_paths(build: Path) -> list[tuple[Path, Path]]:
    """Read source/stage mappings emitted by registered Python modules.

    Args:
        build: CMake build directory.

    Returns:
        Pairs of source and staged Python paths.

    Raises:
        RuntimeError: The build contains no Python source mappings.
    """
    paths = []
    state = build / "artifact-state.json"
    producer = json.loads(state.read_text())["repository_root"] if state.exists() else str(ROOT)
    for mapping in sorted((build / "coverage-paths").glob("*.txt")):
        source, stage = mapping.read_text(encoding="utf-8").splitlines()
        paths.append(tuple(ROOT / Path(value).relative_to(producer) for value in (source, stage)))
    if not paths:
        raise RuntimeError(f"No Python source mappings found in {build}")
    return paths


def write_python_config(tools: Path, output: Path, paths: list[tuple[Path, Path]], *, capture: bool) -> Path:
    """Map staged copies to sources and include unimported modules in the denominator."""
    config = configparser.ConfigParser(interpolation=None)
    branch = python_branch_coverage()
    config["run"] = {
        "branch": str(branch).lower(),
        "parallel": "true",
        "data_file": str(output / "raw" / ".coverage"),
        "sigterm": "true",
        "concurrency": "multiprocessing,thread",
        "patch": "\n_exit\nexecv",
    }
    if not branch:
        # Before Python 3.14, branch measurement forces the settrace core, which slows every frame, measured or not:
        # MuJoCo model setup in mujoco_warp ran about 6x slower under it. sys.monitoring measures lines at full speed.
        config["run"]["core"] = "sysmon"
    if capture:
        config["run"]["include"] = "\n" + "\n".join(
            [*(str(path / "*") for pair in paths for path in pair), "*/isaacsim/*", "*/isaacsim_deprecated/*"]
        )
    else:
        config["run"]["source"] = str(ROOT / "source/libraries")
    aliases = {}
    for index, (source, stage) in enumerate(sorted(paths, key=lambda pair: len(pair[1].parts), reverse=True)):
        parts = stage.parts
        start = next((i for i, part in enumerate(parts) if part in {"isaacsim", "isaacsim_deprecated"}), len(parts) - 1)
        suffix = Path(*parts[start:]).as_posix()
        aliases[f"module_{index}"] = f"\n{source}\n*/{source.relative_to(ROOT).as_posix()}\n{stage}\n*/{suffix}"
    config["paths"] = aliases
    config["report"] = {
        "include_namespace_packages": "true",
        "omit": "\n*/tests/*",
        "include": "\n" + "\n".join(str(source / "*") for source, _ in paths),
        # Warp executes these function bodies as compiled kernels, outside Python tracing.
        "exclude_also": r"@(wp|warp)\.(kernel|func)\b",
    }
    destination = tools / ("coverage.rc" if capture else "report.rc")
    with destination.open("w", encoding="utf-8") as stream:
        config.write(stream)
    return destination


def merge_native_lines(reports: list[dict]) -> dict:
    """Union source-line hits; compiler branch/function IDs cannot be merged across profiles."""
    merged: dict[str, dict[int, dict]] = {}
    for report in reports:
        for entry in report["files"]:
            lines = merged.setdefault(entry["file"], {})
            for line in entry["lines"]:
                number = line["line_number"]
                if number not in lines:
                    lines[number] = copy.deepcopy(line)
                    lines[number]["branches"] = []
                    lines[number].pop("gcovr/decision", None)
                    lines[number].pop("gcovr/calls", None)
                    lines[number].pop("conditions", None)
                    lines[number].pop("function_name", None)
                else:
                    lines[number]["count"] += line["count"]
    return {
        "gcovr/format_version": reports[0]["gcovr/format_version"],
        "files": [
            {"file": name, "lines": [lines[number] for number in sorted(lines)], "functions": []}
            for name, lines in sorted(merged.items())
        ],
    }


def line_counts(covered: int, total: int) -> dict:
    """Return counts and a line-only percentage; empty sources have no percentage."""
    return {"covered": covered, "total": total, "percent": round(100 * covered / total, 2) if total else None}


# Directories of source/libraries that own library modules, and the namespace of the modules in each.
LIBRARY_GROUP_NAMESPACES = {
    ("isaacsim",): "isaacsim",
    ("isaacsim_deprecated",): "isaacsim.deprecated",
    ("isaacsim_usd_schemas", "sensors", "isaacsim", "sensors", "schema"): "isaacsim.sensors.schema",
}


def module_for_file(filename: str) -> str:
    """Group authored library sources by the directory owning their implementation.

    Args:
        filename: Path of an authored library source file.

    Returns:
        Name of the library module owning the file.

    Raises:
        ValueError: The file is not a library source or its module cannot be identified.
    """
    parts = Path(filename).parts
    try:
        start, namespace, is_schema_package = next(
            (i + len(prefix), namespace, prefix[0] == "isaacsim_usd_schemas")
            for i in range(len(parts))
            for prefix, namespace in LIBRARY_GROUP_NAMESPACES.items()
            if parts[i : i + len(prefix)] == prefix
        )
    except StopIteration as error:
        raise ValueError(f"Not a library source: {filename}") from error
    if is_schema_package:
        return namespace
    end = next(
        (i for i in range(start, len(parts)) if parts[i] in {"python", "src", "include", "private", "bindings"}),
        None,
    )
    if end is None:
        raise ValueError(f"Cannot identify library module: {filename}")
    return ".".join((namespace, *parts[start:end]))


def build_summary(python_report: dict, native_report: dict, statuses: dict[str, int]) -> dict:
    """Keep Python and native line measurements separate, with weighted totals.

    Args:
        python_report: Python line measurements.
        native_report: Native line measurements.
        statuses: Test job statuses.

    Returns:
        Coverage summary with separate and weighted totals.

    Raises:
        RuntimeError: A collector produced no executable library lines.
    """
    modules: dict[str, dict] = {}
    totals = {language: [0, 0] for language in ("python", "native")}
    entries = [
        (name, "python", row["summary"]["covered_lines"], row["summary"]["num_statements"])
        for name, row in python_report["files"].items()
    ]
    for row in native_report["files"]:
        lines = [
            line for line in row["lines"] if not line.get("gcovr/excluded", False) and not line.get("noncode", False)
        ]
        entries.append((row["file"], "native", sum(line["count"] > 0 for line in lines), len(lines)))
    for filename, language, covered, total in entries:
        module = module_for_file(filename)
        counts = modules.setdefault(module, {}).setdefault(language, [0, 0])
        counts[0] += covered
        counts[1] += total
        totals[language][0] += covered
        totals[language][1] += total
    if any(total == 0 for _, total in totals.values()):
        raise RuntimeError("A collector produced no executable library lines; refusing an empty coverage report")
    return {
        "schema_version": 1,
        "platform": "linux-x86_64",
        "created_at": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "commit": get_source_commit(),
        "pipeline_url": os.environ.get("CI_PIPELINE_URL", ""),
        "test_exit_codes": statuses,
        "tests_passed": all(code == 0 for code in statuses.values()),
        "totals": {language: line_counts(*counts) for language, counts in totals.items()},
        "modules": [
            {"name": name, **{language: line_counts(*counts) for language, counts in languages.items()}}
            for name, languages in sorted(modules.items())
        ],
    }


def write_dashboard(summary: dict, output: Path) -> None:
    """Write a self-contained snapshot dashboard and its machine-readable data."""

    def cell(counts: dict | None) -> str:
        if not counts or counts["percent"] is None:
            return "<td>—</td>"
        return (
            f'<td><strong>{counts["percent"]:.2f}%</strong> <small>({counts["covered"]}/{counts["total"]})</small></td>'
        )

    rows = "\n".join(
        f'<tr><th>{html.escape(module["name"])}</th>{cell(module.get("python"))}' f'{cell(module.get("native"))}</tr>'
        for module in summary["modules"]
    )
    status = ""
    if not summary["tests_passed"]:
        status = '<div class="panel"><strong>Tests failed — coverage is from a partial test run</strong></div>'
    template = Path(__file__).with_name("library_coverage.html").read_text(encoding="utf-8")
    replacements = {
        "__ROWS__": rows,
        "__TOTALS__": cell(summary["totals"]["python"]) + cell(summary["totals"]["native"]),
        "__STATUS__": status,
        "__COMMIT__": html.escape(summary["commit"][:12] or "Local run"),
        "__TIMESTAMP__": html.escape(summary["created_at"]),
    }
    for marker, value in replacements.items():
        template = template.replace(marker, value)
    (output / "index.html").write_text(template, encoding="utf-8")
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")


def build_native_exit_helper(compiler: Path, destination: Path, env: dict[str, str]) -> Path:
    """Flush native counters when vendor shutdown skips GCC's exit handlers."""
    helper = destination / "libisaacsim-gcov-exit.so"
    run(
        [
            compiler,
            "-std=c++17",
            "-shared",
            "-fPIC",
            ROOT / "source/libraries/testing/coverage/GcovExit.cpp",
            "-o",
            helper,
            "-lgcov",
        ],
        env=env,
    )
    return helper


def normalize_python_xml(filename: Path) -> None:
    """Give GitLab unambiguous repository-relative filenames for merge-request annotations."""
    tree = ET.parse(filename)
    for entry in tree.findall(".//class"):
        path = Path(entry.attrib["filename"])
        if not path.is_absolute():
            path = ROOT / "source/libraries" / path
        entry.set("filename", path.relative_to(ROOT).as_posix())
    for source in tree.findall("./sources/source"):
        source.text = str(ROOT)
    tree.write(filename, encoding="utf-8", xml_declaration=True)


def seed_python_sources(python: Path, report_config: Path, env: dict[str, str]) -> None:
    """Include authored files never imported by any suite in the coverage denominator."""
    run(
        [
            python,
            "-c",
            """
import sys
from pathlib import Path
from coverage import Coverage
cov = Coverage(config_file=sys.argv[1])
cov.load()
files = {str(path) for pattern in cov.config.report_include
         for path in Path(pattern.removesuffix('*')).rglob('*.py') if 'tests' not in path.parts}
cov.get_data().touch_files(files)
cov.save()
""",
            report_config,
        ],
        env=env,
    )


def write_python_reports(python: Path, report_config: Path, report_env: dict[str, str]) -> None:
    """Combine the Python traces and write the JSON, XML, and HTML reports."""
    python_output = OUTPUT / "python"
    python_output.mkdir(parents=True, exist_ok=True)
    run([python, "-m", "coverage", "combine", f"--rcfile={report_config}", "--keep"], env=report_env)
    seed_python_sources(python, report_config, report_env)

    def render(command: str, option: str, destination: str) -> None:
        """Write one Python coverage report.

        Args:
            command: ``coverage`` subcommand that selects the report format.
            option: Output option for the subcommand.
            destination: Report file or directory, relative to the Python report directory.
        """
        run(
            [python, "-m", "coverage", command, f"--rcfile={report_config}", option, python_output / destination],
            env=report_env,
        )

    # The three renderers only read the combined data file, so they run side by side.
    with ThreadPoolExecutor(max_workers=3) as pool:
        for future in [
            pool.submit(render, "json", "-o", "coverage.json"),
            pool.submit(render, "xml", "-o", "coverage.xml"),
            pool.submit(render, "html", "-d", "html"),
        ]:
            future.result()
    normalize_python_xml(python_output / "coverage.xml")


def write_reports(
    python: Path, native_reports: list[dict], statuses: dict[str, int], report_env: dict[str, str]
) -> int:
    """Publish the combined native report and dashboard once the Python and per-profile reports exist."""
    python_output = OUTPUT / "python"
    merged = merge_native_lines(native_reports)
    combined_path = OUTPUT / "native" / "coverage.json"
    combined_path.parent.mkdir(parents=True, exist_ok=True)
    combined_path.write_text(json.dumps(merged) + "\n", encoding="utf-8")
    run(
        [
            python,
            "-m",
            "gcovr",
            "--root",
            ROOT,
            "--add-tracefile",
            combined_path,
            "--xml",
            OUTPUT / "native/coverage.xml",
            "--html-details",
            OUTPUT / "native/index.html",
            "--html-template-dir",
            Path(__file__).with_name("coverage_templates"),
        ],
        env=report_env,
    )
    python_report = json.loads((python_output / "coverage.json").read_text(encoding="utf-8"))
    summary = build_summary(python_report, merged, statuses)
    write_dashboard(summary, OUTPUT)
    for language, counts in summary["totals"].items():
        print(f"{language.upper()} LINE COVERAGE: {counts['percent']:.2f}% ({counts['covered']}/{counts['total']})")
    covered = sum(counts["covered"] for counts in summary["totals"].values())
    total = sum(counts["total"] for counts in summary["totals"].values())
    print(f"COMBINED LINE COVERAGE: {100 * covered / total:.2f}% ({covered}/{total})")
    run(
        [python, Path(__file__).with_name("library_mr_coverage.py"), "--root", ROOT, "--coverage-dir", OUTPUT],
        env=report_env,
    )
    return 1 if any(statuses.values()) else 0


def python_branch_coverage() -> bool:
    """Measure Python branches unless the pipeline opts out; every job in one pipeline must agree."""
    return os.environ.get("ISAACSIM_PYTHON_BRANCH_COVERAGE", "true") == "true"


def coverage_enabled() -> bool:
    """Keep ordinary test commands unchanged when CI coverage is disabled."""
    return os.environ.get("RUN_LIBRARY_COVERAGE", "false") == "true" and os.environ.get("RUN_TESTS", "true") == "true"


def install_tools(*, native: bool = True) -> tuple[Path, Path, dict[str, str]]:
    """Bootstrap only the pinned reporting/compiler environment, without building libraries."""
    sys.path.insert(0, str(ROOT / "tools"))
    from pixi_run import ensure_pixi

    env = os.environ.copy()
    env.pop("COVERAGE_PROCESS_START", None)
    python = Path(sys.executable)
    if native:
        from ci.pixi_dependency_cache import restore_cache

        # Coverage bootstraps Pixi before the test launcher can restore its bundle.
        restore_cache(ROOT)
        pixi = ensure_pixi(repository_root=ROOT)
        run(
            [pixi, "install", "--manifest-path", ROOT / "pixi.toml", "--locked", "--environment", "build-driver"],
            env=env,
        )
        python = ROOT / ".pixi/envs/build-driver/bin/python"
    gcov = python.with_name("x86_64-conda-linux-gnu-gcov")
    TOOLS.mkdir(parents=True, exist_ok=True)
    run(
        [
            python,
            "-m",
            "pip",
            "install",
            "--upgrade",
            "--target",
            TOOLS,
            "-r",
            ROOT / "tools/github/ci/requirements-coverage.txt",
        ],
        env=env,
    )
    return python, gcov, env | {"PYTHONPATH": str(TOOLS)}


def prepare_build() -> int:
    """Build the coverage-instrumented standard test tree and wheels in their own CI job.

    The tree is configured first when needed, since the coverage configuration maps the Python sources it registers.

    Returns:
        Zero after the instrumented tree and wheels are built.

    Raises:
        RuntimeError: Coverage is disabled, so this job would upload an uninstrumented tree.
    """
    if not coverage_enabled():
        raise RuntimeError("Coverage is disabled; the coverage build job must not run")
    _, _, env = install_tools()
    build = BUILD_ROOT / PROFILES["standard"]
    if not (build / "coverage-paths").is_dir():
        run([ROOT / "build.sh", "libraries", "-r", "--profile", "standard", "--generate"], env=env)
    paths = read_python_paths(build)
    write_python_config(TOOLS, OUTPUT, paths, capture=True)
    shutil.rmtree(WHEELS, ignore_errors=True)
    run(
        [
            ROOT / "build.sh",
            "libraries",
            "-r",
            "--rebuild",
            "--profile",
            "standard",
            "--coverage",
            "--wheel",
            "--skip-developer-environment",
            "--output-dir",
            WHEELS,
        ],
        env=env | {"ISAACSIM_PYTHON_COVERAGE_DIR": str(TOOLS)},
    )
    # Build/storage charts describe the release build job's metrics. Consumers extract this tree beside that job's
    # artifact, so the instrumented build must not carry a second copy.
    (build / "source-build-metrics.json").unlink(missing_ok=True)
    for data in build.rglob("*.gcda"):
        data.unlink()
    return 0


def premerge_traces(python: Path, traces: list[Path], scratch: Path, env: dict[str, str]) -> list[Path]:
    """Merge groups of native traces and return the partial traces.

    Args:
        python: Interpreter that provides gcovr.
        traces: Native traces to merge.
        scratch: Directory that receives the partial traces.
        env: Environment for gcovr.

    Returns:
        The partial traces, or ``traces`` unchanged when there are too few to benefit.
    """
    groups = min(PREMERGE_MAX_GROUPS, len(traces) // PREMERGE_MIN_GROUP_SIZE)
    if groups < 2:
        return traces
    partials = [scratch / f"partial-{index}.json" for index in range(groups)]

    # gcovr merges its --add-tracefile inputs serially, and that merge dominates report time. Its JSON output is
    # itself a trace, so merging in two levels gives the same final report with the first level run concurrently.
    def merge(index: int) -> None:
        """Merge one group of traces into its partial trace.

        Args:
            index: Group to merge; it takes every ``groups``-th trace starting at this position.
        """
        run(
            [
                python,
                "-m",
                "gcovr",
                "--root",
                ROOT,
                *[arg for trace in traces[index::groups] for arg in ("--add-tracefile", trace)],
                "--json",
                partials[index],
            ],
            env=env,
        )

    with ThreadPoolExecutor(max_workers=groups) as pool:
        for future in [pool.submit(merge, index) for index in range(groups)]:
            future.result()
    return partials


def write_native_report(python: Path, traces: list[Path], destination: Path, env: dict[str, str]) -> dict:
    """Let gcovr merge compatible traces and render detailed source reports."""
    destination.mkdir(parents=True, exist_ok=True)
    # Partial traces stay outside the published report directory, even if the process is killed mid-merge.
    with tempfile.TemporaryDirectory(prefix="gcovr-premerge-") as scratch:
        inputs = premerge_traces(python, traces, Path(scratch), env)
        run(
            [
                python,
                "-m",
                "gcovr",
                "--root",
                ROOT,
                *[arg for trace in inputs for arg in ("--add-tracefile", trace)],
                "--json",
                destination / "coverage.json",
                "--xml",
                destination / "coverage.xml",
                "--html-details",
                destination / "index.html",
                "--html-template-dir",
                Path(__file__).with_name("coverage_templates"),
            ],
            env=env,
        )
    return json.loads((destination / "coverage.json").read_text())


def read_gcov_documents(notes: list[Path], build: Path, gcov: Path, env: dict[str, str]) -> Iterator[dict]:
    """Read counters with one worker by default, preserving source order.

    Args:
        notes: GCC notes files to process.
        build: CMake build directory.
        gcov: Path of the ``gcov`` executable.
        env: Environment for the ``gcov`` processes.

    Yields:
        Parsed GCC JSON document for each notes file, in source order.

    Raises:
        ValueError: ``ISAACSIM_COVERAGE_JOBS`` is less than one.
    """
    jobs = int(env.get("ISAACSIM_COVERAGE_JOBS", "1"))
    if jobs < 1:
        raise ValueError("ISAACSIM_COVERAGE_JOBS must be positive")

    def read_note(note: Path) -> subprocess.CompletedProcess:
        return subprocess.run(
            [str(gcov), "--json-format", "--branch-probabilities", "--stdout", str(note)],
            cwd=build,
            env=env,
            check=True,
            capture_output=True,
            text=True,
        )

    with ThreadPoolExecutor(max_workers=jobs) as executor:
        # Bound retained JSON output as well as processes: CUDA/header traces can be large.
        for offset in range(0, len(notes), jobs):
            for result in executor.map(read_note, notes[offset : offset + jobs]):
                if result.stderr:
                    print(result.stderr, file=sys.stderr, end="")
                yield json.loads(result.stdout)


def collect_relocated_native(build: Path, destination: Path, gcov: Path, env: dict[str, str]) -> None:
    """Read GCC's JSON counters without opening paths embedded by a different CI runner.

    GCC's JSON does not require the original source checkout to exist. Translate
    JSON v1 (the pinned GCC 13) and v2 into gcovr's trace format; gcovr 8.6 only
    accepts v2 directly. Branch identities remain local to each compiled profile.

    Args:
        build: CMake build directory.
        destination: Directory receiving the report.
        gcov: Path of the ``gcov`` executable.
        env: Environment for the ``gcov`` processes.

    Raises:
        RuntimeError: No native test counters are found, a GCC JSON format is unsupported, a native source is missing,
            or no authored native sources are measured.
    """
    producer = Path(json.loads((build / "artifact-state.json").read_text())["repository_root"])
    files = []
    notes = [path for path in build.rglob("*.gcno") if "_deps" not in path.parts]
    if not notes or not any(build.rglob("*.gcda")):
        raise RuntimeError(f"No native test counters found in {build}")
    for document in read_gcov_documents(sorted(notes), build, gcov, env):
        if document["format_version"] not in {"1", "2"}:
            raise RuntimeError(f"Unsupported GCC JSON format: {document['format_version']}")
        for entry in document["files"]:
            path = Path(os.path.normpath(str(Path(document["current_working_directory"]) / entry["file"])))
            try:
                relative = path.relative_to(producer)
            except ValueError:
                continue
            if not relative.as_posix().startswith("source/libraries/isaacsim/") or "tests" in relative.parts:
                continue
            if not (ROOT / relative).is_file():
                raise RuntimeError(f"Missing native source: {relative}")
            lines = []
            for line in entry["lines"]:
                branches = []
                for number, branch in enumerate(line["branches"]):
                    count = branch["count"]
                    if count < 0:
                        print(
                            f"Warning: Negative GCC branch counter in {relative}:{line['line_number']}", file=sys.stderr
                        )
                    branches.append(
                        {
                            "branchno": number,
                            "count": max(0, count),
                            "fallthrough": branch["fallthrough"],
                            "throw": branch["throw"],
                            **{
                                key: branch[key] for key in ("source_block_id", "destination_block_id") if key in branch
                            },
                        }
                    )
                count = line["count"]
                if count < 0:
                    print(f"Warning: Negative GCC line counter in {relative}:{line['line_number']}", file=sys.stderr)
                lines.append(
                    {
                        "line_number": line["line_number"],
                        "count": max(0, count),
                        "function_name": line.get("function_name"),
                        "branches": branches,
                        **{key: line[key] for key in ("block_ids", "calls") if key in line},
                        "conditions": [
                            {"conditionno": number, **condition}
                            for number, condition in enumerate(line.get("conditions", []))
                        ],
                    }
                )
            functions = [
                {
                    "name": function["name"],
                    "demangled_name": function["demangled_name"],
                    "lineno": function["start_line"],
                    "execution_count": function["execution_count"],
                    "blocks_percent": (
                        100 * function["blocks_executed"] / function["blocks"] if function["blocks"] else 0
                    ),
                }
                for function in entry["functions"]
            ]
            files.append({"file": relative.as_posix(), "lines": lines, "functions": functions})
    if not files:
        raise RuntimeError("No authored native library sources were measured")
    destination.write_text(json.dumps({"gcovr/format_version": "0.14", "files": files}) + "\n")


def run_python_probe(command: list[str]) -> int:
    """Run a Python-only integration probe without requiring authored native counters.

    Args:
        command: Existing test command, whose failure status is retained.

    Returns:
        The test command's exit status.

    Raises:
        RuntimeError: Enabled Python coverage produced no counters.

    Example:

        Run a probe from a prepared worker checkout.

        .. code-block:: python

            import sys
            from tools.github.ci.library_coverage import run_python_probe

            test = "source/libraries/isaacsim/usd/ovstage/tests/python/test_storage_auth.py"
            status = run_python_probe([sys.executable, "-m", "pytest", test])
            print(status)
    """
    if not coverage_enabled():
        return run(command, env=os.environ.copy(), check=False)
    _, _, env = install_tools()
    output = INPUTS / "python-probe"
    shutil.rmtree(output, ignore_errors=True)
    (output / "raw").mkdir(parents=True, exist_ok=True)
    paths = read_python_paths(BUILD_ROOT / PROFILES["standard"])
    config = write_python_config(TOOLS, output, paths, capture=True)
    env.update(ISAACSIM_PYTHON_COVERAGE_DIR=str(TOOLS), COVERAGE_PROCESS_START=str(config))
    status = run(command, env=env, check=False)
    if not list((output / "raw").glob(".coverage.*")):
        raise RuntimeError("No Python coverage was collected by the integration probe")
    return status


def run_suite(suite: str, command: list[str]) -> int:
    """Run an existing CI command once, retaining counters and its failure status.

    Args:
        suite: Name of the test suite.
        command: Command that runs the suite.

    Returns:
        Exit status of the command.

    Raises:
        RuntimeError: No Python coverage was collected by the suite.
    """
    enabled = coverage_enabled()
    if not enabled:
        return run(command, env=os.environ.copy(), check=False)
    if suite == "cpp-tests":
        run(
            [
                ROOT / "build.sh",
                "libraries",
                "-r",
                "--rebuild",
                "--profile",
                "cpp-tests",
                "--coverage",
            ],
            env=os.environ.copy(),
        )
    commit = get_source_commit()
    _, gcov, report_env = install_tools()
    profile = "cpp-tests" if suite == "cpp-tests" else "standard"
    build = BUILD_ROOT / PROFILES[profile]
    paths = read_python_paths(build) if profile == "standard" else []
    output = INPUTS / suite
    shutil.rmtree(output, ignore_errors=True)
    (output / "raw").mkdir(parents=True)
    if paths:
        config = write_python_config(TOOLS, output, paths, capture=True)
    state = json.loads((build / "artifact-state.json").read_text())
    helper = build_native_exit_helper(gcov.with_name("x86_64-conda-linux-gnu-g++"), TOOLS, report_env)
    env = os.environ | {
        "GCOV_PREFIX": str(ROOT),
        "GCOV_PREFIX_STRIP": str(len(Path(state["repository_root"]).parts) - 1),
        "LD_PRELOAD": str(helper) + (":" + os.environ["LD_PRELOAD"] if os.environ.get("LD_PRELOAD") else ""),
    }
    if paths:
        env.update(ISAACSIM_PYTHON_COVERAGE_DIR=str(TOOLS), COVERAGE_PROCESS_START=str(config))
    for data in build.rglob("*.gcda"):
        data.unlink()
    statuses = {}
    try:
        statuses[suite] = run(command, env=env, check=False)
        if suite == "wheels":
            # Keep release-wheel validation/metrics, then smoke-test instrumented wheels
            # in a clean installation (no second install-size benchmark).
            statuses["wheels-native"] = run(
                [
                    ROOT / "build.sh",
                    "libraries",
                    "--validate-wheelhouse",
                    WHEELS,
                    "--install-metrics-output",
                    output / "wheel_install_metrics.json",
                ],
                env=env | {"ISAACSIM_COVERAGE_WHEEL_SMOKE": "1"},
                check=False,
            )
        if paths and not list((output / "raw").glob(".coverage.*")):
            raise RuntimeError(f"No Python coverage was collected by {suite}")
        collect_relocated_native(build, output / "native.json", gcov, report_env)
    finally:
        metadata = {
            "schema_version": 1,
            "commit": commit,
            "profile": profile,
            "statuses": statuses,
            "paths": [[str(source.relative_to(ROOT)), str(stage.relative_to(ROOT))] for source, stage in paths],
        }
        (output / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    return 1 if any(statuses.values()) else 0


def aggregate() -> int:
    """Combine all required test-job artifacts without rebuilding or rerunning tests.

    Returns:
        Process exit status.

    Raises:
        RuntimeError: Coverage artifacts are missing or belong to a different commit.
    """
    missing = [
        suite
        for suite in SUITES
        if not (INPUTS / suite / "metadata.json").is_file() or not (INPUTS / suite / "native.json").is_file()
    ]
    if missing:
        raise RuntimeError(
            f"Missing coverage artifacts from {', '.join(missing)}. "
            "Run the coverage-enabled test jobs or extract their _build/ci/coverage-inputs artifacts "
            "into the repository root. "
            "The report command does not run tests; any existing dashboard has been left unchanged."
        )
    commit = get_source_commit()
    statuses = {}
    paths = set()
    raw_inputs = []
    profiles = {profile: [] for profile in PROFILES}
    for suite in SUITES:
        source = INPUTS / suite
        metadata = json.loads((source / "metadata.json").read_text())
        if metadata["commit"] != commit:
            raise RuntimeError(
                f"Coverage artifact from another commit: {suite} "
                f"(artifact: {metadata['commit'] or 'missing'}, checkout: {commit})"
            )
        statuses.update(metadata["statuses"])
        paths.update((ROOT / first, ROOT / second) for first, second in metadata["paths"])
        profiles[metadata["profile"]].append(source / "native.json")
        raw_files = list((source / "raw").glob(".coverage.*"))
        if suite != "cpp-tests" and not raw_files:
            raise RuntimeError(f"Missing Python coverage artifacts from {suite}")
        for number, raw in enumerate(raw_files):
            raw_inputs.append((raw, f".coverage.{suite}.{number}"))
    # Validate every suite before installing tools or replacing a previous dashboard.
    python, _, env = install_tools(native=False)
    shutil.rmtree(OUTPUT, ignore_errors=True)
    (OUTPUT / "raw").mkdir(parents=True)
    for raw, name in raw_inputs:
        shutil.copy2(raw, OUTPUT / "raw" / name)
    report_config = write_python_config(TOOLS, OUTPUT, sorted(paths), capture=False)
    # The Python report and each native profile report read disjoint inputs; the slow gcovr merges dominate.
    with ThreadPoolExecutor(max_workers=len(profiles) + 1) as pool:
        python_report = pool.submit(write_python_reports, python, report_config, env)
        native_jobs = [
            pool.submit(write_native_report, python, traces, OUTPUT / "native" / profile, env)
            for profile, traces in profiles.items()
        ]
        native_reports = [job.result() for job in native_jobs]
        python_report.result()
    return write_reports(python, native_reports, statuses, env)


def main() -> int:
    """Prepare coverage binaries, wrap a test command, or aggregate its artifacts."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("prepare-build")
    commands.add_parser("report")
    test = commands.add_parser("test")
    test.add_argument("suite", choices=SUITES)
    test.add_argument("command", nargs=argparse.REMAINDER)
    probe = commands.add_parser("python-probe")
    probe.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if sys.platform != "linux" or platform.machine() != "x86_64":
        parser.error("This coverage workflow currently supports Linux x86_64 only")
    if args.action == "prepare-build":
        return prepare_build()
    if args.action == "report":
        return aggregate()
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not command:
        parser.error("A test command is required after --")
    if args.action == "python-probe":
        return run_python_probe(command)
    return run_suite(args.suite, command)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (RuntimeError, subprocess.CalledProcessError) as error:
        print(f"Coverage failed: {error}", file=sys.stderr)
        raise SystemExit(1) from error
