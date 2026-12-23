#!/usr/bin/env python3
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

"""Install and validate a completed source-library wheelhouse."""

from __future__ import annotations

import argparse
import email.parser
import hashlib
import importlib.metadata
import json
import os
import re
import subprocess
import sys
import tempfile
import time
import zipfile
from pathlib import Path
from types import ModuleType

from packaging.requirements import Requirement
from packaging.utils import InvalidName, canonicalize_name

_IMPORT_MODULE_CODE = """\
import importlib
import os
import site
import sys
from pathlib import Path

if coverage_tools := os.environ.get("ISAACSIM_PYTHON_COVERAGE_DIR"):
    sys.path.insert(0, coverage_tools)
    try:
        import coverage
        coverage.process_startup()
    finally:
        sys.path.remove(coverage_tools)
sys.path.insert(0, sys.argv[1])
target = Path(sys.argv[1]).resolve()
original = set(sys.path)
site.addsitedir(sys.argv[1])
for entry in set(sys.path) - original:
    if not Path(entry).resolve().is_relative_to(target):
        raise RuntimeError(f"Installed .pth adds an external path: {entry}")
module = importlib.import_module(sys.argv[2])
origin = getattr(module, "__file__", None)
paths = [origin] if origin else list(getattr(module, "__path__", ()))
if not paths or any(not Path(path).resolve().is_relative_to(target) for path in paths):
    raise RuntimeError(f"{module.__name__} did not load from {target}: {paths}")
"""


def _parse_arguments() -> argparse.Namespace:
    """Parse command-line arguments.

    Returns:
        Parsed arguments.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wheel_directory", type=Path, help="Directory containing wheel artifacts.")
    parser.add_argument(
        "--requirement",
        action="append",
        default=[],
        help="Select a local library by name and optional extras, e.g. isaacsim-rendering[lite-gl]. Repeat to combine roots.",
    )
    parser.add_argument(
        "--forbid-distribution",
        action="append",
        default=[],
        help="Fail if this distribution is installed. The name must occur in local or resolved wheel metadata.",
    )
    parser.add_argument(
        "--metrics-output",
        type=Path,
        required=True,
        help="Path for install metrics JSON.",
    )
    return parser.parse_args()


def _read_wheel_metadata(wheel: Path) -> email.message.Message:
    """Read the unique distribution metadata document from a wheel.

    Args:
        wheel: Wheel artifact to inspect.

    Returns:
        Parsed distribution metadata.

    Raises:
        RuntimeError: If the wheel does not contain exactly one metadata document.
    """
    with zipfile.ZipFile(wheel) as archive:
        metadata_paths = [path for path in archive.namelist() if path.endswith(".dist-info/METADATA")]
        if len(metadata_paths) != 1:
            raise RuntimeError(f"Expected one METADATA file in {wheel}")
        return email.parser.BytesParser().parsebytes(archive.read(metadata_paths[0]))


def _validate_forbidden_names(wheels: list[Path], forbidden: list[str]) -> None:
    """Reject misspelled absence assertions using available dependency metadata.

    Args:
        wheels: All local wheels and downloaded dependency wheels, including unselected local roots.
        forbidden: Distribution names that must be absent.

    Raises:
        RuntimeError: If a name is invalid or absent from the available metadata.
    """
    if not forbidden:
        return
    requested = set()
    for name in forbidden:
        try:
            requested.add(canonicalize_name(name, validate=True))
        except InvalidName as error:
            raise RuntimeError(f"Invalid forbidden distribution name: {name}") from error
    known = set()
    for wheel in wheels:
        metadata = _read_wheel_metadata(wheel)
        known.add(canonicalize_name(metadata["Name"]))
        known.update(canonicalize_name(Requirement(value).name) for value in metadata.get_all("Requires-Dist", []))
    if unknown := requested - known:
        raise RuntimeError(
            f"Unknown forbidden distributions: {', '.join(sorted(unknown))}. "
            "Names must occur in local or resolved wheel metadata, including optional requirements."
        )


def _select_wheel_requirements(wheels: list[Path], selectors: list[str]) -> tuple[list[Path], list[str]]:
    """Select local wheel roots and validate their requested extras.

    Args:
        wheels: Available local wheels.
        selectors: Distribution names with optional extras, without version constraints.

    Returns:
        Selected wheels and direct pip requirements for those exact artifacts.

    Raises:
        RuntimeError: If a selector is ambiguous, unsupported, or requests an unknown extra.
    """
    if not selectors:
        return wheels, [str(wheel) for wheel in wheels]
    requested: dict[str, set[str]] = {}
    for selector in selectors:
        requirement = Requirement(selector)
        if requirement.specifier or requirement.marker is not None or requirement.url is not None:
            raise RuntimeError(f"Select a local wheel by name and extras only: {selector}")
        name = _canonical_distribution_name(requirement.name)
        requested.setdefault(name, set()).update(_canonical_distribution_name(extra) for extra in requirement.extras)

    selected, requirements = [], []
    for name, extras in sorted(requested.items()):
        matches = [wheel for wheel in wheels if _wheel_distribution_name(wheel) == name]
        if len(matches) != 1:
            raise RuntimeError(f"Expected one local wheel for {name}, found {len(matches)}")
        wheel = matches[0]
        metadata = _read_wheel_metadata(wheel)
        provided = {_canonical_distribution_name(extra) for extra in metadata.get_all("Provides-Extra", [])}
        if missing := extras - provided:
            raise RuntimeError(f"Unknown extras for {name}: {', '.join(sorted(missing))}")
        suffix = f"[{','.join(sorted(extras))}]" if extras else ""
        selected.append(wheel)
        requirements.append(f"{name}{suffix} @ {wheel.resolve().as_uri()}")
    return selected, requirements


def _validate_absent_distributions(install_directory: Path, forbidden: list[str]) -> None:
    """Reject unwanted distributions in a resolved installation.

    Args:
        install_directory: Isolated installation directory.
        forbidden: Distribution names that must be absent.

    Raises:
        RuntimeError: If a forbidden distribution is present.
    """
    installed = {
        _canonical_distribution_name(distribution.metadata["Name"] or "")
        for distribution in importlib.metadata.distributions(path=[str(install_directory)])
    }
    if unexpected := installed.intersection(_canonical_distribution_name(name) for name in forbidden):
        raise RuntimeError(f"Forbidden distributions installed: {', '.join(sorted(unexpected))}")


def _directory_size(path: Path) -> tuple[int, int]:
    """Measure regular files in a directory tree.

    Args:
        path: Directory to measure.

    Returns:
        Total file size and file count.
    """
    files = [candidate for candidate in path.rglob("*") if candidate.is_file() and not candidate.is_symlink()]
    return sum(candidate.stat().st_size for candidate in files), len(files)


def _canonical_distribution_name(name: str) -> str:
    """Normalize a Python distribution name for comparison.

    Args:
        name: Distribution name.

    Returns:
        PEP 503-style normalized distribution name.
    """
    return re.sub(r"[-_.]+", "-", name).lower()


def _wheel_distribution_name(wheel: Path) -> str:
    """Extract the normalized distribution name encoded in a wheel filename.

    Args:
        wheel: Wheel artifact path.

    Returns:
        Normalized distribution name.
    """
    return _canonical_distribution_name(wheel.name.split("-", 1)[0])


def _distribution_size(install_directory: Path, name: str) -> tuple[int, int]:
    """Measure files owned by one installed distribution.

    Args:
        install_directory: Clean installation root.
        name: Normalized distribution name.

    Returns:
        Installed file size and file count.

    Raises:
        RuntimeError: If the requested distribution or its file manifest is missing.
    """
    matches = [
        distribution
        for distribution in importlib.metadata.distributions(path=[str(install_directory)])
        if _canonical_distribution_name(distribution.metadata["Name"] or "") == name
    ]
    if len(matches) != 1:
        raise RuntimeError(f"Expected one installed {name} distribution, found {len(matches)}")
    files = matches[0].files
    if files is None:
        raise RuntimeError(f"Installed distribution {name} has no file manifest")

    root = install_directory.resolve()
    owned_files: set[Path] = set()
    for relative_path in files:
        path = Path(matches[0].locate_file(relative_path)).resolve()
        if not path.is_file() or path.is_symlink():
            continue
        try:
            path.relative_to(root)
        except ValueError as error:
            raise RuntimeError(f"Installed distribution {name} owns a file outside the target: {path}") from error
        owned_files.add(path)
    return sum(path.stat().st_size for path in owned_files), len(owned_files)


def _distribution_count(install_directory: Path) -> int:
    """Count distributions installed into a clean target.

    Args:
        install_directory: Clean installation root.

    Returns:
        Installed distribution count.
    """
    return sum(1 for _ in importlib.metadata.distributions(path=[str(install_directory)]))


def _measure_installed_distributions(
    install_directory: Path, root_distribution_names: set[str]
) -> list[dict[str, object]]:
    """Measure installed dependency distributions.

    Args:
        install_directory: Clean installation root.
        root_distribution_names: Normalized names of the explicitly installed wheels.

    Returns:
        Dependency distribution names, versions, installed sizes, and file counts.
    """
    rows = []
    for distribution in importlib.metadata.distributions(path=[str(install_directory)]):
        name = distribution.metadata["Name"] or ""
        normalized_name = _canonical_distribution_name(name)
        if not normalized_name or normalized_name in root_distribution_names:
            continue
        size, file_count = _distribution_size(install_directory, normalized_name)
        rows.append(
            {
                "name": name,
                "version": distribution.version,
                "installed_size_bytes": size,
                "installed_file_count": file_count,
            }
        )
    return sorted(rows, key=lambda row: (-int(row["installed_size_bytes"]), str(row["name"]).lower()))


def _download_wheel_dependencies(
    wheel_directory: Path,
    download_directory: Path,
    cache_directory: Path,
    *,
    requirements: list[str],
    use_indexes: bool = True,
) -> float:
    """Download a resolved wheelhouse for the requested wheels.

    Args:
        wheel_directory: Local wheelhouse used to resolve source-library dependencies.
        download_directory: Destination for the resolved wheel archives.
        cache_directory: Shared pip download cache.
        requirements: Explicit local root requirements, including selected extras.
        use_indexes: Whether to resolve dependencies from configured network sources.

    Returns:
        Dependency resolution and download duration in seconds.
    """
    if use_indexes:
        index_arguments = []
    else:
        index_arguments = ["--no-index"]
    download_directory.mkdir(parents=True, exist_ok=True)
    start = time.perf_counter()
    subprocess.run(
        [
            sys.executable,
            "-s",
            "-m",
            "pip",
            "download",
            "--disable-pip-version-check",
            *index_arguments,
            "--find-links",
            str(wheel_directory),
            "--cache-dir",
            str(cache_directory),
            "--dest",
            str(download_directory),
            *requirements,
        ],
        check=True,
        env={**os.environ, "PYTHONNOUSERSITE": "1"},
    )
    return time.perf_counter() - start


def _load_manifest(directory: Path) -> ModuleType:
    """Import the examples manifest module without writing bytecode into the source tree.

    Args:
        directory: CLI package directory containing ``core``.

    Returns:
        Examples manifest module.
    """
    package = sys.modules["_isaacsim_wheelhouse_cli"] = ModuleType("_isaacsim_wheelhouse_cli")
    package.__path__ = [str(directory)]
    previous, sys.dont_write_bytecode = sys.dont_write_bytecode, True
    try:
        return importlib.import_module(f"{package.__name__}.core.manifest")
    finally:
        sys.dont_write_bytecode = previous


def _validate_example_requirements(wheels: list[Path], download_directory: Path, cache_directory: Path) -> None:
    """Resolve all examples with the built libraries without installing their dependencies.

    Args:
        wheels: Built library wheels to validate together.
        download_directory: Previously downloaded library dependencies.
        cache_directory: Shared pip download cache.
    """
    source = Path(__file__).resolve().parents[2]
    manifest = _load_manifest(source / "cli")
    examples, _ = manifest._load_collection(source / "examples")
    requirements = [requirement.specifier for requirement in manifest._collect_python_packages(examples)]
    requirements.extend(manifest._read_toml(source / "cli/pyproject.toml")["project"]["dependencies"])
    subprocess.run(
        [
            sys.executable,
            "-s",
            "-m",
            "pip",
            "install",
            "--dry-run",
            "--ignore-installed",
            "--disable-pip-version-check",
            "--find-links",
            str(download_directory),
            "--cache-dir",
            str(cache_directory),
            *(str(wheel) for wheel in wheels),
            *requirements,
        ],
        check=True,
        env={**os.environ, "PYTHONNOUSERSITE": "1"},
    )


def _measure_downloaded_distributions(
    download_directory: Path, root_distribution_names: set[str]
) -> list[dict[str, object]]:
    """Measure downloaded dependency wheel archives.

    Args:
        download_directory: Directory containing the resolved wheel archives.
        root_distribution_names: Normalized names of the explicitly requested wheels.

    Returns:
        Dependency distribution names, versions, filenames, and archive sizes.
    """
    rows = []
    for wheel in download_directory.glob("*.whl"):
        name = _wheel_distribution_name(wheel)
        if name in root_distribution_names:
            continue
        filename_parts = wheel.name.split("-")
        rows.append(
            {
                "name": name,
                "version": filename_parts[1] if len(filename_parts) > 1 else None,
                "filename": wheel.name,
                "archive_size_bytes": wheel.stat().st_size,
            }
        )
    return sorted(rows, key=lambda row: (-int(row["archive_size_bytes"]), str(row["name"])))


def _install_wheels(
    wheel_directory: Path,
    install_directory: Path,
    wheels: list[Path],
    cache_directory: Path,
    *,
    use_indexes: bool = True,
    dependency_directory: Path | None = None,
    requirements: list[str] | None = None,
    report: Path | None = None,
) -> float:
    """Install wheels and their dependencies into a clean target.

    Args:
        wheel_directory: Local wheelhouse used to resolve source-library dependencies.
        install_directory: Clean installation root.
        wheels: Explicit root wheels to install.
        cache_directory: Shared pip download cache.
        use_indexes: Whether to resolve dependencies from configured network sources.
        dependency_directory: Optional local directory containing resolved dependency archives.
        requirements: Explicit local root requirements, including selected extras.
        report: Optional destination for the pip installation report.

    Returns:
        Install duration in seconds.
    """
    start = time.perf_counter()
    if use_indexes:
        index_arguments = []
    else:
        index_arguments = ["--no-index"]

    subprocess.run(
        [
            sys.executable,
            "-s",
            "-m",
            "pip",
            "install",
            "--disable-pip-version-check",
            "--ignore-installed",
            *index_arguments,
            *(["--report", str(report)] if report is not None else []),
            "--find-links",
            str(wheel_directory),
            *(["--find-links", str(dependency_directory)] if dependency_directory is not None else []),
            "--cache-dir",
            str(cache_directory),
            "--target",
            str(install_directory),
            *(requirements if requirements is not None else [str(wheel) for wheel in wheels]),
        ],
        check=True,
        env={**os.environ, "PYTHONNOUSERSITE": "1"},
    )
    return time.perf_counter() - start


def _measure_wheel_dependency_closures(
    wheel_directory: Path,
    wheels: list[Path],
    cache_directory: Path,
    *,
    use_indexes: bool = True,
) -> list[dict[str, object]]:
    """Measure an independent clean installation for every wheel.

    Args:
        wheel_directory: Local wheelhouse used for dependency resolution.
        wheels: Wheels to measure.
        cache_directory: Shared pip download cache.
        use_indexes: Whether to resolve dependencies from configured network sources.

    Returns:
        Per-wheel installed size metrics.
    """
    rows = []
    for wheel in wheels:
        with tempfile.TemporaryDirectory(prefix="isaacsim-wheel-closure-") as temporary_directory:
            install_directory = Path(temporary_directory) / "site-packages"
            install_duration = _install_wheels(
                wheel_directory,
                install_directory,
                [wheel],
                cache_directory,
                use_indexes=use_indexes,
            )
            total_size, total_file_count = _directory_size(install_directory)
            own_size, own_file_count = _distribution_size(install_directory, _wheel_distribution_name(wheel))
            rows.append(
                {
                    "filename": wheel.name,
                    "installed_size_bytes": own_size,
                    "installed_file_count": own_file_count,
                    "dependency_install_size_bytes": total_size,
                    "dependency_install_file_count": total_file_count,
                    "dependency_distribution_count": _distribution_count(install_directory),
                    "dependency_install_duration_seconds": round(install_duration, 6),
                }
            )
    return rows


def _load_installed_manifests(install_directory: Path) -> list[dict[str, object]]:
    """Load installed source-library package manifests.

    Args:
        install_directory: Clean wheel installation directory.

    Returns:
        Installed package manifests.

    Raises:
        RuntimeError: If no package manifests are installed or a manifest is invalid.
    """
    paths = sorted((install_directory / "share" / "isaacsim" / "packages").glob("*/package.json"))
    if not paths:
        raise RuntimeError("Installed wheelhouse contains no source-library package manifests")
    manifests = []
    for path in paths:
        document = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(document, dict):
            raise RuntimeError(f"Installed package manifest is invalid: {path}")
        manifests.append(document)
    return manifests


def _validate_provenance(report: Path, available: list[Path], roots: list[Path], target: Path) -> None:
    """Check pip's sources and hashes for local packages in the clean install.

    Args:
        report: Temporary pip installation report.
        available: Wheelhouse artifacts.
        roots: Explicitly selected wheels.
        target: Installation directory.

    Raises:
        RuntimeError: Local package provenance is missing or does not match.
    """
    artifacts = {wheel.as_uri(): wheel for wheel in available}
    local = {_wheel_distribution_name(wheel) for wheel in available}
    selected = {_wheel_distribution_name(wheel): wheel for wheel in roots}
    required = set(selected)
    for dist in importlib.metadata.distributions(path=[str(target)]):
        name = _canonical_distribution_name(dist.name)
        if name in local or name.startswith("isaacsim-") or name == "isaacsim":
            required.add(name)
    if not report.is_file():
        raise RuntimeError("Missing pip installation report")
    for entry in json.loads(report.read_text(encoding="utf-8")).get("install", []):
        name = _canonical_distribution_name(entry["metadata"]["name"])
        if name not in required:
            continue
        info = entry.get("download_info", {})
        wheel = artifacts.get(info.get("url"))
        if wheel is None or _wheel_distribution_name(wheel) != name or selected.get(name, wheel) != wheel:
            raise RuntimeError(f"Expected a local wheelhouse URL for {name}")
        digest = info.get("archive_info", {}).get("hashes", {}).get("sha256")
        with wheel.open("rb") as stream:
            if not digest or hashlib.file_digest(stream, "sha256").hexdigest() != digest:
                raise RuntimeError(f"Missing or incorrect wheel SHA-256 for {name}")
        required.remove(name)
    if required:
        raise RuntimeError(f"Missing wheel provenance for {sorted(required)}")


def _import_environment() -> dict[str, str]:
    """Exclude checkout and SDK search paths from wheel imports.

    Returns:
        Child environment retaining system and driver search paths.
    """
    env = {**os.environ, "PYTHONNOUSERSITE": "1"}
    env.pop("PYTHONPATH", None)
    roots = [Path(__file__).absolute().parents[3]]
    roots.extend(Path(path).absolute() for path in env.pop("CMAKE_PREFIX_PATH", "").split(os.pathsep) if path)
    roots.extend([root.resolve() for root in roots])
    coverage = env.get("ISAACSIM_PYTHON_COVERAGE_DIR")
    helper = str(Path(coverage) / "libisaacsim-gcov-exit.so") if coverage else None
    keys = ["PATH", "LD_LIBRARY_PATH", "DYLD_LIBRARY_PATH"]
    if sys.platform.startswith("linux"):
        keys.append("LD_PRELOAD")
    for key in keys:
        if key not in env:
            continue
        value = env[key]
        if key == "LD_LIBRARY_PATH" and sys.platform.startswith("linux"):
            value = value.replace(";", ":")
        if key == "LD_PRELOAD":
            value = value.replace(" ", ":")
        retained = []
        for path in value.split(os.pathsep):
            if not path:
                continue
            if key == "LD_PRELOAD" and (path == helper or "/" not in path):
                # Keep the explicit coverage helper and sonames resolved by the filtered loader.
                retained.append(path)
                continue
            # A checkout path can be a Packman link into a shared cache, or vice versa.
            locations = (Path(os.path.abspath(path)), Path(path).resolve())
            if not any(location.is_relative_to(root) for location in locations for root in roots):
                retained.append(path)
        env[key] = os.pathsep.join(retained)
    return env


def _validate_imports(install_directory: Path, manifests: list[dict[str, object]]) -> int:
    """Import every declared module without inheriting the build's Python path.

    Args:
        install_directory: Clean wheel installation directory.
        manifests: Installed package manifests.

    Returns:
        Number of imported modules.

    Raises:
        RuntimeError: If a package manifest contains invalid metadata.
    """
    versions = {
        _canonical_distribution_name(dist.name): dist.version
        for dist in importlib.metadata.distributions(path=[str(install_directory)])
    }
    environment = _import_environment()
    imported = 0
    for manifest in manifests:
        name = manifest.get("name")
        version = manifest.get("version")
        imports = manifest.get("python_imports")
        if not isinstance(name, str) or not isinstance(version, str) or not isinstance(imports, list):
            raise RuntimeError("Installed package manifest has invalid name, version, or imports")
        installed_version = versions.get(_canonical_distribution_name(name))
        if installed_version != version:
            raise RuntimeError(f"Installed {name} version {installed_version} does not match {version}")
        for module_name in imports:
            if not isinstance(module_name, str):
                raise RuntimeError(f"Installed package {name} has an invalid import name")
            print(f"Validating import {module_name}", flush=True)
            subprocess.run(
                [sys.executable, "-I", "-S", "-c", _IMPORT_MODULE_CODE, str(install_directory), module_name],
                check=True,
                cwd=install_directory,
                env=environment,
            )
            imported += 1
    return imported


def _write_metrics(path: Path, metrics: dict[str, object]) -> None:
    """Write install metrics atomically.

    Args:
        path: Metrics output path.
        metrics: Metrics document to write.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(f"{path.suffix}.tmp")
    temporary.write_text(json.dumps(metrics, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temporary.replace(path)


def _main() -> int:
    """Install the wheelhouse, validate imports, and record metrics.

    Returns:
        Zero after successful validation.

    Raises:
        RuntimeError: The wheel directory contains no wheels.
    """
    arguments = _parse_arguments()
    wheel_directory = arguments.wheel_directory.resolve()
    available_wheels = sorted(wheel_directory.glob("*.whl"))
    if not available_wheels:
        raise RuntimeError(f"No wheels found in {wheel_directory}")
    wheels, requirements = _select_wheel_requirements(available_wheels, arguments.requirement)

    with tempfile.TemporaryDirectory(prefix="isaacsim-wheel-metrics-") as temporary_directory:
        temporary_root = Path(temporary_directory)
        cache_directory = temporary_root / "pip-cache"
        download_directory = temporary_root / "downloaded-wheelhouse"
        install_directory = temporary_root / "complete-environment"
        root_distribution_names = {_wheel_distribution_name(wheel) for wheel in wheels}
        download_duration = _download_wheel_dependencies(
            wheel_directory, download_directory, cache_directory, requirements=requirements
        )
        _validate_forbidden_names([*available_wheels, *download_directory.glob("*.whl")], arguments.forbid_distribution)
        downloaded_dependency_distributions = _measure_downloaded_distributions(
            download_directory, root_distribution_names
        )
        # pip download also copies local artifacts. Keep only third-party candidates in this temporary directory.
        for wheel in available_wheels:
            (download_directory / wheel.name).unlink(missing_ok=True)
        install_duration = download_duration + _install_wheels(
            wheel_directory,
            install_directory,
            wheels,
            cache_directory,
            use_indexes=False,
            dependency_directory=download_directory,
            requirements=requirements,
            report=temporary_root / "install.json",
        )
        _validate_provenance(temporary_root / "install.json", available_wheels, wheels, install_directory)
        _validate_absent_distributions(install_directory, arguments.forbid_distribution)
        installed_size, file_count = _directory_size(install_directory)
        installed_distribution_count = _distribution_count(install_directory)
        dependency_distributions = _measure_installed_distributions(install_directory, root_distribution_names)
        manifests = _load_installed_manifests(install_directory)
        imported_modules = _validate_imports(install_directory, manifests)
        # The release wheelhouse always receives full validation and size metrics.
        # Its instrumented companion only needs installation and import smoke tests.
        if arguments.requirement or os.environ.get("ISAACSIM_COVERAGE_WHEEL_SMOKE") == "1":
            wheel_metrics = []
        else:
            wheel_metrics = _measure_wheel_dependency_closures(wheel_directory, wheels, cache_directory)
            _validate_example_requirements(wheels, download_directory, cache_directory)

    metrics = {
        "schema_version": 4,
        "requirements": arguments.requirement,
        "forbidden_distributions": arguments.forbid_distribution,
        "wheel_count": len(wheels),
        "package_count": len(manifests),
        "import_count": imported_modules,
        "install_duration_seconds": round(install_duration, 6),
        "installed_size_bytes": installed_size,
        "installed_file_count": file_count,
        "installed_distribution_count": installed_distribution_count,
        "downloaded_dependency_distributions": downloaded_dependency_distributions,
        "dependency_distributions": dependency_distributions,
        "wheels": wheel_metrics,
    }
    _write_metrics(arguments.metrics_output.resolve(), metrics)
    print(
        f"Installed {len(wheels)} wheels in {install_duration:.2f} seconds; "
        f"final size {installed_size / (1024 * 1024):.2f} MiB; imported {imported_modules} modules"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(_main())
