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

"""Build the isaacsim-cli wheel."""

from __future__ import annotations

import argparse
import json
import os
import runpy
import shutil
import subprocess
import sys
import tempfile
import venv
from pathlib import Path
from urllib.parse import urlsplit
from zipfile import ZipFile

HELLO_WORLD = "source/examples/libraries/isaacsim_common/logging/hello_world"
# Distribution files that only the staged copy contains, and stale files earlier builds wrote into the checkout.
GENERATED = ("__pycache__", "*.egg-info", "build", "_templates", "release.json", "VERSION", "sdk.internal.toml")


def validate_public_catalog(release: dict) -> None:
    """Reject a catalog whose download endpoints are outside the release services.

    Args:
        release: Validated CLI catalog.

    Raises:
        ValueError: A release endpoint or version is unsuitable for public distribution.
    """
    from packaging.version import Version

    if Version(release["version"]).local:
        raise ValueError("Public release catalogs must not use local snapshot versions")
    endpoints = [
        (release["repository"], {"github.com"}),
        (release["index_url"], {"pypi.nvidia.com"}),
        *((url, {"pypi.org", "pypi.nvidia.com"}) for url in release.get("extra_index_urls", [])),
        *(
            (artifact["url"], {"downloads.isaacsim.nvidia.com"})
            for artifacts in release.get("sdks", {}).values()
            for artifact in artifacts.values()
        ),
    ]
    if release.get("docs_url"):
        endpoints.append((release["docs_url"], {"docs.isaacsim.omniverse.nvidia.com", "docs.isaacsim.nvidia.com"}))
    for url, hosts in endpoints:
        parsed = urlsplit(url)
        if parsed.scheme != "https" or parsed.hostname not in hosts or parsed.username or parsed.password:
            raise ValueError("Public catalog endpoint is outside the configured release services")


def stage_distribution(package_root: Path, staging: Path, catalog: Path | None, *, public: bool = False) -> Path:
    """Stage the CLI sources, license, catalog, templates, version, and system requirements.

    The checkout is never written. Its CLI uses the live templates and version instead.

    Args:
        package_root: CLI source directory.
        staging: Empty temporary directory.
        catalog: Existing release catalog, or None to generate one from the committed checkout.
        public: Use defaults and require public release endpoints.

    Returns:
        Staged project directory.
    """
    repository_root = package_root.parents[1]
    project = staging / "isaacsim-cli"
    shutil.copytree(package_root, project, ignore=shutil.ignore_patterns(*GENERATED))
    shutil.copy2(repository_root / "LICENSE", project)
    shutil.copytree(repository_root / HELLO_WORLD, project / "_templates", ignore=shutil.ignore_patterns("__pycache__"))
    shutil.copy2(repository_root / "source/libraries/system_requirements.toml", project / "core")
    if catalog:
        release = json.loads(catalog.read_text(encoding="utf-8"))
    else:
        sdk = runpy.run_path(str(package_root / "sdk_config.py"))["load_sdk_config"](package_root, public=public)
        release = runpy.run_path(str(package_root / "catalog_build.py"))["package"](
            repository_root,
            staging / "catalog",
            version=os.environ.get("ISAACSIM_CLI_VERSION", sdk["version"]),
            repository=os.environ.get("ISAACSIM_CLI_REPOSITORY", sdk["repository"]),
            index_url=os.environ.get("ISAACSIM_CLI_INDEX_URL", sdk["index_url"]),
            extra_index_urls=sdk["extra_index_urls"],
            usd_variants=sdk["usd_variants"],
            platforms=sdk["platforms"],
            sdk_base_url=os.environ.get("ISAACSIM_CLI_SDK_BASE_URL", sdk["sdk_base_url"]),
            sdk_artifacts=os.environ.get("ISAACSIM_CLI_SDK_ARTIFACTS"),
            docs_url=os.environ.get("ISAACSIM_CLI_DOCS_URL", sdk.get("docs_url")),
        )
    runpy.run_path(str(package_root / "_run.py"))["load_package"]()
    from isaacsim_cli.core.release import validate_release

    release = validate_release(release)
    if public:
        validate_public_catalog(release)
    (project / "release.json").write_text(json.dumps(release, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    (project / "VERSION").write_text(release["version"] + "\n", encoding="utf-8")
    return project


def main() -> int:
    """Build a CLI wheel or test an existing wheel and run the CLI suite.

    Returns:
        Process exit code.
    """
    package_root = Path(__file__).resolve().parent
    repository_root = package_root.parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=repository_root / "_build/packages/cli",
        help="Directory for the built wheel",
    )
    parser.add_argument(
        "--catalog",
        type=Path,
        default=os.environ.get("ISAACSIM_CLI_CATALOG") or None,
        help="Use an existing release catalog (default: ISAACSIM_CLI_CATALOG)",
    )
    parser.add_argument(
        "--public", action="store_true", help="Use default settings and require public release endpoints"
    )
    parser.add_argument("--test", action="store_true", help="Run the CLI tests and check the installed wheel.")
    parser.add_argument("--test-wheelhouse", type=Path, help="Test an existing wheel directory without building")
    options = parser.parse_args()
    output_dir = options.output_dir.resolve()
    # Loading the CLI package to validate the catalog must not write __pycache__ into source/cli.
    sys.dont_write_bytecode = True
    environment = {**os.environ, "PYTHONDONTWRITEBYTECODE": "1"}
    with tempfile.TemporaryDirectory(prefix="isaacsim-cli-wheel-") as temporary:
        staging = Path(temporary)
        if options.test_wheelhouse:
            (wheel,) = options.test_wheelhouse.resolve().glob("*.whl")
            # The installed-wheel checks compare against the files the producer bundled.
            project = staging / "isaacsim-cli"
            project.mkdir()
            with ZipFile(wheel) as archive:
                for name in ("release.json", "VERSION"):
                    (project / name).write_bytes(archive.read(f"isaacsim_cli/{name}"))
            if options.public:
                validate_public_catalog(json.loads((project / "release.json").read_text(encoding="utf-8")))
        else:
            project = stage_distribution(
                package_root, staging, options.catalog and options.catalog.resolve(), public=options.public
            )
            # Build through an sdist so the wheel contains only distributed files.
            subprocess.run(
                [sys.executable, "-m", "build", "--no-isolation", "--outdir", str(staging / "dist"), str(project)],
                env=environment,
                check=True,
            )
            (wheel,) = (staging / "dist").glob("*.whl")
        if options.test or options.test_wheelhouse:
            installed = staging / "venv"
            venv.EnvBuilder(with_pip=True).create(installed)
            scripts = installed / ("Scripts" if os.name == "nt" else "bin")
            python = scripts / ("python.exe" if os.name == "nt" else "python")
            command = scripts / ("isaacsim-cli.exe" if os.name == "nt" else "isaacsim-cli")
            for arguments in (
                [python, "-I", "-m", "pip", "install", wheel],
                [python, "-I", "-m", "pip", "check"],
                [command, "--version"],
                [
                    scripts / ("isaacsim-cli-completion.exe" if os.name == "nt" else "isaacsim-cli-completion"),
                    "--version",
                ],
                [command, "list", "--available"],
                [
                    python,
                    "-I",
                    "-c",
                    "import subprocess, sys; from importlib.resources import files\n"
                    "from isaacsim_cli.core.contract import request_file\n"
                    "from isaacsim_cli.core.models import ExampleRequest\n"
                    "with request_file(ExampleRequest('list', sys.argv[1])) as path:\n"
                    "    worker = files('isaacsim_cli').joinpath('core/_worker.py')\n"
                    "    subprocess.run([sys.executable, '-I', str(worker), str(path)], check=True)",
                    repository_root,
                ],
                [command, "list", "--source-root", repository_root, "--format", "json"],
                [
                    python,
                    "-I",
                    "-c",
                    "import importlib.util, sys; from importlib.resources import files; from pathlib import Path; "
                    "assert importlib.util.find_spec('textual') is None; "
                    "assert files('isaacsim_cli').joinpath('tui/theme.tcss').is_file(); "
                    "assert files('isaacsim_cli').joinpath('core/_worker.py').is_file(); "
                    "assert files('isaacsim_cli').joinpath('core/system_requirements.toml').is_file(); "
                    "assert all(files('isaacsim_cli').joinpath(name).is_file() for name in ('completion_dispatch.py', "
                    "'completion_install.py', 'completions/bash', 'completions/zsh', 'completions/fish', "
                    "'completions/powershell')); "
                    "assert files('isaacsim_cli').joinpath('_templates/python/isaacsim.toml').is_file(); "
                    "assert files('isaacsim_cli').joinpath('release.json').read_bytes() == Path(sys.argv[1]).read_bytes(); "
                    "import isaacsim_cli; assert isaacsim_cli.__version__ == Path(sys.argv[2]).read_text().strip()",
                    project / "release.json",
                    project / "VERSION",
                ],
            ):
                subprocess.run(arguments, cwd=staging, env={**environment, "PYTHONPATH": ""}, check=True)
            subprocess.run(
                [sys.executable, "-m", "pytest", str(package_root / "tests"), "-q"],
                cwd=repository_root,
                env={
                    **environment,
                    "ISAACSIM_TEST_CLI": str(command),
                    "ISAACSIM_TEST_CATALOG": str(project / "release.json"),
                    "ISAACSIM_TEST_CUSTOM_CATALOG": "1" if options.catalog or options.test_wheelhouse else "0",
                },
                check=True,
            )
        if not options.test_wheelhouse:
            output_dir.mkdir(parents=True, exist_ok=True)
            destination = output_dir / wheel.name
            shutil.copyfile(wheel, destination)
            print(f"Wheel: {destination}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
