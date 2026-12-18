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

"""Prepare generated public inputs required by the repository build."""

from __future__ import annotations

import argparse
import glob
import importlib
import os
import shutil
import subprocess
import sys
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import Any

REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
PREPARE_TOOL = REPOSITORY_ROOT / "tools" / "isaac_build" / "prepare_extensions.py"
WINDOWS_TOOLCHAIN_DIRECTORY = REPOSITORY_ROOT / "_build" / "host-deps"
ASSEMBLE_NOTICE_TOOL = REPOSITORY_ROOT / "tools" / "isaac_build" / "assemble_third_party_notice.py"
REPAIR_PIP_NOTICES_TOOL = REPOSITORY_ROOT / "tools" / "isaac_build" / "repair_pip_notices.py"


def _activate_packaged_windows_debug_runtime() -> None:
    """Expose portable Debug runtimes to Kit tools launched by Repo Build."""
    toolchain_root = WINDOWS_TOOLCHAIN_DIRECTORY / "msvc"
    sdk_root = WINDOWS_TOOLCHAIN_DIRECTORY / "winsdk"
    crt = sorted(toolchain_root.glob("VC/Redist/MSVC/*/debug_nonredist/x64/Microsoft.VC*.DebugCRT"))
    ucrt = sorted({path.parent for path in sdk_root.rglob("ucrtbased.dll")})
    if not crt or not ucrt:
        raise RuntimeError("Packaged Windows Debug CRT/UCRT is missing")
    directories = os.pathsep.join(map(str, (*crt, *ucrt)))
    os.environ["PATH"] = directories + os.pathsep + os.environ.get("PATH", "")
    os.environ["ISAACSIM_WINDOWS_DEBUG_RUNTIME_PATH"] = directories


def _reset_windows_ros_staging(
    repo_man: Any, repo_folders: dict[str, str], settings: Any, configurations: Sequence[str]
) -> None:
    """Replace generated ROS runtimes before the additive Windows stage-files step."""
    build_root = Path(repo_folders["build"]).resolve()
    generated_plan = build_root / "generated" / "prebuild.toml"
    plans = settings.stage_files_prebuild_files
    if plans is None:
        plans = [repo_folders["prebuild_toml"]]
    if not generated_plan.is_file() or not any(Path(plan).resolve() == generated_plan for plan in plans):
        return

    staged_runtimes = [
        build_root / "windows-x86_64" / config / "exts" / "isaacsim.ros2.core" / distro
        for config in configurations
        for distro in ("jazzy", "lyrical")
    ]
    root = Path(repo_folders["root"])
    plan = repo_man.get_toml_module().load(str(generated_plan))
    runtime_subdirectories = ("lib", "share", "rclpy")
    runtime_destinations = {runtime / name for runtime in staged_runtimes for name in runtime_subdirectories}
    planned_copies = {
        (root / source, Path(os.path.abspath(root / destination)))
        for section in (plan, *plan.get("root", []))
        for source, destination in repo_man.gather_files_from_dict_for_platform(
            section,
            root=None,
            platform="windows-x86_64",
            configs=configurations,
            keyword="copy",
            extra_mapping={**settings.stage_files_extra_mapping, **repo_folders},
        )
        if "isaacsim.ros2.core" in Path(destination).parts
    }
    runtime_copies = {
        (source, destination) for source, destination in planned_copies if destination in runtime_destinations
    }
    if not runtime_copies:
        return
    planned_destinations = {destination for _, destination in runtime_copies}
    target_deps = root / repo_folders["target_deps"]
    for runtime in staged_runtimes:
        if runtime.resolve() != runtime or (runtime.exists() and not runtime.is_dir()):
            raise RuntimeError(f"Unexpected Windows ROS staging path: {runtime}")
        if not all(runtime / name in planned_destinations for name in runtime_subdirectories):
            raise RuntimeError(f"Incomplete copy plan for Windows ROS staging path: {runtime}")
        main_dlls = target_deps / f"nv_ros2_{runtime.name}" / "bin/**.dll"
        if (main_dlls, runtime / "lib") not in runtime_copies:
            raise RuntimeError(f"Missing Windows ROS staging copy for {runtime}: {main_dlls}")
    jazzy = target_deps / "nv_ros2_jazzy"
    # The Jazzy package can ship these DLLs in its main bin or in separate vendor folders.
    jazzy_vendor_fallbacks = {
        jazzy / "opt/libyaml_vendor/bin/**.dll": jazzy / "bin/yaml.dll",
        jazzy / "opt/spdlog_vendor/bin/**.dll": jazzy / "bin/spdlog.dll",
    }
    for source in sorted({source for source, _ in runtime_copies}):
        fallback = jazzy_vendor_fallbacks.get(source)
        if fallback is not None and fallback.is_file():
            continue
        if source.is_dir():
            has_input = any(source.iterdir())
        else:
            has_input = any(
                Path(match).is_file() for match in glob.iglob(str(source), recursive=True, include_hidden=True)
            )
        if not has_input:
            raise RuntimeError(f"Missing Windows ROS staging input: {source}")
    for runtime in staged_runtimes:
        if runtime.exists():
            shutil.rmtree(runtime)


class _BuildPreparation:
    """Prepare generated build inputs once at the latest safe Repo Build step."""

    def __init__(self) -> None:
        self._prepared = False

    def run(self, configurations: Sequence[str], *, fetch_only: bool = False) -> None:
        """Prepare extension schemas and notices once per build."""
        if self._prepared:
            return

        if not fetch_only:
            if (
                sys.platform == "win32"
                and (WINDOWS_TOOLCHAIN_DIRECTORY / "msvc").is_dir()
                and (WINDOWS_TOOLCHAIN_DIRECTORY / "winsdk").is_dir()
            ):
                _activate_packaged_windows_debug_runtime()
            subprocess.run([sys.executable, "-s", REPAIR_PIP_NOTICES_TOOL], cwd=REPOSITORY_ROOT, check=True)
            subprocess.run(
                [sys.executable, "-s", str(PREPARE_TOOL), "--config", *configurations],
                cwd=REPOSITORY_ROOT,
                check=True,
            )
        subprocess.run(
            [sys.executable, "-s", ASSEMBLE_NOTICE_TOOL],
            cwd=REPOSITORY_ROOT,
            check=True,
        )
        self._prepared = True


def setup_repo_tool(
    parser: argparse.ArgumentParser, config: dict[str, Any]
) -> Callable[[argparse.Namespace, dict[str, Any]], None]:
    """Set up Repo Build with generated-input preparation at build lifecycle boundaries."""
    repo_build = importlib.import_module("omni.repo.build.main")

    repo_build.TOOL_CONFIG = config.get("repo_build", {})
    repo_build.setup_argument_parser(parser)

    def run_repo_tool(options: argparse.Namespace, merged_config: dict[str, Any]) -> None:
        repo_folders = merged_config["repo"]["folders"]
        preparation = _BuildPreparation()

        def pull_dependencies(**kwargs: Any) -> dict[str, Any]:
            dependencies = repo_build.pull_dependencies(**kwargs)
            if options.fetch_only:
                preparation.run(kwargs["configs"], fetch_only=True)
            return dependencies

        def stage_files(**kwargs: Any) -> None:
            preparation.run(kwargs["configs"])
            if kwargs["platform_target"] == "windows-x86_64":
                _reset_windows_ros_staging(
                    repo_build.repo_man, kwargs["repo_folders"], kwargs["settings"], kwargs["configs"]
                )
            repo_build.stage_files(**kwargs)

        def build(**kwargs: Any) -> None:
            preparation.run(kwargs["configs"])
            repo_build.build(**kwargs)

        repo_build.run_build(
            options,
            repo_folders,
            None,
            merged_config,
            pull_dependencies_fn=pull_dependencies,
            stage_files_fn=stage_files,
            build_fn=build,
        )

    return run_repo_tool
