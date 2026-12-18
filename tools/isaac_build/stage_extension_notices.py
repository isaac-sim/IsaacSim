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

"""Stage third-party license files alongside redistributed extension code."""

from __future__ import annotations

import argparse
import shutil
from collections.abc import Iterator
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
NATIVE_LICENSES = ROOT / "tools" / "isaac_build" / "extension_licenses"
KIT_LICENSES = ROOT / "licenses"
PYBIND11 = KIT_LICENSES / "kit-native-pybind11-2.11.1-0.txt"
GSL = KIT_LICENSES / "kit-native-gsl-3.1.0.1.txt"
RAPIDJSON = KIT_LICENSES / "kit-native-rapidjson-5.2.1-5-b4cf59b6.txt"

ROS_COMMON_NOTICES = (
    KIT_LICENSES / "ros-native-cyclonedds-11.0.1.txt",
    KIT_LICENSES / "ros-native-empy-3.3.4.txt",
    KIT_LICENSES / "ros-native-orocos-kdl-1.5.1.txt",
    KIT_LICENSES / "ros-native-zenoh-c-1.9.0.txt",
)
ROS_LINUX_NOTICES = (
    *ROS_COMMON_NOTICES,
    KIT_LICENSES / "ros-native-openssl-3.5.10.txt",
)
ROS_CORE_NOTICES = {
    "linux-x86_64": ROS_LINUX_NOTICES,
    "linux-aarch64": ROS_LINUX_NOTICES,
    "windows-x86_64": (
        *ROS_COMMON_NOTICES,
        KIT_LICENSES / "ros-native-cyclonedds-0.10.5.txt",
        KIT_LICENSES / "ros-native-openssl-3.6.5.txt",
        KIT_LICENSES / "ros-native-orocos-kdl-1.5.3.txt",
        KIT_LICENSES / "ros-native-tinyxml2-10.0.0.txt",
        KIT_LICENSES / "ros-native-zenoh-c-1.8.0.txt",
    ),
}

# These packages ship pybind11 in their ARM64 binaries. Extra entries cover other
# code or libraries redistributed inside the same package.
ARM64_EXTENSIONS = {
    "isaacsim.app.compatibility_check": (),
    "isaacsim.asset.gen.conveyor": (),
    "isaacsim.asset.gen.omap": ("octomap-1.9.8-LICENSE.txt",),
    "isaacsim.core.cloner": (),
    "isaacsim.core.experimental.prims": (),
    "isaacsim.core.nodes": (GSL,),
    "isaacsim.core.simulation_manager": (),
    "isaacsim.core.utils": (),
    "isaacsim.examples.ipc": ("doctest-2.4.5-LICENSE.txt", GSL),
    "isaacsim.hsb.core": ("hsb-emulator-2.7.0-LICENSE.txt", "doctest-2.4.5-LICENSE.txt"),
    "isaacsim.hsb.nodes": (GSL,),
    "isaacsim.physics.newton.tensors": (),
    "isaacsim.replicator.experimental.mobility_gen": (),
    "isaacsim.replicator.mobility_gen": (),
    "isaacsim.robot.surface_gripper": (),
    "isaacsim.robot.wheeled_robots": (),
    "isaacsim.robot.wheeled_robots.nodes": (),
    "isaacsim.ros2.control": ("libfmt9-LICENSE.txt",),
    "isaacsim.ros2.nodes": ("nlohmann-json-3.11.3-LICENSE.txt", "hedley-15-LICENSE.txt"),
    "isaacsim.ros2.tf_viewer": (),
    "isaacsim.sensors.experimental.physics": (),
    "isaacsim.sensors.experimental.rtx": ("hdf5-2.1.0-LICENSE.txt", "zlib-1.3.1-LICENSE.txt"),
    "isaacsim.sensors.physics": (),
    "isaacsim.sensors.physics.nodes": (),
    "isaacsim.sensors.physx": (),
    "isaacsim.sensors.rtx": (RAPIDJSON,),
    "isaacsim.sensors.rtx.nodes": (),
    "isaacsim.ucx.nodes": ("flatbuffers-22.12.06-LICENSE.txt", GSL),
    "isaacsim.util.debug_draw": (),
    "isaacsim.zmq.core": (
        "zeromq-4.3.5-LICENSE.txt",
        "zeromq-4.3.5-SOURCE.txt",
        "cppzmq-4.11.0-LICENSE.txt",
        "libsodium-1.0.20-LICENSE.txt",
    ),
    "isaacsim.zmq.nodes": ("protobuf-5.26.0-LICENSE.txt", "abseil-20240116.1-LICENSE.txt", GSL),
    "omni.kit.loop-isaac": (),
}


def extension_notice_paths(platform: str, build_dir: Path) -> Iterator[tuple[Path, Path]]:
    """Yield build-relative notice paths and their canonical license files."""
    if not build_dir.is_dir():
        raise FileNotFoundError(f"Extension build directory does not exist: {build_dir}")

    if platform == "linux-aarch64":
        extensions = {name: (PYBIND11, *licenses) for name, licenses in ARM64_EXTENSIONS.items()}
        # Supply the missing ARM64 pip notices separately from the pybind11 list.
        extensions["isaacsim.robot_setup.sysid"] = (KIT_LICENSES / "mcap-1.3.0.txt",)
        extensions["isaacsim.ucx.core"] = (KIT_LICENSES / "flatbuffers-22.12.6.txt",)
    else:
        names = [
            "isaacsim.asset.gen.omap",
            "isaacsim.ros2.nodes",
            "isaacsim.sensors.experimental.rtx",
        ]
        if platform == "linux-x86_64":
            names.extend(("isaacsim.hsb.core", "isaacsim.hsb.nodes", "isaacsim.zmq.core", "isaacsim.zmq.nodes"))
        extensions = {name: ARM64_EXTENSIONS[name] for name in names}

    if platform in ROS_CORE_NOTICES:
        extensions["isaacsim.ros2.core"] = ROS_CORE_NOTICES[platform]

    for bucket in ("exts", "extsDeprecated", "extsInternal"):
        for name, extra_licenses in extensions.items():
            extension = Path(bucket, name)
            if not (build_dir / extension / "config" / "extension.toml").is_file():
                continue
            # Kit links "dependencies" to a single directory shared by every extension.
            destination = extension / "PACKAGE-LICENSES" / "extension-dependencies"
            for source in extra_licenses:
                license_path = NATIVE_LICENSES / source if isinstance(source, str) else source
                if not license_path.is_file() or license_path.stat().st_size == 0:
                    raise FileNotFoundError(f"Missing or empty license for {name}: {license_path}")
                yield destination / license_path.name, license_path


def stage_extension_notices(platform: str, build_dir: Path) -> None:
    """Copy only into built extensions, including when building a subset from source."""
    # Older incremental builds may still contain notices written through the shared link.
    shared = build_dir.parent.parent / "PACKAGE-LICENSES"
    if shared.is_dir():
        staged_names = {path.name for path in NATIVE_LICENSES.glob("*.txt")} | {PYBIND11.name, GSL.name, RAPIDJSON.name}
        for path in shared.iterdir():
            if path.name in staged_names:
                raise RuntimeError(f"Extension notice found in shared licenses: {path}. Run a clean build.")

    for destination, license_path in extension_notice_paths(platform, build_dir):
        target = build_dir / destination
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(license_path, target)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("platform")
    parser.add_argument("build_dir", type=Path)
    args = parser.parse_args()
    stage_extension_notices(args.platform, args.build_dir)


if __name__ == "__main__":
    main()
