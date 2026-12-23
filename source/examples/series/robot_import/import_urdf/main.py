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

"""Import a URDF robot into a simulation-ready USD package."""

from __future__ import annotations

import argparse
import tempfile
from pathlib import Path

from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

MESH_DECIMATION_MAX_MEAN_ERROR_MM = 1.0

# A fixed-base, two-joint arm built from primitive shapes, so the example needs no mesh files.
_URDF = """<?xml version="1.0"?>
<robot name="two_link_arm">
  <link name="base_link">
    <inertial><mass value="2.0"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
    <visual><geometry><box size="0.2 0.2 0.1"/></geometry></visual>
    <collision><geometry><box size="0.2 0.2 0.1"/></geometry></collision>
  </link>
  <link name="upper_arm">
    <inertial>
      <origin xyz="0 0 0.2"/><mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.001"/>
    </inertial>
    <visual><origin xyz="0 0 0.2"/><geometry><cylinder radius="0.04" length="0.4"/></geometry></visual>
    <collision><origin xyz="0 0 0.2"/><geometry><cylinder radius="0.04" length="0.4"/></geometry></collision>
  </link>
  <link name="forearm">
    <inertial>
      <origin xyz="0 0 0.15"/><mass value="0.5"/>
      <inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.0005"/>
    </inertial>
    <visual><origin xyz="0 0 0.15"/><geometry><cylinder radius="0.03" length="0.3"/></geometry></visual>
    <collision><origin xyz="0 0 0.15"/><geometry><cylinder radius="0.03" length="0.3"/></geometry></collision>
  </link>
  <joint name="shoulder" type="revolute">
    <parent link="base_link"/><child link="upper_arm"/>
    <origin xyz="0 0 0.05"/><axis xyz="0 1 0"/>
    <limit lower="-1.57" upper="1.57" effort="50" velocity="2"/>
  </joint>
  <joint name="elbow" type="revolute">
    <parent link="upper_arm"/><child link="forearm"/>
    <origin xyz="0 0 0.4"/><axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="2.0" effort="20" velocity="3"/>
  </joint>
</robot>
"""


def main(output_dir: str | None = None) -> Path:
    """Write the URDF to disk and import it as a USD package.

    Args:
        output_dir: Directory for the URDF and the imported package. A new temporary directory is used when omitted.

    Returns:
        Path to the imported robot's USD file.
    """
    work_dir = Path(output_dir or tempfile.mkdtemp(prefix="import_urdf_"))
    work_dir.mkdir(parents=True, exist_ok=True)
    urdf_path = work_dir / "two_link_arm.urdf"
    urdf_path.write_text(_URDF, encoding="utf-8")

    config = URDFImporterConfig(
        urdf_path=str(urdf_path),
        usd_path=str(work_dir / "usd"),
        fix_base=True,
        decimate_meshes=True,
        mesh_decimation_max_mean_error_mm=MESH_DECIMATION_MAX_MEAN_ERROR_MM,
        # Run the default asset-transformer profile, which packages the robot with Physics variants.
        run_asset_transformer=True,
    )
    usd_path = Path(URDFImporter(config).import_urdf())
    print(f"Imported {urdf_path.name} to {usd_path}.")
    return usd_path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", help="Directory for the URDF and imported USD package.")
    arguments = parser.parse_args()
    try:
        main(arguments.output_dir)
    except KeyboardInterrupt:
        pass
