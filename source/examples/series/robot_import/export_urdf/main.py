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

"""Import a URDF robot to USD, then export the USD robot back to URDF."""

from __future__ import annotations

import argparse
import tempfile
from pathlib import Path

from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
from pxr import Usd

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


def main(output_dir: str | None = None) -> tuple[Path, Path]:
    """Import the arm from URDF, then export the imported USD robot to a new URDF.

    Args:
        output_dir: Directory for the source URDF, the USD package, and the exported URDF. A new temporary directory is
            used when omitted.

    Returns:
        Paths to the source URDF and the exported URDF.

    Raises:
        RuntimeError: If the imported stage or its required Physics variant is unavailable.
    """
    work_dir = Path(output_dir or tempfile.mkdtemp(prefix="export_urdf_"))
    work_dir.mkdir(parents=True, exist_ok=True)
    source_urdf = work_dir / "two_link_arm.urdf"
    source_urdf.write_text(_URDF, encoding="utf-8")
    config = URDFImporterConfig(
        urdf_path=str(source_urdf),
        usd_path=str(work_dir / "usd"),
        fix_base=True,
        # The default asset-transformer profile creates the Physics variants that the export selects.
        run_asset_transformer=True,
    )
    usd_path = URDFImporter(config).import_urdf()
    print(f"Imported {source_urdf.name} to {usd_path}.")

    stage = Usd.Stage.Open(usd_path)
    if stage is None:
        raise RuntimeError(f"Could not open the imported USD stage: {usd_path}")
    variant_root = stage.GetDefaultPrim()
    variant_root_path = str(variant_root.GetPath())
    physics = variant_root.GetVariantSet("Physics")
    if "physx" not in physics.GetVariantNames():
        raise RuntimeError("The imported robot is missing the 'physx' Physics variant.")

    converter = UsdToUrdfConverter(
        stage,
        urdf_version="1.2",
        variant_root_prim_path=variant_root_path,
        variant_selections={"Physics": "physx"},
    )
    export_dir = work_dir / "exported"
    export_dir.mkdir(exist_ok=True)
    exported_urdf = Path(converter.convert(str(export_dir / "two_link_arm.urdf")))
    print(f"Exported the USD robot to {exported_urdf}.")
    return source_urdf, exported_urdf


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", help="Directory for the source URDF, USD package, and exported URDF.")
    arguments = parser.parse_args()
    try:
        main(arguments.output_dir)
    except KeyboardInterrupt:
        pass
