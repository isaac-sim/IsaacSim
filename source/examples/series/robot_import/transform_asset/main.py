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

"""Restructure an imported robot with the asset transformer's built-in profile."""

from __future__ import annotations

import argparse
import tempfile
from pathlib import Path

from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
from isaacsim.asset.transformer import AssetTransformerManager, ExecutionReport, RuleProfile
from isaacsim.asset.transformer.rules import DEFAULT_PROFILE_PATH, register_all_rules

_URDF = """<?xml version="1.0"?>
<robot name="one_joint_arm">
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
  <joint name="shoulder" type="revolute">
    <parent link="base_link"/><child link="upper_arm"/>
    <origin xyz="0 0 0.05"/><axis xyz="0 1 0"/>
    <limit lower="-1.57" upper="1.57" effort="50" velocity="2"/>
  </joint>
</robot>
"""


def _import_flat(work_dir: Path) -> Path:
    """Import the URDF without running the transformer, leaving a single unstructured USD file.

    Args:
        work_dir: Directory for the URDF and the flat import.

    Returns:
        Path to the flat USD file.
    """
    urdf_path = work_dir / "one_joint_arm.urdf"
    urdf_path.write_text(_URDF, encoding="utf-8")
    config = URDFImporterConfig(
        urdf_path=str(urdf_path), usd_path=str(work_dir / "flat"), fix_base=True, run_asset_transformer=False
    )
    return Path(URDFImporter(config).import_urdf())


def main(output_dir: str | None = None) -> ExecutionReport:
    """Import a robot without restructuring it, then run the built-in transformer profile on it.

    Args:
        output_dir: Directory for the intermediate and packaged output. A new temporary directory is used when omitted.

    Returns:
        The transformer's execution report.
    """
    work_dir = Path(output_dir or tempfile.mkdtemp(prefix="transform_asset_"))
    work_dir.mkdir(parents=True, exist_ok=True)
    flat_usd = _import_flat(work_dir)
    print(f"Imported an unstructured robot to {flat_usd}.")

    # Rule classes register themselves with the transformer's registry; the profile refers to them by type name.
    register_all_rules()
    profile = RuleProfile.from_json(Path(DEFAULT_PROFILE_PATH).read_text(encoding="utf-8"))
    report = AssetTransformerManager().run(
        input_stage=str(flat_usd), profile=profile, package_root=str(work_dir / "package")
    )

    for result in report.results:
        status = "ok" if result.success else f"failed: {result.error}"
        print(f"  {result.rule.name}: {status}")
    print(f"Packaged robot written to {report.output_stage_path}.")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", help="Directory for the intermediate and packaged output.")
    arguments = parser.parse_args()
    try:
        main(arguments.output_dir)
    except KeyboardInterrupt:
        pass
