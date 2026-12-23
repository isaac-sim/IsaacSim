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

"""Import an MJCF gripper with a coupled (mimic) joint into a simulation-ready USD package."""

from __future__ import annotations

import argparse
import tempfile
from pathlib import Path

from isaacsim.asset.importer.mjcf import MJCFImporter, MJCFImporterConfig

MESH_DECIMATION_MAX_MEAN_ERROR_MM = 1.0

# Two sliding fingers. The equality constraint couples them: finger_joint1 = 0.01 + 2 * finger_joint2.
_MJCF = """<mujoco model="mimic_gripper">
  <default><joint damping="2"/></default>
  <worldbody>
    <body name="base">
      <geom type="sphere" size="0.05" mass="1"/>
      <body name="left">
        <joint name="finger_joint1" type="slide" axis="1 0 0"/>
        <geom type="sphere" size="0.02" mass="0.1"/>
      </body>
      <body name="right">
        <joint name="finger_joint2" type="slide" axis="1 0 0"/>
        <geom type="sphere" size="0.02" mass="0.1"/>
      </body>
    </body>
  </worldbody>
  <equality>
    <joint joint1="finger_joint1" joint2="finger_joint2" polycoef="0.01 2 0 0 0"/>
  </equality>
</mujoco>
"""


def main(output_dir: str | None = None) -> Path:
    """Write the MJCF to disk and import it as a USD package.

    Args:
        output_dir: Directory for the MJCF and the imported package. A new temporary directory is used when omitted.

    Returns:
        Path to the imported robot's USD file.
    """
    work_dir = Path(output_dir or tempfile.mkdtemp(prefix="import_mjcf_"))
    work_dir.mkdir(parents=True, exist_ok=True)
    mjcf_path = work_dir / "mimic_gripper.xml"
    mjcf_path.write_text(_MJCF, encoding="utf-8")

    config = MJCFImporterConfig(
        mjcf_path=str(mjcf_path),
        usd_path=str(work_dir / "usd"),
        decimate_meshes=True,
        mesh_decimation_max_mean_error_mm=MESH_DECIMATION_MAX_MEAN_ERROR_MM,
        # Run the default asset-transformer profile, which packages the robot with Physics variants.
        run_asset_transformer=True,
    )
    usd_path = Path(MJCFImporter(config).import_mjcf())
    print(f"Imported {mjcf_path.name} to {usd_path}.")
    return usd_path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", help="Directory for the MJCF and imported USD package.")
    arguments = parser.parse_args()
    try:
        main(arguments.output_dir)
    except KeyboardInterrupt:
        pass
