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

"""Test the URDF round trip."""

from __future__ import annotations

import math
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import patch

import main as example
from pxr import Usd


def _joints(urdf_path: Path) -> dict[str, dict[str, object]]:
    """Read the kinematic description of each joint.

    Args:
        urdf_path: URDF file to read.

    Returns:
        Joint type, parent, child, axis, origin, and limits, keyed by joint name.
    """
    joints = {}
    for joint in ET.parse(urdf_path).getroot().iter("joint"):
        limit = joint.find("limit")
        origin = joint.find("origin")
        origin_values = [origin.get(key, "0 0 0") if origin is not None else "0 0 0" for key in ("xyz", "rpy")]
        joints[joint.get("name")] = {
            "type": joint.get("type"),
            "parent": joint.find("parent").get("link"),
            "child": joint.find("child").get("link"),
            "axis": [float(value) for value in joint.find("axis").get("xyz").split()],
            "origin": [float(value) for text in origin_values for value in text.split()],
            "limits": [float(limit.get(key)) for key in ("lower", "upper", "effort", "velocity")],
        }
    return joints


def main() -> None:
    """Verify temporary Physics selection and the links and joints of the exported URDF.

    Raises:
        RuntimeError: The Physics selection is not composed or restored, or the exported robot differs from the source.
    """
    real_converter = example.UsdToUrdfConverter

    def verifying_converter(stage: Usd.Stage, **options: Any) -> SimpleNamespace:
        """Observe the real export from a different source Physics variant.

        Args:
            stage: Imported stage used by the example.
            **options: Converter options selected by the example.

        Returns:
            A proxy that verifies the real converter's variant handling.

        Raises:
            RuntimeError: The imported robot lacks the test's MuJoCo variant.
        """
        root_path = options["variant_root_prim_path"]
        physics = stage.GetPrimAtPath(root_path).GetVariantSet("Physics")
        if "mujoco" not in physics.GetVariantNames():
            raise RuntimeError("The imported robot lacks the MuJoCo variant needed for the restoration test.")
        physics.SetVariantSelection("mujoco")
        source_selection = physics.GetVariantSelection()
        converter = real_converter(stage, **options)
        composed: list[str] = []

        def verify_composition(selected_stage: Usd.Stage) -> None:
            """Record the Physics variant composed before the real exporter reads the robot."""
            composed.append(selected_stage.GetPrimAtPath(root_path).GetVariantSet("Physics").GetVariantSelection())

        def convert(output_path: str) -> str:
            """Run the real converter and check its temporary selection and restoration.

            Args:
                output_path: Destination selected by the example.

            Returns:
                Path returned by the real converter.

            Raises:
                RuntimeError: The exporter did not compose PhysX or restore the source selection.
            """
            result = converter.convert(output_path, stage_preprocess=verify_composition)
            if composed != ["physx"]:
                raise RuntimeError(f"The exporter composed Physics variants {composed!r}, expected ['physx'].")
            if physics.GetVariantSelection() != source_selection:
                raise RuntimeError("The exporter did not restore the source Physics variant selection.")
            return result

        return SimpleNamespace(convert=convert)

    with (
        tempfile.TemporaryDirectory(prefix="export_urdf_test_") as work_dir,
        patch.object(example, "UsdToUrdfConverter", verifying_converter),
    ):
        source, exported = example.main(work_dir)
        roots = [ET.parse(path).getroot() for path in (source, exported)]
        if roots[1].get("version") != "1.2":
            raise RuntimeError(f"Exported URDF version is {roots[1].get('version')!r}, expected '1.2'.")
        links = [{link.get("name") for link in root.iter("link")} for root in roots]
        if links[0] != links[1]:
            raise RuntimeError(f"Links differ after the round trip: {sorted(links[0])} != {sorted(links[1])}")

        expected, actual = _joints(source), _joints(exported)
        if set(expected) != set(actual):
            raise RuntimeError(f"Joints differ after the round trip: {sorted(expected)} != {sorted(actual)}")
        for name, joint in expected.items():
            for key in ("type", "parent", "child"):
                if joint[key] != actual[name][key]:
                    raise RuntimeError(f"{name}: {key} is {actual[name][key]!r}, expected {joint[key]!r}.")
            for key in ("axis", "origin", "limits"):
                if not all(
                    math.isclose(a, b, abs_tol=1e-5) for a, b in zip(joint[key], actual[name][key], strict=True)
                ):
                    raise RuntimeError(f"{name}: {key} is {actual[name][key]}, expected {joint[key]}.")
    print("URDF export test passed.")


if __name__ == "__main__":
    main()
