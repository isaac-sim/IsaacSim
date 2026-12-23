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

"""Test the URDF import."""

from __future__ import annotations

import math
import tempfile
from unittest.mock import patch

import main as example
from isaacsim.asset.importer.utils import merge_mesh_utils
from pxr import Usd, UsdPhysics

# URDF limits are in radians; USD revolute limits are in degrees.
_EXPECTED_LIMITS = {"shoulder": (-1.57, 1.57), "elbow": (-2.0, 2.0)}


def main() -> None:
    """Verify the imported package has an articulation and correctly limited joints in each Physics variant.

    Raises:
        RuntimeError: The USD file cannot be opened or a Physics variant lacks the expected articulation or joint
            limits.
    """
    with tempfile.TemporaryDirectory(prefix="import_urdf_test_") as work_dir:
        with patch.object(
            merge_mesh_utils,
            "decimate_visual_meshes_operation",
            wraps=merge_mesh_utils.decimate_visual_meshes_operation,
        ) as decimate:
            stage = Usd.Stage.Open(str(example.main(work_dir)))
        if decimate.call_count != 1 or not math.isclose(
            decimate.call_args.args[1], example.MESH_DECIMATION_MAX_MEAN_ERROR_MM
        ):
            raise RuntimeError(f"Unexpected mesh-decimation call: {decimate.call_args_list}")
        if stage is None:
            raise RuntimeError("The imported USD file could not be opened.")
        variants = stage.GetDefaultPrim().GetVariantSet("Physics")
        missing = {"physx", "mujoco"} - set(variants.GetVariantNames())
        if missing:
            raise RuntimeError(f"Missing Physics variants: {sorted(missing)}")

        for variant in ("physx", "mujoco"):
            variants.SetVariantSelection(variant)
            roots = [prim for prim in stage.Traverse() if prim.HasAPI(UsdPhysics.ArticulationRootAPI)]
            if [prim.GetName() for prim in roots] != ["base_link"]:
                raise RuntimeError(f"{variant}: expected one articulation root on base_link, found {roots}")
            joints = {
                prim.GetName(): UsdPhysics.RevoluteJoint(prim)
                for prim in stage.Traverse()
                if prim.IsA(UsdPhysics.RevoluteJoint)
            }
            if set(joints) != set(_EXPECTED_LIMITS):
                raise RuntimeError(
                    f"{variant}: expected revolute joints {sorted(_EXPECTED_LIMITS)}, found {sorted(joints)}"
                )
            for name, (lower, upper) in _EXPECTED_LIMITS.items():
                limits = (joints[name].GetLowerLimitAttr().Get(), joints[name].GetUpperLimitAttr().Get())
                if not all(
                    math.isclose(got, math.degrees(want), abs_tol=1e-3)
                    for got, want in zip(limits, (lower, upper), strict=True)
                ):
                    raise RuntimeError(f"{variant}: {name} limits are {limits} degrees.")
    print("URDF import test passed.")


if __name__ == "__main__":
    main()
