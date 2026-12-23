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

"""Test the MJCF import."""

from __future__ import annotations

import math
import tempfile
from unittest.mock import patch

import main as example
from isaacsim.asset.importer.utils import merge_mesh_utils
from pxr import Usd

_LEADER = "/mimic_gripper/Geometry/base/right/finger_joint2"
_FOLLOWER = "/mimic_gripper/Geometry/base/left/finger_joint1"


def main() -> None:
    """Verify both Physics variants carry the complete mimic coupling from the MJCF equality constraint.

    Raises:
        RuntimeError: The USD file cannot be opened or a Physics variant lacks the expected mimic coupling.
    """
    with tempfile.TemporaryDirectory(prefix="import_mjcf_test_") as work_dir:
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
        for variant in ("physx", "mujoco"):
            if not variants.SetVariantSelection(variant):
                raise RuntimeError(f"Missing Physics variant: {variant}")
            follower = stage.GetPrimAtPath(_FOLLOWER)
            if not follower.HasAPI("NewtonMimicAPI"):
                raise RuntimeError(f"{variant}: {_FOLLOWER} has no NewtonMimicAPI.")
            targets = [str(path) for path in follower.GetRelationship("newton:mimicJoint").GetTargets()]
            if targets != [_LEADER] or not stage.GetPrimAtPath(_LEADER).IsValid():
                raise RuntimeError(f"{variant}: mimic target is {targets}, expected [{_LEADER}].")
            coefficients = (
                follower.GetAttribute("newton:mimicCoef0").Get(),
                follower.GetAttribute("newton:mimicCoef1").Get(),
            )
            if None in coefficients or not all(
                math.isclose(got, want, abs_tol=1e-6) for got, want in zip(coefficients, (0.01, 2.0), strict=True)
            ):
                raise RuntimeError(f"{variant}: mimic coefficients are {coefficients}, expected (0.01, 2.0).")
    print("MJCF import test passed.")


if __name__ == "__main__":
    main()
