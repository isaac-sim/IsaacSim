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

"""Test the asset transformer run."""

from __future__ import annotations

import tempfile
from pathlib import Path

import main as example
from pxr import Usd, UsdPhysics


def main() -> None:
    """Verify every rule succeeds and the package exposes the joint through its Physics variants.

    Raises:
        RuntimeError: A transformer rule fails, the package is incomplete or cannot be opened, or a Physics variant
            lacks the shoulder joint.
    """
    with tempfile.TemporaryDirectory(prefix="transform_asset_test_") as work_dir:
        report = example.main(work_dir)
        if not report.results:
            raise RuntimeError("The transformer ran no rules.")
        failed = [result.rule.name for result in report.results if not result.success]
        if failed:
            raise RuntimeError(f"Transformer rules failed: {failed}")
        if report.output_stage_path is None:
            raise RuntimeError("The transformer did not write a packaged stage.")

        package = Path(report.output_stage_path).parent
        for layer in ("payloads/base.usda", "payloads/Physics/physx.usda", "payloads/Physics/mujoco.usda"):
            if not (package / layer).is_file():
                raise RuntimeError(f"The package is missing {layer}.")

        stage = Usd.Stage.Open(report.output_stage_path)
        if stage is None:
            raise RuntimeError("The packaged USD file could not be opened.")
        variants = stage.GetDefaultPrim().GetVariantSet("Physics")
        for variant in ("physx", "mujoco"):
            if not variants.SetVariantSelection(variant):
                raise RuntimeError(f"Missing Physics variant: {variant}")
            joints = [prim.GetName() for prim in stage.Traverse() if prim.IsA(UsdPhysics.RevoluteJoint)]
            if joints != ["shoulder"]:
                raise RuntimeError(f"{variant}: expected the shoulder joint, found {joints}.")
    print("Asset transformer test passed.")


if __name__ == "__main__":
    main()
