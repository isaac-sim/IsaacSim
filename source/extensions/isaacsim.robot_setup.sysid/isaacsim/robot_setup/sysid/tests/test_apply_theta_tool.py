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

# ruff: noqa: ANN001, ANN202, D101, D102

"""The apply-theta tool authors a solved theta into a copied stage that keeps it after a reopen.

The tool's own run is exercised on the pendulum of the end-to-end solve test, with the
production controller, Newton MuJoCo bridge, USD writeback, and stage save. Only the Kit
stage open and the timeline are replaced, so the stage is a plain USD stage on disk.
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import shutil
import tempfile
from pathlib import Path
from unittest.mock import AsyncMock, Mock, patch

import omni.kit.test
from pxr import Sdf, Usd

from .. import headless_job
from .test_end_to_end_solve import (
    _DAMPING_ATTR,
    _DAMPING_ATTR_VALUE,
    _JOINT_PATH,
    _ROBOT_PATH,
    _author_pendulum,
    _record_truth_telemetry,
    _run_spec,
)
from .test_headless_tools import _load_tool

# Damping scale and cost of the solve whose result is applied.
_THETA = 1.8
_COST = 0.0125


class ApplyThetaToolTests(omni.kit.test.AsyncTestCase):
    async def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory(prefix="sysid_apply_theta_")
        self._dir = Path(self._tmp.name).resolve()
        # The source and the output share one folder tree, so a copy of it reopens from disk.
        self._work = self._dir / "work"
        self._source = self._work / "source"
        self._source.mkdir(parents=True)
        stage, _tuning_layer, _robot_layer = _author_pendulum(self._source)
        csv_path, mapping_path = await _record_truth_telemetry(stage, self._source)
        del stage, _tuning_layer, _robot_layer

        spec = _run_spec(apply_to_usd=True, telemetry_csv=csv_path, mapping_json=mapping_path)
        spec.stage.input_path = str(self._source / "scene.usda")
        self._run_spec_path = self._dir / "run_spec.json"
        self._run_spec_path.write_text(spec.to_json(), encoding="utf-8")
        self._result_path = self._dir / "result.json"
        self._result_path.write_text(
            json.dumps(
                {
                    "backend": "Levenberg-Marquardt",
                    "selected_status": {
                        "iteration": 4,
                        "cost": _COST,
                        "damping": 0.01,
                        "accepted": True,
                        "theta": [_THETA],
                    },
                }
            ),
            encoding="utf-8",
        )
        self._tool = _load_tool("headless_sysid_apply_theta_to_stage")

    async def tearDown(self) -> None:
        self._tmp.cleanup()

    def _source_files(self) -> dict[str, bytes]:
        """Return the bytes of every source layer, keyed by file name."""
        return {path.name: path.read_bytes() for path in sorted(self._source.glob("*.usda"))}

    async def _apply(self, output: Path, *, opened=Usd.Stage.Open, save=None) -> dict:
        """Run the tool on a plain USD stage and return its summary."""
        args = argparse.Namespace(
            run_spec=str(self._run_spec_path),
            result_json=str(self._result_path),
            stage="",
            output_stage=str(output),
            summary_json=str(output.with_suffix(".summary.json")),
            status_key="selected_status",
            no_enable_extension=True,
            timeline_warmup_updates=0,
            overwrite=False,
        )
        with contextlib.ExitStack() as stack:
            stack.enter_context(patch.object(self._tool, "_ensure_extension_package_visible", Mock()))
            stack.enter_context(patch.object(headless_job, "resolve_stage", AsyncMock(side_effect=opened)))
            stack.enter_context(patch.object(headless_job, "start_timeline", AsyncMock()))
            if save is not None:
                stack.enter_context(patch.object(headless_job, "save_stage", save))
            stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
            return await self._tool._run(args)

    async def test_applied_theta_and_provenance_persist_after_a_reopen(self) -> None:
        output = self._work / "out" / "tuned.usda"
        source_before = self._source_files()
        self.assertEqual(sorted(source_before), ["robot.usda", "scene.usda", "tuning.usda"])

        summary = await self._apply(output)

        self.assertTrue(summary["ok"])
        self.assertTrue(summary["parameters_written"])
        self.assertTrue(summary["stage_saved"])
        self.assertEqual(Path(summary["output_stage"]).resolve(), output.resolve())
        self.assertEqual(summary["theta"], [_THETA])
        self.assertTrue(output.with_suffix(".summary.json").is_file())
        # The source asset is composed into the output, never written.
        self.assertEqual(self._source_files(), source_before)

        # The value sits in an output-owned layer file, read without the layer cache.
        layers_dir = output.parent / "tuned_layers" / "Physics"
        self.assertEqual(sorted(path.name for path in layers_dir.iterdir()), ["mujoco.usda", "physics.usda"])
        authored = []
        for path in sorted(layers_dir.iterdir()):
            # The layer is held so the spec read from it stays valid.
            layer = Sdf.Layer.OpenAsAnonymous(str(path))
            joint_spec = layer.GetPrimAtPath(_JOINT_PATH)
            if joint_spec is not None and _DAMPING_ATTR in joint_spec.attributes:
                authored.append(float(joint_spec.attributes[_DAMPING_ATTR].default))
        self.assertTrue(authored, msg="no output layer file holds the applied damping")
        for value in authored:
            self.assertAlmostEqual(value / _DAMPING_ATTR_VALUE, _THETA, delta=1e-3)
        output_layer = Sdf.Layer.OpenAsAnonymous(str(output))
        robot_spec = output_layer.GetPrimAtPath(_ROBOT_PATH)
        self.assertIsNotNone(robot_spec, msg="the saved output root layer carries no provenance")
        self.assertAlmostEqual(float(robot_spec.attributes["isaac:sysid:finalCost"].default), _COST)

        # A copy has new layer identifiers, so this stage composes what is on disk.
        reopened_root = self._dir / "reopened"
        shutil.copytree(self._work, reopened_root)
        reopened = Usd.Stage.Open(str(reopened_root / "out" / "tuned.usda"))
        joint = reopened.GetPrimAtPath(_JOINT_PATH)
        self.assertTrue(joint.IsValid())
        self.assertAlmostEqual(float(joint.GetAttribute(_DAMPING_ATTR).Get()) / _DAMPING_ATTR_VALUE, _THETA, delta=1e-3)
        robot = reopened.GetPrimAtPath(_ROBOT_PATH)
        self.assertAlmostEqual(float(robot.GetAttribute("isaac:sysid:finalCost").Get()), _COST)
        # The source the copy composes still holds the value the solve started from.
        source_stage = Usd.Stage.Open(str(reopened_root / "source" / "scene.usda"))
        source_joint = source_stage.GetPrimAtPath(_JOINT_PATH)
        source_damping = float(source_joint.GetAttribute(_DAMPING_ATTR).Get())
        self.assertAlmostEqual(source_damping / _DAMPING_ATTR_VALUE, 1.0, places=5)

    async def test_failed_save_is_an_error(self) -> None:
        """A stage that could not be saved raises, which the tool's ``main`` turns into exit code 1."""
        with self.assertRaisesRegex(RuntimeError, "Failed to save the copied USD stage"):
            await self._apply(self._work / "out" / "unsaved.usda", save=AsyncMock(return_value=False))

    async def test_a_modified_source_layer_is_not_saved(self) -> None:
        """Saving the stage writes every dirty layer, so a dirty source layer stops the tool first."""
        source_before = self._source_files()
        edited = []

        def open_and_edit_source(path: str) -> Usd.Stage:
            stage = Usd.Stage.Open(path)
            robot_layer = Sdf.Layer.FindOrOpen(str(self._source / "robot.usda"))
            robot_layer.comment = "edited while applying theta"
            edited.append(robot_layer)
            return stage

        save = AsyncMock(return_value=True)
        with self.assertRaisesRegex(RuntimeError, "Refusing to save.*robot\\.usda"):
            await self._apply(self._work / "out" / "refused.usda", opened=open_and_edit_source, save=save)

        save.assert_not_awaited()
        self.assertTrue(edited[0].dirty)
        self.assertEqual(self._source_files(), source_before)
        edited.clear()
