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

"""Controller integration using a real TorchScript graph with feedback."""

from __future__ import annotations

import contextlib
import logging
import tempfile
from collections.abc import Iterator
from pathlib import Path
from unittest.mock import patch

import carb
import leapp
import omni.kit.test
import torch
import warp as wp
from isaacsim.robot_motion.experimental.motion_generation.impl.types import (
    RobotSpec,
    SignalKey,
)
from isaacsim.robot_motion.leapp_deploy import LeappController, create_minimal_robot_spec

_CONTROLLER_MODULE = "isaacsim.robot_motion.leapp_deploy.impl.leapp_controller"
_TYPES_MODULE = "isaacsim.robot_motion.experimental.motion_generation.impl.types"
_SPEC_MISMATCH = "RobotState RobotSpec does not match the expected interface."


@contextlib.contextmanager
def _capture_carb_records(source: str) -> Iterator[list[tuple[int, str]]]:
    """Collect the level and message of each Carbonite log record emitted by a module.

    Args:
        source: Module name that Carbonite reports as the record source.

    Yields:
        List that receives ``(level, message)`` for each matching record.
    """
    records: list[tuple[int, str]] = []

    def capture(record_source: str, level: int, filename: str, line_number: int, message: str) -> None:
        if record_source == source:
            records.append((level, message))

    carb_logging = carb.logging.acquire_logging()
    handle = carb_logging.add_logger(capture)
    try:
        yield records
    finally:
        carb_logging.remove_logger(handle)


class TestLeappController(omni.kit.test.AsyncTestCase):
    """Controller integration using a real TorchScript graph with feedback."""

    async def tearDown(self) -> None:
        """Release export logs even if a test fails before compilation finishes."""
        self._close_export_log()

    def _close_export_log(self) -> None:
        """Release LEAPP's file handlers so Windows can delete the temporary exports."""
        logger = logging.getLogger("leapp")
        for handler in list(logger.handlers):
            if isinstance(handler, logging.FileHandler):
                logger.removeHandler(handler)
                handler.close()

    def _create_export_path(self, tmp_path: Path) -> Path:
        """Export joint, site, and signal ports with an internal feedback connection."""
        self.enterContext(patch.object(torch.cuda, "is_available", return_value=False))
        joint_axes = [leapp.Axis(leapp.AxisKind.SYSTEM), leapp.Axis(leapp.AxisKind.ELEMENT, ["right", "left"])]
        site_axes = [
            leapp.Axis(leapp.AxisKind.ELEMENT, ["tool"]),
            leapp.Axis(leapp.AxisKind.COMPONENT, ["x", "y", "z"]),
        ]
        previous = torch.full((1, 2), 2.0)
        leapp.start("policy", save_path=str(tmp_path))
        try:

            # Two ticks let LEAPP discover the feedback connection and capture its initial value.
            for _ in range(2):
                q, p, command, previous = leapp.annotate.input_tensors(
                    "policy",
                    [
                        leapp.joint_position("q", torch.zeros(1, 2), axes=joint_axes),
                        leapp.frame_position("p", torch.zeros(1, 3), axes=site_axes),
                        leapp.TensorSemantics("command", torch.zeros(2), is_setpoint=True),
                        leapp.TensorSemantics("previous", previous),
                    ],
                )
                action = q + previous
                _, _, _, previous = leapp.annotate.output_tensors(
                    "policy",
                    [
                        leapp.joint_position("q", action, axes=joint_axes),
                        leapp.frame_position("p", p.clone(), axes=site_axes),
                        leapp.TensorSemantics("command", command.clone()),
                        # A separate feedback output leaves the joint command externally accessible.
                        leapp.TensorSemantics("feedback", action.clone()),
                    ],
                    export_with="jit-trace",
                )
        finally:
            leapp.stop()
        leapp.compile_graph(visualize=False)

        # Some tests delete artifacts before teardown; Windows requires the log to be closed first.
        self._close_export_log()
        return tmp_path / "policy" / "policy.yaml"

    def _create_setup(self, export_path: Path) -> tuple:
        """Provide a controller and matching states with one unused joint."""
        signal = SignalKey("command", wp.float32, (2,))
        spec = RobotSpec(joint_space=["left", "unused", "right"], site_space=["tool"], signals=[signal])
        estimated = spec.state(
            joints=spec.joint_state(
                names=["left", "right"], positions=wp.array([1, 3], dtype=wp.float32, device="cpu")
            ),
            sites=spec.spatial_state(names=["tool"], positions=wp.array([[4, 5, 6]], dtype=wp.float32, device="cpu")),
        )
        setpoint = spec.state(command=wp.array([[7, 8]], dtype=wp.float32, device="cpu"))
        return LeappController(export_path, robot_spec=spec), estimated, setpoint

    async def test_mixed_controller_and_reset(self) -> None:
        """Map all three state groups, preserve joint order, and restore exported feedback on reset."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        export_path = self._create_export_path(tmp_path)
        setup = self._create_setup(export_path)
        controller, estimated, setpoint = setup
        self.assertIs(controller.robot_spec, estimated.robot_spec)
        self.assertTrue(controller.reset(t=0))
        first = controller.forward(estimated_state=estimated, setpoint_state=setpoint, t=0)
        second = controller.forward(estimated_state=estimated, setpoint_state=setpoint, t=1)

        # Exported right/left values [3,1] plus initial feedback [2,2] return in full joint order.
        torch.testing.assert_close(wp.to_torch(first.joints.data_array)[0], torch.tensor([3.0, 0.0, 5.0]))
        torch.testing.assert_close(wp.to_torch(second.joints.data_array)[0], torch.tensor([4.0, 0.0, 8.0]))
        torch.testing.assert_close(wp.to_torch(first.sites.position_data), torch.tensor([[4.0, 5.0, 6.0]]))
        signal = controller.robot_spec.signals["command"]
        torch.testing.assert_close(wp.to_torch(first.signals[signal]), torch.tensor([[7.0, 8.0]]))
        self.assertTrue(controller.reset(t=2))
        again = controller.forward(estimated_state=estimated, setpoint_state=setpoint, t=2)
        torch.testing.assert_close(wp.to_torch(again.joints.data_array), wp.to_torch(first.joints.data_array))
        torch.testing.assert_close(wp.to_torch(estimated.joints.data_array)[0], torch.tensor([1.0, 0.0, 3.0]))

    async def test_missing_input_does_not_advance_feedback(self) -> None:
        """Return None for missing required state without consuming a policy tick."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        export_path = self._create_export_path(tmp_path)
        setup = self._create_setup(export_path)
        controller, estimated, setpoint = setup
        with _capture_carb_records(_CONTROLLER_MODULE) as records:
            self.assertIsNone(controller.forward(estimated_state=estimated, t=0))
        self.assertEqual(
            records,
            [
                (
                    carb.logging.LEVEL_WARN,
                    "LeappController: cannot gather policy inputs: policy/command: missing required signal state.",
                )
            ],
        )
        desired = controller.forward(estimated_state=estimated, setpoint_state=setpoint, t=1)
        torch.testing.assert_close(wp.to_torch(desired.joints.data_array)[0], torch.tensor([3.0, 0.0, 5.0]))

    async def test_incompatible_controller_state(self) -> None:
        """Reject a different RobotSpec through the BaseController failure return values."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        export_path = self._create_export_path(tmp_path)
        setup = self._create_setup(export_path)
        controller, _, setpoint = setup
        incompatible = RobotSpec(joint_space=["other"]).state()
        with _capture_carb_records(_TYPES_MODULE) as records:
            self.assertFalse(controller.reset(estimated_state=incompatible, t=0))
        self.assertEqual(records, [(carb.logging.LEVEL_WARN, _SPEC_MISMATCH)])
        with _capture_carb_records(_TYPES_MODULE) as records:
            self.assertIsNone(controller.forward(estimated_state=incompatible, setpoint_state=setpoint, t=0))
        self.assertEqual(records, [(carb.logging.LEVEL_WARN, _SPEC_MISMATCH)])

    async def test_minimal_robot_spec(self) -> None:
        """Infer only external declarations and use the spec to run the exported policy."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        export_path = self._create_export_path(tmp_path)
        spec = create_minimal_robot_spec(export_path)
        self.assertEqual(spec.joint_space, ["right", "left"])
        self.assertEqual(spec.site_space, ["tool"])
        self.assertEqual(spec.signals, {"command": SignalKey("command", wp.float32, (2,))})
        controller = LeappController(export_path, robot_spec=spec)
        estimated = spec.state(
            joints=spec.joint_state(
                names=["left", "right"], positions=wp.array([1, 3], dtype=wp.float32, device="cpu")
            ),
            sites=spec.spatial_state(names=["tool"], positions=wp.array([[4, 5, 6]], dtype=wp.float32, device="cpu")),
        )
        setpoint = spec.state(command=wp.array([[7, 8]], dtype=wp.float32, device="cpu"))
        self.assertTrue(controller.reset(t=0))
        desired = controller.forward(estimated_state=estimated, setpoint_state=setpoint, t=0)
        torch.testing.assert_close(wp.to_torch(desired.joints.data_array)[0], torch.tensor([5.0, 3.0]))

    async def test_minimal_spec_without_artifacts(self) -> None:
        """Read the interface without needing executable models or feedback value files."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        export_path = self._create_export_path(tmp_path)
        for artifact in export_path.parent.iterdir():
            if artifact.suffix != ".yaml":
                artifact.unlink()
        self.assertEqual(create_minimal_robot_spec(export_path).joint_space, ["right", "left"])

    async def test_minimal_spec_output_only_declarations(self) -> None:
        """Include output-only joints/sites and remove only the explicit system axis from signals."""
        tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
        leapp.start("outputs", save_path=str(tmp_path))
        try:
            value = leapp.annotate.input_tensors("policy", [leapp.TensorSemantics("scalar", torch.tensor(1.0))])
            leapp.annotate.output_tensors(
                "policy",
                [
                    leapp.joint_effort("tau", value.expand(1), axes=[leapp.Axis(leapp.AxisKind.ELEMENT, ["finger"])]),
                    leapp.frame_position(
                        "p",
                        value.expand(1, 3),
                        reference="world",
                        axes=[
                            leapp.Axis(leapp.AxisKind.ELEMENT, ["tip"]),
                            leapp.Axis(leapp.AxisKind.COMPONENT, ["x", "y", "z"]),
                        ],
                    ),
                    leapp.TensorSemantics("unbatched", value.expand(1, 2)),
                    leapp.image(
                        "pixels",
                        value.expand(2, 1, 3).to(torch.uint8),
                        axes=[None, leapp.Axis(leapp.AxisKind.SYSTEM), None],
                    ),
                ],
                export_with="jit-trace",
            )
        finally:
            leapp.stop()
        leapp.compile_graph(visualize=False)

        # Some tests delete artifacts before teardown; Windows requires the log to be closed first.
        self._close_export_log()
        spec = create_minimal_robot_spec(tmp_path / "outputs" / "outputs.yaml")
        self.assertEqual(spec.joint_space, ["finger"])
        self.assertEqual(spec.site_space, ["tip"])
        self.assertEqual(
            spec.signals,
            {
                "scalar": SignalKey("scalar", wp.float32, ()),
                "pixels": SignalKey("pixels", wp.uint8, (2, 3)),
                "unbatched": SignalKey("unbatched", wp.float32, (1, 2)),
            },
        )

    async def test_minimal_spec_invalid_metadata(self) -> None:
        """Reject an export corrupted to contain conflicts, missing names, or an unsupported joint kind."""
        for change in ["conflicting_signal", "missing_names", "unsupported_kind"]:
            with self.subTest(change=change):
                tmp_path = Path(self.enterContext(tempfile.TemporaryDirectory()))
                export_path = self._create_export_path(tmp_path)
                import yaml

                document = yaml.safe_load(export_path.read_text())
                policy = document["models"]["policy"]
                if change == "conflicting_signal":
                    policy["outputs"][2]["shape"] = [3]
                    message = "conflicting signal"
                elif change == "missing_names":
                    del policy["inputs"][0]["axes"][1]["names"]
                    message = "element names"
                else:
                    policy["inputs"][0]["kind"] = "joint/unknown"
                    message = "unsupported joint kind"
                export_path.write_text(yaml.safe_dump(document))
                with self.assertRaisesRegex(ValueError, message):
                    create_minimal_robot_spec(export_path)
