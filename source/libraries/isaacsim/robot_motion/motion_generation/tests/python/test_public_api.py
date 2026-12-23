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

"""Verify the standalone motion-generation facade and its Kit-independent public imports."""

from __future__ import annotations

import inspect
import subprocess
import sys

import pytest

# Public facade of the shared standalone state and controller API.
_FROZEN_PUBLIC_API = [
    "BaseController",
    "SelectableController",
    "CombinedController",
    "ChainedController",
    "ObstacleConfiguration",
    "ObstacleRepresentation",
    "ObstacleStrategy",
    "Path",
    "SceneQuery",
    "TrackableApi",
    "Trajectory",
    "TrajectoryFollower",
    "JointState",
    "RobotState",
    "RobotSpec",
    "SignalKey",
    "SpatialState",
    "check_robot_state_specs",
    "combine_robot_states",
    "WorldBinding",
    "WorldInterface",
]


def test_public_import_path_and_frozen_all() -> None:
    """The public import path resolves and exposes the frozen ``__all__`` names in any order."""
    import isaacsim.robot_motion.motion_generation as motion_generation

    assert set(motion_generation.__all__) == set(_FROZEN_PUBLIC_API)
    for symbol in _FROZEN_PUBLIC_API:
        assert hasattr(motion_generation, symbol), f"missing public symbol: {symbol}"


def test_import_is_kit_free() -> None:
    """Importing the library in a fresh interpreter must not import ``carb`` or any ``omni.*`` module.

    Run in a subprocess so this assertion is not polluted by modules another test (or the test runner) already imported
    into this interpreter.
    """
    program = (
        "import sys\n"
        "import isaacsim.robot_motion.motion_generation  # noqa: F401\n"
        "leaked = sorted(m for m in sys.modules if m == 'carb' or m.split('.')[0] == 'omni' or m.startswith('isaacsim.core.experimental') or m.startswith('isaacsim.deprecated'))\n"
        "assert not leaked, 'Kit modules leaked into a Kit-free import: %r' % leaked\n"
    )
    result = subprocess.run(
        [sys.executable, "-c", program],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert result.returncode == 0, (
        "Kit-free import check failed.\n" f"stdout:\n{result.stdout}\n" f"stderr:\n{result.stderr}"
    )


@pytest.mark.parametrize(
    "controller_name",
    ["BaseController", "SelectableController", "CombinedController", "ChainedController", "TrajectoryFollower"],
)
@pytest.mark.parametrize("method_name", ["forward", "reset"])
def test_controller_keyword_contract(controller_name: str, method_name: str) -> None:
    """Keep state inputs optional while requiring explicit keyword clock time."""
    import isaacsim.robot_motion.motion_generation as mg

    signature = inspect.signature(getattr(getattr(mg, controller_name), method_name))
    for name in ("estimated_state", "setpoint_state", "t"):
        assert signature.parameters[name].kind is inspect.Parameter.KEYWORD_ONLY
    for name in ("estimated_state", "setpoint_state"):
        assert signature.parameters[name].default is None
    assert signature.parameters["t"].default is inspect.Parameter.empty
    signature.bind(object(), t=0.0)
    with pytest.raises(TypeError):
        signature.bind(object())
    with pytest.raises(TypeError):
        signature.bind(object(), None, None, 0.0)


@pytest.mark.parametrize("composition", ["SelectableController", "CombinedController", "ChainedController"])
def test_composition_forwards_keyword_inputs(composition: str) -> None:
    """Exercise default states and explicit state/time/context forwarding to a child."""
    import isaacsim.robot_motion.motion_generation as mg
    import warp as wp

    spec = mg.RobotSpec(joint_space=["first", "second"])

    class RecordingController(mg.BaseController):
        def __init__(self, joint: str) -> None:
            self.calls = []
            self.output = spec.joint_state(names=[joint], positions=wp.zeros(1), as_robot_state=True)

        @property
        def robot_spec(self) -> mg.RobotSpec:
            return spec

        def reset(
            self,
            *,
            estimated_state: mg.RobotState | None = None,
            setpoint_state: mg.RobotState | None = None,
            t: float,
            **kwargs: object,
        ) -> bool:
            self.calls.append(("reset", estimated_state, setpoint_state, t, kwargs))
            return True

        def forward(
            self,
            *,
            estimated_state: mg.RobotState | None = None,
            setpoint_state: mg.RobotState | None = None,
            t: float,
            **kwargs: object,
        ) -> mg.RobotState:
            self.calls.append(("forward", estimated_state, setpoint_state, t, kwargs))
            return self.output

    children = [
        RecordingController(name) for name in spec.joint_space[: 1 if composition == "SelectableController" else 2]
    ]
    controller_type = getattr(mg, composition)
    controller = (
        controller_type({0: children[0]}, 0) if composition == "SelectableController" else controller_type(children)
    )
    assert controller.reset(t=1.0)
    assert controller.forward(t=2.0).robot_spec == spec
    for index, child in enumerate(children):
        forwarded_setpoint = children[index - 1].output if composition == "ChainedController" and index else None
        assert child.calls == [("reset", None, None, 1.0, {}), ("forward", None, forwarded_setpoint, 2.0, {})]

    estimated = spec.joint_state(positions=wp.zeros(2), as_robot_state=True)
    setpoint = spec.joint_state(positions=wp.ones(2), as_robot_state=True)
    for child in children:
        child.calls.clear()
    assert controller.reset(estimated_state=estimated, setpoint_state=setpoint, t=3.0, context="reset")
    assert controller.forward(estimated_state=estimated, setpoint_state=setpoint, t=4.0, context="step") is not None
    for index, child in enumerate(children):
        forwarded_setpoint = children[index - 1].output if composition == "ChainedController" and index else setpoint
        assert child.calls == [
            ("reset", estimated, setpoint, 3.0, {"context": "reset"}),
            ("forward", estimated, forwarded_setpoint, 4.0, {"context": "step"}),
        ]
    for method in (controller.reset, controller.forward):
        with pytest.raises(TypeError):
            method()
        with pytest.raises(TypeError):
            method(None, None, 0.0)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))
