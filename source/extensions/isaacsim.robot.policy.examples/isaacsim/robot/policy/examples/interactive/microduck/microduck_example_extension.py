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

"""Extension and UI for the MicroDuck goal-navigation example."""

from __future__ import annotations

import os

import omni.ui as ui
from isaacsim.examples.base import BaseSampleUITemplate
from isaacsim.gui.components import btn_builder, dropdown_builder
from isaacsim.robot.policy.examples.interactive.example_base import PolicyExampleExtension
from isaacsim.robot.policy.examples.interactive.microduck.microduck_example import MicroDuckNavigationExample
from isaacsim.robot.policy.examples.interactive.microduck.scene import GOAL_PRESETS


class MicroDuckNavigationUI(BaseSampleUITemplate):
    """Sample UI with a goal-preset selector, a restart button, and a status line."""

    def build_extra_frames(self) -> None:
        """Build the navigation-control frame."""
        with self.get_extra_frames_handle():
            with ui.CollapsableFrame(title="Navigation", height=0, collapsed=False):
                with ui.VStack(spacing=5):
                    dropdown_builder(
                        label="Goal Preset",
                        items=list(GOAL_PRESETS),
                        tooltip="Move the goal marker to a preset; you can also click the floor",
                        on_clicked_fn=self.sample.set_goal_preset,
                    )
                    btn_builder(
                        label="Restart Robot",
                        text="RESTART",
                        tooltip="Respawn the robot at its start pose",
                        on_clicked_fn=self.sample.restart_robot,
                    )
                    self.status = ui.Label("Load the scene", word_wrap=True)
        self.sample.status_callback = lambda text: setattr(self.status, "text", text)

    def post_clear_button_event(self) -> None:
        """Update the status after the timeline stops; the scene stays loaded."""
        self.status.text = "Press Play to start"

    def on_shutdown(self) -> None:
        """Release the physics resources and restore the physics engine before the window closes."""
        if self.sample._prev_physics_engine is not None:
            self.sample._physics_cleanup()
        super().on_shutdown()


class MicroDuckNavigationExtension(PolicyExampleExtension):
    """Register the MicroDuck goal-navigation example in the examples browser."""

    example_name = "MicroDuck Navigation"
    title = "MicroDuck: Goal Navigation"
    sample_class = MicroDuckNavigationExample
    ui_class = MicroDuckNavigationUI
    doc_link = (
        "https://docs.isaacsim.omniverse.nvidia.com/latest/robot_simulation/"
        "ext_isaacsim_robot_policy_example.html#isaac-sim-policy-example-microduck"
    )
    file_path = os.path.abspath(__file__)
    overview = (
        "This Example shows the Pollen Robotics MicroDuck walking to a goal through a cluttered corner. "
        "An Isaac Lab velocity policy drives the legs on Newton; a motion-generation navigator plans "
        "around the props and recovers from falls. The example switches the physics engine to Newton."
        "\n\nPress 'Load' to start. Click the floor or pick a goal preset. "
        "Goals inside a prop are rejected."
        "\n\nPress the 'Open in IDE' button to view the source code."
    )
