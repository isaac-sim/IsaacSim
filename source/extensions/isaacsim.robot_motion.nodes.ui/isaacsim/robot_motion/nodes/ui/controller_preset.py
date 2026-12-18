# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Dialog for creating a generic Motion Generation controller graph."""

import omni.ui as ui
import omni.usd
from isaacsim.gui.components.widgets import SelectPrimWidget
from isaacsim.robot_motion.nodes import create_controller_graph
from omni.graph.window.action.action_graph_extension import ActionGraphExtension
from omni.kit.menu.utils import MenuHelperWindow

MENU_NAME = "Motion Generation Controller"


class ControllerPresetWindow(MenuHelperWindow):
    """Choose a robot, setpoint type, and feedback wiring."""

    def __init__(self) -> None:
        super().__init__(MENU_NAME, width=520, height=235)
        selected = omni.usd.get_context().get_selection().get_selected_prim_paths()
        with self.frame:
            with ui.VStack(spacing=8, style={"margin": 8}):
                self._robot = SelectPrimWidget(label="Robot Prim", default=selected[0] if len(selected) == 1 else "")
                with ui.HStack(height=24):
                    ui.Label("Goal Type", width=ui.Percent(30))
                    self._goal = ui.ComboBox(0, "Spatial State", "Joint State").model
                with ui.HStack(height=24, spacing=8):
                    self._feedback = ui.CheckBox(width=20).model
                    ui.Label("Read Joint Feedback")
                ui.Label("Set the controller factory and goal in the Action Graph after creation.", word_wrap=True)
                self._status = ui.Label("", word_wrap=True)
                with ui.HStack(height=26, spacing=8):
                    ui.Button("Create Graph", clicked_fn=self._create_graph)
                    ui.Button("Cancel", clicked_fn=self._cancel)

    def _cancel(self) -> None:
        self.visible = False

    def _create_graph(self) -> None:
        try:
            goal = "spatial" if self._goal.get_item_value_model().as_int == 0 else "joint"
            prim = create_controller_graph(
                self._robot.get_value().strip(), goal=goal, read_feedback=self._feedback.as_bool
            )
        except (ValueError, RuntimeError) as error:
            self._status.text = str(error)
            return
        self._status.text = ""
        self.visible = False
        ActionGraphExtension.show_graph([prim])
