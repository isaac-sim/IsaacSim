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

"""Install stage-variable controls and ROS layer authoring tools."""

from __future__ import annotations

import omni.ext
import omni.kit.commands
from isaacsim.gui.stage_variables.authoring import ConfigureRosLayerCommand
from isaacsim.gui.stage_variables.authoring_window import RosAuthoringWindow
from isaacsim.gui.stage_variables.menu import StageVariablesMenu
from isaacsim.gui.stage_variables.model import SetStageVariableCommand
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items


class Extension(omni.ext.IExt):
    """Manage viewport controls, authoring tools, and their command lifecycle."""

    def on_startup(self, ext_id: str) -> None:
        """Register the undo command and viewport menu.

        Args:
            ext_id: Extension identifier.
        """
        omni.kit.commands.register(SetStageVariableCommand)
        omni.kit.commands.register(ConfigureRosLayerCommand)
        self._menu = StageVariablesMenu()
        self._authoring = RosAuthoringWindow()
        #: ROS layer dialog owned by this extension.
        self._tools_menu = [
            MenuItemDescription(
                name="Robotics",
                sub_menu=[MenuItemDescription(name="ROS Layer Setup", onclick_fn=self._authoring.show)],
            )
        ]
        #: Menu entries removed when the extension shuts down.
        add_menu_items(self._tools_menu, "Tools")

    def on_shutdown(self) -> None:
        """Release menus, notices, callbacks, and the undo command."""
        remove_menu_items(self._tools_menu, "Tools")
        self._tools_menu = []
        self._authoring.destroy()
        self._authoring = None
        self._menu.destroy()
        self._menu = None
        omni.kit.commands.unregister(ConfigureRosLayerCommand)
        omni.kit.commands.unregister(SetStageVariableCommand)
