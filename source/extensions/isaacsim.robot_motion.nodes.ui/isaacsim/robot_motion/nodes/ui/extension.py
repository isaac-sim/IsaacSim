# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Register the Motion Generation Controller preset in the Robotics menu."""

import omni.ext
from isaacsim.robot_motion.nodes.ui.controller_preset import MENU_NAME, ControllerPresetWindow
from omni.kit.menu.utils import MenuHelperExtensionFull


class Extension(omni.ext.IExt, MenuHelperExtensionFull):
    """Own the preset menu entry and the graph setup dialog."""

    def on_startup(self, ext_id: str) -> None:
        """Register the preset when this UI extension is enabled.

        Args:
            ext_id: Extension identifier assigned by Kit.
        """
        self.menu_startup(ControllerPresetWindow, MENU_NAME, MENU_NAME, "Tools/Robotics")

    def on_shutdown(self) -> None:
        """Remove the menu entry and close the preset window."""
        self.menu_shutdown()
