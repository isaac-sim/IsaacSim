# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Extension entry point for the Teleop controls and Teleop Setup windows."""

import omni.ext
from omni.kit.menu.utils import MenuHelperExtensionFull, MenuItemOrder

from .setup_window import SETUP_WINDOW_NAME, TeleopSetupWindow
from .teleop_window import TeleopWindow
from .ui_helpers import TELEOP_WINDOW_NAME


class TeleopUIExtension(omni.ext.IExt, MenuHelperExtensionFull):
    """Register and own the Teleop controls and Teleop Setup windows."""

    WINDOW_NAME = TELEOP_WINDOW_NAME
    MENU_GROUP = "Tools/Replicator"

    def on_startup(self, ext_id: str) -> None:
        """Initialize the extension.

        Args:
            ext_id: Extension identifier assigned by Kit.
        """
        self.menu_startup(
            lambda: TeleopWindow(title=TeleopUIExtension.WINDOW_NAME),
            self.WINDOW_NAME,
            self.WINDOW_NAME,
            self.MENU_GROUP,
            argv={"appear_after": ["Synthetic Data Recorder", MenuItemOrder.LAST]},
        )

        self.menu_startup(
            lambda: TeleopSetupWindow(title=SETUP_WINDOW_NAME),
            SETUP_WINDOW_NAME,
            SETUP_WINDOW_NAME,
            self.MENU_GROUP,
            argv={"appear_after": [self.WINDOW_NAME, MenuItemOrder.LAST]},
        )

    def on_shutdown(self) -> None:
        """Clean up resources."""
        self.menu_shutdown()
