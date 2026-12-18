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

"""Extension entry point for the Thumbnail Generator window."""

from __future__ import annotations

import omni.ext
from isaacsim.asset.thumbnail.ui.window import WINDOW_TITLE, ThumbnailWindow
from omni.kit.menu.utils import MenuHelperExtensionFull

__all__ = ["MENU_PATH", "ThumbnailUiExtension"]

#: Menu that lists the Thumbnail Generator.
MENU_PATH = "Tools/Robotics/Asset Editors"


class ThumbnailUiExtension(omni.ext.IExt, MenuHelperExtensionFull):
    """Register the Thumbnail Generator window and its menu entry."""

    def on_startup(self, ext_id: str) -> None:
        """Register the menu entry.

        Args:
            ext_id: Extension identifier provided by the extension manager.
        """
        self.menu_startup(ThumbnailWindow, WINDOW_TITLE, WINDOW_TITLE, MENU_PATH)

    def on_shutdown(self) -> None:
        """Close the window, leaving Thumbnail Studio, and remove the menu entry."""
        self.menu_shutdown()
