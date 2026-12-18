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

"""Register policy node property editors when OmniGraph UI is available."""

from __future__ import annotations

from pathlib import Path

import omni.ext
import omni.kit.app


class PolicyGraphUIExtension(omni.ext.IExt):
    """Provide the command editor within the existing policy extension."""

    def on_startup(self, ext_id: str) -> None:
        """Subscribe to the optional OmniGraph property panel lifecycle."""
        self._widget = None
        self._template_path = Path(__file__).parent / "templates"
        self._subscription = (
            omni.kit.app.get_app()
            .get_extension_manager()
            .subscribe_to_extension_enable(
                on_enable_fn=self._register,
                on_disable_fn=self._unregister,
                ext_name="omni.graph.ui",
                hook_name="isaacsim.robot.policy.examples.command_ui",
            )
        )

    def _register(self, ext_id: str) -> None:
        """Register the command editor when the OmniGraph property UI is enabled.

        Args:
            ext_id: Enabled extension identifier supplied by the extension manager.
        """
        from omni.graph.ui import ComputeNodeWidget

        self._widget = ComputeNodeWidget.get_instance()
        self._widget.add_template_path(__file__)

    def _unregister(self, ext_id: str = "") -> None:
        """Remove the command editor when the property UI or policy extension shuts down.

        Args:
            ext_id: Disabled extension identifier, or empty during policy extension shutdown.
        """
        if self._widget is not None:
            if self._template_path in self._widget.template_paths:
                self._widget.template_paths.remove(self._template_path)
            self._widget = None

    def on_shutdown(self) -> None:
        """Remove the editor registration and extension subscription."""
        self._unregister()
        self._subscription = None
