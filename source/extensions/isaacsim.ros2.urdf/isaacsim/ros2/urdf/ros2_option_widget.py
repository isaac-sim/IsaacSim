# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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


"""UI option widgets for the ROS 2 URDF node importer."""

from collections.abc import Callable

import omni.ui as ui
from isaacsim.asset.importer.urdf import URDFImporterConfig
from isaacsim.asset.importer.urdf.ui.impl.option_widget import OptionWidget, option_frame
from isaacsim.asset.importer.urdf.ui.impl.style import get_option_style
from isaacsim.gui.components import str_builder
from isaacsim.gui.components.ui_utils import string_filed_builder


class Ros2UrdfOptionWidget(OptionWidget):
    """Build and manage option widgets for ROS 2 URDF node imports.

    Args:
        models: Dictionary used to store UI models.
        config: Import configuration to update from the UI.
        on_node_changed: Optional callback invoked on node changes.
        on_import_clicked: Optional callback invoked on import.

    Example:

    .. code-block:: python

        >>> models = {}
        >>> config = URDFImporterConfig()
        >>> widget = Ros2UrdfOptionWidget(models, config)
        >>> widget.build_options()  # doctest: +SKIP
    """

    def __init__(
        self,
        models: dict[str, ui.AbstractValueModel],
        config: URDFImporterConfig,
        on_node_changed: Callable[[ui.AbstractValueModel], None] | None = None,
        on_import_clicked: Callable[[], None] | None = None,
    ) -> None:
        super().__init__(models, config)
        self._on_node_changed = on_node_changed
        self._on_import_clicked = on_import_clicked
        self._refresh_button: ui.Button | None = None
        self._status_label: ui.Label | None = None
        self._import_button: ui.Button | None = None

    def build_options(self) -> None:
        """Build the ROS 2 source controls and shared URDF importer options.

        Example:

        .. code-block:: python

            >>> widget.build_options()  # doctest: +SKIP
        """
        with ui.VStack(style=get_option_style()):
            self._build_model_frame()
            self._build_colliders_frame()
            self._build_options_frame()
            self._build_import_button()

    def set_refresh_enabled(self, enabled: bool) -> None:
        """Enable or disable the refresh button.

        Args:
            enabled: Whether the refresh button is enabled.

        Example:

        .. code-block:: python

            >>> widget.set_refresh_enabled(True)  # doctest: +SKIP
        """
        if self._refresh_button is not None:
            self._refresh_button.enabled = enabled

    def get_ros2_node(self) -> str:
        """Return the ROS 2 node name from the UI.

        Returns:
            ROS 2 node name string, or an empty string when unset.

        Example:

        .. code-block:: python

            >>> widget.get_ros2_node()  # doctest: +SKIP
        """
        model = self._models.get("ros2_node")
        return model.get_value_as_string() if model else ""

    def set_status(self, text: str, color: int = 0xFF5CB85C) -> None:
        """Update the status label under the ROS 2 node field.

        Args:
            text: Status text to display.
            color: Text color to apply.

        Example:

        .. code-block:: python

            >>> widget.set_status("robot_state_publisher found")  # doctest: +SKIP
        """
        if self._status_label is None:
            return
        self._status_label.text = text
        self._status_label.visible = bool(text)
        if color is not None:
            self._status_label.style = {"color": color}

    def set_import_enabled(self, enabled: bool) -> None:
        """Enable or disable the import button.

        Args:
            enabled: Whether the import button is enabled.

        Example:

        .. code-block:: python

            >>> widget.set_import_enabled(True)  # doctest: +SKIP
        """
        if self._import_button is not None:
            self._import_button.enabled = enabled

    def _build_model_frame(self) -> None:
        """Build the Model options frame."""

        def build_model_content() -> None:
            with ui.VStack(spacing=0):
                self._models["ros2_node"] = str_builder(
                    label="ROS 2 Node",
                    default_val="",
                    tooltip="ROS 2 node containing the robot_description parameter",
                    use_folder_picker=False,
                    identifier="ros2_urdf_node_name",
                    label_width=90,
                )
                if self._on_node_changed is not None:
                    self._models["ros2_node"].add_end_edit_fn(self._on_node_changed)

                ui.Spacer(height=2)
                with ui.HStack(height=ui.Pixel(18)):
                    self._status_label = ui.Label("", name="ros2_node_status", width=0)
                    self._status_label.visible = False

                ui.Spacer(height=4)
                with ui.HStack():
                    ui.Spacer(width=ui.Fraction(1))
                    self._refresh_button = ui.Button(
                        "Find Node",
                        clicked_fn=self._on_refresh_clicked,
                        width=ui.Pixel(90),
                        identifier="ros2_urdf_find_node",
                    )

                ui.Spacer(height=6)
                ui.Label("USD Output")
                self._models["dst_path"] = string_filed_builder(
                    tooltip="USD output folder for the imported robot",
                    default_val="System temp directory (Default)",
                    folder_dialog_title="Select Output Folder",
                    folder_button_title="Select Folder",
                    read_only=True,
                    identifier="ros2_urdf_output_path",
                )

        option_frame("Model", build_model_content)

    def _build_import_button(self) -> None:
        """Build the import button at the bottom of the UI."""
        callback = self._on_import_clicked
        if callback is None:
            callback = lambda: None
        ui.Spacer(height=8)
        with ui.HStack():
            ui.Spacer(width=ui.Fraction(1))
            self._import_button = ui.Button(
                "Import",
                clicked_fn=callback,
                width=ui.Pixel(90),
                height=ui.Pixel(24),
                identifier="ros2_urdf_import",
            )

    def _on_refresh_clicked(self) -> None:
        """Handle the refresh button click."""
        if self._on_node_changed is None:
            return
        model = self._models.get("ros2_node")
        if model is None:
            return
        self._on_node_changed(model)
