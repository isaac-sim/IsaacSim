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

"""Configure an existing robot ROS layer through a stage-scoped dialog."""

from __future__ import annotations

import carb
import carb.eventdispatcher
import carb.settings
import omni.client
import omni.kit.app
import omni.kit.commands
import omni.ui as ui
import omni.usd
from isaacsim.gui.stage_variables.authoring import get_authoring_block_reason, get_ros_layer_setup_error
from omni.kit.window.filepicker import FilePickerDialog
from pxr import Sdf, Tf, Usd


def _contains_graph(layer: Sdf.Layer) -> bool:
    """Check whether a loaded layer defines an OmniGraph without composing it.

    Args:
        layer: Already loaded layer to inspect.

    Returns:
        Whether the layer contains a graph definition.
    """
    found = False

    def inspect(path: Sdf.Path) -> None:
        """Inspect one authored prim specification.

        Args:
            path: Layer path visited by the traversal.
        """
        nonlocal found
        spec = layer.GetPrimAtPath(path)
        if spec is not None and spec.specifier == Sdf.SpecifierDef and spec.typeName == "OmniGraph":
            found = True

    layer.Traverse(Sdf.Path.absoluteRootPath, inspect)
    return found


def _select_graph_layer_path(stage: Usd.Stage | None) -> str:
    """Choose an existing direct graph layer without opening files or editing USD.

    Args:
        stage: Stage being configured, or None when no stage is open.

    Returns:
        Authored literal layer path, or an empty string when a choice is required.
    """
    if stage is None:
        return ""
    root = stage.GetRootLayer()
    if root is None:
        return ""
    configured = []
    candidates = []
    for path in root.subLayerPaths:
        if Sdf.VariableExpression.IsExpression(path):
            expression = Sdf.VariableExpression(path)
            values = dict(root.expressionVariables)
            enabled = expression.Evaluate({**values, "ROS": True})
            disabled = expression.Evaluate({**values, "ROS": False})
            if (
                not enabled.errors
                and not disabled.errors
                and isinstance(enabled.value, str)
                and enabled.value
                and disabled.value in (None, "")
            ):
                configured.append(enabled.value)
            continue
        layer = Sdf.Layer.Find(Sdf.ComputeAssetPathRelativeToLayer(root, path))
        if layer is not None and _contains_graph(layer):
            candidates.append((path, layer))
    if configured:
        return configured[0] if len(configured) == 1 else ""
    target = stage.GetEditTarget().GetLayer()
    selected = [path for path, layer in candidates if layer == target]
    if len(selected) == 1:
        return selected[0]
    return candidates[0][0] if len(candidates) == 1 else ""


class RosAuthoringWindow:
    """Offer an existing ROS layer for the current stage's root asset.

    Applying the dialog creates an undoable, unsaved root-layer edit. It does
    not extract graphs or save the robot's files.

    Example:

    .. code-block:: python

        from isaacsim.gui.stage_variables.authoring_window import RosAuthoringWindow

        authoring = RosAuthoringWindow()
        authoring.show()
        # Release the window when its owner shuts down.
        authoring.destroy()
    """

    def __init__(self) -> None:
        self._window: ui.Window | None = None
        #: Lazily created authoring dialog.
        self._picker: FilePickerDialog | None = None
        #: File picker owned by the dialog.
        self._stage: Usd.Stage | None = None
        #: Stage captured when the user opens the dialog.
        self._path_model: ui.SimpleStringModel = ui.SimpleStringModel("")
        #: Existing graph layer to configure.
        self._enabled_model: ui.SimpleBoolModel = ui.SimpleBoolModel(False)
        #: Root-layer default requested by the user.
        self._status: ui.Label | None = None
        #: Inline result or blocking reason.
        self._apply_button: ui.Button | None = None
        #: Apply control whose availability follows stage and timeline state.
        self._update_subscription: object | None = None
        #: Update callback retained only while the dialog is visible.
        self._needs_placement: bool = False
        #: Whether initial workspace layout still needs a placement correction.
        self._message: str = ""
        #: Most recent result retained until an input changes.
        self._path_callback: int = self._path_model.add_value_changed_fn(self._on_input_changed)
        #: Callback identifier removed during shutdown.
        self._enabled_callback: int = self._enabled_model.add_value_changed_fn(self._on_input_changed)
        #: Default-value callback identifier removed during shutdown.

    def show(self) -> None:
        """Open the dialog for the current default USD context.

        A new invocation captures the current stage and selects its existing
        graph layer when unambiguous. No layer metadata is written until Apply.
        """
        self._close_picker()
        self._stage = omni.usd.get_context().get_stage()
        self._message = ""
        self._path_model.set_value(_select_graph_layer_path(self._stage))
        root = self._stage.GetRootLayer() if self._stage else None
        value = root.expressionVariables.get("ROS", False) if root else False
        self._enabled_model.set_value(value if type(value) is bool else False)
        if self._window is None:
            self._window = ui.Window("ROS Layer Setup", width=600, height=480, visible=False)
            self._window.set_visibility_changed_fn(self._on_visibility_changed)
        destination = root.identifier if root else "No stage open"
        with self._window.frame:
            with ui.VStack():
                ui.Spacer(height=12)
                with ui.HStack():
                    ui.Spacer(width=12)
                    with ui.VStack(spacing=10):
                        with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF):
                            with ui.VStack(spacing=10, height=0):
                                ui.Label("Configure the open robot asset", height=24)
                                ui.Label(
                                    "Choose an existing layer containing this robot's ROS graphs. "
                                    "The setup applies to the open stage, regardless of the selected prim.",
                                    word_wrap=True,
                                    height=40,
                                )
                                ui.Label("Destination root layer", height=18)
                                ui.Label(destination, word_wrap=True, height=36, identifier="ros_authoring_destination")
                                with ui.HStack(height=24, spacing=8):
                                    ui.Label("ROS graph layer", width=110)
                                    ui.StringField(model=self._path_model, identifier="ros_authoring_layer_path")
                                    ui.Button(
                                        "Browse...",
                                        width=85,
                                        clicked_fn=self._browse,
                                        identifier="ros_authoring_browse",
                                    )
                                with ui.HStack(height=22, spacing=8):
                                    ui.CheckBox(
                                        model=self._enabled_model, width=20, identifier="ros_authoring_default_enabled"
                                    )
                                    ui.Label("Enable ROS by default")
                                self._status = ui.Label(
                                    "",
                                    word_wrap=True,
                                    alignment=ui.Alignment.LEFT_TOP,
                                    identifier="ros_authoring_status",
                                )
                        with ui.HStack(height=28, spacing=8):
                            ui.Spacer()
                            self._apply_button = ui.Button(
                                "Apply", width=90, clicked_fn=self._apply, identifier="ros_authoring_apply"
                            )
                            ui.Button("Cancel", width=90, clicked_fn=self._hide, identifier="ros_authoring_cancel")
                    ui.Spacer(width=12)
                ui.Spacer(height=12)
        self._needs_placement = True
        self._fit_to_application()
        self._window.visible = True
        self._refresh()

    def _fit_to_application(self) -> None:
        """Keep the floating dialog and its title bar inside the application."""
        if self._window is None or self._window.docked:
            return
        settings = carb.settings.get_settings()
        width = ui.Workspace.get_main_window_width() or settings.get_as_int("/app/window/width") or 1280
        height = ui.Workspace.get_main_window_height() or settings.get_as_int("/app/window/height") or 720
        self._window.width = min(600, max(1, width - 48))
        self._window.height = min(480, max(1, height - 72))
        self._window.setPosition(
            max(0, (width - self._window.width) / 2), max(0, (height - self._window.height - 24) / 2)
        )

    def destroy(self) -> None:
        """Release dialog callbacks, models, and windows."""
        self._update_subscription = None
        self._needs_placement = False
        self._close_picker()
        self._path_model.remove_value_changed_fn(self._path_callback)
        self._enabled_model.remove_value_changed_fn(self._enabled_callback)
        if self._window is not None:
            self._window.set_visibility_changed_fn(None)
            self._window.destroy()
            self._window = None
        self._stage = None
        self._status = None
        self._apply_button = None

    def _on_visibility_changed(self, visible: bool) -> None:
        """Track the stage only while the dialog is visible.

        Args:
            visible: Whether the dialog is shown.
        """
        self._update_subscription = None
        if visible:
            self._update_subscription = carb.eventdispatcher.get_eventdispatcher().observe_event(
                event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
                on_event=self._on_update,
                observer_name="RosAuthoringWindow._on_update",
            )
            self._refresh()
        else:
            self._close_picker()
            self._stage = None
            self._needs_placement = False

    def _on_update(self, event: object) -> None:
        """Refresh the availability after stage and timeline changes.

        Args:
            event: Application update event.
        """
        if self._needs_placement:
            # Native workspace restoration can replace the initial position.
            self._fit_to_application()
            self._needs_placement = False
        self._refresh()

    def _on_input_changed(self, model: ui.AbstractValueModel) -> None:
        """Clear an old result when the requested configuration changes.

        Args:
            model: Changed path or default-value model.
        """
        self._message = ""
        self._refresh()

    def _refresh(self) -> None:
        """Display current blocking reasons and update Apply availability."""
        if self._status is None or self._apply_button is None:
            return
        if omni.usd.get_context().get_stage() != self._stage:
            reason = "The stage changed. Reopen ROS Layer Setup for the current stage."
        else:
            reason = get_authoring_block_reason(self._stage)
        if not reason and not self._path_model.as_string.strip():
            reason = "Choose an existing ROS graph layer."
        enabled = not bool(reason)
        if self._apply_button.enabled != enabled:
            self._apply_button.enabled = enabled
        message = reason or self._message or "Apply changes the root layer. Save the stage to keep the setup."
        if self._status.text != message:
            self._status.text = message

    def _browse(self) -> None:
        """Choose an existing USD graph layer without modifying the stage."""
        self._close_picker()
        self._picker = FilePickerDialog(
            "Select ROS Graph Layer",
            allow_multi_selection=False,
            apply_button_label="Select",
            click_apply_handler=self._on_layer_selected,
            click_cancel_handler=self._on_picker_cancelled,
            file_extension_options=[("", "USD-readable layers"), ("*.*", "All files")],
            item_filter_fn=self._filter_layer,
        )
        self._picker.show()

    def _filter_layer(self, item: object) -> bool:
        """Use Kit's USD reader registry or the user's All files selection.

        Args:
            item: File-browser item to inspect.

        Returns:
            Whether the item can be selected or traversed.
        """
        if item is None or getattr(item, "is_folder", False):
            return True
        if self._picker is not None and self._picker.get_file_extension() == "*.*":
            return True
        return omni.usd.is_usd_readable_filetype(getattr(item, "path", "") or "")

    def _on_layer_selected(self, filename: str | None, directory: str | None) -> None:
        """Copy the selected file path into the form.

        Args:
            filename: Selected file name, absolute path, URL, or None when nothing is selected.
            directory: Directory or remote folder containing a relative name, or None when unavailable.
        """
        if filename:
            folder = (directory or "").replace("\\", "/")
            if folder and not folder.endswith("/"):
                folder += "/"
            self._path_model.set_value(omni.client.make_absolute_url_if_possible(folder, filename))
        if self._picker is not None:
            self._picker.hide()

    def _on_picker_cancelled(self, filename: str, directory: str) -> None:
        """Hide the picker after cancellation without changing the form.

        Args:
            filename: Unused file-picker selection.
            directory: Unused file-picker directory.
        """
        if self._picker is not None:
            self._picker.hide()

    def _close_picker(self) -> None:
        """Release the owned picker and its selection callbacks."""
        if self._picker is not None:
            self._picker.destroy()
            self._picker = None

    def _hide(self) -> None:
        """Close the authoring dialog without writing or saving files."""
        if self._window is not None:
            self._window.visible = False

    def _apply(self) -> None:
        """Execute the undoable configuration command for the captured stage."""
        self._refresh()
        if self._apply_button is None or not self._apply_button.enabled:
            return
        try:
            reason = get_ros_layer_setup_error(
                self._stage, self._path_model.as_string.strip(), self._enabled_model.as_bool
            )
            if reason:
                raise ValueError(reason)
            success, _ = omni.kit.commands.execute(
                "ConfigureRosLayer",
                stage=self._stage,
                layer_path=self._path_model.as_string.strip(),
                enabled=self._enabled_model.as_bool,
            )
            if not success:
                raise RuntimeError("Could not configure the ROS layer. Check the Console for the reported reason.")
        except (Tf.ErrorException, RuntimeError, ValueError, TypeError) as error:
            self._message = str(error)
            carb.log_warn(f"Could not set up the ROS layer: {error}")
        else:
            self._message = "ROS layer setup applied. Save the stage, then use Stage Features > ROS to toggle it."
        self._refresh()
