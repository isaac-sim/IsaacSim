# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Configure an actuator before authoring it on the stage."""

import asyncio
import re
from typing import Any

import omni.kit.app
import omni.kit.commands
import omni.ui as ui
from carb.eventdispatcher import get_eventdispatcher
from isaacsim.core.experimental.utils import app as app_utils
from isaacsim.physics.newton.ui.actuator_authoring import (
    find_articulation_joints,
    get_actuator_items,
    validate_configuration,
    validate_destination,
)
from pxr import Sdf, Tf, Usd


class ActuatorDialog:
    """Choose a target, drive, optional delay, and clamping stages.

    Args:
        usd_context: Context owning the destination stage and selection.
    """

    def __init__(self, usd_context: Any) -> None:
        self._context = usd_context
        self._stage = None
        self._notice = self._update_sub = self._teardown_task = None
        self._root = self._target = ""
        self._dirty = True
        self._items = get_actuator_items()
        self._drives = [item for item in self._items if item.exclusive_classes]
        self._enabled = {item.schema: ui.SimpleBoolModel(False) for item in self._items if not item.exclusive_classes}
        self._selection = self._validated_input = None
        self._parameter_frames = []
        self._models = {}
        for item in self._items:
            for spec in item.attributes:
                value = spec.default
                text = ", ".join(map(str, value)) if spec.typeName.isArray else str(value if value is not None else "")
                self._models.setdefault(spec.name, ui.SimpleStringModel(text))
        self._name = ui.SimpleStringModel("newton_actuator")
        self.window = ui.Window("Create Newton Actuator", width=580, height=600)
        with self.window.frame:
            with ui.VStack(spacing=6):
                self._choices = ui.Frame(height=54, build_fn=self._build_choices)
                with ui.HStack(height=24):
                    ui.Label("Name", width=110)
                    ui.StringField(model=self._name, identifier="actuator_name")
                self._parameters = ui.ScrollingFrame(
                    horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                )
                with self._parameters:
                    with ui.VStack(height=0, spacing=6):
                        with ui.HStack(height=24):
                            ui.Label("Drive", width=160)
                            self._controller = ui.ComboBox(
                                0, "PD", "PID", "Neural", identifier="actuator_controller"
                            ).model
                        self._parameter_frames.append(
                            ui.Frame(
                                height=0,
                                build_fn=lambda: self._build_parameters(
                                    self._drives[self._controller.get_item_value_model().as_int]
                                ),
                            )
                        )
                        delay = next(item for item in self._items if item.schema == "NewtonActuatorDelayAPI")
                        ui.Separator(height=6)
                        self._build_optional_stage(delay, "Delay")
                        ui.Separator(height=6)
                        ui.Label("Clamping", height=24)
                        for item in self._items:
                            if "Clamping" in item.schema:
                                self._build_optional_stage(
                                    item, item.menu_label.removeprefix("Newton Actuator ").removesuffix(" Clamping")
                                )
                self._status = ui.Label("", height=40, word_wrap=True)
                with ui.HStack(height=28, spacing=6):
                    ui.Button("Refresh", clicked_fn=self.refresh)
                    ui.Button("Cancel", clicked_fn=self.request_close, identifier="actuator_cancel")
                    self._create_button = ui.Button(
                        "Create",
                        clicked_fn=self._create,
                        enabled=False,
                        identifier="actuator_create",
                        style={
                            "Button:disabled": {"background_color": 0xFF383838},
                            "Button.Label:disabled": {"color": 0xFF777777},
                        },
                    )
        for model in [
            self._controller.get_item_value_model(),
            *self._enabled.values(),
            self._name,
            *self._models.values(),
        ]:
            model.add_value_changed_fn(lambda _: self._validate())
        self.window.set_visibility_changed_fn(lambda visible: None if visible else self.request_close())
        self.show()

    def show(self) -> None:
        """Refresh the dialog, cancelling pending teardown when reopening it."""
        if self._teardown_task is not None:
            self._teardown_task.cancel()
            self._teardown_task = None
        self.window.visible = True
        self._update_sub = get_eventdispatcher().observe_event(
            observer_name="NewtonActuatorDialog",
            event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
            on_event=self._on_update,
        )
        self.refresh()

    def refresh(self) -> None:
        """Discover articulation joints and follow changes to the stage."""
        self._stage = self._context.get_stage()
        if self._notice is not None:
            self._notice.Revoke()
        self._notice = (
            Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._on_stage_changed, self._stage) if self._stage else None
        )
        self._dirty = False
        self._articulations = find_articulation_joints(self._stage)
        if self._root not in self._articulations:
            selected = self._context.get_selection().get_selected_prim_paths()
            self._root = next(iter(self._articulations), "")
            for root, joints in self._articulations.items():
                if any(path == root or path in joints or root.startswith(path + "/") for path in selected):
                    self._root = root
                    self._target = next((path for path in selected if path in joints), "")
                    break
        joints = self._articulations.get(self._root, [])
        if self._target not in joints:
            self._target = next(iter(joints), "")
        self._choices.rebuild()
        self._validate()

    def _on_stage_changed(self, notice: Any, sender: Any) -> None:
        """Defer stage inspection until after USD changes finish."""
        self._dirty = True

    def _on_update(self, event: Any) -> None:
        """Keep readiness current after edits, stage switches, or playback changes."""
        stage = self._context.get_stage()
        if stage != self._stage or (app_utils.is_stopped() and self._dirty):
            self.refresh()
        elif self._input_state() != self._validated_input:
            self._validate()

    def _build_choices(self) -> None:
        """Build articulation and target selectors outside input callbacks."""
        with ui.VStack(spacing=6):
            for label, paths, attribute in (
                ("Articulation", list(self._articulations), "_root"),
                ("Target joint", self._articulations.get(self._root, []), "_target"),
            ):
                with ui.HStack(height=24):
                    ui.Label(label, width=110)
                    current = getattr(self, attribute)
                    model = ui.ComboBox(paths.index(current) if paths else 0, *(paths or ["None available"])).model
                    model.add_item_changed_fn(
                        lambda model, _, paths=paths, attribute=attribute: self._select_path(model, paths, attribute)
                    )

    def _select_path(self, model: ui.AbstractItemModel, paths: list[str], attribute: str) -> None:
        """Update a target selection and its dependent choices."""
        if paths:
            setattr(self, attribute, paths[model.get_item_value_model().as_int])
            self.refresh()

    def _input_state(self) -> tuple:
        """Snapshot inputs and editability without running Newton validation each frame."""
        edit_target = self._stage.GetEditTarget() if self._stage else None
        return (
            (self._controller.get_item_value_model().as_int, *(model.as_bool for model in self._enabled.values())),
            self._name.as_string,
            tuple(model.as_string for model in self._models.values()),
            app_utils.is_stopped(),
            edit_target,
            edit_target.GetLayer().permissionToEdit if edit_target else False,
        )

    def _build_optional_stage(self, item: Any, label: str) -> None:
        """Keep each optional stage's enable state visible beside its label."""
        with ui.HStack(height=24):
            ui.CheckBox(model=self._enabled[item.schema], width=24, identifier=item.schema)
            ui.Label(label)
        self._parameter_frames.append(ui.Frame(height=0, build_fn=lambda: self._build_parameters(item)))

    def _build_parameters(self, item: Any) -> None:
        """Show schema fields only for the selected drive and enabled optional stages."""
        with ui.VStack(height=0, spacing=6):
            if item.schema in self._enabled and not self._enabled[item.schema].as_bool:
                return
            for spec in item.attributes:
                label = re.sub(r"(?<=[a-z])([A-Z])", r" \1", spec.name.removeprefix("newton:")).title()
                with ui.HStack(height=24):
                    ui.Label(label, width=160)
                    ui.StringField(
                        model=self._models[spec.name],
                        identifier=spec.name,
                        tooltip="Comma-separated values" if spec.typeName.isArray else spec.documentation,
                    )

    def _read_configuration(self) -> dict:
        """Parse exactly the selected drive and explicitly enabled optional stages."""
        schemas = {self._drives[self._controller.get_item_value_model().as_int].schema}
        schemas.update(schema for schema, model in self._enabled.items() if model.as_bool)
        result = {}
        for item in self._items:
            if item.schema not in schemas:
                continue
            values = {}
            for spec in item.attributes:
                text = self._models[spec.name].as_string.strip()
                try:
                    if spec.typeName.isArray:
                        value = [float(v) for v in text.replace(",", " ").split()]
                    elif spec.typeName == Sdf.ValueTypeNames.Int:
                        value = int(text)
                        if not -(2**31) <= value < 2**31:
                            raise ValueError()
                    elif spec.typeName == Sdf.ValueTypeNames.Float:
                        value = float(text)
                    else:
                        value = text
                except ValueError:
                    raise ValueError(f"Enter a valid value for {spec.name.removeprefix('newton:')}.") from None
                values[spec.name] = value
            result[item.schema] = values
        return result

    def _validate(self) -> bool:
        """Disable Create and explain the first missing or invalid requirement."""
        self._create_button.enabled = False
        self._status.text = ""
        self._validated_input = self._input_state()
        selection = self._validated_input[0]
        if selection != self._selection:
            self._selection = selection
            for frame in self._parameter_frames:
                frame.rebuild()
        try:
            if self._stage != self._context.get_stage():
                raise ValueError("The stage changed. Click Refresh.")
            if not app_utils.is_stopped():
                raise ValueError("Stop the simulation before creating an actuator.")
            validate_destination(self._stage, self._root, self._target, self._name.as_string, self._articulations)
            validate_configuration(self._read_configuration())
        except Exception as error:
            self._status.text = str(error)
            return False
        self._create_button.enabled = True
        return True

    def _create(self) -> None:
        """Recheck readiness and author the complete configuration as one undoable edit."""
        if self._teardown_task is not None or not self._validate():
            return
        try:
            success, prim = omni.kit.commands.execute(
                "CreateNewtonActuatorCommand",
                stage=self._stage,
                parent_path=self._root,
                target_path=self._target,
                actuator_name=self._name.as_string,
                configuration=self._read_configuration(),
            )
            if success and prim:
                self._context.get_selection().set_selected_prim_paths([str(prim.GetPath())], True)
                self.request_close()
        except Exception as error:
            self._status.text = str(error)
            self._create_button.enabled = False

    def request_close(self) -> None:
        """Hide now and destroy outside the current input or draw callback."""
        if self.window is None or self._teardown_task is not None:
            return
        self._teardown_task = asyncio.ensure_future(self._destroy_after_update())
        self.window.visible = False
        self._update_sub = None

    async def _destroy_after_update(self) -> None:
        """Release the hidden native window on the next app update."""
        await omni.kit.app.get_app().next_update_async()
        self._teardown_task = None
        self.destroy()

    def destroy(self) -> None:
        """Release subscriptions and UI resources outside callbacks."""
        self._update_sub = None
        if self._notice is not None:
            self._notice.Revoke()
            self._notice = None
        if self._teardown_task is not None:
            self._teardown_task.cancel()
            self._teardown_task = None
        if self.window is not None:
            self.window.set_visibility_changed_fn(None)
            self.window.destroy()
            self.window = None
