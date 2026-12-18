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

"""Present curated stage variables in Kit's responsive viewport menubar."""

from __future__ import annotations

from dataclasses import dataclass, field
from functools import partial
from pathlib import Path
from typing import Any

import carb
import omni.kit.app
import omni.kit.commands
import omni.kit.notification_manager as notifications
from isaacsim.gui.stage_variables.graph_lifecycle import get_edit_block_reason, plan_graph_edit
from omni import ui
from omni.kit.viewport.menubar.core import (
    IconMenuDelegate,
    SelectableMenuItem,
    ViewportMenuContainer,
    ViewportMenuDelegate,
)
from pxr import Sdf, Tf, Usd

from .model import VariableState, read_variables
from .registry import _registry

try:
    from _isaacsim_gui_stage_variables import get_discovery_changed_layers
except ImportError as error:
    # Source-only builds can still track all authored edits.
    carb.log_warn(f"Stage Variables will rescan edited layers because its change filter could not load: {error}")
    get_discovery_changed_layers = Sdf.Notice.LayersDidChange.GetLayers

_ICON = Path(__file__).resolve().parents[3] / "data" / "stage_variables.svg"


@dataclass
class _View:
    viewport: Any
    menu: ui.Menu
    stage: Usd.Stage | None = None
    states: tuple[VariableState, ...] = ()
    items: list[ui.MenuItem] = field(default_factory=list)
    expression_cache: dict[Sdf.Layer, set[str]] = field(default_factory=dict)
    revision: int = -1
    editable: bool = False
    #: Whether the displayed stage's root layer permits edits.
    block_reason: str = ""
    #: Timeline restriction displayed when variable editing is unavailable.

    def destroy(self) -> None:
        for item in self.items:
            item.destroy()
        self.items.clear()
        self.expression_cache.clear()
        self.menu.destroy()
        self.stage = None
        self.viewport = None


class StageVariablesMenu(ViewportMenuContainer):
    """Present an icon-only stage feature menu in the viewport."""

    def __init__(self) -> None:
        self._views: dict[int, _View] = {}
        self._dirty = True
        super().__init__(
            name="Stage Variables",
            order_setting_path="/exts/isaacsim.gui.stage_variables/order",
        )
        self._notice = Tf.Notice.RegisterGlobally(Sdf.Notice.LayersDidChange, self._on_layers_changed)
        self._stage_notice = Tf.Notice.RegisterGlobally(Usd.Notice.ObjectsChanged, self._on_stage_changed)
        self._update = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(self._on_update)

    def destroy(self) -> None:
        """Release all viewport widgets and subscriptions."""
        self._update = None
        if self._notice:
            self._notice.Revoke()
            self._notice = None
        if self._stage_notice:
            self._stage_notice.Revoke()
            self._stage_notice = None
        for view in self._views.values():
            view.destroy()
        self._views.clear()
        super().destroy()

    def build_fn(self, factory_args: dict) -> None:
        """Build a menu bound to this viewport's USD context.

        Args:
            factory_args: Kit viewport menu factory arguments.
        """
        viewport = factory_args["viewport_api"]
        old_view = self._views.pop(viewport.id, None)
        if old_view:
            old_view.destroy()
        menu = ui.Menu(
            self.name,
            identifier="StageVariables",
            delegate=IconMenuDelegate("StageVariables", text=False, has_triangle=False, tooltip="Stage Features"),
            style={"Menu.Item.Icon::StageVariables": {"image_url": str(_ICON)}},
            hide_on_click=factory_args.get("hide_on_click", False),
        )
        view = _View(viewport, menu)
        self._views[viewport.id] = view
        menu.set_on_build_fn(partial(self._build_items, view))
        self._refresh(view)

    def _on_layers_changed(self, notice: Sdf.Notice.LayersDidChange, sender: object) -> None:
        # USD notices can arrive during composition; update widgets on the next UI tick.
        for layer in get_discovery_changed_layers(notice):
            for view in self._views.values():
                if layer in view.expression_cache:
                    del view.expression_cache[layer]
                    self._dirty = True

    def _on_stage_changed(self, notice: Usd.Notice.ObjectsChanged, stage: Usd.Stage) -> None:
        # Payload loading and layer muting can change composition without editing a layer.
        if notice.GetResyncedPaths() and any(view.stage == stage for view in self._views.values()):
            self._dirty = True

    def _on_update(self, event: carb.events.IEvent) -> None:
        dirty, self._dirty = self._dirty, False
        for view_id, view in list(self._views.items()):
            try:
                context = view.viewport.usd_context
                if context is None:
                    view.destroy()
                    del self._views[view_id]
                    continue
                stage = context.get_stage()
            except ReferenceError:
                view.destroy()
                del self._views[view_id]
                continue
            root = stage.GetRootLayer() if stage else None
            if root is None:
                stage = None
            editable = bool(root and root.permissionToEdit)
            block_reason = get_edit_block_reason(stage) if stage else ""
            if (
                dirty
                or stage != view.stage
                or editable != view.editable
                or block_reason != view.block_reason
                or view.revision != _registry.revision
            ):
                self._refresh(view)

    def _refresh(self, view: _View) -> None:
        stage = view.viewport.stage
        root = stage.GetRootLayer() if stage else None
        if root is None:
            stage = None
        if stage != view.stage:
            view.expression_cache.clear()
        states = read_variables(stage, list(_registry.variables.values()), expression_cache=view.expression_cache)
        changed = stage != view.stage or states != view.states
        view.stage = stage
        view.states = states
        view.revision = _registry.revision
        view.editable = bool(root and root.permissionToEdit)
        view.block_reason = get_edit_block_reason(stage) if stage else ""
        view.menu.visible = bool(states)
        if changed:
            # Invalidate only the popup, preserving the toolbar button.
            view.menu.invalidate()

    def _build_items(self, view: _View, *args: object) -> None:
        for item in view.items:
            item.destroy()
        view.items.clear()
        for state in view.states:
            variable = state.variable
            label = variable.label if state.value is not None or state.reason else f"{variable.label} (mixed)"
            tooltip = state.reason or variable.tooltip or f"Include {variable.label} in this stage."
            view.items.append(
                SelectableMenuItem(
                    label,
                    identifier=f"StageVariable_{variable.name}",
                    model=ui.SimpleBoolModel(state.value is True),
                    delegate=ViewportMenuDelegate(),
                    enabled=not state.reason,
                    tooltip=tooltip,
                    trigger_will_set_model=True,
                    triggered_fn=partial(self._toggle, view, variable.name, view.stage),
                )
            )

    def _toggle(self, view: _View, name: str, expected_stage: Usd.Stage) -> None:
        stage = view.viewport.stage
        # A popup from the previous stage must never author into a newly opened stage.
        if stage is None or stage != expected_stage:
            self._refresh(view)
            return
        states = read_variables(stage, list(_registry.variables.values()), expression_cache=view.expression_cache)
        state = next((state for state in states if state.variable.name == name), None)
        if state is None or state.reason:
            self._refresh(view)
            return
        previous_errors = {str(error) for error in stage.GetCompositionErrors()}
        try:
            root = stage.GetRootLayer()
            retained = {root, stage.GetSessionLayer()}
            if any(layer.dirty and layer not in retained for layer in stage.GetUsedLayers()):
                # Show save instructions before command execution can replace the specific error.
                values = {**dict(root.expressionVariables), name: state.value is not True}
                plan_graph_edit(stage, values)
            success, _ = omni.kit.commands.execute(
                "SetStageVariable", stage=stage, variable_name=name, value=state.value is not True
            )
            if not success:
                raise RuntimeError("The root-layer edit could not be applied.")
        except (Tf.ErrorException, RuntimeError) as error:
            self._notify(f"Could not change {state.variable.label}: {error}")
        else:
            errors = {str(error) for error in stage.GetCompositionErrors()} - previous_errors
            if errors:
                self._notify(
                    f"{state.variable.label} changed, but some stage assets could not be composed. "
                    "Check their paths or undo the change."
                )
                for error in errors:
                    carb.log_warn(f"Stage variable {name}: {error}")
        # Restore the checkbox after a rejected timeline/lifecycle edit.
        view.menu.invalidate()
        self._refresh(view)
        self._dirty = True

    @staticmethod
    def _notify(message: str) -> None:
        carb.log_warn(message)
        notifications.post_notification(message, duration=6, status=notifications.NotificationStatus.WARNING)
