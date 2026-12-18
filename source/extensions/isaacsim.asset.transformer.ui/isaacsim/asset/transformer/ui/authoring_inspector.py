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

"""Kit view and command adapter for portable Layer Stack authoring APIs."""

from __future__ import annotations

import asyncio
import hashlib
import json
import stat
from collections.abc import Callable
from pathlib import Path

import carb
import carb.input
import omni.appwindow
import omni.kit.app
import omni.kit.commands
import omni.ui as ui
import omni.usd
from isaacsim.asset.transformer.authoring import (
    EditConflictError,
    ValueEditError,
    commit_clear_property_opinion,
    commit_property_edit,
    discover_destination_sites,
    format_edit_value,
    get_property_edit_list_mode,
    inspect_prim,
    inspect_property,
    plan_clear_property_opinion,
    plan_property_edit,
    read_property_edit_value,
)
from isaacsim.asset.transformer.authoring.opinion_transfer import (
    commit_opinion_transfer,
    plan_opinion_transfer,
)
from omni.kit.commands import Command, register_all_commands_in_module
from omni.ui import color as cl
from pxr import Sdf, Tf, Usd

from .constants import ICON_PATH, REMOVE_ICON_URL
from .property_labels import property_labels
from .ui_lifecycle import defer_window_destroy

__all__ = ["LayerStackInspector"]

WINDOW_TITLE = "Layer Stack"
WINDOW_NAME = "Layer Stack##isaacsim.asset.transformer.ui"
_SURFACE = cl("#252527")
_HEADER = cl("#1E1E20")
_SEARCH = cl("#1A1A1C")
_SELECTION = 0x66888777
_TEXT = cl("#D4D4D8")
_MUTED = cl("#71717A")
_SOURCE_COLORS = {
    "fallback": cl("#E8843A"),
    "default": cl("#60A5FA"),
    "custom": cl("#F87171"),
    "time_samples": cl("#AADD8E"),
    "value_clips": cl("#E183E1"),
    "spline": cl("#62C1B9"),
    "no_value": _MUTED,
}


def _layer_name(identifier: str) -> str:
    """Give a layer a compact display name.

    Args:
        identifier: Full layer identifier.

    Returns:
        Layer basename or identifier.
    """
    return Path(identifier).name or identifier


def _layer_editable(context: object, layer: Sdf.Layer) -> bool:
    """Check all host-level direct-authoring protections.

    Args:
        context: Active USD context for Kit lock state.
        layer: Candidate edit layer.

    Returns:
        Whether direct editing is permitted.
    """
    if not layer.permissionToEdit or omni.usd.is_layer_locked(context, layer.identifier):
        return False
    path = layer.realPath
    if path and "://" not in path:
        try:
            return bool(stat.S_IMODE(Path(path).stat().st_mode) & 0o222)
        except OSError:
            return False
    return True


def _pointer_screen_pos() -> tuple[float, float] | None:
    """Read the pointer in Omni UI widget screen coordinates.

    Returns:
        Point coordinates, or None when no app window is available.
    """
    window = omni.appwindow.get_default_app_window()
    if window is None:
        return None
    pixels = carb.input.acquire_input_interface().get_mouse_coords_pixel(window.get_mouse())
    scale = ui.Workspace.get_dpi_scale() or 1.0
    return pixels[0] / scale, pixels[1] / scale


class _GuardedSingleLayerCommand:
    """Share guarded single-layer commit, undo, and redo for Kit commands.

    Args:
        stage: Stage that owns the composed occurrence.
        plan: Portable validated authoring plan.
        context: Kit USD context for lock checks.
    """

    _commit = None
    _missing_layer_message = "Edited layer is no longer loaded"

    def __init__(self, stage: Usd.Stage, plan: object, context: object) -> None:
        self._stage = stage
        self._plan = plan
        self._context = context
        self._undo = None
        self._undone = False

    def _can_edit(self, layer: Sdf.Layer) -> bool:
        return _layer_editable(self._context, layer)

    def _undo_layer(self) -> Sdf.Layer:
        """Resolve the layer captured by the portable undo token.

        Returns:
            Loaded layer that still owns the original opinion.

        Raises:
            EditConflictError: The authored layer is no longer loaded.
        """
        layer = Sdf.Layer.Find(self._undo.layer_identifier)
        if layer is None:
            raise EditConflictError(self._missing_layer_message)
        return layer

    def do(self) -> None:
        if self._undone:
            self._undo.redo(self._undo_layer(), can_edit=self._can_edit)
            self._undone = False
        else:
            self._undo = self._commit(self._stage, self._plan, can_edit=self._can_edit)

    def undo(self) -> None:
        if self._undo is None:
            return
        self._undo.undo(self._undo_layer(), can_edit=self._can_edit)
        self._undone = True


class AuthorPropertyEditCommand(_GuardedSingleLayerCommand, Command):
    """Route one validated edit through the portable transaction and Kit undo.

    Args:
        stage: Stage that owns the composed occurrence.
        plan: Portable validated authoring plan.
        context: Kit USD context for lock checks.
    """

    _commit = staticmethod(commit_property_edit)


class ClearPropertyOpinionCommand(_GuardedSingleLayerCommand, Command):
    """Clear one exact authored local property spec with guarded undo and redo.

    Args:
        stage: Stage that owns the composed occurrence.
        plan: Portable clear-opinion plan.
        context: Kit USD context for lock checks.
    """

    _commit = staticmethod(commit_clear_property_opinion)
    _missing_layer_message = "Cleared layer is no longer loaded"


class TransferPropertyOpinionCommand(Command):
    """Guard a move or copy across layers on the Kit undo stack.

    Args:
        stage: Stage that owns the composed occurrence.
        plan: Portable validated authoring plan.
        context: Kit USD context for lock checks.
    """

    def __init__(self, stage: Usd.Stage, plan: object, context: object) -> None:
        self._stage = stage
        self._plan = plan
        self._context = context
        self._undo = None
        self._undone = False

    def _can_edit(self, layer: Sdf.Layer) -> bool:
        return _layer_editable(self._context, layer)

    def do(self) -> None:
        if self._undone:
            self._undo.redo(can_edit=self._can_edit)
            self._undone = False
        else:
            self._undo = commit_opinion_transfer(self._stage, self._plan, can_edit=self._can_edit)

    def undo(self) -> None:
        if self._undo is not None:
            self._undo.undo(can_edit=self._can_edit)
            self._undone = True


register_all_commands_in_module(__name__)
_commands_registered = True


def register_authoring_commands() -> None:
    """Restore Kit command types when the extension is re-enabled."""
    global _commands_registered
    if not _commands_registered:
        register_all_commands_in_module(__name__)
        _commands_registered = True


def unregister_authoring_commands() -> None:
    """Remove this module's Kit command types during extension shutdown."""
    global _commands_registered
    if _commands_registered:
        omni.kit.commands.unregister_module_commands(__name__)
        _commands_registered = False


class LayerStackInspector:
    """Inspect one prim with all USD queries and edits delegated to the core."""

    def __init__(self) -> None:
        self._context = omni.usd.get_context()
        self._stage = None
        self._path = ""
        self._property_name = ""
        self._layer_identifier = ""
        self._spec_prim_path = ""
        self._list_mode = "explicit"
        self._show_legend = False
        self._properties_collapsed = False
        self._layers_collapsed = False
        self._split_hover_strip = None
        self._layer_click_generation = 0
        self._value_press_site = None
        self._top_height = 280.0
        self._split_start = None
        self._property_panel = None
        self._property_scroll_y = 0.0
        self._layer_scroll_y = 0.0
        self._property_highlights = {}
        self._layer_highlights = {}
        self._layer_content = None
        self._status_label = None
        self._refresh_queued = False
        self._cached_prim = None
        self._cached_properties = {}
        self._cached_destinations = None
        self._pending_property_updates = set()
        self._property_update_queued = False
        self._property_rows = {}
        self._property_labels = {}
        self._detail_frames = {}
        self._detail_cells = {}
        self._layer_opinions = {}
        self._known_prim_sites = set()
        self._property_click_generation = 0
        self._destroyed = False
        self._status = "Select one prim to inspect its properties."
        self._transfer_dialog = None
        self._transfer_plan = None
        self._transfer_mode = "move"
        self._transfer_source_identifier = ""
        self._transfer_source_spec_path = ""
        self._transfer_override_model = ui.SimpleBoolModel(False)
        self._editable_value = False
        self._inline_edit = None
        self._inline_stage = None
        self._inline_original = ""
        self._inline_focus_pending = False
        self._inline_generation = 0
        self._inline_button_press = None
        self._inline_pending_action = None
        self._transfer_menu = None
        self._menu_scope = None
        self._drag_intent = "move"
        self._right_drag_source = None
        self._left_drag_source = None
        self._layer_panel = None
        self._drop_rows = {}
        self._search = ui.SimpleStringModel("")
        self._value = ui.SimpleStringModel("")
        self._search.add_value_changed_fn(lambda _: self.refresh())
        self._window = ui.Window(WINDOW_NAME, width=640, height=660, visible=False)
        self._window.frame.set_build_fn(self._build)
        self._window.frame.set_mouse_released_fn(self._on_window_mouse_released)
        # `StringField` key callbacks in this Kit version depend on pointer hover.
        # The focused owner window receives Enter/Escape wherever its field is.
        self._window.set_key_pressed_fn(self._inline_key)
        self._stage_events = self._context.get_stage_event_stream().create_subscription_to_pop(
            self._on_stage_event, name="isaacsim.asset.transformer.ui.layer_stack"
        )
        self._notice = None
        self._attach_notice()
        ui.Workspace.set_show_window_fn(WINDOW_NAME, self.show)
        ui.Workspace.set_show_window_fn(WINDOW_TITLE, self.show)
        self.refresh()

    def destroy(self) -> None:
        """Release Kit callbacks, notices and the owned window."""
        self._destroyed = True
        self._property_click_generation += 1
        self._layer_click_generation += 1
        ui.Workspace.set_show_window_fn(WINDOW_NAME, None)
        ui.Workspace.set_show_window_fn(WINDOW_TITLE, None)
        self._stage_events = None
        self._notice = None
        self._close_transfer()
        self._close_context_menu()
        self._window.destroy()

    def show(self, visible: bool = True) -> None:
        """Show the inspector from menus and workspace layouts.

        Args:
            visible: Requested window visibility.
        """
        self._window.visible = bool(visible)
        if visible:
            self.refresh()
            self._window.focus()

    def _on_stage_event(self, event: object) -> None:
        event_type = int(event.type)
        if event_type in {
            int(omni.usd.StageEventType.SELECTION_CHANGED),
            int(omni.usd.StageEventType.OPENED),
            int(omni.usd.StageEventType.CLOSED),
        }:
            self._attach_notice()
            self.refresh()

    def _attach_notice(self) -> None:
        stage = self._context.get_stage()
        if stage is self._stage:
            return
        self._notice = None
        self._invalidate_inspections()
        self._inline_edit = None
        self._right_drag_source = None
        self._left_drag_source = None
        self._close_transfer()
        self._close_context_menu()
        self._stage = stage
        if stage is not None:
            self._notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._on_usd_notice, stage)

    def _on_usd_notice(self, notice: object, _sender: object) -> None:
        """Ignore unrelated edits and update exact property cells without replacing tables.

        Args:
            notice: Composed USD object changes for this stage.
            _sender: Stage that sent the notice.
        """
        if not self._path or not self._window.visible:
            self._invalidate_inspections()
            return
        prim_path = Sdf.Path(self._path)
        changed = tuple(notice.GetChangedInfoOnlyPaths())
        resynced = tuple(notice.GetResyncedPaths())
        if not changed and not resynced:
            self._invalidate_inspections()
            self._queue_refresh()
            return
        if any(
            path == prim_path or prim_path.HasPrefix(path) or (path.IsPrimPath() and path.HasPrefix(prim_path))
            for path in resynced
        ):
            self._invalidate_inspections()
            self._queue_refresh()
            return
        property_names = set()
        property_resync = False
        for path in (*resynced, *changed):
            if path == prim_path or (path.IsPrimPath() and prim_path.HasPrefix(path)):
                self._invalidate_inspections()
                self._queue_refresh()
                return
            if path.IsPropertyPath() and path.GetPrimPath() == prim_path:
                property_names.add(path.name)
                property_resync |= path in resynced
        if not property_names:
            return
        if not property_names.issubset(self._property_rows):
            self._invalidate_inspections()
            self._queue_refresh()
            return
        if property_resync:
            self._cached_prim = None
            try:
                fresh = self._inspect_prim()
                sites = {(site.layer_identifier, site.spec_path) for site in fresh.sites}
                if (
                    set(fresh.properties) != set(self._property_rows) - {"(Prim metadata)"}
                    or sites != self._known_prim_sites
                ):
                    self._invalidate_inspections()
                    self._queue_refresh()
                    return
            except ValueError:
                self._invalidate_inspections()
                self._queue_refresh()
                return
        for name in property_names:
            self._cached_properties.pop(name, None)
        self._queue_property_updates(property_names)

    def _queue_refresh(self) -> None:
        """Coalesce USD notices and command completion into one rendered rebuild."""
        if not self._destroyed and self._window.visible and not self._refresh_queued:
            self._refresh_queued = True
            asyncio.ensure_future(self._refresh_next_frame())

    async def _refresh_next_frame(self) -> None:
        await omni.kit.app.get_app().next_update_async()
        self._refresh_queued = False
        if not self._destroyed and self._window.visible:
            self.refresh()

    def refresh(self) -> None:
        """Rebuild after external edits while preserving scroll on one selection."""
        previous_stage = self._stage
        self._capture_scroll()
        self._attach_notice()
        paths = self._context.get_selection().get_selected_prim_paths()
        path = paths[0] if len(paths) == 1 else ""
        if path != self._path or self._stage is not previous_stage:
            self._property_scroll_y = 0.0
            self._layer_scroll_y = 0.0
            self._property_click_generation += 1
            self._layer_click_generation += 1
            self._value_press_site = None
            self._close_transfer()
            self._close_context_menu()
            self._right_drag_source = None
            self._left_drag_source = None
            self._path = path
            self._invalidate_inspections()
            self._status = f"Selected {path}" if path else "Select one prim to inspect its properties."
            self._property_name = ""
            self._inline_edit = None
            self._layer_identifier = ""
            self._spec_prim_path = ""
        self._window.frame.rebuild()

    def _invalidate_inspections(self) -> None:
        """Drop snapshots when the stage or its composed opinions change."""
        self._cached_prim = None
        self._cached_properties.clear()
        self._cached_destinations = None

    def _inspect_prim(self) -> object:
        """Read the selected prim once per USD revision.

        Returns:
            Current selected-prim inspection.
        """
        if self._cached_prim is None:
            self._cached_prim = inspect_prim(self._stage, self._path)
        return self._cached_prim

    def _inspect_property(self, name: str) -> object:
        """Read each property once per USD revision.

        Args:
            name: Composed property name.

        Returns:
            Current property inspection.
        """
        if name not in self._cached_properties:
            self._cached_properties[name] = inspect_property(self._stage, self._path, name)
        return self._cached_properties[name]

    def _get_destination_sites(self) -> tuple:
        """Reuse composition destinations until a relevant USD notice arrives.

        Returns:
            Mapped destination sites for the selected prim.
        """
        if self._cached_destinations is None:
            try:
                self._cached_destinations = discover_destination_sites(
                    self._stage,
                    self._path,
                    can_edit=self._can_edit,
                    include_impact_paths=False,
                )
            except ValueError:
                self._cached_destinations = ()
        return self._cached_destinations

    def _queue_property_updates(self, names: set[str]) -> None:
        """Coalesce exact property changes into one cell-only UI update.

        Args:
            names: Changed composed property names.
        """
        if self._destroyed or not self._window.visible:
            return
        self._pending_property_updates.update(names)
        if getattr(self, "_property_update_queued", False):
            return
        self._property_update_queued = True
        stage, path = self._stage, self._path

        async def update_next_frame() -> None:
            await omni.kit.app.get_app().next_update_async()
            self._property_update_queued = False
            pending = self._pending_property_updates
            self._pending_property_updates = set()
            if self._destroyed or not self._window.visible or self._stage is not stage or self._path != path:
                return
            for name in pending:
                self._refresh_property_row(name)
            if self._property_name in pending:
                self._refresh_layer_details()

        asyncio.ensure_future(update_next_frame())

    def _can_edit(self, layer: Sdf.Layer) -> bool:
        try:
            return _layer_editable(self._context, layer)
        except Exception:
            return False

    def _capture_scroll(self) -> None:
        """Remember both table offsets before replacing a full inspector frame."""
        if self._property_panel is not None:
            self._property_scroll_y = self._property_panel.scroll_y
        if self._layer_panel is not None:
            self._layer_scroll_y = self._layer_panel.scroll_y

    def _show_status(self) -> None:
        """Update status text without rebuilding input widgets."""
        if self._status_label is not None:
            self._status_label.text = self._status

    @staticmethod
    def _highlight_row(highlights: dict, old: object, new: object) -> None:
        """Toggle existing row overlays without destroying pointer targets.

        Args:
            highlights: Visible row overlay widgets keyed by row identity.
            old: Previously selected row key.
            new: Newly selected row key.
        """
        if old in highlights:
            highlights[old].visible = False
        if new in highlights:
            highlights[new].visible = True

    def _rebuild_layer_rows(self) -> None:
        """Update property-dependent layer values while preserving table position."""
        if self._layer_panel is None or self._layer_content is None:
            self.refresh()
            return
        position = self._layer_panel.scroll_y
        self._layer_content.rebuild()
        self._layer_panel.scroll_y = position
        self._layer_scroll_y = position

    def _choose_property(self, name: str) -> None:
        if name == self._property_name and self._inline_edit is None:
            return
        previous = self._property_name
        previous_layer = (self._layer_identifier, self._spec_prim_path)
        editing = self._inline_edit
        was_editing = editing is not None
        self._property_click_generation += 1
        self._inline_edit = None
        self._property_name = name
        self._layer_identifier = ""
        self._spec_prim_path = ""
        self._editable_value = False
        self._value.set_value("")
        self._status = "Double-click a value to edit its authored source, or choose a layer."
        self._highlight_row(self._property_highlights, previous, name)
        self._highlight_row(self._layer_highlights, previous_layer, None)
        self._show_status()
        if was_editing:
            self._window.exclusive_keyboard = False
            self._refresh_inline_cells(editing)
        self._refresh_layer_details()

    def _queue_property_select(self, name: str) -> None:
        """Select immediately while retaining the clicked cell for double-click.

        Args:
            name: Property selected by the mouse press.
        """
        if self._inline_edit is not None and self._inline_edit[1] == name:
            # A click on the editor's child controls bubbles through its row.
            # Keep that editor alive until its own Apply or Cancel callback runs.
            return
        self._choose_property(name)

    def _choose_layer(self, identifier: str, spec_path: str) -> None:
        previous = (self._layer_identifier, self._spec_prim_path)
        selected = (identifier, spec_path)
        if previous == selected and self._inline_edit is None:
            return
        editing = self._inline_edit
        was_editing = editing is not None
        self._layer_click_generation += 1
        self._inline_edit = None
        self._layer_identifier = identifier
        self._spec_prim_path = spec_path
        self._status = "Layer selected. Double-click its DETAIL value to edit the local opinion."
        self._highlight_row(self._layer_highlights, previous, selected)
        self._show_status()
        if was_editing:
            self._window.exclusive_keyboard = False
            self._refresh_inline_cells(editing)

    def _queue_layer_select(self, identifier: str, spec_path: str) -> None:
        """Select an existing row without rebuilding a possible drag source.

        Args:
            identifier: Pressed composition layer.
            spec_path: Mapped local prim path.
        """
        if self._value_press_site == (identifier, spec_path) or (
            self._inline_edit is not None and self._inline_edit[2:] == (identifier, spec_path)
        ):
            return
        self._choose_layer(identifier, spec_path)

    def _start_inline_edit(
        self,
        property_name: str,
        layer_identifier: str,
        spec_prim_path: str,
        *,
        location: str = "detail",
        list_mode: str | None = None,
    ) -> None:
        """Open a cell editor seeded from the exact authored local opinion.

        Args:
            property_name: Composed property to edit.
            layer_identifier: Layer that owns the authored opinion.
            spec_prim_path: Mapped local prim path in that layer.
            location: Upper property value or lower layer detail cell.
            list_mode: Relationship target-list operation, or local authored mode.
        """
        self._property_click_generation += 1
        self._left_drag_source = None
        previous_edit = self._inline_edit
        if self._stage is None or not layer_identifier or not spec_prim_path:
            self._status = "No single authored value source can be edited here."
            self._show_status()
            return
        try:
            layer = Sdf.Layer.Find(layer_identifier)
            if layer is None or not self._can_edit(layer):
                raise EditConflictError(f"Layer is not editable: {layer_identifier}")
            inspection = self._inspect_property(property_name)
            local = next(
                (
                    opinion
                    for opinion in inspection.opinions
                    if opinion.layer_identifier == layer_identifier
                    and opinion.spec_path == f"{spec_prim_path}.{property_name}"
                ),
                None,
            )
            empty_local = local is None or (local.value_source == "no_value" and local.value_text == "<no value>")
            if list_mode is None:
                list_mode = (
                    "explicit"
                    if empty_local
                    else get_property_edit_list_mode(
                        self._stage,
                        self._path,
                        property_name,
                        layer_identifier,
                        target_spec_prim_path=spec_prim_path,
                    )
                )
            if empty_local:
                if inspection.kind == "attribute":
                    if inspection.connections_or_targets:
                        raise ValueEditError("Connected attributes are read-only in typed default editing")
                    prop = self._stage.GetPrimAtPath(self._path).GetAttribute(property_name)
                    value = prop.Get()
                    text = format_edit_value(value, prop.GetTypeName()) if value is not None else ""
                else:
                    text = "[]"
            else:
                text = read_property_edit_value(
                    self._stage,
                    self._path,
                    property_name,
                    layer_identifier,
                    target_spec_prim_path=spec_prim_path,
                    list_mode=list_mode,
                    can_edit=self._can_edit,
                )
        except Exception as exc:
            self._inline_edit = None
            self._status = f"Read only in inline editor: {exc}"
            self._show_status()
            return
        previous_property = self._property_name
        previous_layer = (self._layer_identifier, self._spec_prim_path)
        self._property_name = property_name
        self._layer_identifier = layer_identifier
        self._spec_prim_path = spec_prim_path
        self._list_mode = list_mode
        self._value.set_value(text)
        self._editable_value = True
        self._inline_generation += 1
        self._inline_button_press = None
        self._inline_edit = (location, property_name, layer_identifier, spec_prim_path)
        self._inline_focus_pending = True
        self._inline_stage = self._stage
        self._inline_original = None if empty_local else text
        self._status = (
            f"Author a value in {_layer_name(layer_identifier)}; Enter or Apply commits, Escape cancels."
            if empty_local
            else f"Editing authored value in {_layer_name(layer_identifier)}; Enter or Apply commits, Escape cancels."
        )
        self._window.exclusive_keyboard = True
        if previous_edit is not None and previous_edit != self._inline_edit:
            self._refresh_inline_cells(previous_edit)
        self._refresh_inline_cells()
        self._highlight_row(self._property_highlights, previous_property, property_name)
        self._highlight_row(self._layer_highlights, previous_layer, (layer_identifier, spec_prim_path))
        if previous_property != property_name:
            self._refresh_layer_details()
        self._show_status()

    def _cancel_inline_edit(self) -> None:
        """Dismiss the in-cell editor without changing USD."""
        if self._inline_edit is None:
            return
        editing = self._inline_edit
        self._inline_edit = None
        self._inline_focus_pending = False
        self._inline_stage = None
        self._inline_original = ""
        self._editable_value = False
        self._status = "Edit cancelled."
        self._window.exclusive_keyboard = False
        self._refresh_inline_cells(editing)
        self._show_status()

    def _commit_inline_edit(self) -> None:
        """Apply the in-cell text through the guarded core and Kit undo command."""
        if self._inline_edit is None:
            return
        if self._stage is not self._inline_stage:
            self._status = "Stage changed during editing; reopen the value cell."
            self._cancel_inline_edit()
            return
        try:
            if self._inline_original is None:
                inspection = inspect_property(self._stage, self._path, self._property_name)
                local = next(
                    (
                        opinion
                        for opinion in inspection.opinions
                        if opinion.layer_identifier == self._layer_identifier
                        and opinion.spec_path == f"{self._spec_prim_path}.{self._property_name}"
                    ),
                    None,
                )
                if local is not None and (local.value_source != "no_value" or local.value_text != "<no value>"):
                    raise EditConflictError("The authored value changed while editing; reopen the value cell")
            else:
                current = read_property_edit_value(
                    self._stage,
                    self._path,
                    self._property_name,
                    self._layer_identifier,
                    target_spec_prim_path=self._spec_prim_path,
                    list_mode=self._list_mode,
                    can_edit=self._can_edit,
                )
                if current != self._inline_original:
                    raise EditConflictError("The authored value changed while editing; reopen the value cell")
        except Exception as exc:
            self._status = str(exc)
            self._show_status()
            return
        self._apply()

    def _inline_key(self, key: int, _flags: int, down: bool) -> None:
        """Handle commit and cancellation on a focused inline text field.

        Args:
            key: Kit keyboard input code.
            _flags: Modifier flags.
            down: Whether the key was pressed.
        """
        if not down or self._inline_edit is None or not self._window.focused:
            return
        if carb.input.KeyboardInput(key) in (carb.input.KeyboardInput.ENTER, carb.input.KeyboardInput.NUMPAD_ENTER):
            self._queue_inline_action(self._inline_generation, "apply")
        elif carb.input.KeyboardInput(key) == carb.input.KeyboardInput.ESCAPE:
            self._queue_inline_action(self._inline_generation, "cancel")

    def _queue_inline_action(self, generation: int, action: str) -> None:
        """Run one button action after Kit finishes dispatching its input event.

        Args:
            generation: Editor instance that owns the button.
            action: Apply or cancel.
        """
        key = (generation, action)
        if self._inline_pending_action == key or self._inline_edit is None:
            return
        self._inline_pending_action = key

        async def perform() -> None:
            await omni.kit.app.get_app().next_update_async()
            if self._inline_pending_action == key:
                self._inline_pending_action = None
            if self._destroyed or self._inline_edit is None or self._inline_generation != generation:
                return
            if action == "apply":
                self._commit_inline_edit()
            else:
                self._cancel_inline_edit()

        asyncio.ensure_future(perform())

    def _inline_action_button(self, location: str, action: str) -> None:
        """Build an icon control with a guarded press/release fallback.

        Kit may deliver the input to a nested Button without synthesizing its
        `clicked_fn` while a StringField holds keyboard focus. The release
        fallback uses the same deferred action and only accepts a true click.

        Args:
            location: Property or Detail editor location.
            action: Apply or cancel.
        """
        generation = self._inline_generation
        icon = f"{ICON_PATH}/confirm.svg" if action == "apply" else REMOVE_ICON_URL
        button = ui.Button(
            image_url=icon,
            image_width=16,
            image_height=16,
            width=25,
            height=22,
            tooltip=action.title(),
            identifier=f"inline_{action}_{location}",
            clicked_fn=lambda: self._queue_inline_action(generation, action),
        )

        def pressed(_x: float, _y: float, mouse_button: int, _modifiers: int) -> None:
            if mouse_button == 0 and self._inline_generation == generation:
                self._inline_button_press = (generation, action)

        def released(x: float, y: float, mouse_button: int, _modifiers: int) -> None:
            armed = self._inline_button_press == (generation, action)
            self._inline_button_press = None
            if (
                mouse_button == 0
                and armed
                and button.screen_position_x <= x <= button.screen_position_x + button.computed_width
                and button.screen_position_y <= y <= button.screen_position_y + button.computed_height
            ):
                self._queue_inline_action(generation, action)

        button.set_mouse_pressed_fn(pressed)
        button.set_mouse_released_fn(released)

    def _build_inline_cell(self, location: str, width: int | None = None) -> None:
        """Draw text and explicit Apply/Cancel controls inside the selected value cell.

        Args:
            location: Upper property value or lower layer detail cell.
            width: Optional table column width.
        """
        with ui.HStack(width=width or ui.Fraction(1), spacing=2):
            field = ui.StringField(model=self._value, identifier="layer_stack_inline_" + location)
            field.set_key_pressed_fn(self._inline_key)
            if self._inline_focus_pending:
                self._inline_focus_pending = False
                generation = self._inline_generation

                async def focus_after_layout() -> None:
                    await omni.kit.app.get_app().next_update_async()
                    if not self._destroyed and self._inline_edit is not None and self._inline_generation == generation:
                        field.focus_keyboard()

                asyncio.ensure_future(focus_after_layout())
            self._inline_action_button(location, "apply")
            self._inline_action_button(location, "cancel")

    def _apply(self) -> None:
        if self._stage is None or not all((self._path, self._property_name, self._layer_identifier)):
            return
        try:
            plan = plan_property_edit(
                self._stage,
                self._path,
                self._property_name,
                self._layer_identifier,
                self._value.get_value_as_string(),
                list_mode=self._list_mode,
                target_spec_prim_path=self._spec_prim_path or None,
                can_edit=self._can_edit,
            )
            ok, _ = omni.kit.commands.execute(
                "AuthorPropertyEditCommand",
                stage=self._stage,
                plan=plan,
                context=self._context,
            )
            if not ok:
                raise RuntimeError("Kit rejected the edit command")
            editing = self._inline_edit
            self._inline_edit = None
            self._inline_stage = None
            self._inline_original = ""
            self._window.exclusive_keyboard = False
            self._status = f"Authored {plan.spec_property_path}; Ctrl+Z restores the previous opinion."
            self._cached_properties.pop(self._property_name, None)
            self._refresh_inline_cells(editing)
            self._queue_property_updates({self._property_name})
            self._show_status()
        except Exception as exc:
            self._status = str(exc)
            carb.log_warn(f"Layer Stack edit rejected: {exc}")
            self._show_status()

    def _build(self) -> None:
        # Keep Escape inside the focused inspector only while a draft exists.
        self._window.exclusive_keyboard = self._inline_edit is not None
        self._drop_rows = {}
        self._property_rows = {}
        self._property_highlights = {}
        self._layer_highlights = {}
        self._layer_panel = None
        self._layer_content = None
        with ui.ZStack():
            ui.Rectangle(style={"background_color": _SURFACE})
            with ui.VStack(spacing=0):
                with ui.ZStack(height=28):
                    ui.Rectangle(style={"background_color": _HEADER})
                    ui.Label(
                        "Selection: " + (self._path or "No single prim selected"),
                        style={"color": _TEXT},
                    )
                with ui.ZStack(height=32):
                    ui.Rectangle(style={"background_color": _SEARCH})
                    with ui.HStack(spacing=6):
                        ui.Label("Filter Properties", width=125, style={"color": _MUTED})
                        ui.StringField(model=self._search)
                        ui.Button(
                            "Clear",
                            width=48,
                            clicked_fn=lambda: self._search.set_value(""),
                        )
                if self._stage is None or not self._path:
                    ui.Label(
                        "Select one prim to inspect its properties.",
                        style={"color": _MUTED},
                    )
                    return
                try:
                    prim = self._inspect_prim()
                except ValueError as exc:
                    ui.Label(str(exc), style={"color": _MUTED})
                    return
                self._property_labels = property_labels(self._stage.GetPrimAtPath(self._path), prim.properties)
                with ui.CollapsableFrame(
                    "PROPERTIES",
                    collapsed=self._properties_collapsed,
                    height=0,
                    identifier="property_table_frame",
                    style={"background_color": _SURFACE},
                    collapsed_changed_fn=lambda collapsed: self._set_table_collapsed("properties", collapsed),
                ):
                    with ui.VStack(spacing=0):
                        with ui.ZStack(height=26):
                            ui.Rectangle(style={"background_color": _HEADER})
                            with ui.HStack():
                                ui.Label("TYPE", width=45, style={"color": _MUTED})
                                ui.Label("PROPERTY NAME", width=215, style={"color": _MUTED})
                                ui.Label("VALUE", width=180, style={"color": _MUTED})
                                ui.Label("SOURCE", style={"color": _MUTED})
                        self._property_panel = ui.ScrollingFrame(
                            height=ui.Pixel(self._top_height),
                            style={"background_color": _SURFACE},
                            scroll_y=self._property_scroll_y,
                            identifier="property_table_scroll",
                        )
                        with self._property_panel:
                            with ui.VStack(spacing=1):
                                if not self._search.get_value_as_string():
                                    self._build_property_row("(Prim metadata)", "P", prim.type_name, "custom", "", "")
                                for name in prim.properties:
                                    if self._search.get_value_as_string().lower() not in name.lower():
                                        continue
                                    try:
                                        prop = self._inspect_property(name)
                                    except ValueError:
                                        continue
                                    self._build_property_row(
                                        name,
                                        "R" if prop.kind == "relationship" else "A",
                                        prop.value_text,
                                        prop.value_source,
                                        prop.value_layer_identifier,
                                        prop.value_spec_path,
                                    )
                with ui.ZStack(height=25, opaque_for_mouse_events=True) as legend_bar:
                    ui.Rectangle(style={"background_color": _HEADER})
                    ui.Label(
                        ">  LEGEND" if not self._show_legend else "v  LEGEND",
                        style={"color": _MUTED},
                    )
                legend_bar.set_mouse_pressed_fn(
                    lambda _x, _y, button, _m: self._toggle_legend() if button == 0 else None
                )
                if self._show_legend:
                    self._build_legend()
                with ui.ZStack(
                    height=12,
                    opaque_for_mouse_events=True,
                    identifier="layer_splitter",
                    tooltip="Drag to resize the property and layer tables",
                ) as splitter:
                    ui.Rectangle(style={"background_color": _SURFACE})
                    with ui.VStack():
                        ui.Spacer()
                        ui.Rectangle(height=2, style={"background_color": cl("#5A5A60")})
                        ui.Spacer()
                    self._split_hover_strip = ui.Rectangle(
                        height=4,
                        visible=False,
                        style={"background_color": cl("#6AA7DD")},
                        identifier="layer_splitter_hover",
                    )
                splitter.set_mouse_hovered_fn(self._on_split_hovered)
                splitter.set_mouse_pressed_fn(self._split_pressed)
                splitter.set_mouse_moved_fn(self._split_moved)
                splitter.set_mouse_released_fn(self._split_released)
                with ui.CollapsableFrame(
                    "LAYERS",
                    collapsed=self._layers_collapsed,
                    height=ui.Fraction(1) if not self._layers_collapsed else 0,
                    identifier="layer_table_frame",
                    style={"background_color": _SURFACE},
                    collapsed_changed_fn=lambda collapsed: self._set_table_collapsed("layers", collapsed),
                ):
                    with ui.VStack(spacing=0):
                        with ui.ZStack(height=26):
                            ui.Rectangle(style={"background_color": _HEADER})
                            with ui.HStack():
                                ui.Label("LAYER", width=170, style={"color": _MUTED})
                                ui.Label("PATH", width=180, style={"color": _MUTED})
                                ui.Label("ARC", width=95, style={"color": _MUTED})
                                ui.Label("DETAIL", style={"color": _MUTED})
                        if self._inline_edit is not None:
                            try:
                                editing = self._inspect_property(self._property_name)
                            except ValueError:
                                editing = None
                            if editing is not None and editing.kind == "relationship":
                                with ui.HStack(height=25):
                                    ui.Label("Target list", width=90, style={"color": _MUTED})
                                    for mode in ("explicit", "added", "prepended", "appended", "deleted", "ordered"):
                                        ui.Button(
                                            mode,
                                            width=76,
                                            enabled=mode != self._list_mode,
                                            clicked_fn=lambda m=mode: self._set_list_mode(m),
                                        )
                        self._layer_panel = ui.ScrollingFrame(
                            height=ui.Fraction(1),
                            style={"background_color": _SURFACE},
                            scroll_y=self._layer_scroll_y,
                            identifier="layer_table_scroll",
                        )
                        with self._layer_panel:
                            self._layer_content = ui.Frame()
                            self._layer_content.set_build_fn(self._build_layer_rows)
                self._status_label = ui.Label(self._status, height=30, style={"color": _MUTED}, elided_text=True)

    def _build_layer_rows(self) -> None:
        """Rebuild dependent layer rows while keeping both scroll widgets alive."""
        self._drop_rows = {}
        self._layer_highlights = {}
        self._detail_frames = {}
        self._detail_cells = {}
        prim = self._inspect_prim()
        self._known_prim_sites = {(site.layer_identifier, site.spec_path) for site in prim.sites}
        inspection = None
        if self._property_name and self._property_name != "(Prim metadata)":
            try:
                inspection = self._inspect_property(self._property_name)
            except ValueError:
                self._property_name = ""
        opinions = {(o.layer_identifier, o.spec_path): o for o in inspection.opinions} if inspection else {}
        self._layer_opinions = opinions
        with ui.VStack(spacing=1):
            for site in prim.sites:
                layer = Sdf.Layer.Find(site.layer_identifier)
                editable = bool(layer and self._can_edit(layer))
                selected = (site.layer_identifier, site.spec_path) == (
                    self._layer_identifier,
                    self._spec_prim_path,
                )
                active_inline = self._inline_edit == (
                    "detail",
                    self._property_name,
                    site.layer_identifier,
                    site.spec_path,
                )
                with ui.ZStack(
                    height=28,
                    identifier="layer_"
                    + hashlib.sha256((site.layer_identifier + site.spec_path).encode()).hexdigest()[:12],
                ) as row:
                    highlight = ui.Rectangle(visible=selected, style={"background_color": _SELECTION})
                    self._layer_highlights[(site.layer_identifier, site.spec_path)] = highlight
                    with ui.HStack():
                        layer_name_cell = ui.Label(
                            _layer_name(site.layer_identifier),
                            width=170,
                            style={"color": _TEXT},
                            elided_text=True,
                        )
                        path_cell = ui.Label(
                            site.spec_path,
                            width=180,
                            style={"color": _TEXT},
                            elided_text=True,
                        )
                        arc_cell = ui.Label(
                            site.arc_type.rsplit("ArcType", 1)[-1],
                            width=95,
                            style={"color": _MUTED},
                            elided_text=True,
                        )
                        with ui.ZStack(
                            height=28,
                            opaque_for_mouse_events=not active_inline,
                            identifier="layer_detail_"
                            + hashlib.sha256((site.layer_identifier + site.spec_path).encode()).hexdigest()[:12],
                        ) as value_cell:
                            with ui.Frame(height=28) as detail_frame:
                                detail_frame.set_build_fn(
                                    lambda i=site.layer_identifier, p=site.spec_path, e=editable: self._build_detail_value(
                                        i, p, e
                                    )
                                )
                self._detail_frames[(site.layer_identifier, site.spec_path)] = detail_frame
                self._detail_cells[(site.layer_identifier, site.spec_path)] = value_cell
                self._drop_rows[(site.layer_identifier, site.spec_path)] = row
                if not active_inline:
                    value_cell.set_mouse_double_clicked_fn(
                        lambda _x, _y, button, _m, i=site.layer_identifier, p=site.spec_path: (
                            self._start_inline_edit(self._property_name, i, p) if button == 0 else None
                        )
                    )
                    value_cell.set_mouse_pressed_fn(
                        lambda x, y, button, modifiers, i=site.layer_identifier, p=site.spec_path: (
                            self._on_detail_pressed(x, y, button, modifiers, i, p)
                        )
                    )
                    value_cell.set_mouse_released_fn(
                        lambda x, y, button, modifiers, i=site.layer_identifier, p=site.spec_path: (
                            self._on_detail_released(x, y, button, modifiers, i, p)
                        )
                    )
                    row.set_mouse_pressed_fn(
                        lambda _x, _y, button, _m, i=site.layer_identifier, p=site.spec_path: (
                            self._queue_layer_select(i, p) if button == 0 else None
                        )
                    )
                    row.set_mouse_released_fn(
                        lambda _x, _y, button, _m: (
                            self._finish_left_drag() if button == 0 else self._finish_right_drag()
                        )
                    )
                    row.set_key_pressed_fn(
                        lambda key, flags, down, i=site.layer_identifier, p=site.spec_path: self._activate_row_key(
                            key, flags, down, lambda: self._choose_layer(i, p)
                        )
                    )
                if not active_inline:
                    value_cell.set_drag_fn(
                        lambda i=site.layer_identifier, p=site.spec_path: self._begin_opinion_drag(i, p)
                    )
                    row.set_drag_fn(
                        lambda i=site.layer_identifier, p=site.spec_path: (
                            self._begin_opinion_drag(i, p) if self._value_press_site == (i, p) else ""
                        )
                    )
                row.set_accept_drop_fn(
                    lambda data, i=site.layer_identifier, p=site.spec_path: self._accept_opinion_drop(data, i, p)
                )
                row.set_drop_fn(
                    lambda data, i=site.layer_identifier, p=site.spec_path: self._preview_opinion_drop(data, i, p)
                )
                for drop_cell in (layer_name_cell, path_cell, arc_cell, value_cell):
                    drop_cell.set_accept_drop_fn(
                        lambda data, i=site.layer_identifier, p=site.spec_path: self._accept_opinion_drop(data, i, p)
                    )
                    drop_cell.set_drop_fn(
                        lambda event, i=site.layer_identifier, p=site.spec_path: self._preview_opinion_drop(event, i, p)
                    )
            shown = {(site.layer_identifier, site.spec_path) for site in prim.sites}
            destinations = self._get_destination_sites()
            for destination in destinations:
                if (
                    destination.layer_identifier,
                    destination.spec_prim_path,
                ) in shown:
                    continue
                with ui.ZStack(
                    height=28,
                    identifier="destination_"
                    + hashlib.sha256((destination.layer_identifier + destination.spec_prim_path).encode()).hexdigest()[
                        :12
                    ],
                ) as row:
                    selected = (destination.layer_identifier, destination.spec_prim_path) == (
                        self._layer_identifier,
                        self._spec_prim_path,
                    )
                    highlight = ui.Rectangle(visible=selected, style={"background_color": _SELECTION})
                    self._layer_highlights[(destination.layer_identifier, destination.spec_prim_path)] = highlight
                    with ui.HStack():
                        destination_layer_cell = ui.Label(
                            _layer_name(destination.layer_identifier),
                            width=170,
                            style={"color": _MUTED},
                            elided_text=True,
                        )
                        destination_path_cell = ui.Label(
                            destination.spec_prim_path or "<no active mapping>",
                            width=180,
                            style={"color": _MUTED},
                            elided_text=True,
                        )
                        destination_arc_cell = ui.Label(
                            destination.arc_type.title() or "-",
                            width=95,
                            style={"color": _MUTED},
                        )
                        with ui.ZStack(
                            height=28,
                            opaque_for_mouse_events=True,
                            identifier="destination_detail_"
                            + hashlib.sha256(
                                (destination.layer_identifier + destination.spec_prim_path).encode()
                            ).hexdigest()[:12],
                        ) as destination_detail_cell:
                            with ui.Frame(height=28) as detail_frame:
                                detail_frame.set_build_fn(
                                    lambda d=destination: self._build_detail_value(
                                        d.layer_identifier, d.spec_prim_path, d.editable, d.reason or d.state
                                    )
                                )
                self._detail_frames[(destination.layer_identifier, destination.spec_prim_path)] = detail_frame
                self._detail_cells[(destination.layer_identifier, destination.spec_prim_path)] = destination_detail_cell
                row.set_key_pressed_fn(
                    lambda key, flags, down, d=destination: self._activate_row_key(
                        key,
                        flags,
                        down,
                        lambda: (
                            self._choose_layer(d.layer_identifier, d.spec_prim_path)
                            if d.editable
                            else self._show_destination_reason(d.reason or d.state)
                        ),
                    )
                )
                if destination.editable:
                    destination_detail_cell.set_mouse_double_clicked_fn(
                        lambda _x, _y, button, _m, d=destination: (
                            self._start_inline_edit(self._property_name, d.layer_identifier, d.spec_prim_path)
                            if button == 0 and self._property_name and self._property_name != "(Prim metadata)"
                            else None
                        )
                    )
                    self._drop_rows[(destination.layer_identifier, destination.spec_prim_path)] = row
                    row.set_mouse_released_fn(
                        lambda _x, _y, button, _m: self._finish_right_drag() if button == 1 else None
                    )
                    row.set_accept_drop_fn(
                        lambda data, d=destination: self._accept_opinion_drop(
                            data, d.layer_identifier, d.spec_prim_path
                        )
                    )
                    row.set_drop_fn(
                        lambda data, d=destination: self._preview_opinion_drop(
                            data, d.layer_identifier, d.spec_prim_path
                        )
                    )
                    for drop_cell in (
                        destination_layer_cell,
                        destination_path_cell,
                        destination_arc_cell,
                        destination_detail_cell,
                    ):
                        drop_cell.set_accept_drop_fn(
                            lambda data, d=destination: self._accept_opinion_drop(
                                data, d.layer_identifier, d.spec_prim_path
                            )
                        )
                        drop_cell.set_drop_fn(
                            lambda event, d=destination: self._preview_opinion_drop(
                                event, d.layer_identifier, d.spec_prim_path
                            )
                        )
                row.set_mouse_double_clicked_fn(
                    lambda _x, _y, button, _m, d=destination: (
                        self._choose_layer(d.layer_identifier, d.spec_prim_path) if button == 0 and d.editable else None
                    )
                )
                row.set_mouse_pressed_fn(
                    lambda _x, _y, button, _m, d=destination: (
                        self._queue_layer_select(d.layer_identifier, d.spec_prim_path)
                        if button == 0 and d.editable
                        else self._show_destination_reason(d.reason or d.state)
                    )
                )

    def _build_detail_value(
        self, layer_identifier: str, spec_path: str, editable: bool, destination_reason: str = ""
    ) -> None:
        """Render only one layer's selected-property Detail cell.

        Args:
            layer_identifier: Exact composition layer.
            spec_path: Mapped local prim path.
            editable: Whether the layer accepts direct editing.
            destination_reason: State of a destination without an authored prim site.
        """
        if self._inline_edit == ("detail", self._property_name, layer_identifier, spec_path):
            self._build_inline_cell("detail")
            return
        opinion = self._layer_opinions.get((layer_identifier, f"{spec_path}.{self._property_name}"))
        if opinion is None:
            detail = destination_reason or ("Double-click to author" if editable else "Read only")
            color = _MUTED
        elif editable and opinion.value_source == "no_value" and opinion.value_text == "<no value>":
            detail = "No local value - double-click to author"
            color = _MUTED
        else:
            detail = ("VALUE " if opinion.supplies_value else "MASKED " if opinion.masked else "") + opinion.value_text
            color = _SOURCE_COLORS.get(opinion.value_source, _TEXT)
        ui.Label(detail, style={"color": color}, elided_text=True)

    def _refresh_layer_details(self) -> None:
        """Update Detail cells without replacing layer rows or their scroll view."""
        inspection = None
        if self._property_name and self._property_name != "(Prim metadata)":
            try:
                inspection = self._inspect_property(self._property_name)
            except ValueError:
                pass
        self._layer_opinions = {(o.layer_identifier, o.spec_path): o for o in inspection.opinions} if inspection else {}
        for frame in self._detail_frames.values():
            frame.rebuild()

    def _refresh_inline_cells(self, editing: tuple | None = None) -> None:
        """Redraw the edited value cell while retaining both table containers.

        Args:
            editing: Editor location and exact site before cancellation, when needed.
        """
        editing = editing or self._inline_edit
        if editing is None:
            return
        location, property_name, layer_identifier, spec_path = editing
        if location == "property":
            self._refresh_property_row(property_name)
            return
        key = (layer_identifier, spec_path)
        cell = self._detail_cells.get(key)
        if cell is not None:
            cell.opaque_for_mouse_events = self._inline_edit is None
        frame = self._detail_frames.get(key)
        if frame is not None:
            frame.rebuild()

    def _site_has_opinion(self, layer_identifier: str, spec_path: str) -> bool:
        """Check current selected property's local opinion for drag activation.

        Args:
            layer_identifier: Source layer identifier.
            spec_path: Mapped local prim path.

        Returns:
            Whether a property opinion exists at the exact site.
        """
        return (layer_identifier, f"{spec_path}.{self._property_name}") in self._layer_opinions

    def _show_destination_reason(self, reason: str) -> None:
        self._status = reason
        self._show_status()

    def _build_property_row(
        self,
        name: str,
        _type_glyph: str,
        _value: str,
        _source: str,
        _supplier_layer: str,
        _supplier_spec_path: str,
    ) -> None:
        """Install a stable frame so one property can redraw independently.

        Args:
            name: Composed property or metadata row.
            _type_glyph: Initial type marker supplied by the table builder.
            _value: Initial value supplied by the table builder.
            _source: Initial source classification supplied by the table builder.
            _supplier_layer: Initial supplier supplied by the table builder.
            _supplier_spec_path: Initial mapped supplier path.
        """
        with ui.Frame(height=24) as frame:
            self._property_rows[name] = frame
            frame.set_build_fn(lambda n=name: self._render_property_row(n))

    def _render_property_row(self, name: str) -> None:
        """Render current composed value into one existing property row.

        Args:
            name: Property name or prim metadata label.
        """
        if name == "(Prim metadata)":
            self._draw_property_row(name, "P", self._inspect_prim().type_name, "custom", "", "")
            return
        try:
            prop = self._inspect_property(name)
        except ValueError:
            return
        self._draw_property_row(
            name,
            "R" if prop.kind == "relationship" else "A",
            prop.value_text,
            prop.value_source,
            prop.value_layer_identifier,
            prop.value_spec_path,
        )

    def _refresh_property_row(self, name: str) -> None:
        """Rebuild one existing property row without replacing its scrolling list.

        Args:
            name: Changed composed property.
        """
        row = self._property_rows.get(name)
        if row is not None:
            row.rebuild()

    def _draw_property_row(
        self,
        name: str,
        type_glyph: str,
        value: str,
        source: str,
        supplier_layer: str,
        supplier_spec_path: str,
    ) -> None:
        """Draw one composed property and its resolved value source.

        Args:
            name: Property name or metadata row label.
            type_glyph: Property kind marker.
            value: Display text of the composed value.
            source: Value color classification.
            supplier_layer: Exact layer supplying the resolved value.
            supplier_spec_path: Exact supplier property spec path.
        """
        color = _SOURCE_COLORS.get(source, _MUTED)
        digest = hashlib.sha256(name.encode()).hexdigest()[:12]
        spec_prim_path = str(Sdf.Path(supplier_spec_path).GetPrimPath()) if supplier_spec_path else ""
        active_inline = self._inline_edit == ("property", name, supplier_layer, spec_prim_path)
        with ui.ZStack(height=24, opaque_for_mouse_events=not active_inline, identifier="property_" + digest) as row:
            highlight = ui.Rectangle(visible=name == self._property_name, style={"background_color": _SELECTION})
            self._property_highlights[name] = highlight
            with ui.HStack():
                ui.Label(type_glyph, width=45, style={"color": _TEXT})
                with ui.ZStack(
                    height=24,
                    width=215,
                    opaque_for_mouse_events=True,
                    identifier="property_name_" + digest,
                ) as name_cell:
                    ui.Label(
                        self._property_labels.get(name, name),
                        style={"color": color},
                        elided_text=True,
                        tooltip=f"{self._path}.{name}",
                    )
                with ui.ZStack(
                    height=24,
                    width=180,
                    opaque_for_mouse_events=not active_inline,
                    identifier="property_value_" + digest,
                ) as value_cell:
                    if active_inline:
                        self._build_inline_cell("property", width=180)
                    else:
                        ui.Label(value, style={"color": color}, elided_text=True)
                ui.Label(
                    _layer_name(supplier_layer) if supplier_layer else "—",
                    style={"color": color if supplier_layer else _MUTED},
                    tooltip=(
                        (supplier_layer + "  " + supplier_spec_path)
                        if supplier_layer
                        else "No single resolved supplier"
                    ),
                    elided_text=True,
                )
        if not active_inline:
            row.set_mouse_pressed_fn(
                lambda _x, _y, button, _m: self._queue_property_select(name) if button == 0 else None
            )
            row.set_key_pressed_fn(
                lambda key, flags, down: self._activate_row_key(key, flags, down, lambda: self._choose_property(name))
            )
        name_cell.set_mouse_pressed_fn(
            lambda _x, _y, button, _m: self._queue_property_select(name) if button == 0 else None
        )
        if not active_inline:
            value_cell.set_mouse_pressed_fn(
                lambda _x, _y, button, _m: self._queue_property_select(name) if button == 0 else None
            )
        name_cell.set_mouse_double_clicked_fn(
            lambda _x, _y, button, _m: (
                self._start_inline_edit(name, supplier_layer, spec_prim_path, location="property")
                if button == 0 and name != "(Prim metadata)"
                else None
            )
        )
        value_cell.set_mouse_double_clicked_fn(
            lambda _x, _y, button, _m: (
                self._start_inline_edit(name, supplier_layer, spec_prim_path, location="property")
                if button == 0 and name != "(Prim metadata)"
                else None
            )
        )

    def _close_context_menu(self) -> None:
        """Retire a transient menu after its current Kit input event."""
        if self._transfer_menu is not None:
            menu = self._transfer_menu
            self._transfer_menu = None

            async def release_after_frame() -> None:
                await omni.kit.app.get_app().next_update_async()
                # Keep the menu alive until the triggering callback has returned.
                _ = menu

            asyncio.ensure_future(release_after_frame())
        self._menu_scope = None

    def _show_value_context_menu(self, source_layer: str, source_spec_path: str) -> None:
        """Offer mapped Move/Copy destinations for one authored DETAIL opinion.

        Args:
            source_layer: Exact source layer identifier.
            source_spec_path: Source property path.
        """
        self._close_context_menu()
        self._menu_scope = (self._stage, self._path, self._property_name)
        scope = self._menu_scope
        choices = []
        seen = set()
        source_site = (source_layer, str(Sdf.Path(source_spec_path).GetPrimPath()))
        source = Sdf.Layer.Find(source_layer)
        clear_enabled = bool(source and self._can_edit(source) and source.GetPropertyAtPath(source_spec_path))
        for site in self._inspect_prim().sites:
            key = (site.layer_identifier, site.spec_path)
            layer = Sdf.Layer.Find(site.layer_identifier)
            if key not in seen and key != source_site and layer is not None and self._can_edit(layer):
                choices.append(key)
                seen.add(key)
        for target in self._get_destination_sites():
            key = (target.layer_identifier, target.spec_prim_path)
            if target.editable and target.spec_prim_path and key not in seen and key != source_site:
                choices.append(key)
                seen.add(key)
        self._transfer_menu = ui.Menu("Opinion destinations")
        with self._transfer_menu:
            ui.MenuItem(
                "Clear Opinion",
                identifier="opinion_context_clear",
                enabled=clear_enabled,
                triggered_fn=lambda: self._clear_opinion(source_layer, source_spec_path, scope),
            )
            if not choices:
                ui.MenuItem("No compatible editable destination", enabled=False)
            with ui.Menu("Move to", identifier="opinion_context_move_menu"):
                for layer_identifier, spec_prim_path in choices:
                    label = f"{_layer_name(layer_identifier)}  {spec_prim_path}"
                    target_digest = hashlib.sha256((layer_identifier + spec_prim_path).encode()).hexdigest()[:12]
                    ui.MenuItem(
                        label,
                        identifier="opinion_context_move_" + target_digest,
                        triggered_fn=lambda i=layer_identifier, p=spec_prim_path: self._open_transfer_to(
                            source_layer, source_spec_path, i, p, "move", scope=scope
                        ),
                    )
            with ui.Menu("Copy to", identifier="opinion_context_copy_menu"):
                for layer_identifier, spec_prim_path in choices:
                    label = f"{_layer_name(layer_identifier)}  {spec_prim_path}"
                    target_digest = hashlib.sha256((layer_identifier + spec_prim_path).encode()).hexdigest()[:12]
                    ui.MenuItem(
                        label,
                        identifier="opinion_context_copy_" + target_digest,
                        triggered_fn=lambda i=layer_identifier, p=spec_prim_path: self._open_transfer_to(
                            source_layer, source_spec_path, i, p, "copy", scope=scope
                        ),
                    )
        self._transfer_menu.show()

    def _clear_opinion(self, layer_identifier: str, source_spec_path: str, scope: tuple) -> None:
        """Delete the selected local property spec through a guarded command.

        Args:
            layer_identifier: Exact source layer identifier.
            source_spec_path: Exact authored property spec path.
            scope: Stage, prim and property captured when the menu opened.
        """
        if scope != (self._stage, self._path, self._property_name) or self._menu_scope != scope:
            self._status = "Selection changed; reopen Clear Opinion."
            self._close_context_menu()
            self._show_status()
            return
        self._close_context_menu()
        try:
            plan = plan_clear_property_opinion(
                self._stage,
                self._path,
                self._property_name,
                layer_identifier,
                target_spec_prim_path=str(Sdf.Path(source_spec_path).GetPrimPath()),
                can_edit=self._can_edit,
            )
            ok, _ = omni.kit.commands.execute(
                "ClearPropertyOpinionCommand", stage=self._stage, plan=plan, context=self._context
            )
            if not ok:
                raise RuntimeError("Kit rejected Clear Opinion")
            self._status = (
                f"Deleted {plan.spec_property_path} from {_layer_name(layer_identifier)}; Ctrl+Z restores it."
            )
            self._cached_properties.pop(self._property_name, None)
            self._queue_property_updates({self._property_name})
            self._show_status()
        except Exception as exc:
            self._status = str(exc)
            carb.log_warn(f"Clear Opinion rejected: {exc}")
            self._show_status()

    def _open_transfer_to(
        self,
        source_layer: str,
        source_spec_path: str,
        destination_layer: str,
        destination_path: str,
        mode: str,
        *,
        scope: tuple | None = None,
    ) -> None:
        """Enter the existing conflict preview for a chosen mapped destination.

        Args:
            source_layer: Layer with the authored opinion.
            source_spec_path: Exact source property spec path.
            destination_layer: Chosen target layer.
            destination_path: Mapped target prim path.
            mode: Move or copy.
            scope: Captured menu stage, prim and property; None for native drop.
        """
        if scope is not None and (scope != (self._stage, self._path, self._property_name) or self._menu_scope != scope):
            self._status = "Selection changed; reopen the opinion menu."
            self._close_context_menu()
            self.refresh()
            return
        self._close_context_menu()
        self._layer_identifier = destination_layer
        self._spec_prim_path = destination_path
        self._show_transfer()
        if self._transfer_dialog is not None:
            self._select_transfer(source_layer, source_spec_path, mode)

    def _show_drop_mode_menu(
        self, source_layer: str, source_spec_path: str, destination_layer: str, destination_path: str
    ) -> None:
        """Choose Move or Copy after a right-button value-cell drag.

        Args:
            source_layer: Source opinion layer.
            source_spec_path: Source property spec path.
            destination_layer: Dropped-on layer.
            destination_path: Dropped-on mapped prim path.
        """
        self._close_context_menu()
        self._menu_scope = (self._stage, self._path, self._property_name)
        scope = self._menu_scope
        self._transfer_menu = ui.Menu("Drop opinion")
        with self._transfer_menu:
            ui.MenuItem(
                "Move here",
                identifier="opinion_drop_move",
                triggered_fn=lambda: self._open_transfer_to(
                    source_layer, source_spec_path, destination_layer, destination_path, "move", scope=scope
                ),
            )
            ui.MenuItem(
                "Copy here",
                identifier="opinion_drop_copy",
                triggered_fn=lambda: self._open_transfer_to(
                    source_layer, source_spec_path, destination_layer, destination_path, "copy", scope=scope
                ),
            )
        self._transfer_menu.show()

    def _on_detail_pressed(
        self, _x: float, _y: float, button: int, modifiers: int, layer_id: str, spec_path: str
    ) -> None:
        """Capture drag mode without rebuilding the source value cell.

        Args:
            _x: Mouse x coordinate.
            _y: Mouse y coordinate.
            button: Mouse button code.
            modifiers: Keyboard modifier flags.
            layer_id: Exact source layer.
            spec_path: Exact source prim path.
        """
        if button == 0:
            if not self._site_has_opinion(layer_id, spec_path):
                return
            if self._inline_edit is not None and self._inline_edit[2:] == (layer_id, spec_path):
                return
            self._value_press_site = (layer_id, spec_path)
            self._layer_click_generation += 1
            self._drag_intent = "copy" if modifiers & carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL else "move"
            self._left_drag_source = (
                self._stage,
                self._path,
                self._property_name,
                layer_id,
                spec_path,
                _pointer_screen_pos(),
                self._drag_intent,
            )
        elif button == 1:
            if not self._site_has_opinion(layer_id, spec_path):
                return
            self._right_drag_source = (
                self._stage,
                self._path,
                self._property_name,
                layer_id,
                spec_path,
                _pointer_screen_pos(),
            )

    def _on_detail_released(
        self, _x: float, _y: float, button: int, _modifiers: int, _layer_id: str, _spec_path: str
    ) -> None:
        """Resolve a right-button release against current mapped row geometry.

        Args:
            _x: Mouse x coordinate.
            _y: Mouse y coordinate.
            button: Mouse button code.
            _modifiers: Keyboard modifier flags.
            _layer_id: Event receiver layer.
            _spec_path: Event receiver prim path.
        """
        if button == 0:
            self._finish_left_drag()
            self._value_press_site = None
        elif button == 1:
            self._finish_right_drag()

    def _on_window_mouse_released(self, _x: float, _y: float, button: int, _modifiers: int) -> None:
        """Catch a right-button release when the source retained pointer capture.

        Args:
            _x: Mouse x coordinate.
            _y: Mouse y coordinate.
            button: Mouse button code.
            _modifiers: Keyboard modifier flags.
        """
        if button == 0:
            self._finish_left_drag()
        elif button == 1:
            self._finish_right_drag()

    def _row_at_pointer(self, pointer: tuple[float, float]) -> tuple[str, str] | None:
        """Find a visible mapped layer row under a screen-space pointer.

        Args:
            pointer: Mouse coordinates in Kit logical pixels.

        Returns:
            Layer identifier and spec prim path, or None outside visible rows.
        """
        panel = self._layer_panel
        if self._layers_collapsed or panel is None or not panel.visible:
            return None
        if not (
            panel.screen_position_x <= pointer[0] <= panel.screen_position_x + panel.computed_width
            and panel.screen_position_y <= pointer[1] <= panel.screen_position_y + panel.computed_height
        ):
            return None
        for key, widget in self._drop_rows.items():
            if (
                widget.visible
                and widget.computed_width > 0
                and widget.computed_height > 0
                and widget.screen_position_x <= pointer[0] <= widget.screen_position_x + widget.computed_width
                and widget.screen_position_y <= pointer[1] <= widget.screen_position_y + widget.computed_height
            ):
                return key
        return None

    def _finish_left_drag(self) -> None:
        """Route a completed left/Ctrl drag across the visible Layer Stack rows."""
        source = self._left_drag_source
        self._left_drag_source = None
        if source is None or self._inline_edit is not None or self._transfer_dialog is not None:
            return
        stage, prim_path, property_name, source_layer, source_path, start, mode = source
        if (stage, prim_path, property_name) != (self._stage, self._path, self._property_name):
            return
        pointer = _pointer_screen_pos()
        if start is None or pointer is None or abs(pointer[0] - start[0]) + abs(pointer[1] - start[1]) < 5:
            return
        target = self._row_at_pointer(pointer)
        if target is None or target == (source_layer, source_path):
            return
        self._open_transfer_to(source_layer, source_path + "." + property_name, *target, mode)

    def _finish_right_drag(self) -> None:
        """Hit-test the release pointer and open context or drop choice menu."""
        source = self._right_drag_source
        self._right_drag_source = None
        if source is None:
            return
        source_stage, source_prim, source_property, source_layer, source_path, start_pointer = source
        if (source_stage, source_prim, source_property) != (self._stage, self._path, self._property_name):
            return
        pointer = _pointer_screen_pos()
        if pointer is None:
            return
        target = self._row_at_pointer(pointer)
        if target is None:
            return
        if target == (source_layer, source_path):
            if start_pointer is None or abs(pointer[0] - start_pointer[0]) + abs(pointer[1] - start_pointer[1]) < 5:
                self._show_value_context_menu(source_layer, source_path + "." + self._property_name)
            return
        self._show_drop_mode_menu(source_layer, source_path + "." + self._property_name, *target)

    def _begin_opinion_drag(self, layer_id: str, spec_path: str) -> str:
        """Build Kit's cursor preview from the dragged layer's authored value.

        Args:
            layer_id: Source layer identifier.
            spec_path: Source prim path.

        Returns:
            Namespaced JSON drag payload, or an empty string when unavailable.
        """
        payload = self._opinion_drag_data(layer_id, spec_path)
        if not payload:
            return ""
        opinion = self._layer_opinions.get((layer_id, f"{spec_path}.{self._property_name}"))
        label = self._property_labels.get(self._property_name, self._property_name)
        with ui.ZStack(width=320, height=48):
            ui.Rectangle(style={"background_color": _SURFACE})
            with ui.VStack(spacing=2, margin=4):
                ui.Label(f"{self._drag_intent.title()} {label}", height=18, style={"color": _TEXT}, elided_text=True)
                ui.Label(
                    opinion.value_text if opinion is not None else "No authored value",
                    height=18,
                    style={"color": _MUTED},
                    elided_text=True,
                )
        return payload

    def _opinion_drag_data(self, layer_id: str, spec_path: str) -> str:
        """Encode the source and captured Ctrl-drag mode for native Kit drag.

        Args:
            layer_id: Source layer identifier.
            spec_path: Source prim path.

        Returns:
            Namespaced JSON drag payload.
        """
        self._layer_click_generation += 1
        if not self._site_has_opinion(layer_id, spec_path):
            return ""
        return "isaacsim-opinion:" + json.dumps(
            [self._path, self._property_name, layer_id, spec_path, self._drag_intent]
        )

    def _accept_opinion_drop(self, data: object, destination_id: str, destination_path: str) -> bool:
        """Check a mapped layer target without modifying USD.

        Args:
            data: Kit drag payload.
            destination_id: Destination layer identifier.
            destination_path: Mapped destination prim path.

        Returns:
            Whether this drop may open a preview.
        """
        try:
            source_path, property_name, layer_id, spec_path, _mode = self._parse_opinion_drag(data)
        except ValueError:
            return False
        return bool(
            destination_path
            and source_path == self._path
            and property_name == self._property_name
            and (layer_id, str(Sdf.Path(spec_path).GetPrimPath())) != (destination_id, destination_path)
        )

    def _parse_opinion_drag(self, data: object) -> tuple[str, str, str, str, str]:
        """Reject unrelated Kit drags before preview.

        Args:
            data: Kit drag payload.

        Returns:
            Source prim, property, layer, spec path and mode.
        """
        payload = data.mime_data if hasattr(data, "mime_data") else data
        if not isinstance(payload, str):
            raise ValueError("Invalid Layer Stack drag data")
        text = payload
        if not text.startswith("isaacsim-opinion:"):
            raise ValueError("Not a Layer Stack opinion")
        values = json.loads(text[len("isaacsim-opinion:") :])
        if not isinstance(values, list) or len(values) not in (4, 5) or not all(isinstance(v, str) for v in values):
            raise ValueError("Invalid Layer Stack opinion")
        if len(values) == 4:
            values.append("move")
        if values[4] not in ("move", "copy"):
            raise ValueError("Invalid Layer Stack transfer mode")
        return tuple(values)

    def _preview_opinion_drop(self, data: object, destination_id: str, destination_path: str) -> None:
        """Open the guarded transfer preview used by context actions.

        Args:
            data: Kit drag payload.
            destination_id: Destination layer identifier.
            destination_path: Destination mapped prim path.
        """
        if not self._accept_opinion_drop(data, destination_id, destination_path):
            return
        self._layer_click_generation += 1
        self._value_press_site = None
        self._left_drag_source = None
        _, property_name, source_id, source_spec_path, mode = self._parse_opinion_drag(data)
        self._property_name = property_name
        self._open_transfer_to(source_id, source_spec_path, destination_id, destination_path, mode)

    def _activate_row_key(self, key: int, flags: int, down: bool, action: Callable[[], None]) -> None:
        """Activate a focused table row with Enter or Space.

        Args:
            key: Keyboard input code.
            flags: Modifier flags.
            down: Whether the key was pressed.
            action: Row selection callback.
        """
        if not down or self._inline_edit is not None or flags & ~ui.Widget.FLAG_WANT_CAPTURE_KEYBOARD:
            return
        if carb.input.KeyboardInput(key) in (
            carb.input.KeyboardInput.ENTER,
            carb.input.KeyboardInput.NUMPAD_ENTER,
            carb.input.KeyboardInput.SPACE,
        ):
            action()

    def _toggle_legend(self) -> None:
        self._show_legend = not self._show_legend
        self.refresh()

    def _build_legend(self) -> None:
        names = (
            ("no_value", "No Value"),
            ("fallback", "Fallback"),
            ("default", "Default"),
            ("custom", "Custom"),
            ("time_samples", "Time Samples (Interpolated)"),
            ("value_clips", "Value Clips (Interpolated)"),
            ("spline", "Spline (Interpolated)"),
        )
        with ui.ZStack(height=154):
            ui.Rectangle(style={"background_color": _HEADER})
            with ui.HStack(spacing=15):
                with ui.VStack(spacing=3):
                    for source, label in names[:4]:
                        ui.Label("*  " + label, style={"color": _SOURCE_COLORS[source]})
                with ui.VStack(spacing=3):
                    for source, label in names[4:]:
                        ui.Label("*  " + label, style={"color": _SOURCE_COLORS[source]})
                with ui.VStack(spacing=3):
                    for label in (
                        "A  Attribute",
                        "C  Computed Value",
                        "R  Relationship",
                        "P  Prim",
                    ):
                        ui.Label(label, style={"color": _TEXT})
                with ui.VStack(spacing=3):
                    ui.Label("Connection", style={"color": cl("#60A5FA")})
                    ui.Label("Target", style={"color": cl("#F87171")})

    def _set_table_collapsed(self, section: str, collapsed: bool) -> None:
        """Retain section expansion when the inspector refreshes.

        Args:
            section: Property or layer table.
            collapsed: Requested collapsed state.
        """
        if section == "properties":
            self._properties_collapsed = collapsed
        else:
            self._layers_collapsed = collapsed
        if not self._refresh_queued:
            self._refresh_queued = True
            asyncio.ensure_future(self._refresh_next_frame())

    def _on_split_hovered(self, hovered: bool) -> None:
        """Highlight the resize grip when the pointer enters it.

        Args:
            hovered: Whether the pointer is over the divider.
        """
        if self._split_hover_strip is not None:
            self._split_hover_strip.visible = hovered

    def _split_pressed(self, _x: float, y: float, button: int, _m: int) -> None:
        if button == 0:
            self._split_start = (y, self._top_height)

    def _split_moved(self, _x: float, y: float, _button: int, _m: int) -> None:
        if self._split_start is not None:
            start_y, start_height = self._split_start
            self._top_height = max(100.0, min(440.0, start_height + y - start_y))
            if self._property_panel is not None:
                self._property_panel.height = ui.Pixel(self._top_height)

    def _split_released(self, _x: float, _y: float, _button: int, _m: int) -> None:
        self._split_start = None

    def _set_list_mode(self, mode: str) -> None:
        """Switch relationship list operation and reload that local sublist.

        Args:
            mode: Target-list operation to edit.
        """
        if self._inline_edit is None:
            return
        location, property_name, layer_id, spec_path = self._inline_edit
        self._start_inline_edit(property_name, layer_id, spec_path, location=location, list_mode=mode)

    def _close_transfer(self) -> None:
        if self._transfer_dialog is not None:
            dialog = self._transfer_dialog
            self._transfer_dialog = None
            self._transfer_plan = None
            self._transfer_source_identifier = ""
            self._transfer_source_spec_path = ""
            defer_window_destroy(dialog)
            if not self._destroyed and self._window.visible:
                self._window.focus()

    def _show_transfer(self) -> None:
        if not self._stage or not self._property_name or not self._layer_identifier:
            self._status = "Select a property and destination layer first."
            self.refresh()
            return
        self._close_transfer()
        self._transfer_override_model = ui.SimpleBoolModel(False)
        self._transfer_override_model.add_value_changed_fn(self._on_transfer_override_changed)
        self._transfer_dialog = ui.Window(
            "Review Opinion Transfer",
            width=640,
            height=380,
            flags=ui.WINDOW_FLAGS_MODAL | ui.WINDOW_FLAGS_NO_DOCKING | ui.WINDOW_FLAGS_NO_SAVED_SETTINGS,
        )
        self._transfer_dialog.frame.set_build_fn(self._build_transfer)
        self._transfer_dialog.focus()

    def _on_transfer_override_changed(self, _model: object) -> None:
        """Replan from the reviewed selection when explicit overwrite changes.

        Args:
            _model: Changed Kit checkbox model.
        """
        if self._transfer_dialog is None or not self._transfer_source_identifier:
            return
        dialog = self._transfer_dialog
        source = self._transfer_source_identifier
        spec_path = self._transfer_source_spec_path
        mode = self._transfer_mode
        self._transfer_plan = None
        if getattr(self, "_transfer_commit_button", None) is not None:
            self._transfer_commit_button.enabled = False

        async def replan_after_click() -> None:
            await omni.kit.app.get_app().next_update_async()
            if self._transfer_dialog is dialog and (source, spec_path, mode) == (
                self._transfer_source_identifier,
                self._transfer_source_spec_path,
                self._transfer_mode,
            ):
                self._select_transfer(source, spec_path, mode)

        asyncio.ensure_future(replan_after_click())

    def _toggle_transfer_override(self) -> None:
        """Toggle an explicit overwrite choice from a reliable button click."""
        self._transfer_override_model.set_value(not self._transfer_override_model.get_value_as_bool())

    def _select_transfer(self, source_identifier: str, source_spec_path: str, mode: str) -> None:
        self._transfer_source_identifier = source_identifier
        self._transfer_source_spec_path = source_spec_path
        self._transfer_mode = mode
        try:
            self._transfer_plan = plan_opinion_transfer(
                self._stage,
                self._path,
                self._property_name,
                source_identifier,
                self._layer_identifier,
                source_spec_prim_path=str(Sdf.Path(source_spec_path).GetPrimPath()),
                destination_spec_prim_path=self._spec_prim_path or None,
                mode=mode,
                overwrite_existing=self._transfer_override_model.get_value_as_bool(),
                can_edit=self._can_edit,
            )
            if self._transfer_plan.destination_conflict:
                self._status = (
                    "Override selected: the existing destination opinion will be replaced."
                    if self._transfer_plan.overwrite_existing
                    else "Destination has an opinion. Check Override existing opinion to enable Commit."
                )
            else:
                self._status = "Transfer plan ready for review."
        except Exception as exc:
            self._transfer_plan = None
            self._status = str(exc)
        if self._transfer_dialog is not None:
            self._transfer_dialog.frame.rebuild()

    def _commit_transfer(self) -> None:
        if self._transfer_plan is None:
            return
        if self._transfer_plan.overwrite_existing != self._transfer_override_model.get_value_as_bool():
            self._status = "Review the changed Override choice before committing."
            return
        if self._transfer_plan.destination_conflict and not self._transfer_plan.overwrite_existing:
            self._status = "Select Override existing opinion before committing this transfer."
            self._transfer_dialog.frame.rebuild()
            return
        if self._stage is not self._context.get_stage() or self._context.get_selection().get_selected_prim_paths() != [
            self._transfer_plan.composed_prim_path
        ]:
            self._status = "Stage or selection changed; reopen transfer preview."
            self._close_transfer()
            self._show_status()
            return
        try:
            ok, _ = omni.kit.commands.execute(
                "TransferPropertyOpinionCommand",
                stage=self._stage,
                plan=self._transfer_plan,
                context=self._context,
            )
            if not ok:
                raise RuntimeError("Kit rejected the transfer command")
            self._status = "Opinion transferred. Ctrl+Z restores both layers."
            self._close_transfer()
            self._cached_properties.pop(self._property_name, None)
            self._queue_property_updates({self._property_name})
            self._show_status()
        except Exception as exc:
            self._status = str(exc)
            if self._transfer_dialog is not None:
                self._transfer_dialog.frame.rebuild()

    def _build_transfer(self) -> None:
        """Show one exact source, destination, action and overwrite choice."""
        plan = self._transfer_plan
        source_layer = self._transfer_source_identifier
        source_spec = self._transfer_source_spec_path
        source_property_path = (
            plan.source_spec_path
            if plan is not None
            else str(Sdf.Path(source_spec).GetPrimPath().AppendProperty(self._property_name))
        )
        authored_value = "No authored value preview"
        destination_value = "<no authored opinion>"
        try:
            for opinion in self._inspect_property(self._property_name).opinions:
                if opinion.layer_identifier == source_layer and opinion.spec_path == source_property_path:
                    authored_value = opinion.value_text
                if plan is not None and (
                    opinion.layer_identifier == plan.destination_layer_identifier
                    and opinion.spec_path == plan.destination_spec_path
                ):
                    destination_value = opinion.value_text
        except ValueError:
            pass
        with ui.ZStack():
            ui.Rectangle(style={"background_color": _SURFACE})
            with ui.HStack(spacing=0):
                ui.Spacer(width=12)
                with ui.VStack(spacing=8):
                    ui.Spacer(height=8)
                    ui.Label("Review opinion transfer", style={"color": _TEXT, "font_size": 18})
                    ui.Label(
                        f"Property  {self._path}.{self._property_name}",
                        style={"color": _TEXT},
                        tooltip=f"{self._path}.{self._property_name}",
                        elided_text=True,
                    )
                    ui.Label(
                        f"Source  {_layer_name(source_layer)}  {source_property_path}",
                        style={"color": _TEXT},
                        tooltip=f"{source_layer}  {source_property_path}",
                        elided_text=True,
                    )
                    ui.Label(f"Authored value  {authored_value}", style={"color": _MUTED}, elided_text=True)
                    ui.Label(
                        f"Destination  {_layer_name(self._layer_identifier)}  {self._spec_prim_path}",
                        style={"color": _TEXT},
                        tooltip=f"{self._layer_identifier}  {self._spec_prim_path}",
                        elided_text=True,
                    )
                    ui.Label(f"Existing value  {destination_value}", style={"color": _MUTED}, elided_text=True)
                    ui.Label("Action", style={"color": _MUTED})
                    with ui.HStack(height=30, spacing=8):
                        for mode in ("move", "copy"):
                            selected = self._transfer_mode == mode
                            ui.Button(
                                mode.title() + (" (selected)" if selected else ""),
                                identifier="transfer_mode_" + mode,
                                style={"background_color": _SELECTION if selected else _HEADER},
                                clicked_fn=lambda m=mode: self._select_transfer(source_layer, source_spec, m),
                            )
                    ui.Label("Move removes the source opinion; Copy keeps it.", style={"color": _MUTED})
                    if plan is not None and plan.destination_conflict:
                        checked = self._transfer_override_model.get_value_as_bool()
                        ui.Button(
                            ("[x] " if checked else "[ ] ") + "Override existing destination opinion",
                            identifier="transfer_override_existing",
                            height=30,
                            style={"background_color": _SELECTION if checked else _HEADER},
                            clicked_fn=self._toggle_transfer_override,
                        )
                    if plan is not None:
                        ui.Label(
                            f"Mapped  {plan.source_spec_path} -> {plan.destination_spec_path}",
                            style={"color": _MUTED},
                            elided_text=True,
                        )
                    ui.Label(self._status, style={"color": _MUTED}, elided_text=True)
                    ui.Spacer()
                    with ui.HStack(height=30):
                        ui.Button("Cancel", identifier="transfer_cancel", clicked_fn=self._close_transfer)
                        self._transfer_commit_button = ui.Button(
                            "Commit " + self._transfer_mode.title(),
                            identifier="transfer_commit",
                            enabled=bool(plan and (not plan.destination_conflict or plan.overwrite_existing)),
                            clicked_fn=self._commit_transfer,
                        )
                    ui.Spacer(height=8)
                ui.Spacer(width=12)
