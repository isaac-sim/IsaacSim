# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Small, reusable Kit-native components shared by the workflow pages."""

from __future__ import annotations

import math
from collections.abc import Callable
from pathlib import Path

import omni.ui as ui
from omni.kit.property.usd.control_state_manager import ControlStateManager
from omni.kit.property.usd.usd_property_widget_builder import UsdPropertiesWidgetBuilder

from .design_tokens import (
    ACCENT,
    BG_APP,
    BG_HOVER,
    BUTTON_STYLE,
    CONTROL_HEIGHT,
    DESIGN,
    DIVIDER,
    FIELD_STYLE,
    LABEL_WIDTH,
    SPACE_INLINE,
    SPACE_XS,
    SPACE_XXS,
    STATUS_WIDTH,
    TAB_HEIGHT,
    TEXT_DISABLED,
    TEXT_FIELD,
    TEXT_MUTED,
    TEXT_PRIMARY,
    TEXT_SECONDARY,
    font_for_weight,
    text_style,
)

_CHECKBOX_HIT_STYLE = {
    "": {
        "background_color": 0x00000000,
        "border_color": 0x00000000,
        "border_width": 0,
        "color": 0x00000000,
    },
    ":checked": {
        "background_color": 0x00000000,
        "border_color": 0x00000000,
        "border_width": 0,
        "color": 0x00000000,
    },
    ":disabled": {
        "background_color": 0x00000000,
        "border_color": 0x00000000,
        "border_width": 0,
        "color": 0x00000000,
    },
}
_INACTIVE_ICON_OVERLAY = (int(BG_APP) & 0x00FFFFFF) | 0x80000000
_DISABLED_ICON_OVERLAY = (int(BG_APP) & 0x00FFFFFF) | 0xC0000000
_PROPERTY_LINK_COLOR = 0x338A8777
_DETAIL_MINIMUM = 0.01
_DETAIL_MAXIMUM = 1000.0
_ICON_DIR = Path(__file__).resolve().parents[4] / "data" / "icons"
_CHECKBOX_ICON_DIR = _ICON_DIR / "checkboxes"


class IconCheckbox:
    """Native checkbox behavior with the approved OV checkbox state assets."""

    def __init__(
        self,
        *,
        width: int,
        height: int,
        indeterminate: bool = False,
        name: str = "greenCheck",
        style: dict | None = None,
    ) -> None:
        self._enabled = True
        self._indeterminate = indeterminate
        with ui.ZStack(width=width, height=height):
            self._image = ui.Image(
                "",
                width=width,
                height=height,
                fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                pixel_aligned=True,
                opaque_for_mouse_events=False,
            )
            self._checkbox = ui.CheckBox(
                name=name,
                width=width,
                height=height,
                style=style or _CHECKBOX_HIT_STYLE,
            )
        self.model = self._checkbox.model
        self.model.add_value_changed_fn(self._on_value_changed)
        self._refresh_image()

    def _on_value_changed(self, _model: ui.AbstractValueModel) -> None:
        """Swap the state image when the checkbox is toggled."""
        self._refresh_image()

    def _refresh_image(self) -> None:
        """Show the icon for the current on, off or indeterminate state, in its disabled variant when disabled."""
        if self._indeterminate:
            state = "indeterminate"
        elif self.model.get_value_as_bool():
            state = "on"
        else:
            state = "off"
        disabled = "_disabled" if not self._enabled else ""
        self._image.source_url = (_CHECKBOX_ICON_DIR / f"checkbox_{state}{disabled}.svg").as_posix()

    @property
    def enabled(self) -> bool:
        """Whether the checkbox accepts clicks."""
        return self._enabled

    @enabled.setter
    def enabled(self, value: bool) -> None:
        """Enable or disable the checkbox and switch its icon to the matching variant."""
        self._enabled = bool(value)
        self._checkbox.enabled = self._enabled
        self._refresh_image()

    def set_tooltip(self, text: str) -> None:
        """Set the tooltip shown when the pointer rests on the checkbox.

        Args:
            text: Tooltip text.
        """
        self._checkbox.set_tooltip(text)


def semantic_gap(key: str, height: int | None = None) -> None:
    """Add the vertical gap the design assigns to one kind of spacing."""
    ui.Spacer(height=int(height if height is not None else getattr(DESIGN, key)))


def _group_label_gap() -> None:
    """Add the vertical gap between a radio group's label and its first option."""
    semantic_gap("group_label_to_options")


def _checkbox_spacers(
    slot_width: int,
    row_height: int,
    checkbox_size: int,
    horizontal_compensation: int = 2,
    vertical_compensation: int = 2,
) -> tuple[int, int, int, int]:
    """Return spacers that center Kit's painted checkbox, not only its widget."""
    horizontal = max(0, int(slot_width) - int(checkbox_size))
    vertical = max(0, int(row_height) - int(checkbox_size))
    # Kit paints a 14 px square from the top-left of its 18 px checkbox widget.
    # Shift the widget right and down by two pixels so the painted square,
    # rather than the larger widget bounds, is centered in the slot.
    left = min(
        horizontal,
        (horizontal // 2) + (horizontal_compensation if horizontal else 0),
    )
    right = horizontal - left
    top = min(
        vertical,
        (vertical // 2) + (vertical_compensation if vertical else 0),
    )
    bottom = vertical - top
    return left, right, top, bottom


def centered_checkbox(
    *,
    slot_width: int = 24,
    row_height: int = CONTROL_HEIGHT,
    checkbox_size: int = 18,
    name: str = "greenCheck",
    style: dict | None = None,
    _horizontal_compensation: int = 0,
    _vertical_compensation: int = 0,
) -> IconCheckbox:
    """Build one standard Kit checkbox with its painted box visually centered."""
    left_space, right_space, top_space, bottom_space = _checkbox_spacers(
        slot_width,
        row_height,
        checkbox_size,
        _horizontal_compensation,
        _vertical_compensation,
    )
    with ui.VStack(width=slot_width, height=row_height, spacing=0):
        ui.Spacer(height=top_space)
        with ui.HStack(width=slot_width, height=checkbox_size, spacing=0):
            ui.Spacer(width=left_space)
            checkbox = IconCheckbox(
                name=name,
                width=checkbox_size,
                height=checkbox_size,
                indeterminate=name == "greenCheck_mixed",
                style=style,
            )
            ui.Spacer(width=right_space)
        ui.Spacer(height=bottom_space)
    return checkbox


def centered_radio_button(
    *,
    radio_collection: ui.RadioCollection | None = None,
    value: int = 0,
    enabled: bool = True,
    style: dict | None = None,
    row_height: int = CONTROL_HEIGHT,
) -> ui.RadioButton:
    """Build a standard 18 px Kit radio button with explicit vertical spacers."""
    with ui.VStack(width=18, height=row_height, spacing=0):
        ui.Spacer(height=ui.Fraction(1))
        radio = ui.RadioButton(
            radio_collection=radio_collection,
            value=value,
            width=18,
            height=18,
            image_width=18,
            image_height=18,
            enabled=enabled,
            style=style,
        )
        ui.Spacer(height=ui.Fraction(1))
    return radio


def styled_label(text: str, style_name: str, *, style: dict | None = None, **kwargs) -> ui.Label:
    """Build a left-aligned label in one of the window's named text styles."""
    resolved_style = {**(style or {}), **text_style(style_name)}
    kwargs["alignment"] = ui.Alignment.LEFT_CENTER
    label_style = style_with_standard_tooltip("Label", resolved_style) if kwargs.get("tooltip") else resolved_style
    return ui.Label(text, style=label_style, **kwargs)


def _set_tooltip(widget: ui.Widget, text: str) -> None:
    """Use the native Kit tooltip without custom layout or colors."""
    widget.set_tooltip(text)


def set_standard_tooltip(widget: ui.Widget, text: str) -> None:
    """Apply the native Kit tooltip treatment."""
    _set_tooltip(widget, text)


def style_with_standard_tooltip(
    widget_type: str,
    style: dict[str, object] | None = None,
) -> dict[str, object]:
    """Convert a local widget style into a scoped style with Kit's tooltip."""
    scoped: dict[str, object] = {}
    normal: dict[str, object] = {}
    for selector, value in (style or {}).items():
        if selector == "":
            normal.update(dict(value))
        elif selector.startswith(":"):
            scoped[f"{widget_type}{selector}"] = value
        elif selector.startswith(f"{widget_type}."):
            scoped[selector] = value
        else:
            normal[selector] = value
    if normal:
        scoped[widget_type] = normal
    scoped["Tooltip"] = dict(ui.Style.get_instance().default["Tooltip"])
    return scoped


def centered_file_picker_button(
    on_pick: Callable[[], None],
    *,
    tooltip: str = "Browse files",
) -> ui.Button:
    """Build the shared file picker with measured icon centering."""
    with ui.ZStack(width=32, height=CONTROL_HEIGHT):
        hit_target = ui.Button(
            " ",
            width=32,
            height=CONTROL_HEIGHT,
            clicked_fn=on_pick,
            tooltip=tooltip,
        )
        ui.Rectangle(
            style={"background_color": BG_APP},
            opaque_for_mouse_events=False,
        )
        hover_fill = ui.Rectangle(
            style={"background_color": 0x00000000, "border_radius": 2},
            opaque_for_mouse_events=False,
        )
        with ui.VStack(width=32, height=CONTROL_HEIGHT, spacing=0):
            ui.Spacer(height=3)
            with ui.HStack(width=32, height=18, spacing=0):
                ui.Spacer(width=7)
                ui.Image(
                    (_ICON_DIR / "folder.svg").as_posix(),
                    width=18,
                    height=18,
                    fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                    pixel_aligned=True,
                    opaque_for_mouse_events=False,
                )
                ui.Spacer(width=7)
            ui.Spacer(height=3)
        hit_target.set_mouse_hovered_fn(
            lambda hovered, fill=hover_fill: setattr(
                fill,
                "style",
                {
                    "background_color": DIVIDER if hovered else 0x00000000,
                    "border_radius": 2,
                },
            )
        )
    return hit_target


class _ControlStateModel:
    """Minimal model accepted by Kit's native property control-state tile."""

    _might_be_time_varying = False

    def __init__(
        self,
        is_dirty: Callable[[], bool],
        reset: Callable[[], None],
        is_readonly: Callable[[], bool] | None = None,
    ) -> None:
        self._is_dirty = is_dirty
        self._reset = reset
        self._is_readonly = is_readonly or (lambda: False)
        self._changed_fn: Callable[[], None] | None = None
        # Third-party property-state handlers inspect this private member even
        # for non-USD models. None explicitly opts these run-spec controls out
        # of animation-curve handling while retaining Kit's native state tile.
        self._stage = None

    @property
    def control_state(self) -> int:
        """Control state Kit's state manager computes for this model, as its bit flags."""
        state, _force_refresh = ControlStateManager.get_instance().update_control_state(self)
        return state

    def refresh(self) -> None:
        """Notify the state tile that the value may have changed, so it redraws."""
        if self._changed_fn is not None:
            self._changed_fn()

    def set_on_control_state_changed_fn(self, callback: Callable[[], None]) -> None:
        """Register the callback the state tile uses to redraw itself."""
        self._changed_fn = callback

    def is_different_from_default(self) -> bool:
        """Report whether the control's value differs from its default."""
        return bool(self._is_dirty())

    def set_default(self, _component_index: int = -1) -> None:
        """Reset the control to its default value and redraw the state tile."""
        self._reset()
        self.refresh()

    def is_ambiguous(self) -> bool:
        """Report no mixed value, since the model backs a single control."""
        return False

    def is_comp_ambiguous(self, _component_index: int = -1) -> bool:
        """Report no mixed component, since the model backs a single control."""
        return False

    def get_connections(self) -> list:
        """Return no connections, since the value is not a USD attribute."""
        return []

    def is_locked(self) -> bool:
        """Report the value as unlocked."""
        return False

    def is_readonly(self) -> bool:
        """Report whether the owning control is currently read-only."""
        return bool(self._is_readonly())

    def _get_attributes(self) -> list:
        """Return no USD attributes, since the value is not stored on a stage."""
        return []

    def get_attribute_paths(self) -> list:
        """Return no attribute paths, since the value is not stored on a stage."""
        return []

    def get_current_time_code(self) -> int:
        """Return time code 0, since the value is not time-sampled."""
        return 0


def _status_tile(
    is_dirty: Callable[[], bool],
    reset: Callable[[], None],
    is_readonly: Callable[[], bool] | None = None,
) -> _ControlStateModel:
    """Build Kit's property state tile, centered in the status column, and return the model that drives it.

    Args:
        is_dirty: Returns True when the control's value differs from its default.
        reset: Restores the control's default value; called when the tile is clicked.
        is_readonly: Returns True while the control cannot be edited. Omit for an always-editable control.

    Returns:
        The model backing the tile. Call its ``refresh()`` after the control's value changes.
    """
    model = _ControlStateModel(is_dirty, reset, is_readonly)
    with ui.VStack(width=STATUS_WIDTH, height=CONTROL_HEIGHT, spacing=0):
        ui.Spacer(height=ui.Fraction(1))
        with ui.HStack(height=18, spacing=0):
            ui.Spacer(width=ui.Fraction(1))
            UsdPropertiesWidgetBuilder.create_control_state(model=model)
            ui.Spacer(width=ui.Fraction(1))
        ui.Spacer(height=ui.Fraction(1))
    return model


def property_status_tile(
    is_dirty: Callable[[], bool],
    reset: Callable[[], None],
    is_readonly: Callable[[], bool] | None = None,
) -> _ControlStateModel:
    """Expose Kit's native property state/reset tile to the workflow pages."""
    return _status_tile(is_dirty, reset, is_readonly)


def _status_connector() -> None:
    """Draw Kit's standard value-to-control-state connector."""
    with ui.VStack(width=ui.Fraction(1), height=CONTROL_HEIGHT, spacing=0):
        ui.Spacer(height=ui.Fraction(1))
        ui.Line(height=1, style={"color": _PROPERTY_LINK_COLOR})
        ui.Spacer(height=ui.Fraction(1))


def section_header(title: str, *, large: bool = False, divider: bool = True) -> None:
    """Build an always-open section title with the shared inline divider gap."""
    height = 26 if large else 22
    font_size = DESIGN.section_size if large else DESIGN.subsection_size
    font = font_for_weight(DESIGN.section_weight if large else DESIGN.subsection_weight)
    with ui.HStack(height=height, spacing=SPACE_INLINE):
        styled_label(
            title,
            "Section Heading" if large else "Subsection Heading",
            width=0,
            alignment=ui.Alignment.LEFT_CENTER,
            style={
                "color": TEXT_PRIMARY,
                "font_size": font_size,
                "font": font,
            },
        )
        if divider:
            with ui.VStack():
                ui.Spacer()
                ui.Line(height=1, style={"color": DIVIDER})
                ui.Spacer()


class StringProperty:
    """String field with a native Kit state tile and optional stage picker.

    ``value`` is the text shown; ``default`` is what the state tile compares with and resets to,
    and is ``value`` when omitted.
    """

    def __init__(
        self,
        label: str,
        value: str,
        *,
        tooltip: str,
        on_changed: Callable[[str], None],
        on_end_edit: Callable[[str], None] | None = None,
        on_pick: Callable[[], None] | None = None,
        picker_kind: str = "stage",
        default: str | None = None,
    ) -> None:
        self.default = str(value if default is None else default)
        self.on_changed = on_changed
        self.on_end_edit = on_end_edit
        self.editing = False
        with ui.HStack(
            height=CONTROL_HEIGHT,
            spacing=0,
        ):
            property_label = styled_label(
                label,
                "Body / Feature / Option / Value",
                width=LABEL_WIDTH,
                alignment=ui.Alignment.LEFT_CENTER,
                tooltip=tooltip,
                style={
                    "color": TEXT_SECONDARY,
                    "font_size": DESIGN.body_size,
                    "font": font_for_weight(DESIGN.body_weight),
                },
            )
            _set_tooltip(property_label, tooltip)
            self.field = ui.StringField(
                width=ui.Fraction(1),
                height=CONTROL_HEIGHT,
                style=FIELD_STYLE,
            )
            self.field.model.set_value(str(value))
            if on_pick is not None:
                ui.Spacer(width=SPACE_XXS)
                if picker_kind == "file":
                    picker_button = centered_file_picker_button(
                        on_pick,
                        tooltip="Browse files",
                    )
                else:
                    picker_button = ui.Button(
                        "...",
                        width=32,
                        height=CONTROL_HEIGHT,
                        clicked_fn=on_pick,
                        style=style_with_standard_tooltip(
                            "Button",
                            BUTTON_STYLE,
                        ),
                    )
                    set_standard_tooltip(picker_button, "Select from stage")
            ui.Spacer(width=SPACE_XS)
            self.status = _status_tile(
                lambda: self.value != self.default,
                lambda: self.set_value(self.default),
            )
        self.field.model.add_value_changed_fn(self._changed)
        self.field.model.add_begin_edit_fn(self._begin_edit)
        self.field.model.add_end_edit_fn(self._end_edit)
        self.status.refresh()

    @property
    def value(self) -> str:
        """Text currently in the field."""
        return self.field.model.get_value_as_string()

    def _begin_edit(self, _model: object) -> None:
        """Mark the field as being typed in, so its text is not judged before the edit ends."""
        self.editing = True

    def _end_edit(self, model: object) -> None:
        """Tell a caller that waits for a complete value that the edit ended."""
        self.editing = False
        if self.on_end_edit is not None:
            self.on_end_edit(model.get_value_as_string())

    def set_value(self, value: str) -> None:
        """Replace the field text, which notifies ``on_changed``.

        Args:
            value: New text.
        """
        self.field.model.set_value(str(value))

    def _changed(self, model: object) -> None:
        """Update the state tile and pass the new text to ``on_changed``."""
        self.status.refresh()
        self.on_changed(model.get_value_as_string())


class ComboProperty:
    """Combo box with a native Kit state tile.

    ``index`` is the option shown; ``default_index`` is what the state tile compares with and
    resets to, and is ``index`` when omitted.
    """

    def __init__(
        self,
        label: str,
        options: tuple[str, ...],
        index: int,
        *,
        tooltip: str,
        on_changed: Callable[[str], None],
        identifier: str = "",
        default_index: int | None = None,
    ) -> None:
        self.options = options
        self.default_index = int(index if default_index is None else default_index)
        self.on_changed = on_changed
        with ui.HStack(
            height=CONTROL_HEIGHT,
            spacing=0,
        ):
            property_label = styled_label(
                label,
                "Body / Feature / Option / Value",
                width=LABEL_WIDTH,
                alignment=ui.Alignment.LEFT_CENTER,
                tooltip=tooltip,
                style={
                    "color": TEXT_FIELD,
                    "font_size": DESIGN.body_size,
                    "font": font_for_weight(DESIGN.body_weight),
                },
            )
            _set_tooltip(property_label, tooltip)
            self.combo = ui.ComboBox(
                int(index),
                *options,
                width=ui.Fraction(1),
                height=CONTROL_HEIGHT,
                identifier=identifier,
                style=FIELD_STYLE,
            )
            ui.Spacer(width=SPACE_XS)
            self.status = _status_tile(
                lambda: self.index != self.default_index,
                lambda: self.set_index(self.default_index),
            )
        self.combo.model.add_item_changed_fn(self._changed)
        self.status.refresh()

    @property
    def index(self) -> int:
        """Index of the selected option."""
        return int(self.combo.model.get_item_value_model().as_int)

    def set_index(self, index: int) -> None:
        """Select an option, which notifies ``on_changed``.

        Args:
            index: Index into ``options``.
        """
        self.combo.model.get_item_value_model().set_value(int(index))

    def _changed(self, model: object, _item: object) -> None:
        """Update the state tile and pass the selected option's text to ``on_changed``."""
        self.status.refresh()
        self.on_changed(self.options[int(model.get_item_value_model().as_int)])


class IntProperty:
    """Integer drag field with the same native Kit state tile as other properties.

    ``value`` is the number shown; ``default`` is what the state tile compares with and resets
    to, and is ``value`` when omitted.
    """

    def __init__(
        self,
        label: str,
        value: int,
        *,
        minimum: int,
        maximum: int,
        tooltip: str,
        on_changed: Callable[[int], None],
        default: int | None = None,
    ) -> None:
        self.minimum = int(minimum)
        self.maximum = int(maximum)
        self.default = min(max(int(value if default is None else default), self.minimum), self.maximum)
        self.on_changed = on_changed
        with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
            property_label = styled_label(
                label,
                "Body / Feature / Option / Value",
                width=LABEL_WIDTH,
                alignment=ui.Alignment.LEFT_CENTER,
                tooltip=tooltip,
                style={
                    "color": TEXT_SECONDARY,
                    "font_size": DESIGN.body_size,
                    "font": font_for_weight(DESIGN.body_weight),
                },
            )
            _set_tooltip(property_label, tooltip)
            self.field = ui.IntDrag(
                width=ui.Fraction(1),
                height=CONTROL_HEIGHT,
                min=self.minimum,
                max=self.maximum,
                style=FIELD_STYLE,
            )
            self.field.model.set_value(min(max(int(value), self.minimum), self.maximum))
            ui.Spacer(width=SPACE_XS)
            self.status = _status_tile(
                lambda: self.value != self.default,
                lambda: self.set_value(self.default),
            )
        self.field.model.add_value_changed_fn(self._changed)
        self.status.refresh()

    @property
    def value(self) -> int:
        """Integer currently in the field."""
        return self.field.model.get_value_as_int()

    def set_value(self, value: int) -> None:
        """Set the field value, clamped to the minimum and maximum.

        Args:
            value: New value.
        """
        self.field.model.set_value(min(max(int(value), self.minimum), self.maximum))

    def _changed(self, model: object) -> None:
        """Clamp an out-of-range entry back into bounds, otherwise update the state tile and notify ``on_changed``."""
        bounded = min(
            max(model.get_value_as_int(), self.minimum),
            self.maximum,
        )
        if bounded != model.get_value_as_int():
            model.set_value(bounded)
            return
        self.status.refresh()
        self.on_changed(bounded)


class FloatProperty:
    """Standard Kit float field with the shared property alignment and state tile.

    ``value`` is the number shown; ``default`` is what the state tile compares with and resets
    to, and is ``value`` when omitted.
    """

    def __init__(
        self,
        label: str,
        value: float,
        *,
        tooltip: str,
        on_changed: Callable[[float], None],
        default: float | None = None,
    ) -> None:
        self.default = float(value if default is None else default)
        self.on_changed = on_changed
        with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
            property_label = styled_label(
                label,
                "Body / Feature / Option / Value",
                width=LABEL_WIDTH,
                alignment=ui.Alignment.LEFT_CENTER,
                tooltip=tooltip,
                style={
                    "color": TEXT_SECONDARY,
                    "font_size": DESIGN.body_size,
                    "font": font_for_weight(DESIGN.body_weight),
                },
            )
            _set_tooltip(property_label, tooltip)
            self.field = ui.FloatField(
                width=ui.Fraction(1),
                height=CONTROL_HEIGHT,
                style=FIELD_STYLE,
            )
            self.field.model.set_value(float(value))
            ui.Spacer(width=SPACE_XS)
            self.status = _status_tile(
                lambda: self.value != self.default,
                lambda: self.set_value(self.default),
            )
        self.field.model.add_value_changed_fn(self._changed)
        self.status.refresh()

    @property
    def value(self) -> float:
        """Number currently in the field."""
        return self.field.model.get_value_as_float()

    def set_value(self, value: float) -> None:
        """Set the field value, which notifies ``on_changed``.

        Args:
            value: New value.
        """
        self.field.model.set_value(float(value))

    def _changed(self, model: object) -> None:
        """Update the state tile and pass the new number to ``on_changed``."""
        self.status.refresh()
        self.on_changed(model.get_value_as_float())


class CheckProperty:
    """Standard Kit checkbox with a native Kit state tile.

    ``value`` is the state shown; ``default`` is what the state tile compares with and resets
    to, and is ``value`` when omitted.
    """

    def __init__(
        self,
        label: str,
        value: bool,
        *,
        tooltip: str,
        on_changed: Callable[[bool], None],
        nested: bool = False,
        label_width: int = LABEL_WIDTH,
        default: bool | None = None,
    ) -> None:
        self.default = bool(value if default is None else default)
        self.on_changed = on_changed
        self._enabled = True
        with ui.HStack(
            height=CONTROL_HEIGHT,
            spacing=0,
        ):
            label_style = {
                "": {
                    "color": TEXT_FIELD,
                    "font_size": DESIGN.body_size,
                    "font": font_for_weight(DESIGN.body_weight),
                },
                ":disabled": {
                    "color": TEXT_MUTED,
                    "font_size": DESIGN.body_size,
                    "font": font_for_weight(DESIGN.body_weight),
                },
            }
            if nested:
                # Align the dependent checkbox with the option-label column:
                # one 24 px radio slot plus the standard 8 px inline gap.
                ui.Spacer(width=label_width + 24 + SPACE_XS)
            else:
                self.label = styled_label(
                    label,
                    "Body / Feature / Option / Value",
                    width=label_width,
                    alignment=ui.Alignment.LEFT_CENTER,
                    tooltip=tooltip,
                    style=label_style,
                )
                _set_tooltip(self.label, tooltip)
            checkbox_slot_width = 24
            self.checkbox = centered_checkbox(slot_width=checkbox_slot_width)
            self.checkbox.model.set_value(bool(value))
            if nested:
                ui.Spacer(width=SPACE_XS)
                self.label = styled_label(
                    label,
                    "Body / Feature / Option / Value",
                    width=0,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style=label_style,
                )
            ui.Spacer(width=SPACE_XS)
            _status_connector()
            ui.Spacer(width=5)
            self.status = _status_tile(
                lambda: self.value != self.default,
                lambda: self.set_value(self.default),
            )
        self.checkbox.model.add_value_changed_fn(self._changed)
        self.status.refresh()

    @property
    def value(self) -> bool:
        """Whether the checkbox is checked."""
        return self.checkbox.model.get_value_as_bool()

    def set_value(self, value: bool) -> None:
        """Check or uncheck the checkbox, which notifies ``on_changed``.

        Args:
            value: True to check the box.
        """
        self.checkbox.model.set_value(bool(value))

    def set_enabled(self, enabled: bool) -> None:
        """Enable or disable the label and checkbox together.

        Args:
            enabled: True to let the user toggle the checkbox.
        """
        self._enabled = bool(enabled)
        self.label.enabled = self._enabled
        self.checkbox.enabled = self._enabled
        self.status.refresh()

    def _changed(self, model: object) -> None:
        """Update the state tile and pass the new checked state to ``on_changed``."""
        self.status.refresh()
        self.on_changed(model.get_value_as_bool())


class RadioProperty:
    """Vertical radio set sized consistently with Kit checkboxes.

    ``index`` is the option selected; ``default_index`` is what the state tile compares with and
    resets to, and is ``index`` when omitted.
    """

    def __init__(
        self,
        label: str,
        options: tuple[str, ...],
        index: int,
        *,
        tooltip: str,
        on_changed: Callable[[int], None],
        detail_index: int | None = None,
        detail_default: float = 1.0,
        detail_unit: str = "",
        on_detail_changed: Callable[[float], None] | None = None,
        disabled_indices: tuple[int, ...] = (),
        default_index: int | None = None,
    ) -> None:
        self.options = options
        # The option loop below reuses the name ``index``.
        initial_index = int(index)
        self.default_index = initial_index if default_index is None else int(default_index)
        self.detail_index = detail_index
        self.detail_default = min(
            max(float(detail_default), _DETAIL_MINIMUM),
            _DETAIL_MAXIMUM,
        )
        self._detail_value = self.detail_default
        self.on_changed = on_changed
        self.on_detail_changed = on_detail_changed
        self.detail = None
        self.detail_unit_label = None
        radio_icon_dir = Path(__file__).resolve().parents[4] / "icons"
        radio_style = {
            "": {"background_color": 0x0, "padding": 0},
            ":checked": {"background_color": 0x0, "padding": 0},
            ":hovered": {"background_color": 0x0, "padding": 0},
            "RadioButton.Image": {"image_url": str(radio_icon_dir / "radio_off.svg")},
            "RadioButton.Image:hovered": {"image_url": str(radio_icon_dir / "radio_off.svg")},
            "RadioButton.Image:checked": {"image_url": str(radio_icon_dir / "radio_on.svg")},
            "RadioButton.Image:disabled": {
                "image_url": str(radio_icon_dir / "radio_off.svg"),
                "color": TEXT_DISABLED,
            },
        }
        height = CONTROL_HEIGHT * len(options) + DESIGN.radio_option_to_option * max(0, len(options) - 1)
        with ui.HStack(
            height=height,
            spacing=0,
        ):
            with ui.VStack(width=LABEL_WIDTH, height=height, spacing=0):
                property_label = styled_label(
                    label,
                    "Body / Feature / Option / Value",
                    width=LABEL_WIDTH,
                    height=CONTROL_HEIGHT,
                    alignment=ui.Alignment.LEFT_CENTER,
                    tooltip=tooltip,
                    style={
                        "color": TEXT_SECONDARY,
                        "font_size": DESIGN.body_size,
                        "font": font_for_weight(DESIGN.body_weight),
                    },
                )
                _set_tooltip(property_label, tooltip)
                ui.Spacer(height=ui.Fraction(1))
            self.collection = ui.RadioCollection()
            with ui.VStack(width=0, spacing=0):
                for index, option in enumerate(options):
                    if index:
                        semantic_gap("radio_option_to_option")
                    with ui.HStack(width=0, height=CONTROL_HEIGHT, spacing=0):
                        centered_radio_button(
                            radio_collection=self.collection,
                            value=index,
                            enabled=index not in disabled_indices,
                            style=radio_style,
                        )
                        ui.Spacer(width=SPACE_XS)
                        option_label = styled_label(
                            option,
                            "Body / Feature / Option / Value",
                            width=0,
                            height=CONTROL_HEIGHT,
                            alignment=ui.Alignment.LEFT_CENTER,
                            style={
                                "": {
                                    "color": TEXT_FIELD,
                                    "font_size": DESIGN.body_size,
                                    "font": font_for_weight(DESIGN.body_weight),
                                },
                                ":disabled": {
                                    "color": TEXT_MUTED,
                                    "font_size": DESIGN.body_size,
                                    "font": font_for_weight(DESIGN.body_weight),
                                },
                            },
                        )
                        option_label.enabled = index not in disabled_indices
                        option_label.set_mouse_pressed_fn(
                            lambda _x, _y, button, _modifier, index=index: (
                                self.collection.model.set_value(index)
                                if button == 0 and index not in disabled_indices
                                else None
                            )
                        )
                        if index == detail_index:
                            ui.Spacer(width=SPACE_XS)
                            self.detail = ui.FloatDrag(
                                width=75,
                                height=CONTROL_HEIGHT,
                                min=_DETAIL_MINIMUM,
                                max=_DETAIL_MAXIMUM,
                                style=FIELD_STYLE,
                            )
                            self.detail.model.set_value(self.detail_default)
                            ui.Spacer(width=SPACE_XXS)
                            self.detail_unit_label = ui.Label(
                                detail_unit,
                                width=20,
                                alignment=ui.Alignment.CENTER,
                                style={
                                    "": {
                                        "color": TEXT_SECONDARY,
                                        "font_size": DESIGN.body_size,
                                        "font": font_for_weight(DESIGN.body_weight),
                                    },
                                    ":disabled": {
                                        "color": TEXT_MUTED,
                                        "font_size": DESIGN.body_size,
                                        "font": font_for_weight(DESIGN.body_weight),
                                    },
                                },
                            )
            ui.Spacer(width=SPACE_XS)
            _status_connector()
            ui.Spacer(width=5)
            self.status = _status_tile(
                lambda: self.index != self.default_index,
                lambda: self.set_index(self.default_index),
            )
            self.collection.model.set_value(initial_index)
        self.collection.model.add_value_changed_fn(self._changed)
        if self.detail is not None:
            self.detail.model.add_value_changed_fn(self._detail_changed)
        self._refresh()

    @property
    def index(self) -> int:
        """Index of the selected option."""
        return int(self.collection.model.as_int)

    def set_index(self, index: int) -> None:
        """Select an option, which notifies ``on_changed``.

        Args:
            index: Index into ``options``.
        """
        self.collection.model.set_value(int(index))

    def _refresh(self) -> None:
        """Update the state tile and enable the detail field only while its option is selected."""
        self.status.refresh()
        if self.detail is not None:
            enabled = self.index == self.detail_index
            self.detail.enabled = enabled
            if self.detail_unit_label is not None:
                self.detail_unit_label.enabled = enabled

    def _changed(self, model: object) -> None:
        """Refresh the dependent widgets and pass the selected index to ``on_changed``."""
        self._refresh()
        self.on_changed(int(model.as_int))

    def _detail_changed(self, model: object) -> None:
        """Pass an in-range detail value to ``on_detail_changed``, or restore the last accepted one."""
        if self.on_detail_changed is not None:
            value = model.get_value_as_float()
            if not math.isfinite(value) or value < _DETAIL_MINIMUM or value > _DETAIL_MAXIMUM:
                model.set_value(self._detail_value)
                return
            self._detail_value = value
            self.on_detail_changed(value)


class RadioGroup:
    """Compact label-above radio group for horizontal property clusters.

    ``index`` is the option selected; ``default_index`` is what the state tile compares with and
    resets to, and is ``index`` when omitted.
    """

    def __init__(
        self,
        label: str,
        options: tuple[str, ...],
        index: int,
        *,
        tooltip: str,
        on_changed: Callable[[int], None],
        width: object,
        detail_index: int | None = None,
        detail_default: float = 1.0,
        detail_unit: str = "",
        on_detail_changed: Callable[[float], None] | None = None,
        default_index: int | None = None,
    ) -> None:
        self.options = options
        # The option loop below reuses the name ``index``.
        initial_index = int(index)
        self.default_index = initial_index if default_index is None else int(default_index)
        self.detail_index = detail_index
        self.detail_default = min(
            max(float(detail_default), _DETAIL_MINIMUM),
            _DETAIL_MAXIMUM,
        )
        self._detail_value = self.detail_default
        self.detail = None
        self.detail_unit_label = None
        self.on_changed = on_changed
        self.on_detail_changed = on_detail_changed
        radio_icon_dir = Path(__file__).resolve().parents[4] / "icons"
        radio_style = {
            "": {"background_color": 0x0, "padding": 0},
            ":checked": {"background_color": 0x0, "padding": 0},
            ":hovered": {"background_color": 0x0, "padding": 0},
            "RadioButton.Image": {"image_url": str(radio_icon_dir / "radio_off.svg")},
            "RadioButton.Image:hovered": {"image_url": str(radio_icon_dir / "radio_off.svg")},
            "RadioButton.Image:checked": {"image_url": str(radio_icon_dir / "radio_on.svg")},
        }
        with ui.VStack(
            width=width,
            spacing=0,
        ):
            group_label = styled_label(
                label,
                "Body / Feature / Option / Value",
                height=18,
                alignment=ui.Alignment.LEFT_CENTER,
                tooltip=tooltip,
                style={
                    "color": TEXT_SECONDARY,
                    "font_size": DESIGN.body_size,
                    "font": font_for_weight(DESIGN.body_weight),
                },
            )
            _set_tooltip(group_label, tooltip)
            _group_label_gap()
            self.collection = ui.RadioCollection()
            options_height = CONTROL_HEIGHT * len(options) + DESIGN.radio_option_to_option * max(0, len(options) - 1)
            with ui.HStack(height=options_height, spacing=0):
                with ui.VStack(width=0, spacing=0):
                    for index, option in enumerate(options):
                        if index:
                            semantic_gap("radio_option_to_option")
                        with ui.HStack(width=0, height=CONTROL_HEIGHT, spacing=0):
                            centered_radio_button(
                                radio_collection=self.collection,
                                value=index,
                                style=radio_style,
                            )
                            ui.Spacer(width=SPACE_XS)
                            styled_label(
                                option,
                                "Body / Feature / Option / Value",
                                width=0,
                                height=CONTROL_HEIGHT,
                                alignment=ui.Alignment.LEFT_CENTER,
                                style={
                                    "color": TEXT_FIELD,
                                    "font_size": DESIGN.body_size,
                                    "font": font_for_weight(DESIGN.body_weight),
                                },
                            )
                            if index == detail_index:
                                ui.Spacer(width=SPACE_XS)
                                self.detail = ui.FloatDrag(
                                    width=75,
                                    height=CONTROL_HEIGHT,
                                    min=_DETAIL_MINIMUM,
                                    max=_DETAIL_MAXIMUM,
                                    style=FIELD_STYLE,
                                )
                                self.detail.model.set_value(self.detail_default)
                                ui.Spacer(width=SPACE_XXS)
                                self.detail_unit_label = ui.Label(
                                    detail_unit,
                                    width=20,
                                    alignment=ui.Alignment.CENTER,
                                    style={
                                        "": {
                                            "color": TEXT_SECONDARY,
                                            "font_size": DESIGN.body_size,
                                            "font": font_for_weight(DESIGN.body_weight),
                                        },
                                        ":disabled": {
                                            "color": TEXT_MUTED,
                                            "font_size": DESIGN.body_size,
                                            "font": font_for_weight(DESIGN.body_weight),
                                        },
                                    },
                                )
                ui.Spacer(width=SPACE_XS)
                _status_connector()
                ui.Spacer(width=5)
                self.status = _status_tile(
                    lambda: self.index != self.default_index,
                    lambda: self.set_index(self.default_index),
                )
            self.collection.model.set_value(initial_index)
        self.collection.model.add_value_changed_fn(self._changed)
        if self.detail is not None:
            self.detail.model.add_value_changed_fn(self._detail_changed)
        self._refresh()

    @property
    def index(self) -> int:
        """Index of the selected option."""
        return int(self.collection.model.as_int)

    def set_index(self, index: int) -> None:
        """Select an option, which notifies ``on_changed``.

        Args:
            index: Index into ``options``.
        """
        self.collection.model.set_value(int(index))

    def _refresh(self) -> None:
        """Update the state tile and enable the detail field only while its option is selected."""
        self.status.refresh()
        if self.detail is not None:
            enabled = self.index == self.detail_index
            self.detail.enabled = enabled
            if self.detail_unit_label is not None:
                self.detail_unit_label.enabled = enabled

    def _changed(self, model: object) -> None:
        """Refresh the dependent widgets and pass the selected index to ``on_changed``."""
        self._refresh()
        self.on_changed(int(model.as_int))

    def _detail_changed(self, model: object) -> None:
        """Pass an in-range detail value to ``on_detail_changed``, or restore the last accepted one."""
        if self.on_detail_changed is not None:
            value = model.get_value_as_float()
            if not math.isfinite(value) or value < _DETAIL_MINIMUM or value > _DETAIL_MAXIMUM:
                model.set_value(self._detail_value)
                return
            self._detail_value = value
            self.on_detail_changed(value)


class StepTab:
    """Responsive workflow tab backed by one shared selection model."""

    def __init__(
        self,
        label: str,
        *,
        icon_path: str,
        selected: bool,
        enabled: bool,
        width: object,
        collection: ui.RadioCollection,
        value: int,
    ) -> None:
        text = TEXT_PRIMARY if selected else (TEXT_SECONDARY if enabled else TEXT_DISABLED)
        style = {
            "": {
                "background_color": 0x00000000,
                "padding": 0,
                "border_width": 0,
            },
            ":hovered": {
                "background_color": BG_HOVER if enabled else 0x00000000,
                "padding": 0,
                "border_width": 0,
            },
            ":disabled": {"background_color": 0x00000000, "padding": 0, "border_width": 0},
            "Button.Label": {"color": 0x00000000},
            "Button.Label:disabled": {"color": 0x00000000},
        }
        with ui.ZStack(width=width, height=TAB_HEIGHT):
            self.control = ui.Button(
                label,
                width=width,
                height=TAB_HEIGHT,
                enabled=enabled,
                clicked_fn=lambda: collection.model.set_value(value),
                style=style,
            )
            with ui.VStack(spacing=0):
                ui.Spacer(height=ui.Fraction(1))
                with ui.HStack(height=24, spacing=8):
                    ui.Spacer(width=ui.Fraction(1))
                    with ui.ZStack(width=24, height=24):
                        ui.Image(
                            icon_path,
                            width=24,
                            height=24,
                            fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                            opaque_for_mouse_events=False,
                        )
                        if not selected:
                            ui.Rectangle(
                                opaque_for_mouse_events=False,
                                style={
                                    "background_color": (_INACTIVE_ICON_OVERLAY if enabled else _DISABLED_ICON_OVERLAY)
                                },
                            )
                    styled_label(
                        label,
                        "Tab Label",
                        width=0,
                        height=24,
                        alignment=ui.Alignment.LEFT_CENTER,
                        opaque_for_mouse_events=False,
                        style={
                            "color": (text if enabled else TEXT_DISABLED),
                            "font_size": DESIGN.tab_size,
                            "font": font_for_weight(DESIGN.tab_weight),
                        },
                    )
                    ui.Spacer(width=ui.Fraction(1))
                ui.Spacer(height=ui.Fraction(1))
            with ui.VStack(spacing=0):
                ui.Spacer(height=ui.Fraction(1))
                ui.Line(
                    height=2 if selected else 1,
                    style={"color": ACCENT if selected else (DIVIDER if enabled else TEXT_DISABLED)},
                )
