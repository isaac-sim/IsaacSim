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

"""Shared UI constants and helper functions for teleop panels."""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass

import omni.ui as ui
import omni.usd
from omni.kit.viewport.menubar.core import ResetButton as KitResetButton
from omni.kit.viewport.menubar.core import ResetHelper
from omni.kit.viewport.menubar.core.style import VIEWPORT_MENUBAR_STYLE
from omni.kit.window.property.templates import LABEL_WIDTH

# Color constants (0xAABBGGRR for omni.ui)
CLR_GREEN = 0xFF66AA66
CLR_RED = 0xFF6666CC
CLR_YELLOW = 0xFF44CCEE
CLR_DIM = 0xFF888888

# Name of the main Teleop window, shared by the extension and every view that opens it.
TELEOP_WINDOW_NAME = "Teleop"

# Layout constants (pixels) — single source of truth for all panels
INDENT = 10
ROW_SPACING = 5
ROW_HEIGHT = 22
STATUS_HEIGHT = 16
SECTION_SPACING = 8
OFFSET_AXIS_LABEL_WIDTH = 18
OFFSET_FIELD_WIDTH = 70

NAV_BUTTON_STYLE = {
    "": {"background_color": 0xFF2B2927, "border_radius": 3, "padding": 5},
    ":hovered": {"background_color": 0xFF77746A},
    ":selected": {"background_color": 0xFF8A8777},
    "Button.Label": {"color": 0xFFBDBDBD, "font_size": 13},
    "Button.Label:selected": {"color": 0xFFFFFFFF},
}

GLYPHS = {
    "plus": ui.get_custom_glyph_code("${glyphs}/plus.svg"),
    "delete": ui.get_custom_glyph_code("${glyphs}/menu_delete.svg"),
    "open_folder": ui.get_custom_glyph_code("${glyphs}/folder_open.svg"),
}

# Snap bipolar manual thumbsticks to zero when dragged within this band of center.
MANUAL_SLIDER_ZERO_SNAP_THRESHOLD = 0.05


# =========================================================================
# Field helpers
# =========================================================================


def get_single_selected_prim_path() -> tuple[str | None, str]:
    """Return the one prim selected in the stage, or why there is not exactly one.

    Returns:
        ``(path, "")`` for exactly one selected prim, otherwise ``(None, message)`` with a
        user-facing reason.
    """
    selection = omni.usd.get_context().get_selection()
    paths = selection.get_selected_prim_paths()
    if len(paths) != 1:
        return None, "Select exactly one prim in the Stage window."
    return paths[0], ""


def set_status(
    label: ui.Label | None,
    text: str,
    color: int = CLR_DIM,
    source: str = "",
    emit_terminal: bool = False,
    side: str | None = None,
) -> None:
    """Set a status label's text and color, and optionally prints the change to terminal.

    Always refreshes the color, so a changed severity is shown even for identical text, but skips the
    text update and terminal message when the label already shows the same text. When
    ``side`` is provided, the terminal message is tagged ``[Teleop][Source][Side]``
    (e.g. ``[Teleop][Floating][Left] Active``) so per-side logs can be
    distinguished at a glance.

    Args:
        label: Label widget to update.
        text: Status text to display.
        color: Label text color.
        source: Optional terminal log source tag.
        emit_terminal: Whether to print the status change to the terminal.
        side: Optional controller side for terminal log tagging.
    """
    if label:
        label.style = {"color": color}
        if label.text == text:
            return
        label.text = text
    if text and emit_terminal:
        tag = f"[{source}]" if source else ""
        side_tag = f"[{side.capitalize()}]" if side else ""
        print(f"[Teleop]{tag}{side_tag} {text}")


@dataclass(frozen=True)
class VerdictStyle:
    """How one name from an ordered runtime constant is presented.

    Args:
        text: Word shown in place of the raw runtime name.
        color: Label color for that word.
    """

    text: str
    color: int


class VerdictRow:
    r"""A ``verdict - evidence`` row driven by an ordered runtime constant.

    The IK panel uses this row to show a name from ``ARM_MOVE_STATUSES`` and
    the measured evidence behind it. Styles define the wording and color for
    each live tracking verdict.

    Every name in `order` has to carry a style, so extending a runtime constant
    fails loudly here rather than rendering a name the panel has no colour or
    wording for.

    Args:
        order: Runtime constant naming every verdict this row can show.
        styles: Presentation per name in `order`.
        label: Row label shown ahead of the verdict.
        label_width: Width of the row label in pixels.
        verdict_width: Width of the verdict word in pixels.

    Raises:
        ValueError: If a name in `order` has no style.
    """

    def __init__(
        self,
        order: Sequence[str],
        styles: Mapping[str, VerdictStyle],
        *,
        label: str,
        label_width: int = 55,
        verdict_width: int = 84,
    ) -> None:
        missing = [name for name in order if name not in styles]
        if missing:
            raise ValueError(
                f"No display style for {missing} from the runtime constant {tuple(order)}. Add one entry per "
                "name so a verdict is never shown without wording and a colour."
            )
        self._order = tuple(order)
        self._styles = dict(styles)
        self._label = label
        self._label_width = label_width
        self._verdict_width = verdict_width
        self._verdict: ui.Label | None = None
        self._evidence: ui.Label | None = None
        self._row: ui.HStack | None = None
        self._displayed: tuple[str, str, str] | None = None

    @property
    def order(self) -> tuple[str, ...]:
        """Return the runtime constant this row renders.

        Returns:
            Names in the order the runtime reports them, most upstream first.
        """
        return self._order

    def build(self) -> None:
        """Create the row widgets in the enclosing layout."""
        self._displayed = None
        self._row = ui.HStack(spacing=ROW_SPACING, height=STATUS_HEIGHT)
        with self._row:
            ui.Spacer(width=INDENT)
            ui.Label(self._label, width=self._label_width, style={"color": CLR_DIM})
            self._verdict = ui.Label("", width=self._verdict_width, style={"color": CLR_DIM})
            self._evidence = ui.Label("", style={"color": CLR_DIM}, word_wrap=True)

    def show(self, name: str, evidence: str, tooltip: str = "") -> None:
        """Display one verdict and the evidence behind it.

        Args:
            name: Verdict name, which has to appear in the row's `order`.
            evidence: One-line evidence naming the number behind the verdict.
            tooltip: Full diagnostics, shown on hover.

        Raises:
            KeyError: If `name` is not one of the row's verdicts.
        """
        style = self._styles[name]
        displayed = (name, evidence, tooltip)
        if displayed == self._displayed:
            return
        if self._verdict:
            self._verdict.text = style.text
            self._verdict.style = {"color": style.color}
            self._verdict.tooltip = tooltip
        if self._evidence:
            self._evidence.text = evidence
            self._evidence.tooltip = tooltip
        self._displayed = displayed

    def clear(self) -> None:
        """Blank the row, for an arm that is not being driven."""
        self._displayed = None
        for widget in (self._verdict, self._evidence):
            if widget:
                widget.text = ""
                widget.style = {"color": CLR_DIM}
                widget.tooltip = ""

    def set_visible(self, visible: bool) -> None:
        """Show or hide the whole row.

        Args:
            visible: Whether the row is shown.
        """
        if self._row:
            self._row.visible = visible


def build_prim_path_row(
    label: str,
    tooltip: str = "",
    on_apply_clicked: Callable | None = None,
    apply_label: str = "Apply",
    apply_tooltip: str = "Validate and apply this prim path",
    reset_value: str | None = None,
    reset_tooltip: str = "",
    reset_identifier: str = "",
    buttons_out: dict | None = None,
    label_width: int = LABEL_WIDTH,
    labels_out: list[ui.Label] | None = None,
) -> ui.StringField:
    """Create a prim path row with selection, clear, reset, and optional apply actions.

    Args:
        label: Text for the row label widget.
        tooltip: Tooltip shown on the label widget.
        on_apply_clicked: Optional callback invoked when the Apply button is clicked.
        apply_label: Button label for the apply action.
        apply_tooltip: Tooltip for the apply button.
        reset_value: Optional default path restored by a reset indicator.
        reset_tooltip: Tooltip for the reset indicator.
        reset_identifier: Optional reset indicator identifier for UI automation.
        buttons_out: If provided, populated with ``"plus"``, ``"delete"``,
            ``"reset"``, and ``"apply"`` keys referencing the created widgets.
        label_width: Width for the label widget in pixels.
        labels_out: If provided, append the row label for contextual guidance updates.

    Returns:
        String field containing the prim path.
    """
    with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
        ui.Spacer(width=INDENT)
        label_widget = ui.Label(label, width=label_width, tooltip=tooltip)
        if labels_out is not None:
            labels_out.append(label_widget)
        field = ui.StringField(width=ui.Fraction(1))
        field.model.set_value("")
        reset_btn = None
        if reset_value is not None:
            reset_btn = build_reset_button(
                clicked_fn=lambda f=field, value=reset_value: f.model.set_value(value),
                tooltip=reset_tooltip or ("Reset to empty" if reset_value == "" else f"Reset to {reset_value}"),
                tracked_values=((field.model, reset_value),),
                identifier=reset_identifier,
            )
        plus_btn = ui.Button(
            f"{GLYPHS['plus']}",
            width=22,
            clicked_fn=lambda f=field: _set_field_from_selection(f.model),
            tooltip="Use stage selection",
        )
        del_btn = ui.Button(
            f"{GLYPHS['delete']}", width=22, clicked_fn=lambda f=field: f.model.set_value(""), tooltip="Clear path"
        )
        apply_btn = None
        if on_apply_clicked is not None:
            apply_btn = ui.Button(apply_label, width=56, clicked_fn=on_apply_clicked, tooltip=apply_tooltip)
        if buttons_out is not None:
            buttons_out["plus"] = plus_btn
            buttons_out["delete"] = del_btn
            buttons_out["reset"] = reset_btn
            buttons_out["apply"] = apply_btn
    return field


def _set_field_from_selection(model: object) -> None:
    path, error = get_single_selected_prim_path()
    if path:
        model.set_value(path)
    else:
        print(f"[Teleop][UI] {error}")


def snap_manual_slider_value(
    value: float,
    minimum: float,
    maximum: float,
    *,
    threshold: float = MANUAL_SLIDER_ZERO_SNAP_THRESHOLD,
) -> float:
    """Snap a manual slider reading to its neutral value when near zero.

    Bipolar sliders (``minimum < 0``) snap to ``0.0``. Unipolar sliders snap to
    ``minimum`` (typically ``0.0`` for grasp triggers).

    Args:
        value: Raw slider value.
        minimum: Slider minimum.
        maximum: Slider maximum.
        threshold: Distance from neutral within which values are snapped.

    Returns:
        Snapped slider value.
    """
    neutral = 0.0 if minimum < 0.0 else minimum
    if abs(value - neutral) < threshold:
        return neutral
    return value


class _ModelResetHelper(ResetHelper):
    """Adapt an ``omni.ui`` value model to Kit's default-value reset control."""

    def __init__(self, model: object, default: object, restore_fn: Callable[[], None]) -> None:
        super().__init__()
        self._model = model
        self._default = default
        self._restore_fn = restore_fn

    def get_default(self) -> object:
        """Return the tracked default value."""
        return self._default

    def get_value(self) -> object:
        """Return the tracked model value using its default's type."""
        if isinstance(self._default, bool):
            return self._model.get_value_as_bool()
        if isinstance(self._default, int):
            return self._model.get_value_as_int()
        if isinstance(self._default, float):
            return self._model.get_value_as_float()
        return self._model.get_value_as_string()

    def restore_default(self) -> None:
        """Restore the tracked model through its caller-provided action."""
        self._restore_fn()


def build_reset_button(
    *,
    clicked_fn: Callable[[], None],
    tooltip: str,
    tracked_values: Sequence[tuple[object, object]],
    identifier: str = "",
) -> ui.InvisibleButton:
    """Build Kit's default-value indicator and restore tracked values.

    Args:
        clicked_fn: Callback that restores the default value.
        tooltip: Description of the restored value.
        tracked_values: Model and default-value pairs that determine whether the
            indicator is a dot or a blue modified-value box.
        identifier: Optional widget identifier for UI automation.

    Returns:
        Transparent interaction button over Kit's default-value indicator.
    """
    helpers = [
        _ModelResetHelper(
            model,
            default,
            clicked_fn if index == 0 else lambda current=model, value=default: current.set_value(value),
        )
        for index, (model, default) in enumerate(tracked_values)
    ]
    with ui.VStack(width=15, height=ROW_HEIGHT):
        ui.Spacer()
        with ui.ZStack(width=15, height=15, style=VIEWPORT_MENUBAR_STYLE):
            reset_control = KitResetButton(helpers)
            button = ui.InvisibleButton(
                name="default_value",
                width=15,
                height=15,
                tooltip=tooltip,
                identifier=identifier,
            )
        ui.Spacer()

    def _refresh_indicator() -> None:
        modified = any(helper.get_value() != helper.get_default() for helper in helpers)
        button.name = "modified_value" if modified else "default_value"
        reset_control.refresh()

    def _restore_defaults() -> None:
        for helper in helpers:
            if helper.get_value() != helper.get_default():
                helper.restore_default()
        _refresh_indicator()

    button.set_clicked_fn(_restore_defaults)
    for model, _default in tracked_values:
        model.add_value_changed_fn(lambda _model: _refresh_indicator())
    _refresh_indicator()
    return button


def build_manual_slider(
    *,
    minimum: float,
    maximum: float,
    step: float = 0.01,
    default: float = 0.0,
    initial: float | None = None,
    identifier: str = "",
    tooltip: str = "",
    on_value_changed: Callable[[float], None],
    snap_threshold: float = MANUAL_SLIDER_ZERO_SNAP_THRESHOLD,
    widgets_out: list | None = None,
) -> ui.FloatSlider:
    """Create a manual FloatSlider with snap-to-neutral and a reset button.

    Args:
        minimum: Slider minimum.
        maximum: Slider maximum.
        step: Slider step size.
        default: Neutral value restored by the reset button.
        initial: Initial slider value, or the default if omitted.
        identifier: Slider identifier; its reset button appends ``_reset``.
        tooltip: Tooltip for the slider and reset button.
        on_value_changed: Callback invoked with the snapped value on drag or reset.
        snap_threshold: Neutral snap band (see :func:`snap_manual_slider_value`).
        widgets_out: If provided, appends the slider and reset button for enable/disable.

    Returns:
        The created ``ui.FloatSlider``.
    """
    slider = ui.FloatSlider(
        min=minimum,
        max=maximum,
        step=step,
        width=ui.Fraction(1),
        tooltip=tooltip,
        identifier=identifier,
    )
    slider.model.set_value(default if initial is None else initial)

    def _apply_value(raw: float, *, force: bool = False) -> None:
        snapped = snap_manual_slider_value(raw, minimum, maximum, threshold=snap_threshold)
        if force or snapped != raw:
            slider.model.set_value(snapped)
        on_value_changed(snapped)

    slider.model.add_value_changed_fn(lambda model: _apply_value(model.get_value_as_float()))

    reset_tooltip = f"Reset to {default:g}"
    if tooltip:
        reset_tooltip = f"{reset_tooltip}\n{tooltip}"
    reset_btn = build_reset_button(
        clicked_fn=lambda: _apply_value(default, force=True),
        tooltip=reset_tooltip,
        tracked_values=((slider.model, default),),
        identifier=f"{identifier}_reset" if identifier else "",
    )
    if widgets_out is not None:
        widgets_out.extend((slider, reset_btn))
    return slider
