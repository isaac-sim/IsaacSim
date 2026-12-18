# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Kit-native Parameters workflow: choose robot elements and the parameters to identify."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

import omni.ui as ui
import omni.usd
from isaacsim.gui.components.style import get_style as get_isaac_style
from isaacsim.robot_setup.sysid.usd.articulation_utils import (
    collect_robot_link_and_joint_paths,
    order_joint_paths_for_trajectory,
)
from pxr import UsdPhysics

from .backend_adapter import SysIdBackendAdapter
from .design_tokens import (
    ACCENT,
    BG_FIELD,
    BG_HOVER,
    CONTROL_HEIGHT,
    DESIGN,
    DIVIDER,
    FONT_REGULAR,
    HELPER_TEXT_STYLE,
    SPACE_XS,
    STATUS_WIDTH,
    TEXT_DISABLED,
    TEXT_FIELD,
    TEXT_MUTED,
    TEXT_PRIMARY,
    TEXT_SECONDARY,
    font_for_weight,
)
from .parameter_state import (
    ElementKind,
    ParameterDefinition,
    ParametersState,
    rigid_link_rows,
)
from .robot_synoptic_view import SYNOPTIC_HEIGHT, RobotSynopticPanel
from .ui_components import (
    centered_checkbox,
    property_status_tile,
    section_header,
    semantic_gap,
    set_standard_tooltip,
    style_with_standard_tooltip,
    styled_label,
)

_USE_COLUMN_WIDTH = 24
_PARAMETER_COLUMN_WIDTH = 150
_COLUMN_GAP = SPACE_XS
_INITIAL_TO_BOUNDS_GAP = SPACE_XS * 2
_EDITOR_SCROLL_CONTENT_INSET = 3
_EDITOR_SCROLLBAR_GUTTER = 15
_ELEMENT_ROW_HEIGHT = 26
# Section heading, the synoptic panel, and the gap to the editor below it.
_SYNOPTIC_SECTION_HEIGHT = 32 + SYNOPTIC_HEIGHT + 24
_MASS_LEGEND_HEIGHT = 62
# Editor heading, selected element name, and the mute row above the parameter table.
_EDITOR_HEADER_HEIGHT = 124
_COLUMNS_MINIMUM_HEIGHT = 560
_ELEMENT_HEADER_HEIGHT = 24
_ELEMENT_CHECK_WIDTH = 30
_GAIN_TABLE_SELECTED = 0xFF4B4A42
_GAIN_TABLE_HEADER_BG = BG_FIELD
_GAIN_TABLE_LIST_BG = 0xFF252525
_GAIN_TABLE_TEXT = {
    "color": 0xFFD8D8D8,
    "font_size": 14,
    "font": FONT_REGULAR,
}
_GAIN_TABLE_NUMBER_TEXT = {
    "color": TEXT_MUTED,
    "font_size": 14,
    "font": FONT_REGULAR,
}
_GAIN_TABLE_DISABLED_TEXT = {
    "color": 0xFF6E6E6E,
    "font_size": 14,
    "font": FONT_REGULAR,
}
_KIT_STYLE = get_isaac_style()
_KIT_DISABLED_FIELD = {
    **_KIT_STYLE["Field::models"],
    # Standard Kit property-field disabled treatment.
    "color": 0xFF50504E,
    "background_color": 0xFF302F2D,
}
_KIT_FIELD_STYLE = {
    "": _KIT_STYLE["Field::models"],
    ":disabled": _KIT_DISABLED_FIELD,
}
_KIT_MIXED_FIELD_STYLE = {
    "": _KIT_STYLE["Field::models_mixed"],
    ":disabled": _KIT_DISABLED_FIELD,
}
_INVALID_PARAMETER_TEXT = 0xFF4444FF
_KIT_INVALID_FIELD_STYLE = {
    "": {
        **_KIT_STYLE["Field::models"],
        "color": _INVALID_PARAMETER_TEXT,
    },
    ":disabled": _KIT_DISABLED_FIELD,
}
_KIT_INVALID_MIXED_FIELD_STYLE = {
    "": {
        **_KIT_STYLE["Field::models_mixed"],
        "color": _INVALID_PARAMETER_TEXT,
    },
    ":disabled": _KIT_DISABLED_FIELD,
}
_KIT_CLAMP_FIELD_STYLE = {
    "": {
        **_KIT_STYLE["Field::models"],
        "color": ACCENT,
    },
    ":disabled": _KIT_DISABLED_FIELD,
}
_KIT_CLAMP_MIXED_FIELD_STYLE = {
    "": {
        **_KIT_STYLE["Field::models_mixed"],
        "color": ACCENT,
    },
    ":disabled": _KIT_DISABLED_FIELD,
}
_JOINT_ICON_DIR = Path(__file__).resolve().parents[4] / "data" / "icons"


def _joint_icon_name(joint_type: str) -> str:
    """Return the standard OV icon for a detected USD joint type."""
    return {
        "revolute": "icoRevoluteJoint.svg",
        "prismatic": "icoPrismaticJoint.svg",
        "fixed": "icoFixedJoint.svg",
    }.get(joint_type.lower(), "icoRobotJoint.svg")


def _joint_type_icon(joint_type: str, *, enabled: bool = True) -> ui.Image:
    """Build one 18 px joint icon vertically centered in a standard row."""
    with ui.VStack(width=18, height=CONTROL_HEIGHT, spacing=0):
        ui.Spacer(height=3)
        icon = ui.Image(
            (_JOINT_ICON_DIR / _joint_icon_name(joint_type)).as_posix(),
            width=18,
            height=18,
            fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
            opaque_for_mouse_events=False,
            style={
                "": {"color": 0xFFFFFFFF},
                ":disabled": {"color": 0x55787878},
            },
        )
        icon.enabled = enabled
        ui.Spacer(height=3)
    return icon


def _link_icon(*, enabled: bool = True) -> ui.Image:
    """Build the standard 18 px link icon in the same slot as joint icons."""
    with ui.VStack(width=18, height=CONTROL_HEIGHT, spacing=0):
        ui.Spacer(height=3)
        icon = ui.Image(
            (_JOINT_ICON_DIR / "icoRoboticLink.svg").as_posix(),
            width=18,
            height=18,
            fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
            opaque_for_mouse_events=False,
            style={
                "": {"color": 0xFFFFFFFF},
                ":disabled": {"color": 0x55787878},
            },
        )
        icon.enabled = enabled
        ui.Spacer(height=3)
    return icon


class ParametersPage:
    """Persistent state and Kit composition for the Parameters workflow."""

    def __init__(
        self,
        adapter: SysIdBackendAdapter,
        *,
        request_rebuild: Callable[[], None],
        trajectory: Callable[[], object | None] | None = None,
    ) -> None:
        self._adapter = adapter
        self._request_rebuild = request_rebuild
        self._trajectory = trajectory or (lambda: None)
        self.state = ParametersState()
        self._models: list[object] = []
        self._parameter_status_models: dict[str, object] = {}
        self._internal_parameter_clamps: set[int] = set()
        self._parameter_fields: dict[
            tuple[str, str],
            tuple[ui.FloatDrag, bool],
        ] = {}
        self._parameter_clamp_targets: dict[int, tuple[str, str]] = {}
        self._parameter_editor_enabled = True
        self._element_list_scroll_y = {
            ElementKind.JOINT: 0.0,
            ElementKind.LINK: 0.0,
        }
        self._synoptic = RobotSynopticPanel(
            on_select_joint=self._select_from_synoptic,
            on_select_link=self._select_from_synoptic,
            request_rebuild=self._request_rebuild,
        )

    def cleanup(self) -> None:
        """Release the widget models and the synoptic panel held by the page."""
        self._models.clear()
        self._parameter_status_models.clear()
        self._synoptic.cleanup()

    def invalidate_synoptic(self) -> None:
        """Read the robot's geometry and masses from the stage again at the next build."""
        self._synoptic.invalidate()

    def select_parameter_types(self, type_values: set[str]) -> None:
        """Use exactly the parameter types a recipe selects and publish the selection."""
        self.state.select_parameter_types(type_values)
        self.refresh_inventory()

    def refresh_inventory(self) -> None:
        """Read the robot's joints and rigid links from the stage and publish the resulting parameters.

        Joints follow the loaded telemetry's order when a trajectory is available. The inventory is emptied when
        the stage or the robot prim is missing. The integral gain is offered only when the controller has one.
        """
        # Only the PID controller has an integral term; any other setup would reject the parameter.
        self.state.inactive_parameter_keys = set() if self._adapter.integral_gain_is_available() else {"integral_gain"}
        stage = omni.usd.get_context().get_stage()
        path = self._adapter.spec.simulation.robot_prim_path
        if stage is None or not path or not stage.GetPrimAtPath(path).IsValid():
            self.state.refresh_inventory([], [])
            return
        links, joints = collect_robot_link_and_joint_paths(stage, path)
        # The inventory also lists the mass-carrying collision prims of each body; a link is edited once.
        rigid_bodies = {link for link in links if stage.GetPrimAtPath(link).HasAPI(UsdPhysics.RigidBodyAPI)}
        link_rows = rigid_link_rows(links, rigid_bodies)
        # The backend indexes joints in telemetry order, so the run spec must too.
        trajectory = self._trajectory()
        telemetry_joint_count = None
        if trajectory is not None:
            joints = order_joint_paths_for_trajectory(joints, trajectory)
            telemetry_joint_count = int(trajectory.num_joints)
        self.state.refresh_inventory(
            joints,
            [link for _index, link in link_rows],
            telemetry_joint_count=telemetry_joint_count,
            # The solver indexes links by their position in the full inventory.
            link_indices=[index for index, _link in link_rows],
        )
        self._materialize()

    def build(self) -> None:
        """Build the page into the current UI container.

        Refreshes the inventory first, then lays out the joint/mass tabs, the element list, the synoptic, and the
        parameter editor. Shows a notice instead when the robot has no supported joints or links.
        """
        self._models.clear()
        self._parameter_status_models.clear()
        self._internal_parameter_clamps.clear()
        self._parameter_fields.clear()
        self._parameter_clamp_targets.clear()
        self.refresh_inventory()
        elements = self.state.elements_for()
        if not elements:
            with ui.VStack(spacing=0):
                section_header("Robot Elements", large=True, divider=False)
                semantic_gap("section_heading_to_child")
                styled_label(
                    "No supported joints or links were found below the selected robot.",
                    HELPER_TEXT_STYLE,
                    height=0,
                    word_wrap=True,
                    style=self._text_style(TEXT_SECONDARY),
                )
            return

        with ui.VStack(height=0, spacing=0):
            self._build_family_tabs()
            semantic_gap("page_to_section")
            with ui.HStack(
                height=self._columns_height(),
                spacing=DESIGN.section_column_gap,
            ):
                with ui.ZStack(width=ui.Fraction(6)):
                    with ui.HStack(spacing=0):
                        with ui.VStack(spacing=0):
                            self._build_element_list()
                with ui.ZStack(width=ui.Fraction(7)):
                    with ui.HStack(spacing=0):
                        with ui.VStack(height=ui.Fraction(1), spacing=0):
                            self._build_synoptic()
                            semantic_gap("viewport_to_following_section")
                            self._build_parameter_editor()

    def _columns_height(self) -> int:
        """Return the height that shows the synoptic and every parameter row without an inner scrollbar."""
        groups = self._parameter_groups()
        rows = sum(len(definitions) for _heading, definitions in groups)
        headings = sum(1 for heading, _definitions in groups if heading)
        table = (headings + rows) * (CONTROL_HEIGHT + 12) + len(groups) * 12
        synoptic = _SYNOPTIC_SECTION_HEIGHT + (
            0 if self.state.active_kind == ElementKind.JOINT else _MASS_LEGEND_HEIGHT
        )
        return max(_COLUMNS_MINIMUM_HEIGHT, synoptic + _EDITOR_HEADER_HEIGHT + table)

    def _build_synoptic(self) -> None:
        """Show where the edited joints or links are on the robot."""
        joints = self.state.active_kind == ElementKind.JOINT
        stage = omni.usd.get_context().get_stage()
        link_paths = [element.path for element in self.state.elements_for(ElementKind.LINK)]
        joint_paths = [element.path for element in self.state.elements_for(ElementKind.JOINT)]
        with ui.VStack(height=0, spacing=0):
            section_header("Robot Synoptic" if joints else "Mass Distribution", large=True, divider=False)
            semantic_gap("section_heading_to_child")
            if joints:
                self._synoptic.build_joints(stage, link_paths, joint_paths, self.state.edit_paths)
            else:
                self._synoptic.build_mass(stage, link_paths, joint_paths, self.state.edit_paths)

    def _select_from_synoptic(self, path: str) -> None:
        """Make the element clicked in the synoptic the one being edited."""
        if path not in self.state.elements:
            return
        self.state.clear_checked()
        self._select_row(path)

    def _build_family_tabs(self) -> None:
        """Build the Joints and Mass tabs that switch the kind of element being edited."""
        with ui.HStack(height=34, spacing=0):
            for kind, label, icon_path, icon_size in (
                (
                    ElementKind.JOINT,
                    "Joints",
                    (_JOINT_ICON_DIR / "icoRobotJoint.svg").as_posix(),
                    20,
                ),
                (
                    ElementKind.LINK,
                    "Mass",
                    (_JOINT_ICON_DIR / "icoRoboticLink.svg").as_posix(),
                    20,
                ),
            ):
                selected = self.state.active_kind == kind
                style = {
                    "": {
                        "background_color": 0x00000000,
                        "border_width": 0,
                        "padding": 0,
                    },
                    ":hovered": {
                        "background_color": BG_HOVER,
                        "border_width": 0,
                        "padding": 0,
                    },
                    "Button.Label": {
                        "color": 0x00000000,
                        "font_size": DESIGN.body_size,
                        "font": font_for_weight(DESIGN.body_weight),
                    },
                }
                with ui.ZStack(width=ui.Fraction(1), height=34):
                    with ui.VStack(spacing=0):
                        ui.Spacer(height=ui.Fraction(1))
                        ui.Line(
                            height=2 if selected else 1,
                            style={"color": ACCENT if selected else DIVIDER},
                        )
                    ui.Button(
                        " ",
                        clicked_fn=lambda target=kind: self._select_kind(target),
                        style=style,
                    )
                    with ui.HStack(
                        height=34,
                        spacing=0,
                        opaque_for_mouse_events=False,
                    ):
                        ui.Spacer()
                        if icon_path:
                            with ui.VStack(width=icon_size, height=34, spacing=0):
                                ui.Spacer(height=ui.Fraction(1))
                                ui.Image(
                                    icon_path,
                                    width=icon_size,
                                    height=icon_size,
                                    fill_policy=ui.FillPolicy.PRESERVE_ASPECT_FIT,
                                    opaque_for_mouse_events=False,
                                )
                                ui.Spacer(height=ui.Fraction(1))
                            ui.Spacer(width=4)
                        styled_label(
                            label,
                            "Tab Label",
                            width=0,
                            height=34,
                            alignment=ui.Alignment.LEFT_CENTER,
                            opaque_for_mouse_events=False,
                            style={
                                "color": (TEXT_PRIMARY if selected else TEXT_SECONDARY),
                                "font_size": DESIGN.body_size,
                                "font": font_for_weight(DESIGN.body_weight),
                            },
                        )
                        ui.Spacer()

    def _build_element_list(self) -> None:
        """Build the scrolling table of joints or links with its select-all header."""
        elements = self.state.elements_for()
        with ui.VStack(height=ui.Fraction(1), spacing=0):
            section_header(
                "Joints" if self.state.active_kind == ElementKind.JOINT else "Links",
                large=True,
                divider=False,
            )
            semantic_gap("section_heading_to_child")
            with ui.ZStack(height=ui.Fraction(1)):
                ui.Rectangle(style={"background_color": _GAIN_TABLE_LIST_BG})
                with ui.VStack(spacing=0):
                    checked = self.state.checked_paths
                    element_paths = {element.path for element in elements}
                    checked_in_list = checked & element_paths
                    all_checked = bool(elements) and checked_in_list == element_paths
                    partially_checked = bool(checked_in_list) and not all_checked
                    with ui.ZStack(height=_ELEMENT_HEADER_HEIGHT):
                        ui.Rectangle(style={"background_color": _GAIN_TABLE_HEADER_BG})
                        with ui.HStack(
                            height=_ELEMENT_HEADER_HEIGHT,
                            spacing=0,
                        ):
                            select_all = centered_checkbox(
                                slot_width=_ELEMENT_CHECK_WIDTH,
                                row_height=_ELEMENT_HEADER_HEIGHT,
                                name=("greenCheck_mixed" if partially_checked else "greenCheck"),
                            )
                            select_all.model.set_value(all_checked or partially_checked)
                            select_all.model.add_value_changed_fn(
                                lambda model, was_partial=partially_checked: self._set_all_checked(
                                    True if was_partial else model.get_value_as_bool()
                                )
                            )
                            set_standard_tooltip(select_all, "Select All")
                            styled_label(
                                "#",
                                "Body / Feature / Option / Value",
                                width=28,
                                alignment=ui.Alignment.CENTER,
                                style=_GAIN_TABLE_NUMBER_TEXT,
                            )
                            styled_label(
                                "Name",
                                "Body / Feature / Option / Value",
                                width=ui.Fraction(1),
                                alignment=ui.Alignment.LEFT_CENTER,
                                style=_GAIN_TABLE_TEXT,
                            )
                            styled_label(
                                ("Joint Type" if self.state.active_kind == ElementKind.JOINT else "Link Type"),
                                "Body / Feature / Option / Value",
                                width=90,
                                alignment=ui.Alignment.LEFT_CENTER,
                                style=_GAIN_TABLE_TEXT,
                            )
                            ui.Spacer(width=_EDITOR_SCROLLBAR_GUTTER)
                    with ui.ScrollingFrame(
                        height=ui.Fraction(1),
                        scroll_y=self._element_list_scroll_y[self.state.active_kind],
                        scroll_y_changed_fn=lambda value, kind=self.state.active_kind: self._element_list_scroll_y.__setitem__(
                            kind, float(value)
                        ),
                        horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                        vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                        style={
                            "ScrollingFrame": {"background_color": _GAIN_TABLE_LIST_BG},
                            "Tooltip": dict(ui.Style.get_instance().default["Tooltip"]),
                        },
                    ):
                        with ui.VStack(spacing=0):
                            for number, element in enumerate(elements, start=1):
                                self._build_element_list_row(number, element)
            self._models.append(select_all)

    def _build_element_list_row(self, number: int, element: object) -> None:
        """Build one element row with its checkbox, number, name, and type; clicking the row makes it the edited one.

        Args:
            number: One-based position shown in the row.
            element: Element state the row displays.
        """
        active = element.path == self.state.active_path
        included = bool(element.included)
        style = _GAIN_TABLE_TEXT if included else _GAIN_TABLE_DISABLED_TEXT
        with ui.HStack(height=_ELEMENT_ROW_HEIGHT, spacing=0):
            checkbox = centered_checkbox(
                slot_width=_ELEMENT_CHECK_WIDTH,
                row_height=_ELEMENT_ROW_HEIGHT,
            )
            checkbox.model.set_value(element.path in self.state.checked_paths)
            checkbox.model.add_value_changed_fn(
                lambda model, path=element.path: self._toggle_checked(
                    path,
                    model.get_value_as_bool(),
                )
            )
            with ui.ZStack(height=_ELEMENT_ROW_HEIGHT):
                row_fill = ui.Rectangle(style={"background_color": (_GAIN_TABLE_SELECTED if active else 0x00000000)})
                with ui.HStack(height=_ELEMENT_ROW_HEIGHT, spacing=0):
                    ui.Label(
                        f"{number}.",
                        width=28,
                        alignment=ui.Alignment.CENTER,
                        opaque_for_mouse_events=False,
                        style=(_GAIN_TABLE_NUMBER_TEXT if included else _GAIN_TABLE_DISABLED_TEXT),
                    )
                    ui.Label(
                        element.name,
                        width=ui.Fraction(1),
                        alignment=ui.Alignment.LEFT_CENTER,
                        elided_text=True,
                        tooltip=element.path,
                        opaque_for_mouse_events=False,
                        style=style_with_standard_tooltip("Label", style),
                    )
                    if self.state.active_kind == ElementKind.JOINT:
                        _joint_type_icon(
                            self._element_type(element.path),
                            enabled=included,
                        )
                        ui.Spacer(width=4)
                    ui.Label(
                        self._element_type(element.path),
                        width=64,
                        alignment=ui.Alignment.LEFT_CENTER,
                        elided_text=True,
                        opaque_for_mouse_events=False,
                        style=style,
                    )
                    ui.Spacer(width=4)
                row_hit = ui.InvisibleButton(
                    tooltip=element.path,
                    opaque_for_mouse_events=True,
                )
                row_hit.set_mouse_hovered_fn(
                    lambda hovered, fill=row_fill, is_active=active: setattr(
                        fill,
                        "style",
                        {
                            "background_color": (
                                _GAIN_TABLE_SELECTED if is_active else BG_HOVER if hovered else 0x00000000
                            )
                        },
                    )
                )
                row_hit.set_mouse_pressed_fn(
                    lambda _x, _y, button, _modifier, path=element.path: (
                        self._select_row(path) if button == 0 else None
                    )
                )
            self._models.extend((checkbox, row_hit))

    def _build_parameter_editor(self) -> None:
        """Build the editor for the edited elements, with a title, the mute checkbox, and the grouped parameter rows."""
        edit_paths = self._ordered_edit_paths()
        mixed = len(edit_paths) > 1
        selected_number = None
        if mixed:
            title = f"{len(edit_paths)} Selected " f"{self.state.active_kind.value.title()}s"
        else:
            selected_number = next(
                index
                for index, element in enumerate(
                    self.state.elements_for(),
                    start=1,
                )
                if element.path == edit_paths[0]
            )
            title = self.state.elements[edit_paths[0]].name
        with ui.VStack(height=ui.Fraction(1), spacing=0):
            section_header(
                ("Joint ID Parameters" if self.state.active_kind == ElementKind.JOINT else "Link ID Parameters"),
                large=True,
                divider=False,
            )
            semantic_gap("section_heading_to_child")
            with ui.HStack(height=CONTROL_HEIGHT, spacing=SPACE_XS):
                if self.state.active_kind == ElementKind.JOINT:
                    joint_types = {self._element_type(path).lower() for path in edit_paths}
                    _joint_type_icon(next(iter(joint_types)) if len(joint_types) == 1 else "other")
                else:
                    _link_icon()
                if selected_number is not None:
                    ui.Label(
                        f"{selected_number}.",
                        width=24,
                        alignment=ui.Alignment.CENTER,
                        style={
                            **self._text_style(TEXT_MUTED),
                            "font_size": DESIGN.section_size,
                            "font": font_for_weight(DESIGN.section_weight),
                        },
                    )
                styled_label(
                    title,
                    "Section Heading",
                    width=0,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style={
                        **self._text_style(TEXT_PRIMARY),
                        "font_size": DESIGN.section_size,
                        "font": font_for_weight(DESIGN.section_weight),
                    },
                )
                ui.Spacer(width=ui.Fraction(1))

            semantic_gap("section_heading_to_child")
            included_values = {self.state.elements[path].included for path in edit_paths}
            self._parameter_editor_enabled = included_values != {False}
            with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
                ui.Spacer(width=_EDITOR_SCROLL_CONTENT_INSET)
                mute = self._build_checkbox_slot(mixed=len(included_values) > 1)
                mute.model.set_value(len(included_values) > 1 or included_values == {False})
                ui.Spacer(width=SPACE_XS)
                styled_label(
                    (
                        "Mute Joint for Identification"
                        if self.state.active_kind == ElementKind.JOINT
                        else "Mute Link for Identification"
                    ),
                    "Body / Feature / Option / Value",
                    width=0,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style=self._text_style(TEXT_FIELD),
                )
            mute.model.add_value_changed_fn(lambda model: self._set_selected_included(not model.get_value_as_bool()))

            semantic_gap("subsection_to_subsection")
            with ui.ScrollingFrame(
                height=ui.Fraction(1),
                horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                style={
                    "ScrollingFrame": {
                        "background_color": _GAIN_TABLE_LIST_BG,
                    },
                    "Tooltip": dict(ui.Style.get_instance().default["Tooltip"]),
                },
            ):
                with ui.VStack(spacing=0):
                    for group_index, (heading, definitions) in enumerate(self._parameter_groups()):
                        if group_index:
                            semantic_gap("subsection_to_subsection")
                        if heading:
                            self._build_parameter_group_heading(heading)
                            semantic_gap("subsection_heading_to_content")
                        for index, definition in enumerate(definitions):
                            if index:
                                semantic_gap("control_to_control")
                            self._build_parameter_row(definition)

    def _parameter_groups(
        self,
    ) -> tuple[tuple[str | None, tuple[ParameterDefinition, ...]], ...]:
        """Return the applicable parameter definitions grouped under their table headings, in display order."""
        definitions = self.state.applicable_definitions(self.state.active_kind)
        if self.state.active_kind != ElementKind.JOINT:
            groups: dict[str, list[ParameterDefinition]] = {}
            for definition in definitions:
                groups.setdefault(definition.group, []).append(definition)
            return tuple((heading or None, tuple(members)) for heading, members in groups.items())
        by_key = {definition.key: definition for definition in definitions}
        gain_heading = (
            "Controller Gains (PD)"
            if self._adapter.spec.simulation.actuator_runtime == "newton_explicit"
            else "Drive Gains"
        )
        return (
            (
                "Joint Dynamics",
                tuple(by_key[key] for key in ("friction", "armature") if key in by_key),
            ),
            (
                gain_heading,
                tuple(by_key[key] for key in ("stiffness", "damping", "integral_gain") if key in by_key),
            ),
            (
                "Joint Limits",
                tuple(by_key[key] for key in ("limit_lower", "limit_upper") if key in by_key),
            ),
        )

    def _build_parameter_group_heading(self, heading: str) -> None:
        """Build a group heading row with the Initial, Min, and Max column labels."""
        with ui.ZStack(height=_ELEMENT_HEADER_HEIGHT):
            ui.Rectangle(style={"background_color": _GAIN_TABLE_HEADER_BG})
            with ui.HStack(height=_ELEMENT_HEADER_HEIGHT, spacing=0):
                ui.Spacer(width=_EDITOR_SCROLL_CONTENT_INSET)
                styled_label(
                    heading,
                    "Subsection Heading",
                    width=(_USE_COLUMN_WIDTH + _COLUMN_GAP + _PARAMETER_COLUMN_WIDTH),
                    alignment=ui.Alignment.LEFT_CENTER,
                    style={
                        **self._text_style(TEXT_PRIMARY),
                        "font_size": DESIGN.subsection_size,
                        "font": font_for_weight(DESIGN.subsection_weight),
                    },
                )
                ui.Spacer(width=_COLUMN_GAP)
                for index, label in enumerate(("Initial", "Min", "Max")):
                    styled_label(
                        label,
                        "Body / Feature / Option / Value",
                        width=ui.Fraction(1),
                        alignment=ui.Alignment.CENTER,
                        style=_GAIN_TABLE_TEXT,
                    )
                    ui.Spacer(width=(_INITIAL_TO_BOUNDS_GAP if index == 0 else _COLUMN_GAP))
                ui.Spacer(width=STATUS_WIDTH)

    def _build_parameter_row(self, definition: ParameterDefinition) -> None:
        """Build one parameter row with its use checkbox, label, initial/min/max fields, and reset tile."""
        use_value, use_mixed = self.state.field_value(definition.key, "use")
        row_enabled = self._parameter_editor_enabled and (bool(use_value) or use_mixed)
        with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
            use = self._build_checkbox_slot(mixed=use_mixed)
            use.model.set_value(bool(use_value) if not use_mixed else True)
            use.enabled = self._parameter_editor_enabled
            ui.Spacer(width=_COLUMN_GAP)
            parameter_label = styled_label(
                definition.label,
                "Body / Feature / Option / Value",
                width=_PARAMETER_COLUMN_WIDTH,
                alignment=ui.Alignment.LEFT_CENTER,
                tooltip=definition.help_text,
                style={
                    "": self._text_style(TEXT_SECONDARY),
                    ":disabled": self._text_style(TEXT_DISABLED),
                },
            )
            parameter_label.enabled = row_enabled
            ui.Spacer(width=_COLUMN_GAP)
            fields = []
            parameter_range = definition.maximum - definition.minimum
            drag_step = 1.0 if parameter_range >= 50.0 else (0.1 if parameter_range >= 5.0 else 0.01)
            for index, field_name in enumerate(("initial", "minimum", "maximum")):
                value, field_mixed = self.state.field_value(
                    definition.key,
                    field_name,
                )
                with ui.ZStack(
                    width=ui.Fraction(1),
                    height=CONTROL_HEIGHT,
                ):
                    mixed_label = None
                    field = ui.FloatDrag(
                        height=CONTROL_HEIGHT,
                        min=definition.minimum,
                        max=definition.maximum,
                        step=drag_step,
                        identifier=f"parameter_{definition.key}_{field_name}",
                        name="models_mixed" if field_mixed else "models",
                        style=(_KIT_MIXED_FIELD_STYLE if field_mixed else _KIT_FIELD_STYLE),
                    )
                    field.model.set_value(float(value))
                    field.enabled = row_enabled
                    self._parameter_fields[(definition.key, field_name)] = (field, field_mixed)
                    if field_mixed:
                        mixed_label = ui.Label(
                            "Mixed",
                            name="mixed_overlay",
                            alignment=ui.Alignment.CENTER,
                            opaque_for_mouse_events=False,
                            style={"font": FONT_REGULAR},
                        )
                        mixed_label.enabled = row_enabled
                field.model.add_value_changed_fn(
                    lambda model, widget=field, key=definition.key, name=field_name, overlay=mixed_label: self._preview_parameter_value(
                        key,
                        name,
                        model,
                        widget,
                        mixed_overlay=overlay,
                    )
                )
                field.model.add_end_edit_fn(
                    lambda model, widget=field, key=definition.key, name=field_name, was_mixed=field_mixed: self._commit_parameter_value(
                        key,
                        name,
                        model,
                        widget,
                        was_mixed=was_mixed,
                    )
                )
                fields.append(field)
                ui.Spacer(width=(_INITIAL_TO_BOUNDS_GAP if index == 0 else _COLUMN_GAP))
            status = property_status_tile(
                lambda key=definition.key: self.state.differs_from_default(key),
                lambda key=definition.key: self._reset_parameter(key),
                # A row a recipe or the user switched off can still be reset, which switches it back on.
                is_readonly=lambda: not self._parameter_editor_enabled,
            )
            self._parameter_status_models[definition.key] = status
            self._models.extend((use, *fields, status))
        use.model.add_value_changed_fn(
            lambda model, key=definition.key: self._update_parameter_field(key, "use", model)
        )

    @staticmethod
    def _build_checkbox_slot(
        *,
        mixed: bool = False,
        property_style: bool = True,
        row_height: int = CONTROL_HEIGHT,
    ) -> ui.CheckBox:
        """Center one standard Kit checkbox with equal flexible space above and below."""
        return centered_checkbox(
            slot_width=_USE_COLUMN_WIDTH,
            row_height=row_height,
            name=("greenCheck_mixed" if property_style and mixed else "greenCheck"),
        )

    def _select_kind(self, kind: ElementKind) -> None:
        """Switch between editing joints and links and rebuild the page."""
        if self.state.active_kind == kind:
            return
        self.state.set_active_kind(kind)
        self._request_rebuild()

    def _select_row(self, path: str) -> None:
        """Make the element at ``path`` the edited one and rebuild the page."""
        if self.state.active_path == path:
            return
        self.state.set_active(path)
        self._request_rebuild()

    def _toggle_checked(self, path: str, checked: bool) -> None:
        """Set whether the element at ``path`` is part of the multi-selection and rebuild the page."""
        self.state.set_checked(path, checked)
        self._request_rebuild()

    def _set_all_checked(self, selected: bool) -> None:
        """Check or uncheck every element in the list and rebuild the page."""
        if selected:
            self.state.check_all()
        else:
            self.state.clear_checked()
        self._request_rebuild()

    def _set_selected_included(self, included: bool) -> None:
        """Include the edited elements in identification, or mute them, and publish the change."""
        for path in self.state.edit_paths:
            self.state.set_included(path, included)
        self._materialize()
        self._request_rebuild()

    def _update_parameter_field(
        self,
        key: str,
        field_name: str,
        model: object,
    ) -> bool:
        """Write one field of a parameter from its widget model to the state and publish the parameters.

        Numeric values are limited to the field's allowed bounds first. The model is put back to the stored value
        when the state rejects the edit.

        Args:
            key: Parameter key.
            field_name: One of ``use``, ``initial``, ``minimum``, or ``maximum``.
            model: Widget model holding the edited value.

        Returns:
            True if the state accepted the value, False otherwise.
        """
        value = model.get_value_as_bool() if field_name == "use" else model.get_value_as_float()
        if field_name != "use":
            minimum, maximum = self.state.field_bounds(key, field_name)
            value = min(max(float(value), minimum), maximum)
            if model.get_value_as_float() != value:
                model.set_value(value)
        if not self.state.update_field(key, field_name, value):
            previous, _mixed = self.state.field_value(key, field_name)
            model.set_value(previous)
            return False
        self._materialize()
        status = self._parameter_status_models.get(key)
        if status is not None:
            status.refresh()
        if field_name == "use":
            self._request_rebuild()
        return True

    def _clamp_parameter_model(
        self,
        key: str,
        field_name: str,
        model: object,
        field: ui.FloatDrag,
        *,
        mixed: bool,
    ) -> None:
        """Limit a dragged value to the field's bounds and color the field and the field that constrains it.

        Args:
            key: Parameter key.
            field_name: One of ``initial``, ``minimum``, or ``maximum``.
            model: Widget model holding the dragged value.
            field: Widget showing the value.
            mixed: Whether to use the mixed-value field styles.
        """
        model_id = id(model)
        if model_id in self._internal_parameter_clamps:
            return
        self._clear_parameter_clamp_target(model_id)
        minimum, maximum = self.state.field_bounds(key, field_name)
        value = model.get_value_as_float()
        bounded = min(max(value, minimum), maximum)
        if value != bounded:
            field.set_style(_KIT_INVALID_MIXED_FIELD_STYLE if mixed else _KIT_INVALID_FIELD_STYLE)
            clamp_name = self._relational_clamp_field(
                field_name,
                value,
                minimum,
                maximum,
            )
            if clamp_name is not None:
                clamp_target = self._parameter_fields.get((key, clamp_name))
                if clamp_target is not None:
                    target_field, target_mixed = clamp_target
                    target_field.set_style(_KIT_CLAMP_MIXED_FIELD_STYLE if target_mixed else _KIT_CLAMP_FIELD_STYLE)
                    self._parameter_clamp_targets[model_id] = (
                        key,
                        clamp_name,
                    )
            self._internal_parameter_clamps.add(model_id)
            try:
                model.set_value(bounded)
            finally:
                self._internal_parameter_clamps.discard(model_id)
        else:
            field.set_style(_KIT_MIXED_FIELD_STYLE if mixed else _KIT_FIELD_STYLE)

    def _preview_parameter_value(
        self,
        key: str,
        field_name: str,
        model: object,
        field: ui.FloatDrag,
        *,
        mixed_overlay: ui.Label | None,
    ) -> None:
        """Apply a bulk field edit live and replace the mixed-value overlay."""
        if mixed_overlay is not None:
            mixed_overlay.visible = False
        self._clamp_parameter_model(
            key,
            field_name,
            model,
            field,
            mixed=False,
        )
        self._update_parameter_field(key, field_name, model)

    @staticmethod
    def _relational_clamp_field(
        field_name: str,
        value: float,
        minimum: float,
        maximum: float,
    ) -> str | None:
        """Name the sibling field that stops ``value`` from leaving its bounds, or None when no sibling does."""
        if minimum <= value <= maximum:
            return None
        if field_name == "initial":
            return "minimum" if value < minimum else "maximum"
        if field_name == "minimum" and value > maximum:
            return "initial"
        if field_name == "maximum" and value < minimum:
            return "initial"
        return None

    def _clear_parameter_clamp_target(self, model_id: int) -> None:
        """Restore the normal style of the field highlighted as the constraint for the given model."""
        target = self._parameter_clamp_targets.pop(model_id, None)
        if target is None:
            return
        target_field = self._parameter_fields.get(target)
        if target_field is None:
            return
        field, mixed = target_field
        field.set_style(_KIT_MIXED_FIELD_STYLE if mixed else _KIT_FIELD_STYLE)

    def _commit_parameter_value(
        self,
        key: str,
        field_name: str,
        model: object,
        field: ui.FloatDrag,
        *,
        was_mixed: bool,
    ) -> None:
        """Store a finished field edit, reset the clamp styling, and rebuild the page when the value was accepted."""
        self._clear_parameter_clamp_target(id(model))
        field.set_style(_KIT_FIELD_STYLE)
        del was_mixed
        if self._update_parameter_field(key, field_name, model):
            self._request_rebuild()

    def _reset_parameter(self, key: str) -> None:
        """Put a parameter of the edited elements back to its default selection, initial value, and bounds."""
        self.state.reset_to_default(key)
        self._materialize()
        self._request_rebuild()

    def _ordered_edit_paths(self) -> list[str]:
        """Return the paths of the edited elements in list order."""
        return [element.path for element in self.state.elements_for() if element.path in self.state.edit_paths]

    def _element_type(self, path: str) -> str:
        """Return the type label shown for an element, such as the USD joint type without its Physics/Joint affixes."""
        if self.state.active_kind == ElementKind.LINK:
            return "Rigid Link"
        stage = omni.usd.get_context().get_stage()
        prim = stage.GetPrimAtPath(path) if stage else None
        if prim is None or not prim.IsValid():
            return self.state.active_kind.value.title()
        name = prim.GetTypeName()
        if name.startswith("Physics"):
            name = name.removeprefix("Physics")
        return name.removesuffix("Joint") if name else self.state.active_kind.value.title()

    def _materialize(self) -> None:
        """Push the parameters built from the page state to the backend spec when they differ from it."""
        parameters = self.state.materialize()
        if parameters != self._adapter.spec.parameters:
            self._adapter.set_parameters(parameters)

    @staticmethod
    def _text_style(color: object) -> dict:
        """Return the body text style in the given color."""
        return {
            "color": color,
            "font_size": DESIGN.body_size,
            "font": FONT_REGULAR,
        }
