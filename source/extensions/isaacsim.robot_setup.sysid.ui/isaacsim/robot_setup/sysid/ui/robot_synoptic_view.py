# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Robot Synoptic and Mass Distribution panels of the Parameters step.

Ported from the Robot Rigger joint, actuator, and mass synoptics
(``isaacsim.util.joint_placement``). Both panels draw the robot's link silhouettes in
one projected view; the joint panel adds a marker per joint and the mass panel
colors each link by its authored mass.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from pathlib import Path

import carb
import omni.ui as ui
from omni.ui import scene as sc

from .design_tokens import BUTTON_STYLE, HELPER_TEXT_STYLE, TEXT_MUTED
from .robot_synoptic import (
    SynopticLayout,
    axes_from_view_matrix,
    build_synoptic_layout,
    mass_heat_color,
    project_points,
    reproject_silhouettes,
)
from .robot_synoptic_stage import RobotSynopticData, owning_body_path, read_robot_synoptic
from .ui_components import styled_label

SYNOPTIC_HEIGHT = 290
_CALLOUT_FONT_SIZE = 10
_PANEL_BACKGROUND = 0xFF1A1A1A
_JOINT = (0.18, 0.68, 0.66, 1.0)
_JOINT_PRISMATIC = (0.72, 0.52, 0.22, 1.0)
_SELECTED = (0.35, 0.88, 0.60, 1.0)
_LINK_LINE = (0.34, 0.38, 0.42, 1.0)
_CALLOUT_LEADER = (0.30, 0.35, 0.36, 1.0)
_CALLOUT_FILL = (0.20, 0.30, 0.28, 1.0)
_CALLOUT_TEXT = (0.82, 0.85, 0.85, 1.0)
_BODY_FILL = (0.24, 0.28, 0.31, 0.24)
_BODY_EDGE = (0.53, 0.59, 0.64, 0.85)
_SELECTED_BODY_FILL = (0.18, 0.55, 0.47, 0.36)
_SELECTED_BODY_EDGE = (0.35, 0.88, 0.60, 1.0)
_MASS_SELECTED_EDGE = (0.96, 0.97, 1.0, 1.0)
_COM_MARK = (1.0, 0.9, 0.2, 1.0)
_NODE_RADIUS = 0.04
_NODE_CIRCLE = tuple(
    (_NODE_RADIUS * math.cos(2.0 * math.pi * step / 24), _NODE_RADIUS * math.sin(2.0 * math.pi * step / 24), 0.0)
    for step in range(24)
)
_LEGEND_STEPS = 48
_ICON_DIR = Path(__file__).resolve().parents[4] / "data" / "icons"
_LINK_ICON = (_ICON_DIR / "icoRoboticLink.svg").as_posix()


def _joint_icon(kind: str) -> str:
    """Return the standard element icon used for a joint callout."""
    name = {
        "revolute": "icoRevoluteJoint.svg",
        "prismatic": "icoPrismaticJoint.svg",
        "fixed": "icoFixedJoint.svg",
    }.get(kind.lower(), "icoRobotJoint.svg")
    return (_ICON_DIR / name).as_posix()


def _abgr(rgba: Sequence[float]) -> int:
    """Convert a 0-1 RGB(A) color to the 0xAABBGGRR integer omni.ui styles use."""
    red, green, blue = (int(max(0.0, min(1.0, channel)) * 255) for channel in rgba[:3])
    return (255 << 24) | (blue << 16) | (green << 8) | red


def mass_range(masses: Sequence[float | None]) -> tuple[float, float]:
    """Return the lightest and heaviest valid mass, or zeros when none is valid.

    Args:
        masses: Link masses; missing or non-positive values are ignored.

    Returns:
        Minimum and maximum valid mass.
    """
    valid = [mass for mass in masses if mass is not None and math.isfinite(mass) and mass > 0.0]
    return (min(valid), max(valid)) if valid else (0.0, 0.0)


def normalized_point(point: Sequence[float], data: RobotSynopticData) -> tuple[float, float] | None:
    """Project a world point with the same normalization as the synoptic layout.

    Args:
        point: World-space point.
        data: Synoptic data whose silhouettes define the view.

    Returns:
        Normalized synoptic coordinates, or ``None`` when the view has no extent.
    """
    all_points = [value for body in data.silhouettes for value in body.points]
    if point is None or not all_points or len(data.axes) != 2:
        return None
    x_min = min(value[0] for value in all_points)
    x_max = max(value[0] for value in all_points)
    y_min = min(value[1] for value in all_points)
    y_max = max(value[1] for value in all_points)
    scale = max(x_max - x_min, y_max - y_min)
    if scale <= 1e-8:
        return None
    projected = project_points(point, data.axes)
    return (
        1.68 * (float(projected[0]) - (x_max + x_min) / 2.0) / scale,
        1.68 * (float(projected[1]) - (y_max + y_min) / 2.0) / scale,
    )


class RobotSynopticPanel:
    """Own the synoptic data of the selected robot and draw it for the active parameter family."""

    def __init__(
        self,
        *,
        on_select_joint: Callable[[str], None],
        on_select_link: Callable[[str], None],
        request_rebuild: Callable[[], None],
    ) -> None:
        self._on_select_joint = on_select_joint
        self._on_select_link = on_select_link
        self._request_rebuild = request_rebuild
        self._data: RobotSynopticData | None = None
        self._data_key: tuple | None = None
        self._scene_view: sc.SceneView | None = None

    def cleanup(self) -> None:
        """Release the scene view; the cached robot data is kept for the next build."""
        if self._scene_view is not None:
            try:
                self._scene_view.destroy()
            except Exception as error:  # noqa: BLE001
                carb.log_warn(f"SysID: could not discard the robot synoptic: {error}")
            self._scene_view = None

    def invalidate(self) -> None:
        """Forget the cached robot data so the next build reads the stage again."""
        self._data = None
        self._data_key = None

    def _load(self, stage: object, link_paths: Sequence[str], joint_paths: Sequence[str]) -> RobotSynopticData | None:
        """Read the synoptic data for the stage, reusing the last read while the stage and paths are unchanged.

        Returns:
            The synoptic data, or None when there is no stage or the read failed.
        """
        if stage is None:
            return None
        key = (stage.GetRootLayer().identifier, tuple(link_paths), tuple(joint_paths))
        if key != self._data_key:
            try:
                self._data = read_robot_synoptic(stage, link_paths, joint_paths)
            except Exception as error:  # noqa: BLE001
                carb.log_warn(f"SysID: could not read the robot synoptic: {error}")
                self._data = None
            self._data_key = key
        return self._data

    def match_viewport(self) -> None:
        """Redraw the silhouettes from the active viewport's camera angle."""
        if self._data is None or not self._data.silhouettes:
            return
        try:
            from omni.kit.viewport.utility import get_active_viewport

            viewport = get_active_viewport()
            if viewport is None:
                raise ValueError("Open a viewport first")
            view = viewport.view
            axes = axes_from_view_matrix([[float(view[row][column]) for column in range(4)] for row in range(4)])
            self._data.silhouettes = reproject_silhouettes(self._data.silhouettes, axes)
            self._data.axes = axes
        except Exception as error:  # noqa: BLE001
            carb.log_warn(f"SysID: could not match the viewport angle: {error}")
            return
        self._request_rebuild()

    def _build_frame(self, empty_message: str | None) -> bool:
        """Build the dark panel with its Match Viewport control; return whether a scene follows."""
        self.cleanup()
        with ui.ZStack(height=SYNOPTIC_HEIGHT):
            ui.Rectangle(style={"background_color": _PANEL_BACKGROUND, "border_radius": 3})
            if empty_message is None:
                identity = sc.Matrix44(1.0)
                self._scene_view = sc.SceneView(
                    sc.CameraModel(identity, identity),
                    height=SYNOPTIC_HEIGHT,
                    aspect_ratio_policy=sc.AspectRatioPolicy.PRESERVE_ASPECT_FIT,
                    screen_aspect_ratio=1.0,
                )
            else:
                styled_label(
                    empty_message,
                    HELPER_TEXT_STYLE,
                    alignment=ui.Alignment.CENTER,
                    word_wrap=True,
                    style={"color": TEXT_MUTED},
                )
            with ui.VStack(spacing=0):
                ui.Spacer(height=8)
                with ui.HStack(height=22, spacing=8):
                    ui.Spacer(width=8)
                    ui.Button(
                        "Match Viewport",
                        width=125,
                        height=22,
                        enabled=empty_message is None,
                        tooltip="Use the active viewport camera angle.",
                        clicked_fn=self.match_viewport,
                        style=BUTTON_STYLE,
                    )
                    ui.Spacer()
                ui.Spacer()
        return empty_message is None

    @staticmethod
    def _draw_callout(
        anchor: tuple[float, float],
        text: str,
        icon_url: str,
        edge_color: Sequence[float],
        on_click: Callable[[], None],
    ) -> None:
        """Draw a labelled box at the side of the view with a leader to the selected element."""
        x, y = anchor
        center_x = 0.64 if x < 0 else -0.64
        center_y = max(-0.68, min(0.68, y))
        half_width = 0.30
        edge_x = center_x - half_width if center_x > 0 else center_x + half_width
        sc.Curve(
            [(x, y, 0.03), ((x + edge_x) / 2, center_y, 0.03), (edge_x, center_y, 0.03)],
            colors=[_CALLOUT_LEADER],
            thicknesses=[1.0],
            curve_type=sc.Curve.CurveType.LINEAR,
        )
        corners = [
            (center_x - half_width, center_y - 0.09, 0.04),
            (center_x + half_width, center_y - 0.09, 0.04),
            (center_x + half_width, center_y + 0.09, 0.04),
            (center_x - half_width, center_y + 0.09, 0.04),
        ]
        click = sc.ClickGesture(on_ended_fn=lambda _shape: on_click())
        sc.PolygonMesh(corners, [_CALLOUT_FILL] * 4, [4], [0, 1, 2, 3], wireframe=False, gesture=click)
        sc.Curve(corners + [corners[0]], colors=[edge_color], thicknesses=[1.0], curve_type=sc.Curve.CurveType.LINEAR)
        with sc.Transform(transform=sc.Matrix44.get_translation_matrix(center_x - 0.23, center_y, 0.06)):
            sc.Image(icon_url, 0.10, 0.10)
        with sc.Transform(transform=sc.Matrix44.get_translation_matrix(center_x - 0.15, center_y, 0.06)):
            sc.Label(text, color=_CALLOUT_TEXT, size=_CALLOUT_FONT_SIZE, alignment=ui.Alignment.LEFT_CENTER)

    def build_joints(
        self,
        stage: object,
        link_paths: Sequence[str],
        joint_paths: Sequence[str],
        selected_paths: set[str],
    ) -> None:
        """Draw the link silhouettes with one marker per joint; clicking a marker selects the joint.

        Args:
            stage: Open stage containing the robot.
            link_paths: Link prim paths of the robot.
            joint_paths: Joint prim paths of the robot, in the order the page lists them.
            selected_paths: Joint paths being edited.
        """
        data = self._load(stage, link_paths, joint_paths)
        if not self._build_frame(None if data is not None and data.joints else "No joints to show for this robot."):
            return
        layout = build_synoptic_layout(data.joints, data.up_axis, data.silhouettes, data.axes)
        selected = {index for index, joint in enumerate(data.joints) if joint.path in selected_paths}
        selected_bodies = {
            path for index in selected for path in (data.joints[index].parent_path, data.joints[index].child_path)
        }
        with self._scene_view.scene:
            self._draw_joint_scene(data, layout, selected, selected_bodies)

    def _draw_joint_scene(
        self,
        data: RobotSynopticData,
        layout: SynopticLayout,
        selected: set[int],
        selected_bodies: set[str],
    ) -> None:
        """Draw link silhouettes, or graph edges without them, then the joint nodes and the selected joint's callout.

        Args:
            data: Robot data the layout was built from.
            layout: Positions of the bodies, joint nodes, and edges.
            selected: Row indices of the selected joints.
            selected_bodies: Paths of the links to highlight.
        """
        # Draw the connected links last so their outlines stay legible where silhouettes overlap.
        for body in sorted(layout.bodies, key=lambda item: item.path in selected_bodies):
            positions = [(x, y, -0.02) for x, y in body.points]
            if len(positions) < 3:
                continue
            highlighted = body.path in selected_bodies
            sc.PolygonMesh(
                positions,
                [_SELECTED_BODY_FILL if highlighted else _BODY_FILL] * len(positions),
                [len(positions)],
                list(range(len(positions))),
                wireframe=False,
            )
            sc.Curve(
                positions + [positions[0]],
                colors=[_SELECTED_BODY_EDGE if highlighted else _BODY_EDGE],
                thicknesses=[3.0 if highlighted else 1.0],
                curve_type=sc.Curve.CurveType.LINEAR,
            )
        nodes = {node.row_index: node for node in layout.nodes}
        # Without silhouettes the joints are laid out as a graph, so draw its edges.
        for first, second in () if layout.bodies else layout.edges:
            start, end = nodes.get(first), nodes.get(second)
            if start is None or end is None:
                continue
            active = first in selected or second in selected
            sc.Line(
                (start.x, start.y, 0.0),
                (end.x, end.y, 0.0),
                color=_SELECTED if active else _LINK_LINE,
                thickness=5 if active else 3,
            )
        for node in layout.nodes:
            joint = data.joints[node.row_index]
            is_selected = node.row_index in selected
            color = _SELECTED if is_selected else (_JOINT_PRISMATIC if node.kind == "prismatic" else _JOINT)
            click = sc.ClickGesture(on_ended_fn=lambda _shape, path=joint.path: self._on_select_joint(path))
            with sc.Transform(transform=sc.Matrix44.get_translation_matrix(node.x, node.y, 0.05)):
                sc.PolygonMesh(list(_NODE_CIRCLE), [color] * 24, [24], list(range(24)), wireframe=False, gesture=click)
                if is_selected:
                    sc.Arc(_NODE_RADIUS + 0.012, axis=2, color=color, thickness=2, wireframe=True)
        if len(selected) == 1:
            index = next(iter(selected))
            node = nodes.get(index)
            if node is not None:
                joint = data.joints[index]
                self._draw_callout(
                    (node.x, node.y),
                    joint.name,
                    _joint_icon(node.kind),
                    _SELECTED,
                    lambda path=joint.path: self._on_select_joint(path),
                )

    def build_mass(
        self,
        stage: object,
        link_paths: Sequence[str],
        joint_paths: Sequence[str],
        selected_paths: set[str],
    ) -> None:
        """Draw the link silhouettes colored by authored mass; clicking a link selects it.

        Args:
            stage: Open stage containing the robot.
            link_paths: Link prim paths of the robot.
            joint_paths: Joint prim paths of the robot.
            selected_paths: Link paths being edited.
        """
        data = self._load(stage, link_paths, joint_paths)
        has_bodies = data is not None and bool(data.silhouettes)
        drawn = self._build_frame(None if has_bodies else "No link geometry to show for this robot.")
        minimum, maximum = mass_range([mass.mass for mass in data.masses.values()]) if data is not None else (0.0, 0.0)
        self._build_mass_legend(minimum, maximum, has_valid_mass=maximum > 0.0)
        if not drawn:
            return
        layout = build_synoptic_layout(data.joints, data.up_axis, data.silhouettes, data.axes)
        bodies = layout.bodies
        # A collider that carries its own mass is listed as a link; show it on the body it belongs to.
        selected_bodies = {owning_body_path(stage, path) for path in selected_paths}
        with self._scene_view.scene:
            for body in bodies:
                link = data.masses.get(body.path)
                mass = link.mass if link is not None else None
                is_selected = body.path in selected_bodies
                color = mass_heat_color(mass, minimum, maximum)
                positions = [(x, y, 0.0) for x, y in body.points]
                if len(positions) < 3:
                    continue
                click = sc.ClickGesture(on_ended_fn=lambda _shape, path=body.path: self._on_select_link(path))
                sc.PolygonMesh(
                    positions,
                    [color] * len(positions),
                    [len(positions)],
                    list(range(len(positions))),
                    wireframe=False,
                    gesture=click,
                )
                sc.Curve(
                    positions + [positions[0]],
                    colors=[_MASS_SELECTED_EDGE if is_selected else _BODY_EDGE],
                    thicknesses=[2.5 if is_selected else 1.0],
                    curve_type=sc.Curve.CurveType.LINEAR,
                )
                if is_selected and len(selected_bodies) == 1:
                    center = (
                        sum(point[0] for point in body.points) / len(body.points),
                        sum(point[1] for point in body.points) / len(body.points),
                    )
                    label = "no authored mass" if mass is None else f"{mass:.3g} kg"
                    self._draw_callout(
                        center,
                        f"{body.path.rsplit('/', 1)[-1]}\n{label}",
                        _LINK_ICON,
                        color,
                        lambda path=body.path: self._on_select_link(path),
                    )
            center_of_mass = normalized_point(data.world_com, data) if data.world_com is not None else None
            if center_of_mass is not None:
                x, y = center_of_mass
                sc.Line((x - 0.045, y, 0.08), (x + 0.045, y, 0.08), color=_COM_MARK, thickness=3)
                sc.Line((x, y - 0.045, 0.08), (x, y + 0.045, 0.08), color=_COM_MARK, thickness=3)

    @staticmethod
    def _build_mass_legend(minimum: float, maximum: float, *, has_valid_mass: bool) -> None:
        """Build the light-to-heavy scale that sits below the dark panel."""
        with ui.VStack(height=0, spacing=4):
            ui.Spacer(height=4)
            with ui.HStack(height=18):
                ui.Label(
                    f"Light {minimum:.3g} kg" if has_valid_mass else "Light",
                    elided_text=True,
                    style={"color": _abgr(mass_heat_color(1.0, 1.0, 2.0)), "font_size": 11},
                )
                ui.Label(
                    f"Heavy {maximum:.3g} kg" if has_valid_mass else "Heavy",
                    elided_text=True,
                    alignment=ui.Alignment.RIGHT_CENTER,
                    style={"color": _abgr(mass_heat_color(2.0, 1.0, 2.0)), "font_size": 11},
                )
            with ui.HStack(height=8, spacing=0):
                for index in range(_LEGEND_STEPS):
                    color = mass_heat_color(1.0 + index / (_LEGEND_STEPS - 1), 1.0, 2.0)
                    ui.Rectangle(width=ui.Fraction(1), style={"background_color": _abgr(color)})
            ui.Label(
                (
                    "No authored mass · Gray: missing or invalid"
                    if not has_valid_mass
                    else (
                        "Gray: missing or invalid · Yellow +: overall center of mass"
                        if minimum < maximum
                        else "Equal masses use the midpoint color · Yellow +: overall center of mass"
                    )
                ),
                height=0,
                word_wrap=True,
                style={"font_size": 10, "color": TEXT_MUTED},
            )
