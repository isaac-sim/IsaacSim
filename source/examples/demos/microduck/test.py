# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check scene setup, navigation, walking, and rendering."""

from __future__ import annotations

from contextlib import ExitStack, closing, redirect_stdout
from io import StringIO
from pathlib import Path
from typing import Any
from unittest.mock import patch

import main as example
import numpy as np
from isaacsim.viewports.manager import to_rgba8
from navigation import GoalNavigator, NavigationMode, plan_path

DURATION = 10.0  # Simulated-second cap; the robot reaches the near goal in about 2.5 s.
NEAR_GOAL = (-1.0, -1.5)  # 0.5 m from the spawn, clear of the nearby box.


def _modes_until_restart(navigator: GoalNavigator, position: tuple[float, float], up: float) -> set[NavigationMode]:
    # Hold the robot at one pose; return the modes seen before the navigator requests a restart.
    modes = set()
    for tick in range(3000):
        if navigator.update(tick * 0.02, position, 0.0, up)[1]:
            return modes
        modes.add(navigator.mode)
    raise AssertionError("The navigator did not restart the robot.")


def test_navigator() -> None:
    """Check the navigator branches that the short walk does not reach, without physics."""
    bounds = example.BOUNDS
    navigator = GoalNavigator([(-0.65, 0.1, 0.57, 0.5)], bounds)
    assert not navigator.set_goal((2.3, 0.0)) and navigator.notice == "Goal outside the walking area"
    for blocked, free in [((-0.414, -0.070), (-0.414, -0.21)), ((-0.754, 0.026), (-1.02, 0.026))]:
        assert navigator.set_goal(free) and not navigator.notice
        navigator.update(0.0, (-1.5, -1.5), 0.0, 1.0)
        assert navigator.mode == NavigationMode.NAVIGATE
        assert not navigator.set_goal(blocked)
        assert navigator.goal is None and navigator.mode == NavigationMode.HOLD
        assert navigator.notice == "Too close to an obstacle (0.30 m clearance required)"

    pen = [(1.0, 1.0, 2.0, 1.1), (1.0, 1.9, 2.0, 2.0), (1.0, 1.0, 1.1, 2.0), (1.9, 1.0, 2.0, 2.0)]
    navigator = GoalNavigator(pen, bounds)
    assert navigator.set_goal((1.5, 1.5))
    navigator.update(0.0, (-1.0, -1.0), 0.0, 1.0)
    assert (navigator.goal, navigator.notice) == (None, "No path")

    walls = [(-0.05, -1.0, 0.0, 1.0), (0.30, -1.0, 0.35, 1.0)]
    for x in (0.01, 0.02, 0.025, 0.1, 0.27, 0.29):
        ex, ey = plan_path((x, 0.0), (1.5, 0.0), walls, bounds)[0]
        crossed = [s for s in range(101) if abs(ey * s / 100) <= 1.0 and not 0.0 < x + (ex - x) * s / 100 < 0.30]
        assert not crossed, f"The escape from x={x} to {(ex, ey)} crosses a wall."

    navigator = GoalNavigator([], bounds)
    navigator.set_goal((1.0, -1.0))
    assert NavigationMode.RECOVER in _modes_until_restart(navigator, (0.0, -1.0), up=0.0)
    navigator = GoalNavigator([], bounds)
    navigator.set_goal((1.5, -1.0))
    assert NavigationMode.BACK_OFF in _modes_until_restart(navigator, (-1.0, -1.0), up=1.0)


def test_asset_roots() -> None:
    """Normalize filesystem roots without changing remote URLs."""
    local = Path(__file__).resolve().parent
    roots = [
        ("~/assets", str(Path.home() / "assets")),
        (".", str(Path.cwd())),
        (str(local), str(local)),
        (local.as_uri(), str(local)),
        ("https://example.com/assets", "https://example.com/assets"),
        ("ovstorage://example/assets", "ovstorage://example/assets"),
    ]
    if Path("C:").drive:
        roots.extend((root, str(Path(root).resolve())) for root in ("C:", "C:assets"))
    for root, expected in roots:
        with patch.object(example, "get_asset_root_path", return_value=root):
            assert example._asset_root() == expected


def test_footprints() -> None:
    """Include low colliders, even hidden ones, and ignore visual-only props."""
    from isaacsim.client.prims.shapes import Cube

    with closing(example.make_local_context()) as context:
        context.create()
        example.Stage(context).define_prim("/World/Props")
        for i in range(4):
            cube = Cube.define(context, f"/World/Props/Cube{i}", sizes=0.2)
            cube.set_local_poses(translations=[[float(i), 0.0, 1.0 if i == 3 else 0.0]])
            if i != 2:
                cube.apply_api("PhysicsCollisionAPI")
            if i == 1:
                example._author(cube, "visibility", "token", "invisible")
        context.finalize()
        with closing(example.make_usd_context(example.Backend.OVSTAGE)) as native:
            native.attach(context.stage_id)
            bounds = sorted(example._prop_footprints(native))
        np.testing.assert_allclose(bounds, [(i - 0.1, -0.1, i + 0.1, 0.1) for i in (0, 1)], atol=1e-6)


def test_rendering() -> None:
    """Keep the blue crates and textured floor visible after instance expansion."""
    with ExitStack() as stack:
        context = example.make_local_context()
        stack.callback(context.close)
        context.create()
        example._author_scene(context, example._asset_root())
        context.finalize()
        example._uninstance_scene(context)
        sim = example.make_simulation(
            context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        )
        stack.enter_context(sim)
        sim.create()
        viewport = example.Viewport(
            example.RenderProductSource(context, example._PRODUCT),
            navigation=example.CameraNavigation(path=example._CAMERA, eye=(3.6, -4.8, 3.4), target=(0.0, 0.3, 0.0)),
        )
        stack.enter_context(viewport)
        viewer = example.Viewer(viewport, example.ViewerConfig(desktop=False, rate=example.RationalRate(60, 1)))
        stack.enter_context(viewer)
        config = example.RendererConfig()
        config.provider_config = example.RtxConfig()
        config.render_products = [example._PRODUCT]
        config.rate = example.RationalRate(60, 1)
        renderer = example.make_renderer(config)
        stack.callback(renderer.close)
        sim.attach_participant("viewer_control", viewer.control, position=1)
        sim.attach_participant("renderer", renderer, position=2)
        clock = example.FrameClock(config.rate, realtime=False)
        for _ in range(120):
            sim.step(clock.next_interval_ns())
        pixels = to_rgba8(viewer.read_frame().read_pixels())
        # The crates are blue; the floor alone cannot satisfy this scene-presence check.
        assert np.mean((pixels[:, :, 2] > 1.5 * pixels[:, :, 0]) & (pixels[:, :, 2] > 60)) > 0.03
        assert pixels[200:450, 50:250, :3].mean() > 20, "The floor rendered black."


def test_uninstancing() -> None:
    """Expand nested instances without losing collider properties or per-instance transforms."""
    from isaacsim.usd.ovstage import borrow_stage
    from ovstage import instancing

    with closing(example.make_local_context()) as context:
        context.create_from_string("""#usda 1.0
            (
                upAxis = "Z"
                metersPerUnit = 1
                kilogramsPerUnit = 1
            )
            def Xform "Inner" {
                def Cube "Collider" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
                    double size = 2
                    rel material:binding = </Inner/Surface>
                }
                def Material "Surface" {}
            }
            def Xform "Shape" {
                def Xform "Nested" (
                    instanceable = true
                    prepend references = </Inner>
                ) {
                    double3 xformOp:translate = (0, 3, 0)
                    uniform token[] xformOpOrder = ["xformOp:translate"]
                }
            }
            def Xform "Group" {
                def Xform "Outer" (
                    instanceable = true
                    prepend references = </Shape>
                ) {}
            }
            def Xform "World" {
                def Scope "Props" {
                    def Xform "A" (prepend references = </Group>) {
                        double3 xformOp:translate = (2, 0, 0)
                        uniform token[] xformOpOrder = ["xformOp:translate"]
                    }
                    def Xform "B" (prepend references = </Group>) {
                        double3 xformOp:translate = (-2, 0, 0)
                        uniform token[] xformOpOrder = ["xformOp:translate"]
                    }
                }
            }
        """)
        context.finalize()
        with borrow_stage(context.stage_pointer) as stage:
            assert any(
                path.startswith("/World/Props/")
                for prototype in instancing.get_prototype_roots(stage)
                for path in instancing.get_instance_roots(stage, prototype)
            )
        example._uninstance_scene(context)
        with borrow_stage(context.stage_pointer) as stage:
            assert not any(
                path.startswith("/World/Props/")
                for prototype in instancing.get_prototype_roots(stage)
                for path in instancing.get_instance_roots(stage, prototype)
            )
        for name, x in (("A", 2), ("B", -2)):
            path = f"/World/Props/{name}/Outer/Nested/Collider"
            prim = example.Prim(context, [path])
            assert prim.has_api("PhysicsCollisionAPI").numpy().item()
            assert prim.get_attribute_values("size").numpy().item() == 2
            assert prim.get_relationship_targets("material:binding") == [[f"/World/Props/{name}/Outer/Nested/Surface"]]
            matrix = context.read([path], "omni:fabric:worldMatrix").numpy().reshape(4, 4)
            np.testing.assert_allclose(matrix[3, :3], [x, 3, 0])


def test() -> None:
    """Require the robot to reach a goal near its spawn without falling."""
    ups = []
    view = None

    class ObservedParticipant(example.PythonParticipant):
        """Expose the control view for reading the previous tick's marker state."""

        def initialize(self, control_view: example.SimulationView) -> None:
            nonlocal view
            view = control_view
            super().initialize(control_view)

    def requests() -> list[dict[str, Any]]:
        # Restart with a rejected replacement goal, then resume the walk at the same goal.
        tick = len(ups)
        if tick not in (10, 11, 12):
            return []
        paths = [example._GOAL_PATH, example._GOAL_RING, *(path for path, *_ in example._RIPPLE)]
        visibility = view.read(paths, "visibility")
        if tick == 10:
            assert "inherited" in visibility[2:]
            return [{"point": NEAR_GOAL}, {"point": (-0.414, -0.070)}, {"action": "restart"}]
        if tick == 11:
            assert visibility == ["invisible"] * len(paths)
            return [{"point": NEAR_GOAL}]
        assert visibility[:2] == ["inherited", "inherited"]
        return []

    class ObservedNavigator(GoalNavigator):
        """Record the base up-vector Z that the example passes to the navigator."""

        def update(self, t: float, position: tuple[float, float], yaw: float, up: float) -> tuple[list[float], bool]:
            ups.append(up)
            return super().update(t, position, yaw, up)

    configure_scene = example._configure_scene

    def checked_scene(
        stage_id: int, configuration: example.PolicyEnvConfig, physics: dict[str, Any]
    ) -> tuple[str, list[example.Footprint]]:
        result = configure_scene(stage_id, configuration, physics)
        with closing(example.make_usd_context(example.Backend.OVSTAGE)) as context:
            context.attach(stage_id)
            for name, _, _ in example.PROPS:
                paths = example.find_matching_prim_paths(context, f"/World/Props/{name}", traverse=True)
                props = example.Prim(context, paths)
                assert props.is_a("Gprim").numpy().any(), f"Prop {name} did not load."
                assert not props.has_api("PhysicsRigidBodyAPI").numpy().any(), f"Prop {name} is not static."
                if name in {"CrateWest", "CrateEast", "CaseEast", "CaseSouth"}:
                    assert props.has_api("PhysicsCollisionAPI").numpy().any(), f"Prop {name} has no colliders."
        assert len(result[1]) == 14, "The scene footprints changed."
        assert GoalNavigator(result[1], example.BOUNDS).set_goal((-1.0, 0.1)), "An expected free goal is blocked."
        return result

    output = StringIO()
    with (
        redirect_stdout(output),
        patch.object(example, "_configure_scene", checked_scene),
        patch.dict(example.GOALS, Near=NEAR_GOAL),
        patch.object(example, "GoalNavigator", ObservedNavigator),
        patch.object(example, "PythonParticipant", ObservedParticipant),
        patch.object(example.Dashboard, "requests", side_effect=requests),
    ):
        reached = example.main(["--headless", "--goals", "Near", "--duration", str(DURATION)])
    # A restart needs seconds on the ground, so check the base orientation; NaN also fails.
    assert ups and all(up > 0.5 for up in ups), f"The robot fell (lowest up {min(ups, default=float('nan')):.2f})."
    assert reached == 1, "The robot did not reach the near goal."
    assert output.getvalue().splitlines()[-1] == "Reached 1 of 4 goals; restarts 0."


def test_forced_restart() -> None:
    """Force a restart: the next control tick reads the reset root pose and the reset joint targets.

    The reset is applied before physics' next step, and the restarting tick neither runs the policy nor writes its
    targets, so the targets that physics holds until the next tick are the reset ones.
    """
    restart_call = 50
    seen: dict[str, Any] = {}
    reset_articulation = example.reset_articulation

    def observed_reset(robot: example.Articulation, configuration: example.PolicyEnvConfig) -> None:
        seen["robot"], seen["configuration"], seen["names"] = robot, configuration, robot.dof_names
        reset_articulation(robot, configuration)

    class RestartingNavigator(GoalNavigator):
        """Report a fall on one call, and record what the next control tick reads."""

        calls = 0

        def update(self, t: float, position: tuple[float, float], yaw: float, up: float) -> tuple[list[float], bool]:
            RestartingNavigator.calls += 1
            if RestartingNavigator.calls == restart_call + 1:
                seen["position"] = position
                seen["targets"] = seen["robot"].get_dof_position_targets().numpy()[0].copy()
            velocity, fallen = super().update(t, position, yaw, up)
            return velocity, fallen or RestartingNavigator.calls == restart_call

    with (
        patch.dict(example.GOALS, Near=NEAR_GOAL),
        patch.object(example, "GoalNavigator", RestartingNavigator),
        patch.object(example, "reset_articulation", observed_reset),
    ):
        example.main(["--headless", "--goals", "Near", "--duration", "3"])
    assert "targets" in seen, "The run ended before the control tick after the restart."
    configuration = seen["configuration"]
    initial = configuration.scene_entity_initial_state("robot").position
    # One physics step at most separates the reset from this read; the walk moved the robot well past this.
    np.testing.assert_allclose(seen["position"], initial[:2], atol=5e-3)
    defaults, _ = configuration.scene_entity_joint_default_state("robot", seen["names"])
    np.testing.assert_allclose(seen["targets"], defaults, atol=1e-5)


if __name__ == "__main__":
    test_navigator()
    test_asset_roots()
    test_footprints()
    test_uninstancing()
    test()
    test_forced_restart()
    test_rendering()
    print("navigation policy example passed.")
