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

"""Unit tests for the virtual gantry force law.

The real physics-tensors articulation view only exists inside a running Kit;
these tests use a duck-typed stand-in that records every
``apply_forces_and_torques_at_position`` call so we can assert magnitude,
direction and one-sided damping against the same math the MuJoCo plugin runs.
The force law is pure Python, so no stage or simulation is required.
"""

import math
from unittest import mock

import omni.kit.test
from isaacsim.robot_setup.virtual_gantry import virtual_gantry as vg
from isaacsim.robot_setup.virtual_gantry._runtime import VirtualGantryManager
from isaacsim.robot_setup.virtual_gantry.virtual_gantry import (
    VirtualGantry,
    VirtualGantryConfig,
    _quat_rotate_wxyz,
)


class _FakeView:
    """Minimal stand-in for the physics-tensors articulation view.

    Args:
        link_transforms: Canned link transforms the fake view returns.
    """

    def __init__(self, link_transforms: list) -> None:
        self._link_transforms = link_transforms
        self.count = len(link_transforms)
        self.max_links = max(len(row) for row in link_transforms)
        self.applied_calls = []

    def get_link_transforms(self) -> list:
        """Return the canned link transforms the gantry reads each step.

        Returns:
            The resulting list.
        """
        return self._link_transforms

    def apply_forces_and_torques_at_position(
        self,
        force_data: object,
        torque_data: object,
        position_data: object,
        indices: object,
        is_global: bool,
    ) -> None:
        """Record one wrench application so a test can assert on what was applied.

        Args:
            force_data: Per-link force buffer.
            torque_data: Per-link torque buffer.
            position_data: Per-link application points.
            indices: Indices of the articulations to write.
            is_global: Whether the wrench is expressed in world space.
        """
        self.applied_calls.append(
            {
                "force": [list(map(float, row)) for row in force_data[0]],
                "position": [list(map(float, row)) for row in position_data[0]],
                "is_global": is_global,
            }
        )


class _FakeArticulation:
    """Mimics enough of isaacsim.core.experimental.prims.Articulation.

    Args:
        link_names: Names of the articulation links.
        link_transforms: Canned link transforms the fake view returns.
    """

    def __init__(self, link_names: list, link_transforms: list) -> None:
        self.link_names = link_names
        self._physics_articulation_view = _FakeView(link_transforms)


def _make_articulation(attach_xyz: tuple, body_offset: tuple = (0.0, 0.0, 0.3)) -> "_FakeArticulation":
    """Build a fake articulation whose attach point sits at ``attach_xyz``.

    Args:
        attach_xyz: Desired world position of the attach point.
        body_offset: Body-local offset from the link origin to the attach point.

    Returns:
        The requested value.
    """
    lx, ly, lz = (attach_xyz[i] - body_offset[i] for i in range(3))
    return _FakeArticulation(["torso_link"], [[(lx, ly, lz, 0.0, 0.0, 0.0, 1.0)]])


def _move_articulation(art: "_FakeArticulation", attach_xyz: tuple, body_offset: tuple = (0.0, 0.0, 0.3)) -> None:
    """Move the fake articulation so its attach point sits at ``attach_xyz``.

    Args:
        art: The fake articulation to move.
        attach_xyz: Desired world position of the attach point.
        body_offset: Body-local offset from the link origin to the attach point.
    """
    lx, ly, lz = (attach_xyz[i] - body_offset[i] for i in range(3))
    art._physics_articulation_view._link_transforms = [[(lx, ly, lz, 0.0, 0.0, 0.0, 1.0)]]


class TestVirtualGantryForceLaw(omni.kit.test.AsyncTestCase):
    """Pure-math force-law tests; warp is forced off so the fake view sees lists."""

    _WARP_SENTINEL = object()

    async def setUp(self) -> None:
        """Force the list fallback path so the fake view sees plain lists."""
        # In a live Kit, warp is importable and apply() would feed real warp
        # arrays to the fake view (which can't item-index them). Force the
        # list fallback path so apply() delivers plain lists instead.
        self._saved_warp = getattr(vg._import_warp, "_module", self._WARP_SENTINEL)
        vg._import_warp._module = None

    async def tearDown(self) -> None:
        """Restore the warp module state saved in :meth:`setUp`."""
        if self._saved_warp is self._WARP_SENTINEL:
            if hasattr(vg._import_warp, "_module"):
                delattr(vg._import_warp, "_module")
        else:
            vg._import_warp._module = self._saved_warp

    def test_quat_rotate_identity(self) -> None:
        """The identity quaternion must leave a vector unchanged."""
        v = _quat_rotate_wxyz((1.0, 0.0, 0.0, 0.0), (0.1, 0.2, 0.3))
        for got, exp in zip(v, (0.1, 0.2, 0.3)):
            self.assertAlmostEqual(got, exp, places=9)

    def test_rope_force_zero_when_slack(self) -> None:
        """A body above the rope length is unsupported: the rope applies nothing."""
        cfg = VirtualGantryConfig(rope_length=1.0, anchor_z=1.5)
        art = _make_articulation((0.0, 0.0, 1.0))  # rope_dist 0.5 < 1.0
        cmd = VirtualGantry(art, cfg).step(1.0 / 60.0)
        self.assertFalse(cmd.applied)
        self.assertEqual(art._physics_articulation_view.applied_calls, [])

    def test_rope_force_direction_and_spring(self) -> None:
        """Past the rope length the force pulls back toward the anchor and scales with kp."""
        cfg = VirtualGantryConfig(rope_length=0.5, anchor_z=1.5, kp_pos=5000.0, kd_pos=800.0)
        art = _make_articulation((0.0, 0.0, 0.5))
        cmd = VirtualGantry(art, cfg).step(1.0 / 60.0)
        self.assertTrue(cmd.applied)
        fx, fy, fz = cmd.force_world
        self.assertAlmostEqual(fx, 0.0, places=6)
        self.assertAlmostEqual(fy, 0.0, places=6)
        self.assertAlmostEqual(fz, 2500.0, places=3)  # 5000 * (1.0 - 0.5), no damping yet

    def test_one_sided_damping(self) -> None:
        """Damping resists falling only; it must never add force to a rising body."""
        cfg = VirtualGantryConfig(rope_length=0.5, anchor_z=1.5, kp_pos=5000.0, kd_pos=800.0, ema_alpha=1.0)
        art = _make_articulation((0.0, 0.0, 0.5))
        g = VirtualGantry(art, cfg)
        dt = 1.0 / 60.0
        g.step(dt)
        _move_articulation(art, (0.0, 0.0, 0.44))  # extending
        ce = g.step(dt)
        expected = 5000.0 * (1.06 - 0.5) + 800.0 * (0.06 / dt)
        self.assertAlmostEqual(ce.force_world[2], expected, delta=abs(expected) * 1e-5)
        _move_articulation(art, (0.0, 0.0, 0.48))  # contracting -> no damping
        cc = g.step(dt)
        self.assertAlmostEqual(cc.force_world[2], 5000.0 * (1.02 - 0.5), delta=5e-2)

    def test_force_matches_reference_formula(self) -> None:
        """The applied wrench matches the reference spring-damper formula exactly."""
        cfg = VirtualGantryConfig(rope_length=0.5, anchor_z=1.5, kp_pos=5000.0, kd_pos=800.0, ema_alpha=1.0)
        art = _make_articulation((0.1, -0.2, 0.4))
        g = VirtualGantry(art, cfg)
        dt = 1.0 / 240.0
        g.step(dt)
        new_attach = (0.12, -0.18, 0.38)
        _move_articulation(art, new_attach)
        cmd = g.step(dt)
        anchor = (0.1, -0.2, 1.5)
        dx, dy, dz = (new_attach[i] - anchor[i] for i in range(3))
        rope_dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        prev_dx, prev_dy, prev_dz = 0.1 - anchor[0], -0.2 - anchor[1], 0.4 - anchor[2]
        prev_rope_dist = math.sqrt(prev_dx**2 + prev_dy**2 + prev_dz**2)
        rate = (rope_dist - prev_rope_dist) / dt
        damp = 800.0 * rate if rate > 0 else 0.0
        tension = 5000.0 * (rope_dist - 0.5) + damp
        for got, comp in zip(cmd.force_world, (dx, dy, dz)):
            self.assertAlmostEqual(got, -tension * comp / rope_dist, delta=1e-5)

    def test_unknown_body_disables(self) -> None:
        """An attach body missing from the articulation disables the gantry instead of raising."""
        cfg = VirtualGantryConfig(body_name="nonexistent", enabled=True)
        art = _FakeArticulation(["torso_link"], [[(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)]])
        g = VirtualGantry(art, cfg)
        self.assertFalse(g.is_enabled())
        self.assertFalse(g.step(1.0 / 60.0).applied)

    def test_toggle(self) -> None:
        """Toggling off stops applying force; toggling on resumes it."""
        cfg = VirtualGantryConfig(rope_length=0.5, ema_alpha=1.0)
        g = VirtualGantry(_make_articulation((0.0, 0.0, 0.5)), cfg)
        self.assertTrue(g.is_enabled())
        g.toggle()
        self.assertFalse(g.is_enabled())
        g.toggle()
        self.assertTrue(g.is_enabled())

    def test_adjust_rope_length_clamps_max(self) -> None:
        """Lengthening the rope saturates at the configured maximum."""
        cfg = VirtualGantryConfig(anchor_z=1.5, rope_length=0.5, ema_alpha=1.0)
        g = VirtualGantry(_make_articulation((0.0, 0.0, 0.5)), cfg)
        g.step(1.0 / 60.0)
        g.adjust_rope_length(+10.0)
        self.assertAlmostEqual(g.current_rope_length(), 2.25, places=9)  # 1.5 * 1.5

    def test_anchor_provider_drives_anchor(self) -> None:
        """With a provider the anchor follows the provided point, not the captured spawn x/y."""
        # With a provider, the anchor is the provided point (not auto-captured x/y).
        cfg = VirtualGantryConfig(rope_length=0.5, ema_alpha=1.0)
        art = _make_articulation((0.0, 0.0, 0.5))
        g = VirtualGantry(art, cfg, anchor_provider=lambda: (1.0, 0.0, 1.5))
        cmd = g.step(1.0 / 60.0)
        self.assertTrue(cmd.applied)
        # rope_vec = attach(0,0,0.5) - anchor(1,0,1.5) = (-1,0,-1); force points
        # toward the anchor, i.e. +x and +z.
        self.assertGreater(cmd.force_world[0], 0.0)
        self.assertGreater(cmd.force_world[2], 0.0)
        self.assertEqual(g._anchor[0], 1.0)

    def test_anchor_provider_moves_live(self) -> None:
        """Moving the provider between steps moves the anchor on the next step."""
        cfg = VirtualGantryConfig(rope_length=0.5, ema_alpha=1.0)
        art = _make_articulation((0.0, 0.0, 0.5))
        anchor = {"p": (0.0, 0.0, 1.5)}
        g = VirtualGantry(art, cfg, anchor_provider=lambda: anchor["p"])
        g.step(1.0 / 60.0)
        anchor["p"] = (0.5, 0.0, 1.5)  # operator drags the anchor
        g.step(1.0 / 60.0)
        self.assertEqual(g._anchor[0], 0.5)

    def test_transient_adjust_does_not_survive_reenable(self) -> None:
        """``[`` / ``]`` tweak the live rope only; re-enabling re-derives the length."""
        # [ / ] adjustments mutate the live rope only; a re-enable re-derives.
        cfg = VirtualGantryConfig(anchor_z=1.5, ema_alpha=1.0)  # rope_length auto
        art = _make_articulation((0.0, 0.0, 0.5))
        g = VirtualGantry(art, cfg)
        g.step(1.0 / 60.0)
        self.assertAlmostEqual(g.current_rope_length(), 1.0, places=6)  # |1.5 - 0.5|
        g.adjust_rope_length(-0.3)
        self.assertAlmostEqual(g.current_rope_length(), 0.7, places=6)
        g.disable()
        g.enable()
        g.step(1.0 / 60.0)
        self.assertAlmostEqual(g.current_rope_length(), 1.0, places=6)  # back to auto

    def test_configured_rope_length_survives_reenable(self) -> None:
        """A configured rope length is persistent and survives a re-enable."""
        # set_configured_rope_length is persistent: a re-enable restores it.
        cfg = VirtualGantryConfig(anchor_z=1.5, ema_alpha=1.0)  # rope_length auto
        art = _make_articulation((0.0, 0.0, 0.5))
        g = VirtualGantry(art, cfg)
        g.step(1.0 / 60.0)
        g.set_configured_rope_length(0.6)
        self.assertAlmostEqual(g.current_rope_length(), 0.6, places=6)
        g.disable()
        g.enable()
        g.step(1.0 / 60.0)
        self.assertAlmostEqual(g.current_rope_length(), 0.6, places=6)  # persisted
        # A negative value reverts to auto-derivation on the next capture.
        g.set_configured_rope_length(-1.0)
        g.disable()
        g.enable()
        g.step(1.0 / 60.0)
        self.assertAlmostEqual(g.current_rope_length(), 1.0, places=6)


class TestVirtualGantrySchemaBridge(omni.kit.test.AsyncTestCase):
    """Schema-driven authoring + prim<->config bridge, against a real USD stage."""

    async def setUp(self) -> None:
        """Create the in-memory stage each schema-bridge test authors onto."""
        from pxr import Usd

        self._stage = Usd.Stage.CreateInMemory()

    async def tearDown(self) -> None:
        """Drop the in-memory stage."""
        self._stage = None

    def test_create_unwired_authors_typed_prim(self) -> None:
        """Creating without a robot still authors a typed prim carrying the schema defaults."""
        from isaacsim.robot_setup.virtual_gantry.create import create_virtual_gantry

        prim = create_virtual_gantry(self._stage, parent_path="/World", anchor_z=2.0)
        self.assertEqual(prim.GetTypeName(), vg.GANTRY_PRIM_TYPE)
        # Schema defaults are present on the fresh prim.
        self.assertIsNotNone(prim.GetAttribute(vg._ATTR_STIFFNESS).Get())
        # No articulation on the stage -> relationships stay empty.
        self.assertEqual(prim.GetRelationship(vg._REL_ATTACH_BODY).GetTargets(), [])
        # Anchor sits at the requested world height.
        self.assertAlmostEqual(vg.anchor_from_prim(prim)[2], 2.0, places=6)

    def test_create_is_unique(self) -> None:
        """A second create must not collide with the first prim's path."""
        from isaacsim.robot_setup.virtual_gantry.create import create_virtual_gantry

        a = create_virtual_gantry(self._stage, parent_path="/World")
        b = create_virtual_gantry(self._stage, parent_path="/World")
        self.assertNotEqual(a.GetPath(), b.GetPath())

    def test_create_autowires_articulation(self) -> None:
        """With a single robot on stage both relationships are wired automatically."""
        from isaacsim.robot_setup.virtual_gantry.create import create_virtual_gantry
        from pxr import UsdGeom, UsdPhysics

        robot = UsdGeom.Xform.Define(self._stage, "/World/robot").GetPrim()
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        torso = UsdGeom.Xform.Define(self._stage, "/World/robot/torso_link").GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(torso)

        prim = create_virtual_gantry(self._stage, parent_path="/World")
        self.assertEqual(vg.attach_body_name_from_prim(prim), "torso_link")
        self.assertEqual(vg.articulation_path_from_prim(prim), "/World/robot")

    def test_create_wires_the_hinted_robot_on_a_multi_robot_stage(self) -> None:
        """The hint must select both the articulation *and* its own attach link.

        With ArticulationRootAPI on each robot's top-level Xform, widening the
        link search to the root's parent reaches the shared scope and can pick a
        sibling robot's torso.
        """
        from isaacsim.robot_setup.virtual_gantry.create import create_virtual_gantry
        from pxr import UsdGeom, UsdPhysics

        for name in ("g1_a", "g1_b"):
            robot = UsdGeom.Xform.Define(self._stage, f"/World/{name}").GetPrim()
            UsdPhysics.ArticulationRootAPI.Apply(robot)
            torso = UsdGeom.Xform.Define(self._stage, f"/World/{name}/torso_link").GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(torso)

        # g1_b is second in depth-first order, so a stage-wide link search
        # would return g1_a's torso.
        prim = create_virtual_gantry(self._stage, parent_path="/World", wire_hint="/World/g1_b")
        self.assertEqual(vg.articulation_path_from_prim(prim), "/World/g1_b")
        self.assertEqual(
            vg._first_target(prim, vg._REL_ATTACH_BODY).pathString,
            "/World/g1_b/torso_link",
        )

    def test_create_hint_does_not_prefix_match_a_sibling(self) -> None:
        """A hint of /World/g1 must not match /World/g1_a by string prefix."""
        from isaacsim.robot_setup.virtual_gantry.create import create_virtual_gantry
        from pxr import UsdGeom, UsdPhysics

        for name in ("g1_a", "g1"):
            robot = UsdGeom.Xform.Define(self._stage, f"/World/{name}").GetPrim()
            UsdPhysics.ArticulationRootAPI.Apply(robot)
            torso = UsdGeom.Xform.Define(self._stage, f"/World/{name}/torso_link").GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(torso)

        prim = create_virtual_gantry(self._stage, parent_path="/World", wire_hint="/World/g1")
        self.assertEqual(vg.articulation_path_from_prim(prim), "/World/g1")

    def test_config_from_prim_round_trips(self) -> None:
        """Every schema attribute survives a write-then-read round trip."""
        import isaacsim.robot_setup.virtual_gantry_schema as gantry_schema

        path = "/World/VirtualGantry"
        prim = gantry_schema.CreateVirtualGantry(self._stage, path)
        A = gantry_schema.Attributes
        prim.GetAttribute(A.GANTRY_STIFFNESS.name).Set(1234.0)
        prim.GetAttribute(A.GANTRY_DAMPING.name).Set(56.0)
        prim.GetAttribute(A.GANTRY_ROPE_LENGTH.name).Set(0.7)
        prim.GetAttribute(A.GANTRY_EMA_ALPHA.name).Set(0.3)
        prim.GetAttribute(A.GANTRY_MIN_ROPE_LENGTH.name).Set(0.05)
        prim.GetAttribute(A.GANTRY_ENABLED.name).Set(False)

        cfg = vg.config_from_prim(prim)
        self.assertAlmostEqual(cfg.kp_pos, 1234.0, places=6)
        self.assertAlmostEqual(cfg.kd_pos, 56.0, places=6)
        self.assertAlmostEqual(cfg.rope_length, 0.7, places=6)
        self.assertAlmostEqual(cfg.ema_alpha, 0.3, places=6)
        self.assertAlmostEqual(cfg.min_rope_length, 0.05, places=6)
        self.assertFalse(cfg.enabled)

    def test_negative_rope_length_means_auto(self) -> None:
        """A negative rope length is the sentinel for auto-derive, not a literal length."""
        import isaacsim.robot_setup.virtual_gantry_schema as gantry_schema

        prim = gantry_schema.CreateVirtualGantry(self._stage, "/World/VirtualGantry")
        prim.GetAttribute(gantry_schema.Attributes.GANTRY_ROPE_LENGTH.name).Set(-1.0)
        self.assertIsNone(vg.config_from_prim(prim).rope_length)

    def test_write_status_to_prim(self) -> None:
        """The runtime status token is written back onto the prim."""
        import isaacsim.robot_setup.virtual_gantry_schema as gantry_schema

        prim = gantry_schema.CreateVirtualGantry(self._stage, "/World/VirtualGantry")
        vg.write_status_to_prim(prim, "Taut")
        self.assertEqual(prim.GetAttribute(vg._ATTR_STATUS).Get(), "Taut")


class TestVirtualGantryManagerScan(omni.kit.test.AsyncTestCase):
    """Gantry-prim discovery: one full traversal, then only resynced subtrees."""

    async def setUp(self) -> None:
        """Create an in-memory stage with one gantry and an unrelated subtree."""
        from pxr import Usd

        self._stage = Usd.Stage.CreateInMemory()
        self._stage.DefinePrim("/World/Gantry_A", vg.GANTRY_PRIM_TYPE)
        for i in range(10):
            self._stage.DefinePrim(f"/World/Warehouse/Rack_{i}", "Xform")
        self._manager = VirtualGantryManager()
        self._manager.discover(self._stage)

    async def tearDown(self) -> None:
        """Revoke the manager's listener and drop the stage."""
        self._manager.reset(clear_overlay=False)
        self._stage = None

    def test_first_sync_finds_existing_gantries(self) -> None:
        """The initial full scan finds every gantry prim and nothing else."""
        self.assertEqual(self._manager._candidates, {"/World/Gantry_A"})
        self.assertEqual(self._manager._dirty_paths, set())

    def test_value_edits_do_not_request_a_scan(self) -> None:
        """Attribute value writes (status, transforms) must not trigger a re-scan."""
        prim = self._stage.GetPrimAtPath("/World/Gantry_A")
        vg.write_status_to_prim(prim, "Taut")
        vg.write_status_to_prim(prim, "Slack")
        self.assertEqual(self._manager._dirty_paths, set())

    def test_added_gantry_is_found_without_a_full_scan(self) -> None:
        """An inactive structural notice discovers only its changed subtree."""
        from pxr import Usd

        with mock.patch.object(Usd.Stage, "Traverse", side_effect=AssertionError("Unexpected full scan")):
            self._stage.DefinePrim("/World/Robots/Gantry_B", vg.GANTRY_PRIM_TYPE)
        self.assertEqual(self._manager._dirty_paths, set())
        self.assertEqual(self._manager._candidates, {"/World/Gantry_A", "/World/Robots/Gantry_B"})

    def test_removed_or_deactivated_gantry_is_dropped(self) -> None:
        """Deleting or deactivating a gantry prim (or an ancestor) removes it."""
        self._stage.DefinePrim("/World/Robots/Gantry_B", vg.GANTRY_PRIM_TYPE)
        self._manager._refresh_candidates(self._stage)

        self._stage.RemovePrim("/World/Gantry_A")
        self._stage.GetPrimAtPath("/World/Robots").SetActive(False)
        self._manager._refresh_candidates(self._stage)
        self.assertEqual(self._manager._candidates, set())

    def test_retyped_prim_is_tracked(self) -> None:
        """Changing a prim's type to or from the gantry type updates the set."""
        self._stage.GetPrimAtPath("/World/Warehouse/Rack_3").SetTypeName(vg.GANTRY_PRIM_TYPE)
        self._stage.GetPrimAtPath("/World/Gantry_A").SetTypeName("Xform")
        self._manager._refresh_candidates(self._stage)
        self.assertEqual(self._manager._candidates, {"/World/Warehouse/Rack_3"})

    def test_reset_stops_listening(self) -> None:
        """After reset the listener is revoked and the next play does a full scan."""
        self._manager.reset(clear_overlay=False)
        self.assertIsNone(self._manager._listener)
        self.assertIsNone(self._manager._dirty_paths)

        self._stage.DefinePrim("/World/Gantry_B", vg.GANTRY_PRIM_TYPE)
        self.assertIsNone(self._manager._dirty_paths)


class TestVirtualGantryManagerLifecycle(omni.kit.test.AsyncTestCase):
    """Real USD discovery with instrumented physics and rendering boundaries."""

    async def setUp(self) -> None:
        """Create a robot and controllable gantry without a physics engine."""
        from pxr import Sdf, Usd, UsdGeom, UsdPhysics

        self._stage = Usd.Stage.CreateInMemory()
        robot = UsdGeom.Xform.Define(self._stage, "/World/robot").GetPrim()
        UsdPhysics.ArticulationRootAPI.Apply(robot)
        UsdGeom.Xform.Define(self._stage, "/World/robot/torso_link")
        self._prim = UsdGeom.Xform.Define(self._stage, "/World/Gantry").GetPrim()
        self._prim.SetTypeName(vg.GANTRY_PRIM_TYPE)
        self._prim.CreateAttribute(vg._ATTR_ENABLED, Sdf.ValueTypeNames.Bool).Set(True)
        self._prim.CreateAttribute(vg._ATTR_VISUALIZE, Sdf.ValueTypeNames.Bool).Set(False)
        self._prim.CreateRelationship(vg._REL_ATTACH_BODY).SetTargets(["/World/robot/torso_link"])
        self._prim.CreateRelationship(vg._REL_ARTICULATION).SetTargets(["/World/robot"])
        self._manager = VirtualGantryManager()
        self._manager.discover(self._stage)
        self._art = _make_articulation((0, 0, 1))
        self._build_patch = mock.patch.object(self._manager, "_make_articulation", return_value=self._art)
        self._build = self._build_patch.start()
        self._warp_patch = mock.patch.object(vg._import_warp, "_module", None, create=True)
        self._warp_patch.start()

    async def tearDown(self) -> None:
        """Release the notice listener and instrumented dependencies."""
        self._manager.reset(clear_overlay=False)
        self._build_patch.stop()
        self._warp_patch.stop()
        self._stage = None

    def _start(self) -> bool:
        """Prepare and start the test manager against the in-memory stage.

        Returns:
            Whether the manager has any admitted runtime ropes.
        """
        self._manager.prepare(self._stage)
        return self._manager.start()

    def test_disabled_and_unwired_have_zero_runtime_work(self) -> None:
        """Never-enabled/unwired candidates cannot construct or touch physics/rendering."""
        self._prim.GetAttribute(vg._ATTR_ENABLED).Set(False)
        with mock.patch.object(vg.VirtualGantry, "_draw_gantry") as draw:
            self.assertFalse(self._start())
            for _ in range(40):
                self.assertFalse(self._manager.step(1 / 60))
            self._build.assert_not_called()
            draw.assert_not_called()
        self._manager.suspend(self._stage, stopped=True)
        self._prim.GetAttribute(vg._ATTR_ENABLED).Set(True)
        self._prim.GetRelationship(vg._REL_ATTACH_BODY).ClearTargets(True)
        self.assertFalse(self._start())
        self._build.assert_not_called()

    def test_prepare_only_filters_descriptors_after_inactive_edits(self) -> None:
        """Structural notices reconcile before Play; preparation never discovers."""
        from pxr import Usd

        self._stage.DefinePrim("/World/NewGantry", vg.GANTRY_PRIM_TYPE)
        self.assertIn("/World/NewGantry", self._manager._descriptors)
        with (
            mock.patch.object(self._manager, "_sync", side_effect=AssertionError("Preparation sync")),
            mock.patch.object(self._manager, "discover", side_effect=AssertionError("Preparation discovery")),
            mock.patch.object(Usd.Stage, "Traverse", side_effect=AssertionError("Preparation traversal")),
            mock.patch.object(Usd, "PrimRange", side_effect=AssertionError("Preparation subtree scan")),
        ):
            self.assertTrue(self._manager.prepare(self._stage))

    def test_runtime_never_discovers_or_retries(self) -> None:
        """Active edits do not scan, watch, construct or admit candidates."""
        from pxr import Usd

        self.assertTrue(self._start())
        self.assertIsNone(self._manager._listener)
        self._stage.DefinePrim("/World/NewGantry", vg.GANTRY_PRIM_TYPE)
        with (
            mock.patch.object(self._manager, "_sync", side_effect=AssertionError("Runtime sync")),
            mock.patch.object(self._manager, "_watch", side_effect=AssertionError("Runtime watch")),
            mock.patch.object(Usd.Stage, "Traverse", side_effect=AssertionError("Runtime traversal")),
            mock.patch.object(Usd, "PrimRange", side_effect=AssertionError("Runtime subtree scan")),
        ):
            for _ in range(40):
                self.assertTrue(self._manager.step(1 / 60))
        self.assertEqual(self._build.call_count, 1)
        self.assertNotIn("/World/NewGantry", self._manager._gantries)

    def test_attribute_edits_are_read_at_prepare_without_notices(self) -> None:
        """Existing enabled/wiring attributes need no changed-info observer."""
        self._prim.GetAttribute(vg._ATTR_ENABLED).Set(False)
        self.assertFalse(self._manager._dirty_paths)
        self.assertFalse(self._start())
        self._manager.suspend(self._stage)
        self._prim.GetAttribute(vg._ATTR_ENABLED).Set(True)
        self.assertFalse(self._manager._dirty_paths)
        self.assertTrue(self._start())

    def test_runtime_enable_waits_for_next_boundary(self) -> None:
        """A disabled candidate is not admitted by an active attribute edit."""
        self._prim.GetAttribute(vg._ATTR_ENABLED).Set(False)
        self.assertFalse(self._start())
        self._prim.GetAttribute(vg._ATTR_ENABLED).Set(True)
        self.assertFalse(self._manager.step(1 / 60))
        self._build.assert_not_called()
        self._manager.suspend(self._stage)
        self.assertTrue(self._start())

    def test_disable_removes_before_tunables_status_or_step(self) -> None:
        """A removed rope does one cleanup and never receives subsequent work."""
        self.assertTrue(self._start())
        gantry = self._manager._gantries[str(self._prim.GetPath())][0]
        self._prim.GetAttribute(vg._ATTR_ENABLED).Set(False)
        with (
            mock.patch.object(gantry, "disable", wraps=gantry.disable) as disable,
            mock.patch.object(gantry, "update_tunables") as tune,
            mock.patch.object(gantry, "step") as step,
            mock.patch("isaacsim.robot_setup.virtual_gantry._runtime.write_status_to_prim") as status,
        ):
            for _ in range(3):
                self.assertFalse(self._manager.step(1 / 60))
            disable.assert_called_once()
            tune.assert_not_called()
            step.assert_not_called()
            status.assert_called_once_with(self._prim, "Disabled")
        self._prim.GetAttribute(vg._ATTR_ENABLED).Set(True)
        self.assertFalse(self._manager.step(1 / 60))

    def test_deleted_and_deactivated_members_are_removed(self) -> None:
        """Cached prims are checked without an active USD listener."""
        self.assertTrue(self._start())
        self._stage.GetPrimAtPath("/World").SetActive(False)
        self.assertFalse(self._manager.step(1 / 60))
        self._manager.suspend(self._stage, stopped=True)
        self._stage.GetPrimAtPath("/World").SetActive(True)
        self.assertTrue(self._start())
        self._stage.RemovePrim(self._prim.GetPath())
        self.assertFalse(self._manager.step(1 / 60))

    def test_failed_build_is_not_retried(self) -> None:
        """A failed eligible candidate gets one attempt per start boundary."""
        self._build.side_effect = RuntimeError("Expected build failure")
        self.assertFalse(self._start())
        for _ in range(40):
            self._manager.step(1 / 60)
        self._manager.start()
        self.assertEqual(self._build.call_count, 1)
        self._manager.suspend(self._stage)
        self.assertFalse(self._start())
        self.assertEqual(self._build.call_count, 2)

    def test_pause_preserves_survivors_and_reconciles_created_prims(self) -> None:
        """Pause reconnects discovery; resume reuses valid rope state."""
        self.assertTrue(self._start())
        gantry = next(iter(self._manager._gantries.values()))[0]
        self._stage.DefinePrim("/World/CreatedDuringPlay", vg.GANTRY_PRIM_TYPE)
        self._manager.suspend(self._stage)
        self.assertIsNotNone(self._manager._listener)
        self.assertIn("/World/CreatedDuringPlay", self._manager._descriptors)
        self.assertTrue(self._start())
        self.assertIs(next(iter(self._manager._gantries.values()))[0], gantry)
        self.assertEqual(self._build.call_count, 1)

    def test_paused_rewiring_rebuilds_the_rope(self) -> None:
        """A changed attachment cannot reuse an obsolete physics binding."""
        self.assertTrue(self._start())
        old = next(iter(self._manager._gantries.values()))[0]
        self._manager.suspend(self._stage)
        self._stage.DefinePrim("/World/robot/other_link", "Xform")
        self._prim.GetRelationship(vg._REL_ATTACH_BODY).SetTargets(["/World/robot/other_link"])
        with mock.patch.object(vg.VirtualGantry, "enable", lambda gantry: setattr(gantry, "_enabled", True)):
            self.assertTrue(self._start())
        self.assertIsNot(next(iter(self._manager._gantries.values()))[0], old)
        self.assertEqual(self._build.call_count, 2)

    def test_stop_rebuilds_and_stage_change_drops_old_descriptors(self) -> None:
        """A new stage never inherits old prims or articulation views."""
        from pxr import Usd

        self.assertTrue(self._start())
        self._manager.suspend(self._stage, stopped=True)
        self.assertFalse(self._manager._gantries)
        self.assertTrue(self._start())
        replacement = Usd.Stage.CreateInMemory()
        self._manager.suspend(replacement, stopped=True)
        self.assertFalse(self._manager._descriptors)
        self.assertFalse(self._manager.prepare(replacement))
        self.assertFalse(self._manager.start())

    def test_revoke_preserves_descriptors_and_no_stage_clears_them(self) -> None:
        """Listener lifetime and descriptor lifetime are independent."""
        self._manager._unwatch()
        self.assertIn(str(self._prim.GetPath()), self._manager._descriptors)
        self.assertFalse(self._manager.prepare(None))
        self.assertFalse(self._manager._descriptors)

    def test_inactive_hotkey_uses_descriptors_without_building(self) -> None:
        """The G hotkey works before any physics object has been constructed."""
        self._manager.toggle_all()
        self.assertFalse(self._prim.GetAttribute(vg._ATTR_ENABLED).Get())
        self._manager.toggle_all()
        self.assertTrue(self._prim.GetAttribute(vg._ATTR_ENABLED).Get())
        self._build.assert_not_called()


class TestVirtualGantryDrawingIsolation(omni.kit.test.AsyncTestCase):
    """Drawing ownership and the no-renderer contract for disabled ropes."""

    def test_never_drawn_disable_does_not_acquire_renderer(self) -> None:
        """Cleanup must not instantiate an optional drawing adapter."""
        from isaacsim.robot_setup.virtual_gantry._drawing import GantryDrawing

        gantry = VirtualGantry(_make_articulation((0, 0, 1)), VirtualGantryConfig(enabled=False, visualize=True))
        with mock.patch.object(GantryDrawing, "create") as create:
            gantry._draw_gantry((0, 0, 1), False)
            gantry.disable()
            self.assertFalse(gantry.wants_visualization())
            create.assert_not_called()

    def test_cleanup_is_owned_once_and_visualization_off_releases_it(self) -> None:
        """Only the owned adapter is destroyed; no shared clear interface exists."""
        from isaacsim.robot_setup.virtual_gantry._drawing import GantryDrawing

        drawing = mock.Mock()
        gantry = VirtualGantry(_make_articulation((0, 0, 1)), VirtualGantryConfig(enabled=True, visualize=True))
        with mock.patch.object(GantryDrawing, "create", return_value=drawing) as create:
            gantry._draw_gantry((0, 0, 1), False)
            gantry.update_tunables(visualize=False)
            gantry.disable()
            create.assert_called_once()
            drawing.update.assert_called_once()
            drawing.destroy.assert_called_once_with(clear_scene=True)


class TestVirtualGantryExtensionLifecycle(omni.kit.test.AsyncTestCase):
    """Exercise callback ownership and actual Kit timeline/stage events."""

    async def setUp(self) -> None:
        """Install a separately owned extension with a controlled manager."""
        import omni.timeline
        import omni.usd
        from isaacsim.robot_setup.virtual_gantry import _runtime, extension

        self._extension_module = extension
        self._saved_manager = _runtime.get_manager()
        self._timeline = omni.timeline.get_timeline_interface()
        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        await omni.usd.get_context().new_stage_async()
        self._manager = mock.Mock()
        self._manager._active = False
        self._manager.start.return_value = False
        self._instance = extension.VirtualGantryExtension()
        with mock.patch.object(extension, "VirtualGantryManager", return_value=self._manager):
            self._instance.on_startup("isaacsim.robot_setup.virtual_gantry.lifecycle_test")
        self._manager.reset_mock()

    async def tearDown(self) -> None:
        """Release observers before restoring the backend's published manager."""
        from isaacsim.robot_setup.virtual_gantry import _runtime

        self._timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        self._instance.on_shutdown()
        _runtime._set_active_manager(self._saved_manager)

    def test_no_eligible_candidates_has_no_physics_callback(self) -> None:
        """Empty startup cannot subscribe any per-step runtime work."""
        self._manager._active = True
        with mock.patch.object(self._extension_module.SimulationManager, "register_callback") as register:
            self._instance._on_ready()
        register.assert_not_called()
        self.assertIsNone(self._instance._physics_sub)

    def test_last_member_removal_releases_physics_callback(self) -> None:
        """The final disable/delete removes the callback on the detecting step."""
        self._manager._active = True
        self._manager.start.return_value = True
        self._manager.step.return_value = False
        manager_class = self._extension_module.SimulationManager
        with (
            mock.patch.object(manager_class, "register_callback", return_value=999) as register,
            mock.patch.object(manager_class, "deregister_callback") as deregister,
        ):
            self._instance._on_ready()
            self.assertEqual(self._instance._physics_sub, 999)
            self._instance._pre_step(1 / 60)
            self.assertIsNone(self._instance._physics_sub)
            register.assert_called_once()
            deregister.assert_called_once_with(999)

    def test_startup_during_playback_waits_for_inactive_boundary(self) -> None:
        """Loading mid-run cannot briefly discover or subscribe active USD."""
        other = self._extension_module.VirtualGantryExtension()
        with (
            mock.patch.object(self._extension_module, "VirtualGantryManager", return_value=self._manager),
            mock.patch.object(
                self._extension_module.omni.timeline,
                "get_timeline_interface",
                return_value=mock.Mock(is_playing=mock.Mock(return_value=True)),
            ),
        ):
            other.on_startup("isaacsim.robot_setup.virtual_gantry.already_playing_test")
        try:
            self._manager.discover.assert_not_called()
            self._manager.prepare.assert_not_called()
            self._manager.start.assert_not_called()
        finally:
            other.on_shutdown()

    def test_stop_during_closing_does_not_discover(self) -> None:
        """A close-triggered Stop only performs teardown, in either event order."""
        import omni.usd

        context = mock.Mock()
        context.get_stage_state.return_value = omni.usd.StageState.CLOSING
        with mock.patch.object(omni.usd, "get_context", return_value=context):
            self._instance._on_stop()
        self._manager.suspend.assert_not_called()
        self._manager.discover.assert_not_called()
        self._manager.reset.assert_called_once_with(clear_overlay=False)
        self.assertTrue(self._instance._closing)

    async def test_lifecycle_observers_survive_new_stage(self) -> None:
        """Stage reset cannot silently discard the STARTED/RESUMED observers."""
        import carb.eventdispatcher
        import omni.usd
        from isaacsim.core.simulation_manager import SimulationEvent

        await omni.usd.get_context().new_stage_async()
        self._manager.reset_mock()
        self._manager._active = True
        dispatcher = carb.eventdispatcher.get_eventdispatcher()
        dispatcher.dispatch_event(SimulationEvent.SIMULATION_STARTED.value, payload={})
        dispatcher.dispatch_event(SimulationEvent.SIMULATION_RESUMED.value, payload={})
        self.assertEqual(self._manager.start.call_count, 2)

    async def test_manual_frame_suspends_discovery_until_pause(self) -> None:
        """Kit's actual manual frame sends PLAY, tick, PAUSE in that order."""
        import carb.eventdispatcher
        import omni.timeline

        events = []

        def prepare(_stage: object) -> None:
            """Record entry into the active portion of the manual frame.

            Args:
                _stage: Unused stage passed to the manager.
            """
            self._manager._active = True
            events.append("prepare")

        def suspend(_stage: object, **_kwargs: object) -> None:
            """Record return to the inactive portion of the manual frame.

            Args:
                _stage: Unused stage passed to the manager.
                **_kwargs: Unused suspension options.
            """
            self._manager._active = False
            events.append("suspend")

        def tick(_event: object) -> None:
            """Assert the manual frame ticks while the manager is active.

            Args:
                _event: Unused timeline tick payload.
            """
            self.assertTrue(self._manager._active)
            events.append("tick")

        self._manager.prepare.side_effect = prepare
        self._manager.suspend.side_effect = suspend
        observer = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.timeline.GLOBAL_EVENT_CURRENT_TIME_TICKED,
            on_event=tick,
            observer_name="virtual_gantry_test.manual_tick",
        )
        try:
            self._timeline.forward_one_frame()
            await omni.kit.app.get_app().next_update_async()
            self.assertIn("tick", events)
            self.assertLess(events.index("prepare"), events.index("tick"))
            self.assertLess(events.index("tick"), events.index("suspend"))
            self.assertFalse(self._manager._active)
            self.assertIsNone(self._instance._physics_sub)
        finally:
            observer = None

    async def test_actual_physics_cohort_play_pause_disable_and_manual_step(self) -> None:
        """Actual physics events detach discovery and release the last rope callback."""
        import omni.usd
        from pxr import Sdf, UsdGeom, UsdPhysics

        stage = omni.usd.get_context().get_stage()
        UsdPhysics.Scene.Define(stage, "/physicsScene")
        manager = VirtualGantryManager()
        manager.discover(stage)
        self._instance._manager = manager
        self._timeline.play()
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(self._instance._physics_sub)
        self.assertIsNone(manager._listener)
        self._timeline.pause()
        await omni.kit.app.get_app().next_update_async()
        self.assertIsNotNone(manager._listener)
        UsdGeom.Xform.Define(stage, "/World/robot/torso_link")
        prim = UsdGeom.Xform.Define(stage, "/World/Gantry").GetPrim()
        prim.SetTypeName(vg.GANTRY_PRIM_TYPE)
        prim.CreateAttribute(vg._ATTR_ENABLED, Sdf.ValueTypeNames.Bool).Set(True)
        prim.CreateAttribute(vg._ATTR_VISUALIZE, Sdf.ValueTypeNames.Bool).Set(False)
        prim.CreateRelationship(vg._REL_ATTACH_BODY).SetTargets(["/World/robot/torso_link"])
        prim.CreateRelationship(vg._REL_ARTICULATION).SetTargets(["/World/robot"])
        listener_states = []
        original_step = manager.step

        def checked_step(dt: float) -> bool:
            """Record discovery-listener state before advancing the manager.

            Args:
                dt: Physics timestep in seconds.

            Returns:
                Whether the manager retains any admitted runtime ropes.
            """
            listener_states.append(manager._listener)
            return original_step(dt)

        try:
            with (
                mock.patch.object(manager, "_make_articulation", return_value=_make_articulation((0, 0, 1))) as build,
                mock.patch.object(vg._import_warp, "_module", None, create=True),
                mock.patch.object(manager, "step", side_effect=checked_step) as step,
            ):
                self._timeline.play()
                for _ in range(5):
                    await omni.kit.app.get_app().next_update_async()
                self.assertTrue(manager._gantries)
                self.assertIsNone(manager._listener)
                self.assertIsNotNone(self._instance._physics_sub)
                self.assertGreater(step.call_count, 0)
                self.assertTrue(all(listener is None for listener in listener_states))
                prim.GetAttribute(vg._ATTR_ENABLED).Set(False)
                for _ in range(3):
                    await omni.kit.app.get_app().next_update_async()
                self.assertFalse(manager._gantries)
                self.assertIsNone(self._instance._physics_sub)
                idle_calls = step.call_count
                for _ in range(3):
                    await omni.kit.app.get_app().next_update_async()
                self.assertEqual(step.call_count, idle_calls)
                prim.GetAttribute(vg._ATTR_ENABLED).Set(True)
                await omni.kit.app.get_app().next_update_async()
                self.assertEqual(build.call_count, 1)
                self.assertFalse(manager._gantries)
                self._timeline.pause()
                await omni.kit.app.get_app().next_update_async()
                self.assertIsNotNone(manager._listener)
                self._timeline.forward_one_frame()
                await omni.kit.app.get_app().next_update_async()
                self.assertEqual(build.call_count, 2)
                self.assertTrue(manager._gantries)
                self.assertIsNotNone(manager._listener)
                self.assertIsNone(self._instance._physics_sub)
                self.assertTrue(all(listener is None for listener in listener_states))
        finally:
            self._timeline.stop()
            await omni.kit.app.get_app().next_update_async()
            manager.reset(clear_overlay=False)
            self._instance._manager = self._manager


class TestVirtualGantryNativeDrawing(omni.kit.test.AsyncTestCase):
    """Exercise the actual scene shape API and bounded viewport-frame ownership."""

    async def test_native_scene_ownership_and_repeated_cleanup(self) -> None:
        """Removing one rope preserves another, and repeated cycles reuse one frame."""
        import omni.kit.viewport.utility as viewport_utility
        from isaacsim.robot_setup.virtual_gantry import _drawing
        from omni.ui import scene as sc

        window = viewport_utility.create_viewport_window("Gantry drawing test", width=320, height=240)
        self.assertIsNotNone(window)
        unrelated = sc.SceneView()
        with unrelated.scene:
            other_line = sc.Line([0, 0, 0], [1, 0, 0], thickness=2)
        window.viewport_api.add_scene_view(unrelated)
        drawings = []
        try:
            with mock.patch.object(viewport_utility, "get_active_viewport_window", return_value=window):
                for _ in range(3):
                    first = _drawing.GantryDrawing.create()
                    second = _drawing.GantryDrawing.create()
                    drawings = [first, second]
                    self.assertIs(first._host, second._host)
                    host = first._host
                    self.assertIs(host.frame, window.get_frame("isaacsim.robot_setup.virtual_gantry"))
                    first.update((0, 0, 2), (0, 0, 1), True)
                    second.update((1, 0, 2), (1, 0, 1), False)
                    first.destroy()
                    first.destroy()
                    self.assertEqual(host.count, 1)
                    self.assertIsNotNone(second._line.scene_view)
                    self.assertIsNotNone(other_line.scene_view)
                    second.destroy(clear_scene=False)
                    self.assertNotIn(id(window), _drawing._HOSTS)
                    self.assertIsNone(host.view)
                    drawings = []
        finally:
            for drawing in drawings:
                drawing.destroy()
            window.viewport_api.remove_scene_view(unrelated)
            unrelated.scene.clear()
            window.destroy()
