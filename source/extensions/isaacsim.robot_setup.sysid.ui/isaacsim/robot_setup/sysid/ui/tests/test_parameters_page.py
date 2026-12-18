# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Parameters step: the element inventory read from the stage and the grouping of the parameter rows."""

from __future__ import annotations

from types import SimpleNamespace
from unittest import mock

import omni.kit.test
import omni.usd
from isaacsim.robot_setup.sysid.ui.parameter_state import ElementKind
from isaacsim.robot_setup.sysid.ui.parameters_page import ParametersPage, _joint_icon_name
from isaacsim.robot_setup.sysid.usd.articulation_utils import collect_robot_link_and_joint_paths
from pxr import Usd, UsdGeom, UsdPhysics

_ROBOT = "/World/Robot"
# The last body sits deeper than the collision meshes of the first two, so the stage inventory
# lists those meshes before it.
_BODIES = [f"{_ROBOT}/link0", f"{_ROBOT}/link1", f"{_ROBOT}/arm/wrist/link2"]
_JOINTS = [f"{_BODIES[1]}/joint1", f"{_BODIES[2]}/joint2"]


def _robot_stage() -> Usd.Stage:
    """Three rigid bodies whose collision meshes also carry mass properties, as the tutorial Franka's do."""
    stage = Usd.Stage.CreateInMemory()
    UsdPhysics.ArticulationRootAPI.Apply(UsdGeom.Xform.Define(stage, _ROBOT).GetPrim())
    for index, body in enumerate(_BODIES):
        prim = UsdGeom.Xform.Define(stage, body).GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim)
        mesh = UsdGeom.Mesh.Define(stage, f"{body}/link{index}").GetPrim()
        UsdPhysics.CollisionAPI.Apply(mesh)
        UsdPhysics.MassAPI.Apply(mesh)
        if index:
            joint = UsdPhysics.RevoluteJoint.Define(stage, f"{body}/joint{index}")
            joint.CreateBody0Rel().SetTargets([_BODIES[index - 1]])
            joint.CreateBody1Rel().SetTargets([body])
    return stage


class _Adapter:
    """The part of the backend adapter the Parameters step reads and writes."""

    def __init__(self, *, actuator_runtime: str = "usd_drive", integral_gain: bool = False) -> None:
        self.spec = SimpleNamespace(
            simulation=SimpleNamespace(robot_prim_path=_ROBOT, actuator_runtime=actuator_runtime),
            parameters=None,
        )
        self._integral_gain = integral_gain

    def integral_gain_is_available(self) -> bool:
        return self._integral_gain

    def set_parameters(self, parameters: object) -> None:
        self.spec.parameters = parameters


class ParametersPageTests(omni.kit.test.AsyncTestCase):
    async def setUp(self) -> None:
        self._stage = _robot_stage()
        patcher = mock.patch.object(
            omni.usd, "get_context", return_value=SimpleNamespace(get_stage=lambda: self._stage)
        )
        patcher.start()
        self.addCleanup(patcher.stop)

    def _page(self, **adapter: object) -> ParametersPage:
        page = ParametersPage(_Adapter(**adapter), request_rebuild=lambda: None)
        self.addCleanup(page.cleanup)
        page.refresh_inventory()
        return page

    async def test_each_rigid_body_is_one_link_row(self) -> None:
        """The collision mesh below a body carries mass properties but is not a second link."""
        inventory, _joints = collect_robot_link_and_joint_paths(self._stage, _ROBOT)
        self.assertGreater(len(inventory), len(_BODIES), "the stage inventory lists the collision meshes too")

        page = self._page()

        links = page.state.elements_for(ElementKind.LINK)
        self.assertEqual([link.path for link in links], _BODIES)
        self.assertEqual([link.name for link in links], ["link0", "link1", "link2"])
        self.assertEqual([joint.path for joint in page.state.elements_for(ElementKind.JOINT)], _JOINTS)

    async def test_link_parameters_address_the_solver_inventory(self) -> None:
        """A link row is written to the solver under the index of its rigid body in the full inventory."""
        inventory, _joints = collect_robot_link_and_joint_paths(self._stage, _ROBOT)
        page = self._page()
        page.select_parameter_types({"link_mass"})

        selected = page._adapter.spec.parameters.selected

        self.assertEqual([item.link_index for item in selected], [inventory.index(body) for body in _BODIES])
        self.assertEqual([item.link_index for item in selected], [0, 1, 4])

    async def test_reset_writes_the_default_of_a_parameter_a_recipe_switched_off(self) -> None:
        """A row's state tile resets to the parameter's own default, not to the value the row shows."""
        page = self._page()
        page.state.set_active(_JOINTS[0])
        page.select_parameter_types({"joint_friction"})
        self.assertTrue(page.state.differs_from_default("damping"))
        self.assertFalse(page.state.differs_from_default("friction"))
        self.assertEqual({item.param_type for item in page._adapter.spec.parameters.selected}, {"joint_friction"})

        page._reset_parameter("damping")

        self.assertFalse(page.state.differs_from_default("damping"))
        damping = [item for item in page._adapter.spec.parameters.selected if item.param_type == "joint_damping"]
        # Only the edited joint is identified again, from the default initial value and bounds.
        self.assertEqual([(item.initial, item.min, item.max) for item in damping], [(1.0, 0.0, 100.0)])

    async def test_inventory_is_empty_without_a_robot(self) -> None:
        adapter = _Adapter()
        adapter.spec.simulation.robot_prim_path = "/World/Missing"
        page = ParametersPage(adapter, request_rebuild=lambda: None)
        self.addCleanup(page.cleanup)

        page.refresh_inventory()

        self.assertEqual(page.state.elements, {})

    async def test_joint_parameters_are_grouped_under_three_headings(self) -> None:
        groups = self._page()._parameter_groups()

        self.assertEqual(
            [(heading, [definition.key for definition in definitions]) for heading, definitions in groups],
            [
                ("Joint Dynamics", ["friction", "armature"]),
                ("Drive Gains", ["stiffness", "damping"]),
                ("Joint Limits", ["limit_lower", "limit_upper"]),
            ],
        )

    async def test_gain_heading_and_integral_gain_follow_the_controller(self) -> None:
        groups = self._page(actuator_runtime="newton_explicit", integral_gain=True)._parameter_groups()

        heading, definitions = groups[1]
        self.assertEqual(heading, "Controller Gains (PD)")
        self.assertEqual([definition.key for definition in definitions], ["stiffness", "damping", "integral_gain"])

    async def test_link_parameters_are_grouped_by_their_definition_group(self) -> None:
        page = self._page()
        page.state.set_active_kind(ElementKind.LINK)

        groups = page._parameter_groups()

        self.assertEqual([heading for heading, _definitions in groups], ["Mass", "Center of Mass", "Inertia Tensor"])
        self.assertEqual([len(definitions) for _heading, definitions in groups], [1, 3, 6])

    async def test_element_type_names_the_joint_schema_and_the_link(self) -> None:
        page = self._page()

        self.assertEqual(page._element_type(_JOINTS[0]), "Revolute")
        page.state.set_active_kind(ElementKind.LINK)
        self.assertEqual(page._element_type(_BODIES[0]), "Rigid Link")

    async def test_edited_rows_are_listed_in_element_order(self) -> None:
        page = self._page()
        page.state.set_active_kind(ElementKind.LINK)
        page.state.set_checked(_BODIES[2], True)
        page.state.set_checked(_BODIES[0], True)

        self.assertEqual(page._ordered_edit_paths(), [_BODIES[0], _BODIES[2]])

    async def test_out_of_order_value_names_the_field_that_bounds_it(self) -> None:
        clamp = ParametersPage._relational_clamp_field

        self.assertIsNone(clamp("initial", 1.0, 0.0, 2.0))
        self.assertEqual(clamp("initial", -1.0, 0.0, 2.0), "minimum")
        self.assertEqual(clamp("initial", 3.0, 0.0, 2.0), "maximum")
        self.assertEqual(clamp("minimum", 3.0, 0.0, 2.0), "initial")
        self.assertEqual(clamp("maximum", -1.0, 0.0, 2.0), "initial")
        # Below its own hard lower bound, a minimum is not limited by another field.
        self.assertIsNone(clamp("minimum", -1.0, 0.0, 2.0))

    async def test_joint_icon_follows_the_joint_type(self) -> None:
        self.assertEqual(_joint_icon_name("Revolute"), "icoRevoluteJoint.svg")
        self.assertEqual(_joint_icon_name("prismatic"), "icoPrismaticJoint.svg")
        self.assertEqual(_joint_icon_name("Spherical"), "icoRobotJoint.svg")
