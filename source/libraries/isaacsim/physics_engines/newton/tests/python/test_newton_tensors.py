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

"""Validate Newton tensor registration, dispatch, and shape guards.

Importing ``isaacsim.physics_engines.newton.impl.tensors`` must register all
seven entity types. Unsupported entity operations expose no implementations,
while the supported adapters enforce their padded tensor-shape contracts. The
CPU and GPU data-operation matrix is covered by ``test_get_set_contract.py``.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from types import SimpleNamespace
from typing import TYPE_CHECKING
from unittest.mock import Mock

import isaacsim.physics.manager as t
import isaacsim.physics.registration as registration
import pytest
import warp as wp
from common.tensor_registry_tests import REMOVED_GETTERS, assert_current_getter_surface
from isaacsim.physics.manager import PhysicsManager

if TYPE_CHECKING:
    from isaacsim.physics_engines.newton.impl.tensors.entity_factories import (
        _NewtonArticulationViewAdapter,
        _NewtonRigidContactViewAdapter,
    )


def test_newton_only_forwards_native_metadata() -> None:
    """Native getter methods must stay hidden even when the backing view provides them."""
    from isaacsim.physics_engines.newton.impl.tensors.entity_factories import _LegacyAdapter

    native_getter = Mock()
    metatype = object()
    native = SimpleNamespace(
        count=2,
        get_metatype=Mock(return_value=metatype),
        shared_metatype=metatype,
        max_dofs=5,
        max_links=7,
        max_shapes=11,
        max_fixed_tendons=13,
        max_contact_data_count=17,
        unrelated_native_method=native_getter,
        **dict.fromkeys(REMOVED_GETTERS, native_getter),
    )
    view = _LegacyAdapter(native, ["/World/A", "/World/B"])
    assert view.shared_metatype is metatype
    assert view.max_dofs == 5
    assert view.max_links == 7
    assert view.max_shapes == 11
    assert view.max_fixed_tendons == 13
    # The backing view has no max_spatial_tendons, so the extent reads as 0.
    assert view.max_spatial_tendons == 0
    assert view.max_contact_data_count == 17
    assert view.get_metatype(1) is metatype
    native.get_metatype.assert_called_once_with(1)
    # Register every removed getter's operation so dispatch cannot accidentally
    # recreate aliases only when the backend advertises that capability.
    for name in REMOVED_GETTERS:
        view._register_implementation(
            name.removeprefix("get_").replace("_", "-"),
            registration.ImplementationKind.Get,
            lambda indices, out: None,
            registration.TensorSpecification(shape_hint=[2, 3]),
        )
    view = t.attach_warp_dispatch(view)
    assert_current_getter_surface(view)
    assert not hasattr(view, "unrelated_native_method")
    # Registered shape metadata supersedes the direct native view's dimensions.
    assert view.max_links == 3
    assert view.max_dofs == 3
    native_getter.assert_not_called()


def _requested(*kinds: str) -> SimpleNamespace:
    """Build a solver-observables stub that reports the given kinds as requested.

    Args:
        *kinds: Observable names that ``is_requested`` should accept.

    Returns:
        Namespace with an ``is_requested`` predicate for the supplied kinds.

    """
    requested = frozenset(kinds)
    return SimpleNamespace(is_requested=lambda kind: kind in requested)


def _make_articulation_view_adapter(
    *,
    dof_counts: tuple[int, ...] = (3, 3),
    link_counts: tuple[int, ...] = (4, 4),
    position_map_size: int = 6,
    velocity_map_size: int = 6,
    axis_map_size: int = 6,
    solver: object | None = None,
    solver_observables: object | None = None,
) -> _NewtonArticulationViewAdapter:
    """Build a stub Newton articulation adapter for shape-contract tests.

    Args:
        dof_counts: Per-articulation DOF counts. The view is uniform when every count equals ``max(dof_counts)``.
        link_counts: Number of links for each articulation.
        position_map_size: Length of ``dof_position_indices``.
        velocity_map_size: Length of ``dof_velocity_indices``.
        axis_map_size: Length of ``dof_axis_indices``. Dense when this equals ``len(dof_counts) * max(dof_counts)``.
        solver: Newton solver config, or None for a non-MuJoCo stub.
        solver_observables: Solver-observables stub, or None when no observable is published.

    Returns:
        Adapter wrapping the stub view.

    """
    from isaacsim.physics_engines.newton.impl.tensors.entity_factories import _NewtonArticulationViewAdapter

    device = wp.get_device("cpu")
    max_dofs = max(dof_counts)
    legacy = SimpleNamespace(
        count=len(dof_counts),
        max_dofs=max_dofs,
        max_links=max(link_counts),
        prim_paths=["/World/A", "/World/B"],
        _model=SimpleNamespace(device=device, max_joints_per_articulation=3, max_dofs_per_articulation=3),
        _backend=SimpleNamespace(
            meta_types=[
                SimpleNamespace(dof_count=dofs, link_count=links)
                for dofs, links in zip(dof_counts, link_counts, strict=True)
            ],
            dof_position_indices=SimpleNamespace(shape=(position_map_size,)),
            dof_velocity_indices=SimpleNamespace(shape=(velocity_map_size,)),
            dof_axis_indices=SimpleNamespace(shape=(axis_map_size,)),
        ),
        get_dof_positions=lambda: None,
        set_dof_positions=lambda data, indices: None,
        get_dof_velocities=lambda: None,
        set_dof_velocities=lambda data, indices: None,
        get_dof_position_targets=lambda: None,
        set_dof_position_targets=lambda data, indices: None,
        get_dof_velocity_targets=lambda: None,
        set_dof_velocity_targets=lambda data, indices: None,
        get_dof_actuation_forces=lambda: None,
        set_dof_actuation_forces=lambda data, indices: None,
        get_dof_projected_joint_forces=lambda: None,
        get_dof_stiffnesses=lambda: None,
        set_dof_stiffnesses=lambda data, indices: None,
        get_dof_dampings=lambda: None,
        set_dof_dampings=lambda data, indices: None,
        get_dof_armatures=lambda: None,
        set_dof_armatures=lambda data, indices: None,
        get_dof_max_forces=lambda: None,
        set_dof_max_forces=lambda data, indices: None,
        get_dof_limits=lambda: None,
        set_dof_limits=lambda data, indices: None,
        get_dof_friction_properties=lambda: None,
        set_dof_friction_properties=lambda data, indices: None,
        get_inv_masses=lambda: None,
        get_root_velocities=lambda: None,
        set_root_velocities=lambda data, indices: None,
        get_masses=lambda: None,
        set_masses=lambda data, indices: None,
        get_coms=lambda: None,
        set_coms=lambda data, indices: None,
        get_inertias=lambda: None,
        set_inertias=lambda data, indices: None,
        get_inv_inertias=lambda: None,
        get_link_transforms=lambda: None,
        get_link_velocities=lambda: None,
        get_link_incoming_joint_force=lambda: None,
        get_jacobians=lambda: None,
        get_generalized_mass_matrices=lambda: None,
        get_root_transforms=lambda: None,
        set_root_transforms=lambda data, indices: None,
        _newton_stage=SimpleNamespace(
            solver_is_maximal=True,
            config=SimpleNamespace(solver=solver),
            solver_observables=solver_observables,
        ),
    )
    return _NewtonArticulationViewAdapter(legacy, legacy.prim_paths)


def _make_contact_view_adapter(
    *,
    solver_observables: object | None = None,
    get_raw_contact_data: Callable[[], Sequence[wp.array]] | None = None,
) -> _NewtonRigidContactViewAdapter:
    """Build a stub Newton contact adapter for capability tests.

    Args:
        solver_observables: Solver-observables stub, or None when no observable is published.
        get_raw_contact_data: Callable returning the seven raw-contact buffers. None when the read is not exercised.

    Returns:
        Adapter wrapping the stub contact view.

    """
    from isaacsim.physics_engines.newton.impl.tensors.entity_factories import _NewtonRigidContactViewAdapter

    legacy = SimpleNamespace(
        sensor_count=2,
        filter_count=3,
        sensor_names=["box_0", "box_1"],
        get_net_contact_forces=lambda: None,
        get_contact_force_matrix=lambda: None,
        get_raw_contact_data=get_raw_contact_data,
        _newton_stage=SimpleNamespace(solver_observables=solver_observables),
    )
    return _NewtonRigidContactViewAdapter(legacy, ["/World/box"])


@pytest.mark.parametrize("link_counts", [(4, 4), (2, 4)])
def test_link_velocity_row_shape_capability(link_counts: tuple[int, int]) -> None:
    """Advertise group reads only when each articulation has the full link width.

    Args:
        link_counts: Number of links in each selected articulation.

    """
    view = _make_articulation_view_adapter(link_counts=link_counts)
    spec = view.get_implementation_specification("link-velocities", registration.ImplementationKind.Get)
    assert spec.has_uniform_rows == (link_counts[0] == link_counts[1])


def test_rigid_body_view_keeps_the_first_row_of_a_body_matched_twice() -> None:
    """Give a body that several patterns match one row, at the first pattern that matches it, as articulations do."""
    from isaacsim.physics_engines.newton.impl.tensors.backend import NewtonSimView

    labels = ["/World/A", "/World/B", "/World/C"]
    model = SimpleNamespace(body_label=labels, body_shapes={index: [index] for index in range(len(labels))})
    stage = SimpleNamespace(model=model, usd_stage=None, ovstage=None, device="cpu")
    bodies = NewtonSimView(stage).create_rigid_body_view(["/World/B", "/World/.*", "/World/A"])
    assert bodies.body_paths == ["/World/B", "/World/A", "/World/C"]
    assert bodies.body_indices.numpy().tolist() == [1, 0, 2]
    assert bodies.count == 3


class TestNewtonTensorsRegistration:
    """Validate Newton entity registration and capability reporting."""

    @classmethod
    def setup_class(cls) -> None:
        """Load the Newton tensor adapters and retain the populated registry."""
        # Import as a side effect; registration happens at module load.
        import isaacsim.physics_engines.newton.impl.tensors  # noqa: F401

        cls._registry = registration.get_registry()

    def test_newton_engine_registered(self) -> None:
        """Verify that the Newton engine is registered."""
        assert "newton" in self._registry.list_engines()

    def test_all_seven_entity_types_registered(self) -> None:
        """Verify that Newton registers the exact seven public entity types."""
        entities = sorted(self._registry.list_entities("newton"))
        assert entities == [
            "articulation",
            "deformable-material",
            "rigid-body",
            "rigid-contact",
            "sdf-shape",
            "surface-deformable-body",
            "volume-deformable-body",
        ]

    @pytest.mark.parametrize(
        "entity",
        (
            "sdf-shape",
            "volume-deformable-body",
            "surface-deformable-body",
            "deformable-material",
        ),
    )
    def test_unported_views_report_no_support(self, entity: str) -> None:
        """Verify that unsupported entity views say so rather than coming back empty.

        An empty view is indistinguishable from a broken registration, so these register a read
        implementation that reports ``supports=False``.

        Args:
            entity: Registered entity type without Newton tensor operations.

        """
        view = t.create_entity("newton", entity, ["/World/X"])
        implementations = view.list_implementations(registration.ImplementationKind.Get)
        assert implementations, f"newton/{entity} registered no get implementation"
        for implementation in implementations:
            assert not view.get_implementation_specification(
                implementation, registration.ImplementationKind.Get
            ).supports


class TestNewtonArticulationShapeContracts:
    """Validate Newton articulation padding and variable-width shape contracts."""

    def test_max_links_uses_padded_backend_width(self) -> None:
        """Verify that ``max_links`` reports the padded backend map width."""
        from isaacsim.physics_engines.newton.impl.tensors.backend import ArticulationSet

        backend = object.__new__(ArticulationSet)
        backend.link_indices = SimpleNamespace(shape=(2, 4))
        backend.meta_types = [SimpleNamespace(link_count=2), SimpleNamespace(link_count=4)]

        assert backend.max_links == 4

    def test_variable_dof_width_does_not_advertise_dense_row_operations(self) -> None:
        """Verify heterogeneous DOF counts disable dense DOF-row operations.

        Link-level inverse-mass reads remain available because their shape does
        not depend on a uniform DOF width.
        """
        from isaacsim.physics_engines.newton.impl.solver_config import MuJoCoSolverConfig

        view = _make_articulation_view_adapter(
            dof_counts=(1, 3),
            position_map_size=4,
            velocity_map_size=4,
            axis_map_size=4,
            solver=MuJoCoSolverConfig(),
        )

        assert view._warp_dispatch_attached
        assert not (view.has_implementation("dof-positions", registration.ImplementationKind.Get))
        assert not (view.has_implementation("dof-velocities", registration.ImplementationKind.Get))
        assert not (view.has_implementation("dof-stiffnesses", registration.ImplementationKind.Get))
        assert not (view.has_implementation("dof-friction-properties", registration.ImplementationKind.Get))
        assert view.has_implementation("inv-masses", registration.ImplementationKind.Get)

    def test_each_dense_dof_operation_checks_its_actual_map_width(self) -> None:
        """Verify each dense DOF operation checks its own index-map width.

        An oversized position map disables position access without suppressing
        velocity, stiffness, damping, armature, force-limit, or MuJoCo friction
        operations whose maps remain dense.
        """
        from isaacsim.physics_engines.newton.impl.solver_config import MuJoCoSolverConfig

        # Uniform width and a dense axis map, so MuJoCo friction is registered.
        view = _make_articulation_view_adapter(
            position_map_size=8,
            solver=MuJoCoSolverConfig(),
            solver_observables=_requested("body_parent_f"),
        )

        assert not (view.has_implementation("dof-positions", registration.ImplementationKind.Get))
        assert view.has_implementation("dof-velocities", registration.ImplementationKind.Get)
        assert view.has_implementation("dof-stiffnesses", registration.ImplementationKind.Get)
        assert view.has_implementation("dof-dampings", registration.ImplementationKind.Get)
        assert view.has_implementation("dof-armatures", registration.ImplementationKind.Get)
        assert view.has_implementation("dof-max-forces", registration.ImplementationKind.Get)
        assert view.has_implementation("dof-projected-joint-forces", registration.ImplementationKind.Get)
        assert view.has_implementation("dof-friction-properties", registration.ImplementationKind.Get)

    def test_nondense_velocity_map_gates_only_velocity_operation(self) -> None:
        """Verify a non-dense velocity map disables only velocity access."""
        view = _make_articulation_view_adapter(velocity_map_size=4)

        assert view.has_implementation("dof-positions", registration.ImplementationKind.Get)
        assert not (view.has_implementation("dof-velocities", registration.ImplementationKind.Get))
        assert view.has_implementation("dof-stiffnesses", registration.ImplementationKind.Get)

    def test_mujoco_friction_does_not_advertise_packed_axis_map(self) -> None:
        """Verify a packed axis map disables MuJoCo friction even at uniform width."""
        from isaacsim.physics_engines.newton.impl.solver_config import MuJoCoSolverConfig

        # Default ``dof_counts=(3, 3)`` is uniform width: every articulation has the
        # same DOF count. A dense axis map has length ``len(dof_counts) * max(dof_counts)``
        # (6 here). ``axis_map_size=4`` is packed because it is shorter than 6, so
        # friction is not registered.
        view = _make_articulation_view_adapter(
            axis_map_size=4,
            solver=MuJoCoSolverConfig(),
        )

        assert not (view.has_implementation("dof-friction-properties", registration.ImplementationKind.Get))
        assert not (view.has_implementation("dof-friction-properties", registration.ImplementationKind.Set))

    def test_joint_force_ops_require_body_parent_f_observable(self) -> None:
        """Verify joint-force reads follow ``body_parent_f`` while other dense DOF ops stay available."""
        unsupported = _make_articulation_view_adapter()

        assert unsupported.has_implementation("dof-stiffnesses", registration.ImplementationKind.Get)
        assert not (unsupported.has_implementation("link-incoming-joint-force", registration.ImplementationKind.Get))
        assert not (unsupported.has_implementation("dof-projected-joint-forces", registration.ImplementationKind.Get))

        supported = _make_articulation_view_adapter(solver_observables=_requested("body_parent_f"))

        assert supported.has_implementation("dof-stiffnesses", registration.ImplementationKind.Get)
        assert supported.has_implementation("link-incoming-joint-force", registration.ImplementationKind.Get)
        assert supported.has_implementation("dof-projected-joint-forces", registration.ImplementationKind.Get)


class TestNewtonContactForceCapabilities:
    """Validate contact-force capability reporting from solver observables."""

    def test_contact_force_ops_require_contact_f_observable(self) -> None:
        """Verify contact-force and raw-contact reads follow ``contact_f``."""
        unsupported = _make_contact_view_adapter()

        assert not (unsupported.has_implementation("raw-contact-data", registration.ImplementationKind.Get))
        assert not (unsupported.has_implementation("net-contact-forces", registration.ImplementationKind.Get))
        assert not (unsupported.has_implementation("contact-force-matrix", registration.ImplementationKind.Get))

        supported = _make_contact_view_adapter(solver_observables=_requested("contact_f"))

        assert supported.has_implementation("raw-contact-data", registration.ImplementationKind.Get)
        assert supported.has_implementation("net-contact-forces", registration.ImplementationKind.Get)
        assert supported.has_implementation("contact-force-matrix", registration.ImplementationKind.Get)

    def test_raw_contact_data_read(self) -> None:
        """Verify raw-contact-data reads."""
        unsupported = _make_contact_view_adapter()

        device = "cpu"
        raw_contact_buffers = [
            wp.empty((0, 1), dtype=wp.float32, device=device),
            wp.empty((0, 3), dtype=wp.float32, device=device),
            wp.empty((0, 3), dtype=wp.float32, device=device),
            wp.empty((0, 1), dtype=wp.float32, device=device),
            wp.empty(0, dtype=wp.uint32, device=device),
            wp.empty(0, dtype=wp.uint32, device=device),
            wp.empty(0, dtype=wp.uint64, device=device),
        ]
        supported = _make_contact_view_adapter(
            solver_observables=_requested("contact_f"),
            get_raw_contact_data=lambda: raw_contact_buffers,
        )

        # `get_data` looks up the single-buffer registration. `raw-contact-data` is multi-buffer only.
        for adapter in [unsupported, supported]:
            with pytest.raises(
                IndexError,
                match="EntityView::getData: get-implementation 'raw-contact-data' not registered",
            ):
                adapter.get_data("raw-contact-data")

        # The multi-buffer registration exists with `supports=false`, so `get_data_multi` rejects the call.
        with pytest.raises(
            RuntimeError,
            match="getDataMulti: implementation 'raw-contact-data' is registered but reports supports=false",
        ):
            unsupported.get_data_multi("raw-contact-data")

        # The supported multi-buffer read returns seven raw-contact buffers.
        result = supported.get_data_multi("raw-contact-data")
        assert len(result) == 7


class TestNewtonSolverOutputs:
    """Validate optional solver-output configuration and query guards."""

    def test_solver_output_defaults_preserve_contact_compatibility(self) -> None:
        """Keep contact forces enabled while incoming joint wrenches remain opt-in."""
        from isaacsim.physics_engines.newton import NewtonConfig

        config = NewtonConfig()
        assert config.solver_outputs.contact_forces
        assert not config.solver_outputs.link_incoming_joint_force

    def test_disabled_contact_force_query_raises(self) -> None:
        """Reject contact-force tensor reads when the solver output is disabled."""
        from isaacsim.physics_engines.newton import NewtonConfig
        from isaacsim.physics_engines.newton.impl.tensors.rigid_contact_view import NewtonRigidContactView

        config = NewtonConfig()
        config.solver_outputs.contact_forces = False
        view = object.__new__(NewtonRigidContactView)
        view._newton_stage = SimpleNamespace(config=config)

        with pytest.raises(RuntimeError, match="contact force reporting is disabled"):
            view._require_contact_forces()


class TestRigidContactViewFilters:
    """Validate how flat contact-view filter options reach the Newton backend."""

    @staticmethod
    def _create_with_filters(paths: list[str], filter_patterns: list[str]) -> list[list[str]]:
        """Create a contact view through a recording backend and return the filter groups it received."""
        from isaacsim.physics_engines.newton.impl.tensors.entity_factories import _NewtonSimulationContext

        received: list[list[str]] = []

        def create_rigid_contact_view(
            pattern: list[str], filters: list[list[str]], max_contact_data_count: int
        ) -> None:
            received.extend(filters)

        context = object.__new__(_NewtonSimulationContext)
        context._backend = SimpleNamespace(create_rigid_contact_view=create_rigid_contact_view)
        view = context.create_rigid_contact_view(paths, filter_patterns)
        assert view.count == 0
        return received

    def test_filters_repeat_for_every_sensor_path(self) -> None:
        """Give each sensor path its own copy of the shared filter group."""
        received = self._create_with_filters(["/World/A", "/World/B", "/World/C"], ["/World/F0", "/World/F1"])
        assert received == [["/World/F0", "/World/F1"]] * 3
        assert received[0] is not received[1]

    def test_no_filters_sends_no_groups(self) -> None:
        """Send no filter groups when the caller supplies no filters."""
        assert self._create_with_filters(["/World/A", "/World/B"], []) == []


class TestBackendRigidContactFilters:
    """Validate filter resolution in the Newton backend for one or more sensor paths."""

    @staticmethod
    def _resolve(monkeypatch: pytest.MonkeyPatch, paths: list[str], filters: list[str]) -> dict | None:
        """Create a contact view on a model stub and return the arguments of the contact set it builds."""
        from isaacsim.physics_engines.newton.impl.tensors import backend

        captured: dict = {}

        class RecordingContactSet:
            def __init__(self, *args: object) -> None:
                captured["args"] = args

        monkeypatch.setattr(backend, "RigidContactSet", RecordingContactSet)
        labels = ["/World/A", "/World/B", "/World/F0", "/World/F1"]
        model = SimpleNamespace(
            body_label=labels, shape_label=[], body_count=len(labels), body_shapes={}, shape_body=[]
        )
        view = backend.NewtonSimView(SimpleNamespace(model=model, usd_stage=None, ovstage=None, device="cpu"))
        result = view.create_rigid_contact_view(paths, [list(filters) for _ in paths], 0)
        if result is None:
            return None
        args = captured["args"]
        return {"sensors": list(args[2]), "filter_paths": [list(group) for group in args[5]], "num_filters": args[7]}

    @pytest.mark.parametrize(
        "paths",
        [["/World/A"], ["/World/A", "/World/B"], ["/World/Missing", "/World/A"], ["/World/A", "/World/Missing"]],
        ids=["one-path", "two-paths", "unmatched-first-path", "unmatched-last-path"],
    )
    def test_each_matched_sensor_gets_every_filter(self, monkeypatch: pytest.MonkeyPatch, paths: list[str]) -> None:
        """Resolve both filters for every matched sensor, whichever sensor patterns match nothing."""
        filters = ["/World/F0", "/World/F1"]
        resolved = self._resolve(monkeypatch, paths, filters)
        assert resolved is not None
        matched = [path for path in paths if path != "/World/Missing"]
        assert resolved["sensors"] == matched
        assert resolved["num_filters"] == len(filters)
        assert resolved["filter_paths"] == [filters] * len(matched)


class TestTensorUtilsWithoutTorch:
    """Validate frontend conversion helpers when torch cannot be imported."""

    @pytest.fixture(autouse=True)
    def _hide_torch(self, monkeypatch: pytest.MonkeyPatch) -> None:
        """Make every optional-module import fail as if torch were not installed."""
        from isaacsim.physics_engines.newton.impl.tensors import tensor_utils

        def missing_module(name: str) -> None:
            raise ImportError(name)

        monkeypatch.setattr(tensor_utils, "_legacy_import_module", missing_module)

    def test_unsupported_frontend_returns_none(self) -> None:
        """Return None for an unsupported frontend instead of raising TypeError."""
        from isaacsim.physics_engines.newton.impl.tensors import tensor_utils

        unsupported = [1.0, 2.0]
        assert tensor_utils.convert_to_warp(unsupported, "cpu") is None
        assert tensor_utils.wrap_input_tensor(unsupported, "cpu") is None
        assert tensor_utils.move_tensor_to_cpu(unsupported) is None

    def test_supported_frontends_still_convert(self) -> None:
        """Keep converting Warp and NumPy inputs while torch is unavailable."""
        import numpy as np
        from isaacsim.physics_engines.newton.impl.tensors import tensor_utils

        values = np.arange(3, dtype=np.float32)
        assert isinstance(tensor_utils.convert_to_warp(values, "cpu"), wp.array)
        assert isinstance(tensor_utils.wrap_input_tensor(values, "cpu"), wp.array)
        assert tensor_utils.move_tensor_to_cpu(values) is values


class TestTensorUtilsWithTorch:
    """Validate that frontend conversion helpers take the torch branch when torch is importable."""

    class _FakeTensor:
        """Minimal stand-in for ``torch.Tensor`` that records the calls the helpers make."""

        def __init__(self) -> None:
            self.device = SimpleNamespace(type="cpu")
            self.dtype = "float32"
            self.cpu_calls = 0

        def contiguous(self) -> TestTensorUtilsWithTorch._FakeTensor:
            """Return this tensor, which is already contiguous."""
            return self

        def cpu(self) -> TestTensorUtilsWithTorch._FakeTensor:
            """Record the call and return this tensor."""
            self.cpu_calls += 1
            return self

    @pytest.fixture(autouse=True)
    def _fake_torch(self, monkeypatch: pytest.MonkeyPatch) -> None:
        """Expose a fake torch module and record tensors handed to ``wp.from_torch``."""
        from isaacsim.physics_engines.newton.impl.tensors import tensor_utils

        fake_torch = SimpleNamespace(
            Tensor=self._FakeTensor, int32="int32", int64="int64", uint8="uint8", float32="float32"
        )
        monkeypatch.setattr(tensor_utils, "_legacy_import_module", lambda name: fake_torch)
        self.from_torch_calls = []
        monkeypatch.setattr(
            tensor_utils.wp,
            "from_torch",
            lambda tensor, dtype=None: self.from_torch_calls.append((tensor, dtype)) or "warp-array",
        )

    def test_torch_tensors_take_torch_branch(self) -> None:
        """Route torch tensors through ``wp.from_torch`` and ``Tensor.cpu`` instead of returning None."""
        from isaacsim.physics_engines.newton.impl.tensors import tensor_utils

        tensor = self._FakeTensor()
        assert tensor_utils.convert_to_warp(tensor, "cpu") == "warp-array"
        assert tensor_utils.wrap_input_tensor(tensor, "cpu") == "warp-array"
        assert self.from_torch_calls == [(tensor, None), (tensor, wp.float32)]
        assert tensor_utils.move_tensor_to_cpu(tensor) is tensor
        assert tensor.cpu_calls == 1


class TestNamedSimulationInstances:
    """Validate that distinctly named Newton simulations register and resolve independently."""

    def test_named_simulations_register_their_own_factories(self) -> None:
        """Verify each named simulation gets its own factories and resolves without ambiguity.

        Registering a distinct name per simulation is what allows several to coexist: the entity factories
        resolve their stage by exact name match, so nothing is inferred and nothing is guessed between them.
        """
        import isaacsim.physics.registration as physics_registration
        import isaacsim.physics_engines.newton.impl as newton_backend

        first_id = newton_backend.register(simulation_name="newton-a")
        try:
            second_id = newton_backend.register(simulation_name="newton-b")
            try:
                registry = registration.get_registry()
                simulations = set(registry.list_simulations())
                assert {"newton-a", "newton-b"} <= simulations, f"named simulations missing from {sorted(simulations)}"

                # Engines and simulations are separate: naming simulations does not invent engines, and
                # newton stays one engine however many of its simulations are running.
                engines = set(registry.list_engines())
                assert "newton" in engines
                assert not ({"newton-a", "newton-b"} & engines), f"simulations leaked into engines: {sorted(engines)}"

                # Both are active at once, and each name resolves to its own simulation rather than to
                # whichever the registry happened to yield first.
                physics_registration.activate_simulation(first_id)
                physics_registration.activate_simulation(second_id)
                assert physics_registration.get_active_simulation_id("newton-a") == first_id
                assert physics_registration.get_active_simulation_id("newton-b") == second_id

                # Each name carries the full entity set, and create_entity accepts the instance name.
                # sdf-shape is used because it needs no model: these simulations are registered but never
                # started, and Newton's implemented views require an initialized model to build.
                for name in ("newton-a", "newton-b"):
                    assert len(registry.list_entities(name)) == 7, f"{name} did not register all entity types"
                    view = t.create_entity(name, "sdf-shape", ["/World/X"])
                    assert view.list_implementations(
                        registration.ImplementationKind.Get
                    ), f"create_entity({name!r}) returned an unusable view"
                    assert (
                        PhysicsManager.get_instance().resolve_entity_types(simulation_name=name, paths=["/World/X"])
                        == []
                    )
            finally:
                newton_backend.unregister(second_id)
        finally:
            newton_backend.unregister(first_id)

        # Teardown removes what registration added, so dead names do not accumulate.
        remaining = set(registration.get_registry().list_simulations())
        assert not ({"newton-a", "newton-b"} & remaining), f"factories outlived their simulations: {sorted(remaining)}"
        for name in ("newton-a", "newton-b"):
            with pytest.raises(IndexError):
                PhysicsManager.get_instance().resolve_entity_types(simulation_name=name, paths=["/World/X"])

    def test_registering_under_the_default_name_leaves_it_intact(self) -> None:
        """Verify a simulation never tears down factories it did not register.

        Passing the default name explicitly is the same request as passing nothing, and the factories for
        that name are registered at import by whoever imported the module. A simulation that did not create
        them must not remove them on teardown, or ``create_entity`` would stop working process-wide for
        everyone once that simulation ended.
        """
        import isaacsim.physics_engines.newton.impl as newton_backend
        from isaacsim.physics_engines.newton.impl.tensors import DEFAULT_SIMULATION_NAME

        simulation_id = newton_backend.register(simulation_name=DEFAULT_SIMULATION_NAME)
        newton_backend.unregister(simulation_id)

        registry = registration.get_registry()
        assert DEFAULT_SIMULATION_NAME in set(registry.list_simulations())
        assert len(registry.list_entities(DEFAULT_SIMULATION_NAME)) == 7

        # And the path a consumer actually uses still resolves.
        view = t.create_entity(DEFAULT_SIMULATION_NAME, "articulation", ["/World/X"])
        assert view.list_implementations(
            registration.ImplementationKind.Get
        ), "createEntity stopped working after an unrelated teardown"
