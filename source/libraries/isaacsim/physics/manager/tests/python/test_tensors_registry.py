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

"""Verify tensor registry, dispatch, ownership, and error contracts.

These tests use mock factories and CPU Warp arrays to exercise the native
registry and its Python dispatch layer independently of a physics engine.
"""

from __future__ import annotations

import subprocess
import sys
import textwrap

import isaacsim.physics.manager as t
import isaacsim.physics.registration as registration
import numpy as np
import pytest
import warp as wp
from isaacsim.physics.manager import PhysicsManager


def _asarray(x: object, dtype: str | None = None) -> np.ndarray | None:
    """Convert a Warp array, DLPack capsule, or NumPy array to NumPy.

    Args:
        x: Array-compatible object, or None.
        dtype: Optional NumPy data type name for the result.

    Returns:
        NumPy array with the requested data type, or None for a None input.

    """
    if x is None:
        return None
    if isinstance(x, wp.array):
        arr = x.numpy()
    else:
        try:
            arr = wp.from_dlpack(x).numpy()
        except Exception:
            arr = x  # already a numpy array
    return arr.astype(dtype) if dtype is not None else arr


def teardown_module() -> None:
    """Restore production tensor registry state after TensorsRegistryTestCase clears it.

    ``TensorsRegistryTestCase`` calls ``clear_for_testing()``, which wipes every entity factory.
    Restore the factories of providers already loaded elsewhere in the suite.
    """
    physx = sys.modules.get("isaacsim.physics_engines.physx")
    if physx is not None:
        physx.shutdown()
        physx.activate()

    newton_factories = sys.modules.get("isaacsim.physics_engines.newton.impl.tensors.entity_factories")
    if newton_factories is not None:
        # Registration is a no-op while the guard still records the factories we cleared.
        newton_factories._REGISTERED.clear()
        newton_factories.register_with_umbrella()


class TensorsRegistryTestCase:
    """Common base that wipes the registry on entry/exit so test order doesn't matter."""

    def setup_method(self) -> None:
        """Clear all tensor factories before each test."""
        registration.get_registry().clear_for_testing()

    def teardown_method(self) -> None:
        """Clear all tensor factories after each test."""
        registration.get_registry().clear_for_testing()


class TestRegistryRoundTrip(TensorsRegistryTestCase):
    """Verify entity-factory registration and creation."""

    def test_register_and_create_entity(self) -> None:
        """Verify registration and creation with preserved entity paths."""

        # Engine factory returns a plain EntityView with the requested paths.
        def factory(paths: list[str], options: dict[str, object] | None = None) -> t.EntityView:
            return t.EntityView(paths)

        reg = registration.get_registry()
        was_new = reg.register_entity("mock", "articulation", factory)
        assert was_new

        view = t.create_entity("mock", "articulation", ["/World/A", "/World/B"])
        assert view is not None
        assert list(view.paths) == ["/World/A", "/World/B"]

    def test_register_replaces_existing(self) -> None:
        """Verify that a duplicate entity key replaces its factory."""
        reg = registration.get_registry()
        reg.register_entity("mock", "articulation", lambda paths, options=None: t.EntityView(paths))
        # Re-registering returns False (replaced rather than added).
        was_new = reg.register_entity("mock", "articulation", lambda paths, options=None: t.EntityView(paths))
        assert not (was_new)

    def test_unregister_entity(self) -> None:
        """Verify entity-factory removal and idempotent missing removal."""
        reg = registration.get_registry()
        reg.register_entity("mock", "articulation", lambda paths, options=None: t.EntityView(paths))
        assert reg.has_entity("mock", "articulation")
        assert reg.unregister_entity("mock", "articulation")
        assert not (reg.has_entity("mock", "articulation"))
        assert not (reg.unregister_entity("mock", "articulation"))

    def test_module_level_helpers(self) -> None:
        """Verify module-level registration and creation helpers."""
        # Module-level register_entity/create_entity mirror the registry.
        registration.register_entity("mock", "rigid_body", lambda paths, options=None: t.EntityView(paths))
        view = t.create_entity("mock", "rigid_body", ["/World/Cube"])
        assert list(view.paths) == ["/World/Cube"]


class TestAttributeCatalog(TensorsRegistryTestCase):
    """Verify factory attribute catalogs and the names a view reports."""

    def test_entity_catalog_answers_for_its_entity_type(self) -> None:
        """Verify the per-entity query, which permits any name only for a factory without a catalog."""
        reg = registration.get_registry()
        reg.register_entity("mock", "rigid-body", lambda paths, options=None: None, attributes={"transforms"})
        reg.register_entity("mock", "articulation", lambda paths, options=None: None, attributes={"dof-positions"})
        reg.register_entity("mock", "custom", lambda paths, options=None: None)
        assert reg.may_expose_attribute("mock", "rigid-body", "transforms")
        assert not reg.may_expose_attribute("mock", "rigid-body", "dof-positions")
        assert reg.may_expose_attribute(simulation_name="mock", entity_name="articulation", attribute="dof-positions")
        assert not reg.may_expose_attribute("mock", "sdf-shape", "transforms")
        assert reg.may_expose_attribute("mock", "custom", "physics:mass")
        assert not reg.may_expose_attribute("mock", "rigid-body", "physics:mass")

    def test_view_lists_metadata(self) -> None:
        """Verify that a view lists its metadata providers apart from its operations."""
        view = t.EntityView([])
        assert view.list_metadata() == []
        view._register_metadata("num-dofs", lambda: 3)
        view._register_metadata("dof-names", lambda: ["a", "b", "c"])
        view._register_implementation(
            "dof-positions", registration.ImplementationKind.Get, lambda i, o: None, registration.TensorSpecification()
        )
        assert sorted(view.list_metadata()) == ["dof-names", "num-dofs"]
        assert view.list_implementations(registration.ImplementationKind.Get) == ["dof-positions"]

    def test_extents_without_registered_getters_read_as_zero(self) -> None:
        """Verify that a view with no registered getters and no override reports zero extents."""
        view = t.EntityView(["/World/A"])
        for name in ("max_dofs", "max_links", "max_shapes", "max_fixed_tendons", "max_spatial_tendons"):
            assert getattr(view, name) == 0, name

    def test_provider_view_reports_resolved_prim_paths(self) -> None:
        """Verify that a provider view keeps the prim paths its engine resolved, in row order."""
        view = t.EntityView(["/World/.*"], resolved_prim_paths=["/World/B", "/World/A"])
        assert list(view.paths) == ["/World/.*"]
        assert list(view.resolved_prim_paths) == ["/World/B", "/World/A"]


class TestEntityTypeResolver(TensorsRegistryTestCase):
    """Verify entity-type resolver registration and resolution."""

    def test_register_and_resolve(self) -> None:
        """Verify that the resolver receives the paths and its types reach the caller."""
        observed: list[list[str]] = []

        def resolver(paths: list[str]) -> list[str]:
            observed.append(list(paths))
            return ["articulation", "rigid-body"]

        reg = registration.get_registry()
        assert reg.register_entity_type_resolver("mock", resolver)

        manager = PhysicsManager.get_instance()
        assert manager.resolve_entity_types(simulation_name="mock", paths=["/World/A", "/World/B"]) == [
            "articulation",
            "rigid-body",
        ]
        assert manager.resolve_entity_types(simulation_name="mock", paths="/World/A") == ["articulation", "rigid-body"]
        assert observed == [["/World/A", "/World/B"], ["/World/A"]]

    def test_register_replaces_existing(self) -> None:
        """Verify that re-registering a simulation name replaces its resolver."""
        reg = registration.get_registry()
        reg.register_entity_type_resolver("mock", lambda paths: ["articulation"])
        assert not reg.register_entity_type_resolver("mock", lambda paths: [])
        assert PhysicsManager.get_instance().resolve_entity_types(simulation_name="mock", paths=["/World/A"]) == []

    def test_unregister(self) -> None:
        """Verify resolver removal and idempotent missing removal."""
        reg = registration.get_registry()
        reg.register_entity_type_resolver("mock", lambda paths: [])
        assert reg.unregister_entity_type_resolver("mock")
        assert not reg.unregister_entity_type_resolver("mock")
        with pytest.raises(IndexError):
            PhysicsManager.get_instance().resolve_entity_types(simulation_name="mock", paths=["/World/A"])

    def test_missing_resolver_raises(self) -> None:
        """Verify that a simulation name with factories but no resolver is refused."""
        registration.get_registry().register_entity(
            "mock", "articulation", lambda paths, options=None: t.EntityView(paths)
        )
        with pytest.raises(IndexError):
            PhysicsManager.get_instance().resolve_entity_types(simulation_name="mock", paths=["/World/A"])

    def test_resolver_exception_propagates(self) -> None:
        """Verify that an exception raised by the resolver reaches the caller."""

        def resolver(paths: list[str]) -> list[str]:
            raise ValueError("resolver failed")

        registration.get_registry().register_entity_type_resolver("mock", resolver)
        with pytest.raises(ValueError, match="resolver failed"):
            PhysicsManager.get_instance().resolve_entity_types(simulation_name="mock", paths=["/World/A"])

    def test_malformed_return_raises(self) -> None:
        """Verify that a resolver returning a non-list of strings is refused."""
        registration.get_registry().register_entity_type_resolver("mock", lambda paths: 42)
        with pytest.raises(TypeError):
            PhysicsManager.get_instance().resolve_entity_types(simulation_name="mock", paths=["/World/A"])

    def test_clear_for_testing_removes_resolvers(self) -> None:
        """Verify that clearing the registry removes resolvers."""
        reg = registration.get_registry()
        reg.register_entity_type_resolver("mock", lambda paths: [])
        reg.clear_for_testing()
        with pytest.raises(IndexError):
            PhysicsManager.get_instance().resolve_entity_types(simulation_name="mock", paths=["/World/A"])


class TestPerEngineIsolation(TensorsRegistryTestCase):
    """Verify isolation of equal entity names across engine keys."""

    def test_two_engines_independent(self) -> None:
        """Verify independent factories, views, enumeration, and removal."""
        reg = registration.get_registry()

        def newton_factory(paths: list[str], options: dict[str, object] | None = None) -> t.EntityView:
            v = t.EntityView(paths)
            v.count = 7
            return v

        def physx_factory(paths: list[str], options: dict[str, object] | None = None) -> t.EntityView:
            v = t.EntityView(paths)
            v.count = 11
            return v

        reg.register_entity("newton", "articulation", newton_factory)
        reg.register_entity("physx", "articulation", physx_factory)

        nv = t.create_entity("newton", "articulation", ["/World/X"])
        ov = t.create_entity("physx", "articulation", ["/World/X"])

        assert nv.count == 7
        assert ov.count == 11

        # Listing simulations and entities surfaces both registrations.
        engines = sorted(reg.list_simulations())
        assert engines == ["newton", "physx"]

        # Removing one leaves the other intact.
        reg.unregister_entity("newton", "articulation")
        assert not (reg.has_entity("newton", "articulation"))
        assert reg.has_entity("physx", "articulation")


class TestImplDispatch(TensorsRegistryTestCase):
    """Verify tensor get/set dispatch and result ownership."""

    def _make_view_with_dof_position(self, *, indexed_read: bool = False) -> t.EntityView:
        view = t.EntityView(["/World/Robot"])
        view.count = 1

        # Backing buffer for the engine — the impl returns a view onto it.
        backing = wp.zeros((1, 4), dtype=wp.float32, device="cpu").numpy()

        def get_dof_position(indices: object | None, out: object | None) -> np.ndarray:
            del out
            if indices is not None:
                rows = _asarray(indices, dtype="int32")
                return backing[rows, :].copy()
            return backing

        def set_dof_position(data: object, indices: object | None) -> None:
            arr = _asarray(data, dtype="float32")
            if indices is not None:
                rows = _asarray(indices, dtype="int32")
                backing[rows, :] = arr
            else:
                backing[...] = arr

        spec_get = registration.TensorSpecification(
            dtype=wp.float32,
            shape_hint=[1, 4],
            device="cpu",
            supports_indexed_read=indexed_read,
        )
        spec_set = registration.TensorSpecification(
            dtype=wp.float32,
            shape_hint=[1, 4],
            device="cpu",
            supports_indexed_write=True,
        )

        view._register_implementation("dof-position", registration.ImplementationKind.Get, get_dof_position, spec_get)
        view._register_implementation("dof-position", registration.ImplementationKind.Set, set_dof_position, spec_set)
        view._backing = backing  # keep alive for the test
        return view

    def test_round_trip_read_then_write(self) -> None:
        """Verify full-buffer read, write, and readback."""
        view = self._make_view_with_dof_position()
        out = _asarray(view.get_data("dof-position"))
        assert out is not None
        assert out.tolist() == [[0.0, 0.0, 0.0, 0.0]]

        new_data = wp.array([[1.0, 2.0, 3.0, 4.0]], dtype=wp.float32, device="cpu")
        view.set_data("dof-position", new_data)

        out2 = _asarray(view.get_data("dof-position"))
        assert out2.tolist() == [[1.0, 2.0, 3.0, 4.0]]

    def test_indexed_write(self) -> None:
        """Verify an indexed write updates only the selected row."""
        view = self._make_view_with_dof_position()
        view._backing[...] = 0.0

        view.set_data(
            "dof-position",
            wp.array([[9.0, 9.0, 9.0, 9.0]], dtype=wp.float32, device="cpu"),
            indices=wp.array([0], dtype=wp.int32, device="cpu"),
        )
        assert view._backing.tolist() == [[9.0, 9.0, 9.0, 9.0]]

    def test_indexed_read_when_supported(self) -> None:
        """Verify indexed reads when the implementation advertises support."""
        view = self._make_view_with_dof_position(indexed_read=True)
        view._backing[...] = [[1.0, 2.0, 3.0, 4.0]]
        out = _asarray(view.get_data("dof-position", indices=wp.array([0], dtype=wp.int32, device="cpu")))
        assert out.tolist() == [[1.0, 2.0, 3.0, 4.0]]

    def test_indexed_read_rejected_when_not_supported(self) -> None:
        """Verify rejection of indexed reads without advertised support."""
        # Default spec disables indexed reads.
        view = self._make_view_with_dof_position(indexed_read=False)
        with pytest.raises(Exception):
            view.get_data("dof-position", indices=wp.array([0], dtype=wp.int32, device="cpu"))

    def test_get_result_pins_fresh_backing(self) -> None:
        """Verify that a get result retains its freshly allocated backing array.

        The returned Warp array must remain valid after garbage collection and
        same-sized allocation pressure.
        """
        import gc

        import numpy as np

        wp.init()  # this test's first warp call is from_dlpack, which won't auto-init

        view = t.EntityView(["/World/Robot"])
        view.count = 1

        def get_fresh(indices: object | None, out: object | None) -> np.ndarray:
            del indices, out
            # Fresh array each call -> wrapPyGet's local is the only reference.
            return np.array([[1.0, 2.0, 3.0, 4.0]], dtype=np.float32)

        view._register_implementation(
            "fresh",
            registration.ImplementationKind.Get,
            get_fresh,
            registration.TensorSpecification(dtype=wp.float32, shape_hint=[1, 4], device="cpu"),
        )

        # get_data on a raw EntityView returns a single-use DLPack capsule;
        # import it into a warp array once (which retains the keepalive chain),
        # then drop the capsule so only the pin keeps the fresh backing alive.
        warr = wp.from_dlpack(view.get_data("fresh"))  # C++ getData -> wrapPyGet -> pinned desc
        assert warr.numpy().tolist() == [[1.0, 2.0, 3.0, 4.0]]

        # GC + reuse the freed slab with same-size arrays; a dangling result
        # (no keepalive) would now read clobbered memory.
        gc.collect()
        _pressure = [np.full((1, 4), 7.0, dtype=np.float32) for _ in range(4096)]
        assert warr.numpy().tolist() == [
            [1.0, 2.0, 3.0, 4.0]
        ], "wrapPyGet result dangled: the fresh backing was freed and clobbered"

    def _assert_result_survives_pressure(
        self,
        view: t.EntityView,
        impl: str,
        out: np.ndarray | None = None,
    ) -> None:
        """Verify a raw get result remains valid under allocation pressure.

        Args:
            view: Entity view that owns the get implementation.
            impl: Registered get implementation name.
            out: Optional caller-provided output buffer.

        """
        import gc

        import numpy as np

        warr = wp.from_dlpack(view.get_data(impl, out=out) if out is not None else view.get_data(impl))
        assert warr.numpy().tolist() == [[1.0, 2.0, 3.0, 4.0]]
        out = None  # drop the only reference to the caller out (case A)
        gc.collect()
        _pressure = [np.full((1, 4), 7.0, dtype=np.float32) for _ in range(4096)]
        assert warr.numpy().tolist() == [
            [1.0, 2.0, 3.0, 4.0]
        ], f"{impl} result dangled: its backing was freed and clobbered"
        # Release the result chain so its keepalive (an nb::ndarray owner) is
        # collected within the test, not at interpreter teardown.
        del warr, _pressure
        gc.collect()

    def _fresh_view(self) -> t.EntityView:
        """Create a one-entity view for ownership tests.

        Returns:
            Unregistered entity view representing one entity.

        """
        view = t.EntityView(["/World/Robot"])
        view.count = 1
        return view

    def test_get_result_pins_returned_out(self) -> None:
        """Verify retention when a get implementation returns the caller's output."""
        import numpy as np

        wp.init()
        view = self._fresh_view()
        view._register_implementation(
            "echo-out",
            registration.ImplementationKind.Get,
            lambda indices, out: out,
            registration.TensorSpecification(dtype=wp.float32, shape_hint=[1, 4], device="cpu"),
        )
        # The array passed as `out` is the SOLE reference to the caller storage;
        # the helper drops it before the GC/pressure so only the binding's
        # retention (of the caller's real out) can keep the result alive.
        self._assert_result_survives_pressure(view, "echo-out", out=np.array([[1.0, 2.0, 3.0, 4.0]], dtype=np.float32))

    def test_get_result_pins_fresh_ndarray(self) -> None:
        """Verify that a fresh NumPy result retains its backing array."""
        import numpy as np

        wp.init()
        view = self._fresh_view()
        view._register_implementation(
            "fresh-ndarray",
            registration.ImplementationKind.Get,
            lambda indices, out: np.array([[1.0, 2.0, 3.0, 4.0]], dtype=np.float32),
            registration.TensorSpecification(dtype=wp.float32, shape_hint=[1, 4], device="cpu"),
        )
        self._assert_result_survives_pressure(view, "fresh-ndarray")

    def test_get_result_pins_dlpack_capsule(self) -> None:
        """Verify that a raw DLPack result retains its imported managed tensor."""
        import numpy as np

        wp.init()
        view = self._fresh_view()
        view._register_implementation(
            "dlpack-capsule",
            registration.ImplementationKind.Get,
            lambda indices, out: np.array([[1.0, 2.0, 3.0, 4.0]], dtype=np.float32).__dlpack__(),
            registration.TensorSpecification(dtype=wp.float32, shape_hint=[1, 4], device="cpu"),
        )
        self._assert_result_survives_pressure(view, "dlpack-capsule")

    def test_get_multi_result_pins_fresh_backing(self) -> None:
        """Verify ownership of fresh NumPy and DLPack outputs from a multi-get."""
        import gc

        import numpy as np

        wp.init()
        view = self._fresh_view()
        view._register_multi_implementation(
            "multi-fresh",
            registration.ImplementationKind.Get,
            lambda indices, out: [
                np.array([[1.0, 2.0, 3.0, 4.0]], dtype=np.float32),
                np.array([[5.0, 6.0, 8.0, 9.0]], dtype=np.float32).__dlpack__(),
            ],
            registration.TensorSpecification(dtype=wp.float32, shape_hint=[1, 4], device="cpu"),
        )
        results = view.get_data_multi("multi-fresh")
        warrs = [wp.from_dlpack(r) for r in results]
        assert warrs[0].numpy().tolist() == [[1.0, 2.0, 3.0, 4.0]]
        assert warrs[1].numpy().tolist() == [[5.0, 6.0, 8.0, 9.0]]
        del results
        gc.collect()
        _pressure = [np.full((1, 4), 7.0, dtype=np.float32) for _ in range(4096)]
        assert warrs[0].numpy().tolist() == [[1.0, 2.0, 3.0, 4.0]], "multi output 0 (ndarray) dangled"
        assert warrs[1].numpy().tolist() == [[5.0, 6.0, 8.0, 9.0]], "multi output 1 (dlpack) dangled"
        del warrs, _pressure
        gc.collect()


class TestRawIndexDtypeGuard(TensorsRegistryTestCase):
    """Verify the int32 index contract at the raw EntityView boundary."""

    def _view(self) -> t.EntityView:
        """Create a raw entity view with single and multi implementations.

        Returns:
            Two-entity view backed by a CPU NumPy array.

        """
        import numpy as np

        wp.init()
        view = t.EntityView(["/World/Robot"])
        view.count = 2
        backing = np.zeros((2, 4), dtype=np.float32)

        def get_op(indices: object | None, out: object | None) -> np.ndarray:
            del out
            if indices is not None:
                rows = _asarray(indices)
                if rows.dtype.kind in ("i", "u"):
                    return backing[rows.reshape(-1), :].copy()
            return backing  # None or float payload -> full buffer

        gspec = registration.TensorSpecification(
            dtype=wp.float32, shape_hint=[2, 4], device="cpu", supports_indexed_read=True
        )
        sspec = registration.TensorSpecification(
            dtype=wp.float32, shape_hint=[2, 4], device="cpu", supports_indexed_write=True
        )
        view._register_implementation("op", registration.ImplementationKind.Get, get_op, gspec)
        view._register_implementation("op", registration.ImplementationKind.Set, lambda data, indices: None, sspec)
        view._register_multi_implementation(
            "op-multi", registration.ImplementationKind.Get, lambda indices, out: [backing], gspec
        )
        view._register_multi_implementation(
            "op-multi", registration.ImplementationKind.Set, lambda data, indices: None, sspec
        )
        view._backing = backing
        return view

    def _int64(self) -> wp.array:
        """Create an invalid 64-bit integer index buffer.

        Returns:
            CPU Warp array containing one 64-bit index.

        """
        return wp.array([0], dtype=wp.int64, device="cpu")

    def test_raw_get_rejects_int64(self) -> None:
        """Verify that a raw single-get rejects 64-bit integer indices."""
        with pytest.raises(ValueError, match="int32"):
            self._view().get_data("op", self._int64())

    def test_raw_set_rejects_int64(self) -> None:
        """Verify that a raw single-set rejects 64-bit integer indices."""
        with pytest.raises(ValueError, match="int32"):
            self._view().set_data("op", wp.zeros((1, 4), dtype=wp.float32, device="cpu"), self._int64())

    def test_raw_get_multi_rejects_int64(self) -> None:
        """Verify that a raw multi-get rejects 64-bit integer indices."""
        with pytest.raises(ValueError, match="int32"):
            self._view().get_data_multi("op-multi", self._int64())

    def test_raw_set_multi_rejects_int64(self) -> None:
        """Verify that a raw multi-set rejects 64-bit integer indices."""
        with pytest.raises(ValueError, match="int32"):
            self._view().set_data_multi("op-multi", [wp.zeros((2, 4), dtype=wp.float32, device="cpu")], self._int64())

    def test_raw_get_allows_int32(self) -> None:
        """Verify that a raw get accepts 32-bit integer indices."""
        result = self._view().get_data("op", wp.array([0], dtype=wp.int32, device="cpu"))
        assert result is not None

    def test_raw_get_allows_float_sdf_payload(self) -> None:
        """Verify that a raw get accepts floating-point SDF query payloads."""
        # A float indices payload is the SDF query-point path, not an index array;
        # the guard must let it through (any downstream error is not the int32 one).
        try:
            self._view().get_data("op", wp.array([0.0], dtype=wp.float32, device="cpu"))
        except ValueError as e:
            assert "int32" not in str(e), "float indices payload wrongly rejected as non-int32"


class TestDiscoverability(TensorsRegistryTestCase):
    """Verify implementation enumeration and specification lookup."""

    def test_list_and_has_impl(self) -> None:
        """Verify get/set enumeration and support queries."""
        view = t.EntityView([])
        view._register_implementation(
            "dof-position",
            registration.ImplementationKind.Get,
            lambda i, o: wp.zeros((1,), dtype=wp.float32, device="cpu"),
            registration.TensorSpecification(dtype=wp.float32, shape_hint=[1]),
        )
        # No Set impl registered.
        assert view.list_implementations(registration.ImplementationKind.Get) == ["dof-position"]
        assert view.list_implementations(registration.ImplementationKind.Set) == []
        assert view.has_implementation("dof-position", registration.ImplementationKind.Get)
        assert not (view.has_implementation("dof-position", registration.ImplementationKind.Set))

    def test_supports_false_makes_has_impl_false(self) -> None:
        """Verify that an unsupported registration remains listed but unavailable."""
        # An impl registered with supports=False is queryable but `has_implementation`
        # reports False — the API surface stays uniform without false claims.
        view = t.EntityView([])
        view._register_implementation(
            "fixed-tendon-stiffness",
            registration.ImplementationKind.Get,
            lambda i, o: None,
            registration.TensorSpecification(supports=False),
        )
        assert "fixed-tendon-stiffness" in view.list_implementations(registration.ImplementationKind.Get)
        assert not (view.has_implementation("fixed-tendon-stiffness", registration.ImplementationKind.Get))

    def test_get_impl_spec_round_trip(self) -> None:
        """Verify that implementation specification fields round-trip."""
        view = t.EntityView([])
        spec = registration.TensorSpecification(
            dtype=wp.float64,
            shape_hint=[3, 4],
            device="cuda:0",
            supports_indexed_read=True,
            supports_indexed_write=True,
            supports_masked_write=True,
        )
        view._register_implementation("dof-position", registration.ImplementationKind.Get, lambda i, o: None, spec)
        got = view.get_implementation_specification("dof-position", registration.ImplementationKind.Get)
        assert got.dtype == wp.float64
        assert list(got.shape_hint) == [3, 4]
        assert got.device == "cuda:0"
        assert got.supports_indexed_read
        assert got.supports_indexed_write
        assert got.supports_masked_write


class TestErrorPaths(TensorsRegistryTestCase):
    """Verify registry and dispatch failures for invalid operations."""

    def test_get_unknown_impl_raises(self) -> None:
        """Verify that reading an unknown implementation raises."""
        view = t.EntityView([])
        with pytest.raises(Exception):
            view.get_data("does-not-exist")

    def test_set_unknown_impl_raises(self) -> None:
        """Verify that writing an unknown implementation raises."""
        view = t.EntityView([])
        with pytest.raises(Exception):
            view.set_data("does-not-exist", wp.zeros((1,), dtype=wp.float32, device="cpu"))

    def test_create_unknown_engine_raises(self) -> None:
        """Verify that entity creation for an unknown engine raises.

        The paths are non-empty so the engine lookup is what fails; an empty list is rejected earlier and
        would let this pass without ever reaching the registry.
        """
        with pytest.raises(IndexError):
            t.create_entity("nonexistent", "articulation", ["/World/X"])

    def test_supports_false_raises_on_call(self) -> None:
        """Verify that calling an explicitly unsupported implementation raises."""
        view = t.EntityView([])
        view._register_implementation(
            "no-go",
            registration.ImplementationKind.Get,
            lambda i, o: wp.zeros((1,), dtype=wp.float32, device="cpu"),
            registration.TensorSpecification(supports=False),
        )
        with pytest.raises(
            RuntimeError, match="EntityView::getData: implementation 'no-go' is registered but reports supports=false"
        ):
            view.get_data("no-go")

    def test_python_dispatch_supports_false_does_not_call_single(self) -> None:
        """Verify that unsupported single-get dispatch does not invoke its callback."""
        calls = []
        view = t.EntityView([])
        view._register_implementation(
            "no-go",
            registration.ImplementationKind.Get,
            lambda indices, out: calls.append((indices, out)),
            registration.TensorSpecification(supports=False),
        )
        t.attach_warp_dispatch(view)

        with pytest.raises(
            RuntimeError, match="EntityView::getData: implementation 'no-go' is registered but reports supports=false"
        ):
            view.get_data("no-go")
        assert calls == []

    def test_python_dispatch_uses_registered_spec_copy(self) -> None:
        """Verify that dispatch retains a copy of the registered specification."""
        calls = []
        spec = registration.TensorSpecification(supports=False)
        view = t.EntityView([])
        view._register_implementation(
            "no-go",
            registration.ImplementationKind.Get,
            lambda indices, out: calls.append((indices, out)),
            spec,
        )
        spec.supports = True
        t.attach_warp_dispatch(view)

        assert not (view.has_implementation("no-go", registration.ImplementationKind.Get))
        with pytest.raises(
            RuntimeError, match="EntityView::getData: implementation 'no-go' is registered but reports supports=false"
        ):
            view.get_data("no-go")
        assert calls == []

    def test_python_dispatch_rejects_unadvertised_indexed_single_set(self) -> None:
        """Verify rejection of indexed single-set without advertised support."""
        calls = []
        view = t.EntityView([])
        view._register_implementation(
            "plain-set",
            registration.ImplementationKind.Set,
            lambda data, indices: calls.append((data, indices)),
            registration.TensorSpecification(supports=True, supports_indexed_write=False),
        )
        t.attach_warp_dispatch(view)

        with pytest.raises(
            ValueError, match="EntityView::setData: implementation 'plain-set' does not support indexed writes"
        ):
            view.set_data(
                "plain-set",
                wp.zeros((1,), dtype=wp.float32, device="cpu"),
                wp.array([0], dtype=wp.int32, device="cpu"),
            )
        assert calls == []

    def test_python_dispatch_supports_false_does_not_call_multi_set(self) -> None:
        """Verify that unsupported multi-set dispatch does not invoke its callback."""
        calls = []
        view = t.EntityView([])
        view._register_multi_implementation(
            "no-go-multi",
            registration.ImplementationKind.Set,
            lambda data, indices: calls.append((data, indices)),
            registration.TensorSpecification(supports=False),
        )
        t.attach_warp_dispatch(view)

        with pytest.raises(
            RuntimeError,
            match="EntityView::setDataMulti: implementation 'no-go-multi' is registered but reports supports=false",
        ):
            view.set_data_multi(
                "no-go-multi",
                [wp.zeros((1,), dtype=wp.float32, device="cpu")],
            )
        assert calls == []

    def test_python_dispatch_rejects_unadvertised_indexed_multi_get(self) -> None:
        """Verify rejection of indexed multi-get without advertised support."""
        calls = []
        view = t.EntityView([])
        view._register_multi_implementation(
            "plain-multi-get",
            registration.ImplementationKind.Get,
            lambda indices, out: calls.append((indices, out)),
            registration.TensorSpecification(supports=True, supports_indexed_read=False),
        )
        t.attach_warp_dispatch(view)

        with pytest.raises(
            ValueError,
            match="EntityView::getDataMulti: implementation 'plain-multi-get' does not support indexed reads",
        ):
            view.get_data_multi(
                "plain-multi-get",
                wp.array([0], dtype=wp.int32, device="cpu"),
            )
        assert calls == []

    def test_cross_cardinality_get_registration_is_rejected(self) -> None:
        """Verify rejection of equal get names across single and multi cardinality."""
        view = t.EntityView([])
        view._register_implementation(
            "shared-name",
            registration.ImplementationKind.Get,
            lambda indices, out: wp.zeros((1,), dtype=wp.float32, device="cpu"),
            registration.TensorSpecification(supports=True),
        )
        with pytest.raises(ValueError):
            view._register_multi_implementation(
                "shared-name",
                registration.ImplementationKind.Get,
                lambda indices, out: [],
                registration.TensorSpecification(supports=True),
            )

        reverse = t.EntityView([])
        reverse._register_multi_implementation(
            "shared-name",
            registration.ImplementationKind.Get,
            lambda indices, out: [],
            registration.TensorSpecification(supports=True),
        )
        with pytest.raises(ValueError):
            reverse._register_implementation(
                "shared-name",
                registration.ImplementationKind.Get,
                lambda indices, out: None,
                registration.TensorSpecification(supports=True),
            )

    def test_cross_cardinality_set_registration_is_rejected(self) -> None:
        """Verify rejection of equal set names across single and multi cardinality."""
        view = t.EntityView([])
        view._register_multi_implementation(
            "shared-name",
            registration.ImplementationKind.Set,
            lambda data, indices: None,
            registration.TensorSpecification(supports=True),
        )
        with pytest.raises(ValueError):
            view._register_implementation(
                "shared-name",
                registration.ImplementationKind.Set,
                lambda data, indices: None,
                registration.TensorSpecification(supports=True),
            )

        reverse = t.EntityView([])
        reverse._register_implementation(
            "shared-name",
            registration.ImplementationKind.Set,
            lambda data, indices: None,
            registration.TensorSpecification(supports=True),
        )
        with pytest.raises(ValueError):
            reverse._register_multi_implementation(
                "shared-name",
                registration.ImplementationKind.Set,
                lambda data, indices: None,
                registration.TensorSpecification(supports=True),
            )


class TestEntityOptions(TensorsRegistryTestCase):
    """Verify the construction arguments that paths alone cannot express."""

    def test_options_reach_the_factory(self) -> None:
        """Verify that an options mapping arrives at the registered factory unchanged."""
        seen: list[object] = []

        def factory(paths: list[str], options: dict[str, object] | None = None) -> t.EntityView:
            seen.append(options)
            return t.EntityView(paths)

        registration.register_entity("mock", "rigid-contact", factory)
        t.create_entity(
            "mock",
            "rigid-contact",
            ["/World/Sensor"],
            {"filter-patterns": ["/World/Ground"], "max-contact-data-count": 64},
        )

        assert seen == [{"filter-patterns": ["/World/Ground"], "max-contact-data-count": 64}]

    def test_options_default_to_none(self) -> None:
        """Verify that omitting options hands the factory None rather than an empty mapping.

        The two are not interchangeable: an engine distinguishes "use your defaults" from "the caller
        asked for nothing", and only the first may substitute its own capacities.
        """
        seen: list[object] = []

        def factory(paths: list[str], options: dict[str, object] | None = None) -> t.EntityView:
            seen.append(options)
            return t.EntityView(paths)

        registration.register_entity("mock", "articulation", factory)
        t.create_entity("mock", "articulation", ["/World/Robot"])

        assert seen == [None]

    def test_single_pattern_string_is_one_path(self) -> None:
        """Verify that a bare pattern is one path rather than a sequence of characters.

        ``str`` satisfies ``Sequence[str]``, so a naive ``list(paths)`` would split a pattern into
        per-character entries that match nothing.
        """
        seen: list[list[str]] = []

        def factory(paths: list[str], options: dict[str, object] | None = None) -> t.EntityView:
            seen.append(list(paths))
            return t.EntityView(paths)

        registration.register_entity("mock", "articulation", factory)
        t.create_entity("mock", "articulation", "/World/envs/*/Cube")

        assert seen == [["/World/envs/*/Cube"]]

    def test_empty_string_rejected(self) -> None:
        """Verify that an empty pattern string is refused rather than treated as a path."""
        registration.register_entity("mock", "articulation", lambda paths, options=None: t.EntityView(paths))
        with pytest.raises(ValueError):
            t.create_entity("mock", "articulation", "")

    def test_empty_paths_rejected(self) -> None:
        """Verify that an empty pattern list is refused before it reaches the factory."""
        called: list[object] = []

        def factory(paths: list[str], options: dict[str, object] | None = None) -> t.EntityView:
            called.append(paths)
            return t.EntityView(paths)

        registration.register_entity("mock", "articulation", factory)
        with pytest.raises(ValueError):
            t.create_entity("mock", "articulation", [])
        assert not called

    def test_device_applied_to_view(self) -> None:
        """Verify that a caller-supplied device lands on the created view."""
        registration.register_entity("mock", "articulation", lambda paths, options=None: t.EntityView(paths))

        view = t.create_entity("mock", "articulation", ["/World/Robot"], device="cuda:3")
        assert view.device == "cuda:3"

    def test_device_left_alone_when_unset(self) -> None:
        """Verify that omitting the device preserves what the engine reported."""

        def factory(paths: list[str], options: dict[str, object] | None = None) -> t.EntityView:
            view = t.EntityView(paths)
            view.device = "cuda:5"
            return view

        registration.register_entity("mock", "articulation", factory)
        view = t.create_entity("mock", "articulation", ["/World/Robot"])
        assert view.device == "cuda:5"


class TestDTypeCaster:
    """Verify that element types cross the binding boundary as Warp data types."""

    ALL_TYPES = (
        wp.bool,
        wp.int8,
        wp.int16,
        wp.int32,
        wp.int64,
        wp.uint8,
        wp.uint16,
        wp.uint32,
        wp.uint64,
        wp.float16,
        wp.float32,
        wp.float64,
    )

    def test_default_is_the_warp_float32_singleton(self) -> None:
        """Verify the default element type arrives as Warp's own float32, not a proxy."""
        assert registration.TensorSpecification().dtype is wp.float32

    @pytest.mark.parametrize("dtype", ALL_TYPES)
    def test_every_supported_type_round_trips(self, dtype: object) -> None:
        """Verify each element type survives a write and read back unchanged."""
        assert registration.TensorSpecification(dtype=dtype).dtype is dtype

        spec = registration.TensorSpecification()
        spec.dtype = dtype
        assert spec.dtype is dtype

    @pytest.mark.parametrize("dtype", ALL_TYPES)
    def test_round_trips_through_the_native_registry(self, dtype: object) -> None:
        """Verify the element type survives a registration and spec query through C++."""
        view = t.EntityView(["/World/Robot"])
        view._register_implementation(
            "op",
            registration.ImplementationKind.Get,
            lambda indices, out: wp.zeros(1),
            registration.TensorSpecification(dtype=dtype),
        )
        assert view.get_implementation_specification("op", registration.ImplementationKind.Get).dtype is dtype

    def test_spec_dtype_allocates_a_matching_warp_array(self) -> None:
        """Verify a spec's element type is directly usable for allocation."""
        spec = registration.TensorSpecification(dtype=wp.uint8, shape_hint=[2, 3])
        buffer = wp.zeros(tuple(spec.shape_hint), dtype=spec.dtype)
        assert buffer.dtype is wp.uint8
        assert tuple(buffer.shape) == (2, 3)

    @pytest.mark.parametrize("unsupported", [wp.vec3, wp.mat22, "float32", 0, None])
    def test_rejects_types_with_no_element_type_counterpart(self, unsupported: object) -> None:
        """Verify unrepresentable inputs are refused rather than silently approximated.

        Warp's ``bfloat16`` and its vector and matrix types have no counterpart, and a
        vector is deliberately not flattened to its component type: treating a vector width as a
        trailing shape dimension is the caller's convention, not a property of the element type.
        """
        with pytest.raises(TypeError):
            registration.TensorSpecification(dtype=unsupported)


class TestNativeTensorAdapters(TensorsRegistryTestCase):
    """Keep native engine adaptation separate from direct Python callbacks."""

    def test_adapters_are_selected_by_engine_and_retained_by_view(self, monkeypatch: pytest.MonkeyPatch) -> None:
        from isaacsim.physics.manager.impl import entity_views as implementation

        monkeypatch.setattr(implementation, "_NATIVE_ADAPTERS", {})
        first = wp.array([1.0], dtype=wp.float32, device="cpu")
        second = wp.array([2.0], dtype=wp.float32, device="cpu")

        class Adapter(t.NativeTensorAdapter):
            def __init__(self, value: wp.array) -> None:
                self.value = value
                self.writes = []

            def get_data(self, view, impl, indices=None, out=None):
                return self.value

            def get_data_multi(self, view, impl, indices=None, out=()):
                return [self.value]

            def set_data(self, view, impl, data, indices=None):
                self.writes.append((impl, data, indices))

            def set_data_multi(self, view, impl, data, indices=None):
                self.writes.append((impl, data, indices))

        one, two = Adapter(first), Adapter(second)
        for engine, adapter in (("adapter-one", one), ("adapter-two", two)):
            registration.register_entity(engine, "body", lambda paths, options=None: t.EntityView(paths))
            t.register_native_tensor_adapter(engine, adapter)
        view = t.create_entity("adapter-one", "body", "/A")
        other = t.create_entity("adapter-two", "body", "/B")
        assert view.get_data("native") is first
        assert other.get_data_multi("native") == [second]
        view.set_data("native", first)
        other.set_data_multi("native", [second])
        assert one.writes == [("native", first, None)]
        assert two.writes == [("native", [second], None)]

        t.register_native_tensor_adapter("adapter-one", two)
        assert t.create_entity("adapter-one", "body", "/C").get_data("native") is second
        assert view.get_data("native") is first

    def test_unregistered_engine_uses_default_adapter(self, monkeypatch: pytest.MonkeyPatch) -> None:
        from isaacsim.physics.manager.impl import entity_views as implementation

        default_value = wp.array([4.0], dtype=wp.float32, device="cpu")
        engine_value = wp.array([5.0], dtype=wp.float32, device="cpu")

        class Fixed(t.NativeTensorAdapter):
            def __init__(self, value: wp.array) -> None:
                self.value = value

            def get_data(self, view, impl, indices=None, out=None):
                return self.value

        monkeypatch.setattr(implementation, "_NATIVE_ADAPTERS", {})
        monkeypatch.setattr(implementation, "_DEFAULT_NATIVE_ADAPTER", Fixed(default_value))
        for engine in ("adapter-default", "adapter-removed"):
            registration.register_entity(engine, "body", lambda paths, options=None: t.EntityView(paths))
        t.register_native_tensor_adapter("adapter-removed", Fixed(engine_value))
        registered = t.create_entity("adapter-removed", "body", "/A")

        assert t.create_entity("adapter-default", "body", "/B").get_data("native") is default_value
        t.unregister_native_tensor_adapter("adapter-removed")
        t.unregister_native_tensor_adapter("adapter-never-registered")
        assert t.create_entity("adapter-removed", "body", "/C").get_data("native") is default_value
        assert registered.get_data("native") is engine_value

    def test_reattach_keeps_engine_adapter_and_rejects_a_different_one(self) -> None:
        first, second = t.NativeTensorAdapter(), t.NativeTensorAdapter()
        defaulted = t.attach_warp_dispatch(t.EntityView(["/B"]))
        assert t.attach_warp_dispatch(defaulted) is defaulted
        assert defaulted._native_tensor_adapter is None

        view = t.attach_warp_dispatch(t.EntityView(["/A"]), native_adapter=first)

        assert t.attach_warp_dispatch(view) is view
        assert t.attach_warp_dispatch(view, native_adapter=first) is view
        with pytest.raises(ValueError, match="different native adapter"):
            t.attach_warp_dispatch(view, native_adapter=second)

    def test_falsy_native_adapter_is_used(self) -> None:
        value = wp.array([7.0], dtype=wp.float32, device="cpu")

        class Falsy(t.NativeTensorAdapter):
            def __init__(self) -> None:
                self.calls: list[str] = []

            def __len__(self) -> int:
                return 0

            def get_data(self, view, impl, indices=None, out=None):
                self.calls.append("get_data")
                return value

            def get_data_multi(self, view, impl, indices=None, out=()):
                self.calls.append("get_data_multi")
                return [value]

            def set_data(self, view, impl, data, indices=None):
                self.calls.append("set_data")

            def set_data_multi(self, view, impl, data, indices=None):
                self.calls.append("set_data_multi")

        adapter = Falsy()
        view = t.attach_warp_dispatch(t.EntityView(["/A"]), native_adapter=adapter)

        assert view.get_data("native") is value
        assert view.get_data_multi("native") == [value]
        view.set_data("native", value)
        view.set_data_multi("native", [value])
        assert adapter.calls == ["get_data", "get_data_multi", "set_data", "set_data_multi"]
        assert t.attach_warp_dispatch(view) is view
        assert view._native_tensor_adapter is adapter
        with pytest.raises(ValueError, match="different native adapter"):
            t.attach_warp_dispatch(view, native_adapter=t.NativeTensorAdapter())

    def test_self_attaching_engine_uses_its_registered_adapter(self, monkeypatch: pytest.MonkeyPatch) -> None:
        from isaacsim.physics.manager.impl import entity_views as implementation

        value = wp.array([6.0], dtype=wp.float32, device="cpu")

        class Recording(t.NativeTensorAdapter):
            def __init__(self) -> None:
                self.calls = []

            def get_data(self, view, impl, indices=None, out=None):
                self.calls.append("get_data")
                return value

            def get_data_multi(self, view, impl, indices=None, out=()):
                self.calls.append("get_data_multi")
                return [value]

            def set_data(self, view, impl, data, indices=None):
                self.calls.append("set_data")

            def set_data_multi(self, view, impl, data, indices=None):
                self.calls.append("set_data_multi")

        class SelfAttachingView(t.EntityView):
            def __init__(self, paths: list[str]) -> None:
                super().__init__(paths)
                t.attach_warp_dispatch(self)

        monkeypatch.setattr(implementation, "_NATIVE_ADAPTERS", {})
        registration.register_entity("self-attaching", "body", lambda paths, options=None: SelfAttachingView(paths))
        engine, replacement = Recording(), Recording()
        t.register_native_tensor_adapter("self-attaching", engine)
        view = t.create_entity("self-attaching", "body", "/A")

        def exercise() -> None:
            assert view.get_data("native") is value
            assert view.get_data_multi("native") == [value]
            view.set_data("native", value)
            view.set_data_multi("native", [value])

        exercise()
        t.register_native_tensor_adapter("self-attaching", replacement)
        exercise()
        t.unregister_native_tensor_adapter("self-attaching")
        exercise()
        assert engine.calls == ["get_data", "get_data_multi", "set_data", "set_data_multi"] * 3
        assert replacement.calls == []
        with pytest.raises(ValueError, match="different native adapter"):
            t.attach_warp_dispatch(view, native_adapter=replacement)

    def test_python_callbacks_bypass_native_adapter(self) -> None:
        class RejectNative(t.NativeTensorAdapter):
            def get_data(self, *args, **kwargs):
                pytest.fail("Python callback entered native adapter")

            def set_data(self, *args, **kwargs):
                pytest.fail("Python callback entered native adapter")

            def get_data_multi(self, *args, **kwargs):
                pytest.fail("Python callback entered native adapter")

            def set_data_multi(self, *args, **kwargs):
                pytest.fail("Python callback entered native adapter")

        result = wp.array([3.0], dtype=wp.float32, device="cpu")
        writes = []
        view = t.EntityView(["/A"])
        view._register_implementation("single", registration.ImplementationKind.Get, lambda indices, out: result)
        view._register_implementation(
            "single", registration.ImplementationKind.Set, lambda data, indices: writes.append(data)
        )
        view._register_multi_implementation("multi", registration.ImplementationKind.Get, lambda indices, out: [result])
        view._register_multi_implementation(
            "multi", registration.ImplementationKind.Set, lambda data, indices: writes.extend(data)
        )
        t.attach_warp_dispatch(view, native_adapter=RejectNative())
        assert view.get_data("single") is result
        assert view.get_data_multi("multi") == [result]
        view.set_data("single", result)
        view.set_data_multi("multi", [result])
        assert writes == [result, result]


class TestViewLifetime:
    """Verify attaching dispatch does not keep a view alive."""

    def test_first_attached_view_is_freed_once_dropped(self) -> None:
        """Verify the first view a process attaches is freed when dropped.

        The extent properties are shared by every view, so a fresh process makes
        this view the first one they could capture.
        """
        script = textwrap.dedent("""
            import gc
            import isaacsim.physics.manager as t

            destroyed = []

            class Probe(t.EntityView):
                def __del__(self):
                    destroyed.append(True)

            view = t.attach_warp_dispatch(Probe(["/A"]))
            assert view.max_dofs == 0
            del view
            gc.collect()
            assert destroyed == [True], "the first attached view was kept alive"
            """)
        result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=300)
        assert result.returncode == 0, result.stderr


class TestPublicSurface:
    """Pin the manager's public entity-view surface and keep registration-owned API out of it."""

    def test_entity_view_api_resolves_from_the_package(self) -> None:
        """Verify every public name resolves, through the lazy package, to the object its implementation exports."""
        from isaacsim.physics.manager.impl import api, entity_views

        assert set(entity_views.__all__) <= set(t.__all__)
        assert set(t.__all__) == set(api.__all__)
        assert "_create_entity" not in t.__all__
        with pytest.raises(AttributeError, match="'isaacsim.physics.manager' has no attribute 'not_a_name'"):
            t.not_a_name  # noqa: B018
        for name in t.__all__:
            assert getattr(t, name) is getattr(api, name), name
        for name in entity_views.__all__:
            assert getattr(t, name) is getattr(entity_views, name), name

    def test_entity_view_base_class_is_public(self) -> None:
        """Verify the EntityView base class is exported, so the reference docs resolve its inheritance."""
        assert "IEntityView" in registration.__all__
        assert t.EntityView.__bases__ == (registration.IEntityView,)

    def test_entity_view_api_loads_on_first_access(self) -> None:
        """Verify importing the manager defers the Warp data plane until an entity-view name is used."""
        script = textwrap.dedent("""
            import sys

            import isaacsim.physics.registration  # noqa: F401

            assert not [name for name in sys.modules if name.startswith("isaacsim.physics.manager")]

            import isaacsim.physics.manager as manager

            data_plane = "isaacsim.physics.manager.impl.entity_views"
            assert data_plane not in sys.modules
            assert manager.make_physics is not None
            from isaacsim.physics.manager import PhysicsManager  # noqa: F401

            assert "create_entity" in dir(manager)
            assert data_plane not in sys.modules
            assert manager.EntityView.max_dofs is not None
            assert data_plane in sys.modules
            assert manager.create_entity.__module__ == data_plane
            """)
        result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=300)
        assert result.returncode == 0, result.stderr

    def test_manager_does_not_re_export_registration_api(self) -> None:
        """Verify manager modules expose no registration-owned names."""
        import isaacsim.physics.manager.impl as implementation
        from isaacsim.physics.manager.impl import entity_views as tensor_implementation

        for module in (implementation, tensor_implementation):
            leaked = [
                name for name in registration.__all__ if getattr(module, name, None) is getattr(registration, name)
            ]
            assert leaked == [], f"{module.__name__} re-exports {leaked}"
