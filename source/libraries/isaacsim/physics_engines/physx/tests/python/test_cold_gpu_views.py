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

"""Validate OvPhysX articulation views created first on a scene that has not warmed up yet.

DirectGPU columns are readable only after a warmup. A GPU view warms the scene up while it is built, so its rows and
layout are complete from the start and never change afterwards; its query methods only read what construction
published, including while the simulation steps. On both CPU and GPU, prims added to the stage after OvPhysX attached
are not in its scene, so views select none of them.
"""

from __future__ import annotations

import os
import sys
import threading

import numpy as np
import pytest

_TENSORS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TENSORS_DIR not in sys.path:
    sys.path.insert(0, _TENSORS_DIR)

import common.usd_fixtures as usd_fixtures  # noqa: E402
import isaacsim.physics.registration as registration  # noqa: E402
import warp as wp  # noqa: E402
from _legacy_runner import cpu_device, gpu_device, gpu_only, run_scenario  # noqa: E402
from _scenario import DeviceParams  # noqa: E402
from common.heterogeneous import HeterogeneousSceneArticulationsCommon  # noqa: E402
from isaacsim.physics.manager import PhysicsManager  # noqa: E402

_GET = registration.ImplementationKind.Get
_SET = registration.ImplementationKind.Set
_PATTERN = "/envs/*/franka"
_PATTERN_ROWS = [f"/envs/env{index}/franka" for index in range(16)]
# A path list out of the natural order, so each row must keep its listed position.
_REQUESTED = ["/envs/env10/franka", "/envs/env2/franka", "/envs/env0/franka"]
_FRANKA_DOFS = 9
_CABINET_DOFS = 4
# Rows of two widths, interleaved, so a padded row sits between full ones.
_MIXED_ROWS = ["/envs/env0/franka", "/envs/env0/cabinet", "/envs/env1/cabinet", "/envs/env1/franka"]
_JOINT_FIELDS = ("dof-positions", "dof-velocities", "dof-position-targets")
_OBSERVED: dict[str, object] = {}


def _native_view(paths: list[str]) -> object:
    """Create the first articulation view of a scene that is still cold.

    Each scenario attaches a fresh stage, which resets the warmup, and nothing has stepped or created a view yet.
    The Python frontend is bypassed so that nothing but the view itself touches the scene.

    Args:
        paths: Prim-path patterns or explicit prim paths.

    Returns:
        The engine's entity view.

    """
    manager = PhysicsManager.get_instance()
    assert manager.get_simulated_physics_step_count() == 0, "the scene stepped before the view was created"
    return manager.create_entity(simulation_name="physx", entity_type="articulation", paths=paths)


def _shapes(view: object, name: str) -> list[list[int]]:
    """Get the getter and setter shape hints of one operation.

    Args:
        view: Entity view to inspect.
        name: Operation name.

    Returns:
        The getter shape hint, then the setter shape hint.

    """
    return [list(view.get_implementation_specification(name, kind).shape_hint) for kind in (_GET, _SET)]


class _ColdPatternView(HeterogeneousSceneArticulationsCommon):
    """Create a pattern view first, then read and write through it without asking for its rows."""

    def on_start(self, sim: object) -> None:
        """Record the layout of a view created before anything else touched the scene.

        Args:
            sim: Entity-view factory for the running simulation.

        """
        view = _native_view([_PATTERN])
        _OBSERVED["count"] = view.count
        _OBSERVED["dof_shapes"] = _shapes(view, "dof-positions")
        _OBSERVED["uniform"] = view.get_implementation_specification("dof-positions", _GET).has_uniform_rows
        _OBSERVED["host_joint_data"] = [
            f"{operation} {name}"
            for operation, name, kind in (
                ("read", "dof-positions", _GET),
                ("read", "dof-velocities", _GET),
                ("read", "dof-position-targets", _GET),
                ("write", "dof-position-targets", _SET),
            )
            if view.get_implementation_specification(name, kind).requires_host_data
        ]
        _OBSERVED["dofs"] = view.get_data("dof-positions").numpy().shape
        _OBSERVED["links"] = view.get_data("link-transforms").numpy().shape
        _OBSERVED["link_shape"] = list(view.get_implementation_specification("link-transforms", _GET).shape_hint)
        _OBSERVED["rows"] = list(view.resolved_prim_paths)
        self.view = view

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Write two rows by index and check that only those rows changed.

        Args:
            sim: Entity-view factory for the running simulation.
            stepno: Zero-based simulation step number.
            dt: Simulated time interval in seconds.

        """
        if stepno != 1:
            return
        before = self.view.get_data("dof-positions").numpy().copy()
        written = before.copy()
        written[:, 0] += 0.05
        indices = wp.array(np.array([3, 1], dtype=np.int32), device=self.wp_device)
        self.view.set_data("dof-positions", wp.array(written, device=self.wp_device), indices)
        positions = self.view.get_data("dof-positions")
        _OBSERVED["state_devices"] = [
            str(value.device)
            for value in (
                positions,
                self.view.get_data("dof-velocities"),
                self.view.get_data("root-transforms"),
                self.view.get_data("root-velocities"),
            )
        ]
        after = positions.numpy()
        _OBSERVED["changed"] = sorted(np.nonzero(np.abs(after[:, 0] - before[:, 0]) > 1e-4)[0].tolist())

        # Reuse a selection with new values, change it, then return to the original
        # selection. Other rows must retain their values throughout.
        expected_positions = after.copy()
        for selected, offset in (([3, 1], 0.10), ([8, 4], 0.15), ([3, 1], 0.20)):
            written = expected_positions.copy()
            written[:, 0] += offset
            indices = wp.array(selected, dtype=wp.int32, device=self.wp_device)
            self.view.set_data("dof-positions", wp.array(written, device=self.wp_device), indices)
            expected_positions[selected] = written[selected]
            np.testing.assert_allclose(
                self.view.get_data("dof-positions").numpy(), expected_positions, rtol=1e-6, atol=1e-6
            )

        # The same selected prims can come from different rows in another view.
        # Keep the selected path list identical but swap where its values reside.
        paths = list(self.view.resolved_prim_paths)
        order = list(range(len(paths)))
        order[1], order[3] = order[3], order[1]
        reordered = PhysicsManager.get_instance().create_entity(
            simulation_name="physx", entity_type="articulation", paths=[paths[i] for i in order]
        )
        assert list(reordered.resolved_prim_paths) == [paths[i] for i in order]
        values = expected_positions[order].copy()
        values[1, 0] += 0.03
        values[3, 0] += 0.07
        reordered.set_data(
            "dof-positions",
            wp.array(values, device=self.wp_device),
            wp.array([1, 3], dtype=wp.int32, device=self.wp_device),
        )
        expected_positions[[3, 1]] = values[[1, 3]]
        np.testing.assert_allclose(
            self.view.get_data("dof-positions").numpy(), expected_positions, rtol=1e-6, atol=1e-6
        )

        # An indexed device read keeps the order and duplicate rows in the selection.
        # Invalid rows are NaN, including when the caller supplied the CUDA output.
        rows = wp.array([3, 1, 3, -1, len(_PATTERN_ROWS)], dtype=wp.int32, device=self.wp_device)
        for field in ("dof-positions", "root-transforms", "root-velocities"):
            full = self.view.get_data(field).numpy()
            expected = np.full((rows.size, full.shape[1]), np.nan, dtype=np.float32)
            expected[:3] = full[[3, 1, 3]]
            out = wp.empty(expected.shape, dtype=wp.float32, device=self.wp_device)
            self.view.get_data(field, indices=rows, out=out)
            np.testing.assert_allclose(out.numpy(), expected)

        empty = wp.empty(0, dtype=wp.int32, device=self.wp_device)
        result = self.view.get_data("dof-positions", indices=empty)
        assert result.numpy().shape == (0, _FRANKA_DOFS)
        assert str(result.device) == str(self.wp_device)
        self.finish()


class _MixedLayoutJointParity(HeterogeneousSceneArticulationsCommon):
    """Write and read joint values on the device for rows of two widths, and read them back on the host."""

    def on_start(self, sim: object) -> None:
        """Create one view over Franka and cabinet articulations.

        Args:
            sim: Entity-view factory for the running simulation.

        """
        self.view = _native_view(_MIXED_ROWS)

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Record what a device write leaves for a device read and for the host read of each joint field.

        Args:
            sim: Entity-view factory for the running simulation.
            stepno: Zero-based simulation step number.
            dt: Simulated time interval in seconds.

        """
        if stepno != 1:
            return
        shape = (len(_MIXED_ROWS), _FRANKA_DOFS)
        for field in _JOINT_FIELDS:

            def host_read() -> np.ndarray:
                # The host gather is an independent implementation of the row, joint and unit mapping.
                return self.view.get_data(field, out=wp.zeros(shape, dtype=wp.float32, device="cpu")).numpy().copy()

            # A distinct value in every lane shows a swapped row, joint, or unit.
            written = host_read() + 0.01 * (1.0 + np.arange(np.prod(shape), dtype=np.float32).reshape(shape))
            self.view.set_data(field, wp.array(written, device=self.wp_device))
            on_device = self.view.get_data(field)
            _OBSERVED[field] = (written, str(on_device.device), on_device.numpy().copy(), host_read())
        self.finish()


class _ColdPathList(HeterogeneousSceneArticulationsCommon):
    """Create a path-list view first and check that every listed articulation keeps its row."""

    def on_start(self, sim: object) -> None:
        """Record the rows and layout of a path-list view created before anything else touched the scene.

        Args:
            sim: Entity-view factory for the running simulation.

        """
        view = _native_view(_REQUESTED)
        _OBSERVED["count"] = view.count
        _OBSERVED["rows"] = list(view.resolved_prim_paths)
        _OBSERVED["dof_shapes"] = _shapes(view, "dof-positions")
        self.view = view

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Compare each row with a view of that articulation alone.

        Args:
            sim: Entity-view factory for the running simulation.
            stepno: Zero-based simulation step number.
            dt: Simulated time interval in seconds.

        """
        if stepno != 1:
            return
        _OBSERVED["roots"] = self.view.get_data("root-transforms").numpy()[:, :3].tolist()
        _OBSERVED["expected"] = [
            sim.create_articulation_view(path).get_data("root-transforms").numpy()[0, :3].tolist()
            for path in _REQUESTED
        ]
        self.finish()


class _ConcurrentQueries(HeterogeneousSceneArticulationsCommon):
    """Query a fresh view's specification and rows from two threads at once, then from a thread while it steps."""

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Keep a reader thread querying the view while the runner steps, and stop it after a few steps.

        Args:
            sim: Entity-view factory for the running simulation.
            stepno: Zero-based simulation step number.
            dt: Simulated time interval in seconds.

        """
        if stepno == 0:
            self.stop = threading.Event()
            self.step_shapes: set[tuple[int, ...]] = set()
            self.step_failures: list[BaseException] = []

            def read_while_stepping() -> None:
                try:
                    while not self.stop.is_set():
                        spec = self.view.get_implementation_specification("link-transforms", _GET)
                        self.step_shapes.add(tuple(spec.shape_hint))
                        assert list(self.view.resolved_prim_paths) == _PATTERN_ROWS
                except BaseException as error:  # noqa: BLE001 - reported by the test below
                    self.step_failures.append(error)

            # A daemon thread cannot keep an aborted scenario's process alive.
            self.reader = threading.Thread(target=read_while_stepping, daemon=True)
            self.reader.start()
        elif stepno == 5:
            self.stop.set()
            self.reader.join()
            _OBSERVED["step_failures"] = self.step_failures
            _OBSERVED["step_shapes"] = self.step_shapes
            self.finish()

    def on_start(self, sim: object) -> None:
        """Run the queries concurrently right after creating the view, before any step.

        Args:
            sim: Entity-view factory for the running simulation.

        """
        view = _native_view([_PATTERN])
        self.view = view
        shapes: list[list[int]] = []
        rows: list[list[str]] = []
        failures: list[BaseException] = []
        start = threading.Barrier(2)

        def query_shapes() -> None:
            try:
                start.wait()
                for _ in range(500):
                    shapes.append(list(view.get_implementation_specification("link-transforms", _GET).shape_hint))
            except BaseException as error:  # noqa: BLE001 - reported by the test below
                failures.append(error)

        def query_rows() -> None:
            try:
                start.wait()
                for _ in range(500):
                    rows.append(list(view.resolved_prim_paths))
            except BaseException as error:  # noqa: BLE001 - reported by the test below
                failures.append(error)

        threads = [threading.Thread(target=query_shapes), threading.Thread(target=query_rows)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        _OBSERVED["failures"] = failures
        _OBSERVED["shapes"] = {tuple(shape) for shape in shapes}
        _OBSERVED["rows"] = {tuple(row) for row in rows}


class _LatePrimView(HeterogeneousSceneArticulationsCommon):
    """Add an articulation to the stage after OVPhysX attached, and select it with a new view."""

    stage: object = None

    def on_start(self, sim: object) -> None:
        """Clone a Franka into a new prim, seal it, and create a view of the clone.

        Args:
            sim: Entity-view factory for the running simulation.

        """
        manager = PhysicsManager.get_instance()
        # A first view makes OVPhysX attach and warm up the scene, so the clone below comes after both.
        manager.create_entity(simulation_name="physx", entity_type="articulation", paths=[_PATTERN])
        stage = type(self).stage
        floor = stage.fetch_ordinal(stage.get_attribute_write_floor(None))
        _OBSERVED["cloned"] = stage.clone("/envs/env0/franka", ["/late/franka"], floor + 1).prims_cloned
        stage.advance_write_floor(floor + 1).wait()
        self.view = manager.create_entity(simulation_name="physx", entity_type="articulation", paths=["/late/franka"])
        _OBSERVED["start"] = self._observe()

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Check that steps leave the view as it was created.

        Args:
            sim: Entity-view factory for the running simulation.
            stepno: Zero-based simulation step number.
            dt: Simulated time interval in seconds.

        """
        if stepno == 2:
            _OBSERVED["stepped"] = self._observe()
            self.finish()

    def _observe(self) -> tuple[int, list[str], bool]:
        """Get the view's count, row paths, and whether it binds DOF positions.

        Returns:
            The entity count, the row paths, and whether ``dof-positions`` is registered.

        """
        view = self.view
        return view.count, list(view.resolved_prim_paths), "dof-positions" in view.list_implementations(_GET)


class TestColdGpuViews:
    """Check articulation views created before the scene has warmed up, and views of prims added after attach."""

    @gpu_only
    def test_cold_pattern_view_has_its_layout_and_rows_ovphysx_gg(self) -> None:
        """Publish the full layout at creation, and read and write through the view without asking for rows."""
        _OBSERVED.clear()
        run_scenario(self, _ColdPatternView, "physx", gpu_device())
        rows = len(_PATTERN_ROWS)
        assert _OBSERVED["count"] == rows
        assert _OBSERVED["dof_shapes"] == [[rows, _FRANKA_DOFS], [rows, _FRANKA_DOFS]]
        assert _OBSERVED["uniform"]
        assert _OBSERVED["dofs"] == (rows, _FRANKA_DOFS)
        links = _OBSERVED["links"]
        assert links[0] == rows and links[2] == 7 and links[1] > 0
        assert _OBSERVED["link_shape"] == list(links)
        assert _OBSERVED["rows"] == _PATTERN_ROWS
        assert _OBSERVED["changed"] == [1, 3]
        assert _OBSERVED["state_devices"] == ["cuda:0"] * 4
        assert not _OBSERVED["host_joint_data"], "DirectGPU joint I/O must accept device buffers"

    @gpu_only
    def test_cold_path_list_view_keeps_every_row_ovphysx_gg(self) -> None:
        """Keep a row for every listed articulation, in the listed order, instead of only the first entry."""
        _OBSERVED.clear()
        run_scenario(self, _ColdPathList, "physx", gpu_device())
        assert _OBSERVED["count"] == len(_REQUESTED)
        assert _OBSERVED["rows"] == _REQUESTED
        assert _OBSERVED["dof_shapes"] == [[len(_REQUESTED), _FRANKA_DOFS], [len(_REQUESTED), _FRANKA_DOFS]]
        np.testing.assert_allclose(_OBSERVED["roots"], _OBSERVED["expected"], atol=1e-5)

    def _check_prims_added_after_attach(self, device: DeviceParams, monkeypatch: pytest.MonkeyPatch) -> None:
        """Select nothing for a prim added after OVPhysX attached, since its scene never takes stage edits.

        Args:
            device: Simulation and tensor device selection.
            monkeypatch: Fixture that captures the scenario's stage.

        """
        populate = usd_fixtures.populate_ovstage_from_usd_path

        def capture(path: str) -> tuple[object, int]:
            stage, handle = populate(path)
            _LatePrimView.stage = stage
            return stage, handle

        monkeypatch.setattr(usd_fixtures, "populate_ovstage_from_usd_path", capture)
        _OBSERVED.clear()
        try:
            run_scenario(self, _LatePrimView, "physx", device)
        finally:
            _LatePrimView.stage = None
        assert _OBSERVED["cloned"] > 0
        # The view has no entities, rows or DOF binding rather than unresolved extents, and steps do not change it.
        assert _OBSERVED["start"] == (0, [], False)
        assert _OBSERVED["stepped"] == _OBSERVED["start"]

    def test_prims_added_after_attach_are_not_selected_ovphysx_cc(self, monkeypatch: pytest.MonkeyPatch) -> None:
        """Select nothing for a prim added after attach, with CPU simulation and CPU tensors.

        Args:
            monkeypatch: Fixture that captures the scenario's stage.

        """
        self._check_prims_added_after_attach(cpu_device(), monkeypatch)

    @gpu_only
    def test_prims_added_after_attach_are_not_selected_ovphysx_gg(self, monkeypatch: pytest.MonkeyPatch) -> None:
        """Select nothing for a prim added after attach, with GPU simulation and GPU tensors.

        Args:
            monkeypatch: Fixture that captures the scenario's stage.

        """
        self._check_prims_added_after_attach(gpu_device(), monkeypatch)

    @gpu_only
    def test_device_joint_io_matches_the_host_on_mixed_layouts_ovphysx_gg(self) -> None:
        """Map rows of different widths, joint order and linear or angular units the same on device and host."""
        _OBSERVED.clear()
        run_scenario(self, _MixedLayoutJointParity, "physx", gpu_device())
        joints = np.zeros((len(_MIXED_ROWS), _FRANKA_DOFS), dtype=bool)
        for row, path in enumerate(_MIXED_ROWS):
            joints[row, : _FRANKA_DOFS if path.endswith("franka") else _CABINET_DOFS] = True
        for field in _JOINT_FIELDS:
            written, device, on_device, on_host = _OBSERVED[field]
            assert device == "cuda:0", field
            np.testing.assert_allclose(on_host[joints], written[joints], rtol=1e-5, atol=1e-6, err_msg=field)
            # The comparison includes the padding of the narrower rows.
            np.testing.assert_allclose(on_device, on_host, rtol=1e-6, atol=1e-6, err_msg=field)

    @gpu_only
    def test_concurrent_queries_see_one_layout_ovphysx_gg(self) -> None:
        """Answer specification and row queries from other threads, also during steps, with the same values."""
        _OBSERVED.clear()
        run_scenario(self, _ConcurrentQueries, "physx", gpu_device())
        assert not _OBSERVED["failures"]
        assert len(_OBSERVED["shapes"]) == 1
        assert _OBSERVED["rows"] == {tuple(_PATTERN_ROWS)}
        assert not _OBSERVED["step_failures"]
        assert _OBSERVED["step_shapes"] == _OBSERVED["shapes"]
