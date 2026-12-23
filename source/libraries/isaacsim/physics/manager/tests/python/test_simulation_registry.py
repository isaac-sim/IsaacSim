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

"""Verify simulation registration, activation, enumeration, and events."""

from __future__ import annotations

import threading
import time

import isaacsim.physics.registration as physics_registration
import pytest
from expected_error import ExpectedError
from isaacsim.physics.registration import SimulationBackend, SimulationRegistryEventType, k_invalid_simulation_id


class TestSimulationRegistry:
    """Exercise the process-wide simulation registry."""

    def setup_method(self) -> None:
        """Resolve the registration API before each test."""
        self.physics = physics_registration
        assert self.physics is not None

    def test_backend_struct_has_one_name(self) -> None:
        """Verify the struct an engine registers is SimulationBackend, with no alias under its old name."""
        import isaacsim.physics.registration.bindings._bindings as native

        assert native.SimulationBackend is SimulationBackend
        assert not hasattr(native, "Simulation")
        assert not hasattr(self.physics, "Simulation")

    def test_create_new_simulation(self) -> None:
        """Verify that a registered simulation can be resolved by name."""
        simulation = SimulationBackend()
        simulation_name = "TestSimulation"

        simulation_id = self.physics.register_simulation(simulation, simulation_name)
        assert simulation_id != k_invalid_simulation_id

        retrieved_name = self.physics.get_simulation_name(simulation_id)
        assert retrieved_name == simulation_name

        self.physics.unregister_simulation(simulation_id)

    def test_invalid_simulation_operations(self, capfd: pytest.CaptureFixture[str]) -> None:
        """Verify safe results and diagnostics for an invalid simulation identifier.

        Args:
            capfd: Captures the native log output.
        """
        # A lookup reports an unknown identifier as None, without logging an error.
        capfd.readouterr()
        invalid_sim = self.physics.get_simulation(k_invalid_simulation_id)
        assert invalid_sim is None
        captured = capfd.readouterr()
        assert "simulation not found" not in captured.out + captured.err

        with ExpectedError():
            invalid_name = self.physics.get_simulation_name(k_invalid_simulation_id)
            assert invalid_name == ""

        with ExpectedError():
            assert not (self.physics.is_simulation_active(k_invalid_simulation_id))

        with ExpectedError():
            self.physics.unregister_simulation(k_invalid_simulation_id)

        with ExpectedError():
            self.physics.activate_simulation(k_invalid_simulation_id)

        with ExpectedError():
            self.physics.deactivate_simulation(k_invalid_simulation_id)

    def test_register_and_unregister_simulation(self, capfd: pytest.CaptureFixture[str]) -> None:
        """Verify simulation lookup before and after unregistration.

        Args:
            capfd: Captures the native log output.
        """
        simulation = SimulationBackend()
        simulation_name = "TestSimulation"

        simulation_id = self.physics.register_simulation(simulation, simulation_name)
        assert simulation_id != k_invalid_simulation_id

        retrieved_sim = self.physics.get_simulation(simulation_id)
        assert retrieved_sim is not None

        retrieved_name = self.physics.get_simulation_name(simulation_id)
        assert retrieved_name == simulation_name

        self.physics.unregister_simulation(simulation_id)
        capfd.readouterr()
        assert self.physics.get_simulation(simulation_id) is None
        captured = capfd.readouterr()
        assert "simulation not found" not in captured.out + captured.err

    def test_lookup_while_another_thread_unregisters(self, capfd: pytest.CaptureFixture[str]) -> None:
        """Verify a lookup races a concurrent unregistration safely and logs nothing for the vanished simulation.

        Args:
            capfd: Captures the native log output.
        """
        # A lookup of an identifier the registry never had is not an error either.
        assert self.physics.get_simulation(k_invalid_simulation_id) is None
        start = threading.Barrier(2)
        stop = threading.Event()
        cycles = [0]

        def backend() -> SimulationBackend:
            # A Python-backed table, which a lookup copies while the other thread may release it.
            simulation = SimulationBackend()
            simulation.simulation_functions.close = lambda: True
            return simulation

        current = [self.physics.register_simulation(backend(), "lookup-churn")]
        retired = [current[0]]

        def churn() -> None:
            # The registry calls release the interpreter lock, so this thread runs while the main thread looks up.
            start.wait(timeout=30)
            while not stop.is_set():
                retired[0] = current[0]
                self.physics.unregister_simulation(retired[0])
                current[0] = self.physics.register_simulation(backend(), "lookup-churn")
                cycles[0] += 1

        worker = threading.Thread(target=churn)
        worker.start()
        hits = 0
        misses = 0
        try:
            start.wait(timeout=30)
            # Runs until both sides have made progress and a lookup both found and missed the churned simulation.
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline and (cycles[0] < 200 or hits == 0 or misses == 0):
                # The current simulation may be unregistered while it is looked up; the retired one is gone or going.
                for target in (current[0], retired[0]):
                    found = self.physics.get_simulation(target)
                    if found is None:
                        misses += 1
                    else:
                        assert isinstance(found, SimulationBackend)
                        assert found.simulation_functions.close()
                        hits += 1
        finally:
            stop.set()
            worker.join(timeout=30)
        assert not worker.is_alive()
        self.physics.unregister_simulation(current[0])
        assert cycles[0] >= 200 and hits > 0 and misses > 0, (cycles[0], hits, misses)
        captured = capfd.readouterr()
        assert "simulation not found" not in captured.out + captured.err

    def test_threads_unsubscribing_one_handle(self, capfd: pytest.CaptureFixture[str]) -> None:
        """Verify that threads unsubscribing the same handle at once all succeed, and the subscription stays removed.

        This checks the outcome only. The race it guards against needs a thread to read the handle in the moment between
        releasing the interpreter lock and calling, so a regression is not expected to fail it reliably.

        Args:
            capfd: Captures the native log output.
        """
        calls = [0]
        errors: list[BaseException] = []
        previous_hook = threading.excepthook
        threading.excepthook = lambda args: errors.append(args.exc_value)
        capfd.readouterr()
        try:
            for _ in range(200):
                handle = self.physics.subscribe_simulation_registry_events(
                    lambda *_: calls.__setitem__(0, calls[0] + 1)
                )
                threads = [threading.Thread(target=handle.unsubscribe) for _ in range(8)]
                for thread in threads:
                    thread.start()
                for thread in threads:
                    thread.join(timeout=30)
                assert not any(thread.is_alive() for thread in threads)
                assert not handle.valid
        finally:
            threading.excepthook = previous_hook
        # A thread that read the handle after another released it would call an empty function or an invalid ID.
        assert errors == []
        assert "subscriptionId is invalid" not in capfd.readouterr().err
        # The native subscriptions are gone: a change reaches none of their callbacks.
        calls[0] = 0
        self.physics.unregister_simulation(self.physics.register_simulation(SimulationBackend(), "after-unsubscribe"))
        assert calls[0] == 0

    def test_multiple_simulations_management(self) -> None:
        """Verify enumeration and names for three concurrently registered simulations."""
        sim1 = SimulationBackend()
        sim2 = SimulationBackend()
        sim3 = SimulationBackend()

        id1 = self.physics.register_simulation(sim1, "Simulation1")
        id2 = self.physics.register_simulation(sim2, "Simulation2")
        id3 = self.physics.register_simulation(sim3, "Simulation3")

        assert id1 != k_invalid_simulation_id
        assert id2 != k_invalid_simulation_id
        assert id3 != k_invalid_simulation_id

        # Count includes any auto-registered backends (e.g. ovphysx); check
        # relative to the number registered by this test, not absolute.
        num_sims = self.physics.get_simulation_count()
        assert num_sims >= 3

        sim_ids = self.physics.get_simulation_ids()
        assert len(sim_ids) == num_sims

        found_id1 = found_id2 = found_id3 = False
        for sim_id in sim_ids:
            if sim_id == id1:
                found_id1 = True
                assert self.physics.get_simulation_name(sim_id) == "Simulation1"
            if sim_id == id2:
                found_id2 = True
                assert self.physics.get_simulation_name(sim_id) == "Simulation2"
            if sim_id == id3:
                found_id3 = True
                assert self.physics.get_simulation_name(sim_id) == "Simulation3"

        assert found_id1
        assert found_id2
        assert found_id3

        self.physics.unregister_simulation(id1)
        self.physics.unregister_simulation(id2)
        self.physics.unregister_simulation(id3)

    def test_simulation_activation(self) -> None:
        """Verify simulation deactivation and reactivation."""
        simulation = SimulationBackend()
        simulation_id = self.physics.register_simulation(simulation, "TestSimulation")
        assert simulation_id != k_invalid_simulation_id

        assert self.physics.is_simulation_active(simulation_id)

        self.physics.deactivate_simulation(simulation_id)
        assert not (self.physics.is_simulation_active(simulation_id))

        self.physics.activate_simulation(simulation_id)
        assert self.physics.is_simulation_active(simulation_id)

        self.physics.unregister_simulation(simulation_id)

    def _on_simulation_registry_event(
        self,
        event_type: SimulationRegistryEventType,
        simulation_id: physics_registration.SimulationId,
        simulation_name: str,
    ) -> None:
        """Record the latest simulation registry event.

        Args:
            event_type: Registry operation that emitted the event.
            simulation_id: Identifier of the affected simulation.
            simulation_name: Name of the affected simulation.

        """
        self.event_type = event_type
        self.simulation_id = simulation_id
        self.simulation_name = simulation_name

    def test_simulation_registry_events(self) -> None:
        """Verify registration, activation, deactivation, and unregistration events."""
        simulation = SimulationBackend()
        simulation_name = "TestSimulation"

        _subscription = self.physics.subscribe_simulation_registry_events(self._on_simulation_registry_event)

        simulation_id = self.physics.register_simulation(simulation, simulation_name)
        assert simulation_id != k_invalid_simulation_id
        assert self.simulation_id == simulation_id
        assert self.simulation_name == simulation_name
        assert self.event_type == SimulationRegistryEventType.SIMULATION_REGISTERED

        self.physics.deactivate_simulation(simulation_id)
        assert self.event_type == SimulationRegistryEventType.SIMULATION_DEACTIVATED

        self.physics.activate_simulation(simulation_id)
        assert self.event_type == SimulationRegistryEventType.SIMULATION_ACTIVATED

        self.physics.unregister_simulation(simulation_id)
        assert self.event_type == SimulationRegistryEventType.SIMULATION_UNREGISTERED

        # Unsubscribe and verify no more events
        _subscription = None
        self.simulation_id = k_invalid_simulation_id
        self.simulation_name = ""
        self.event_type = None

        simulation_id = self.physics.register_simulation(simulation, simulation_name)
        assert simulation_id != k_invalid_simulation_id
        assert self.simulation_id == k_invalid_simulation_id
        assert self.simulation_name == ""
        assert self.event_type is None

        self.physics.unregister_simulation(simulation_id)
