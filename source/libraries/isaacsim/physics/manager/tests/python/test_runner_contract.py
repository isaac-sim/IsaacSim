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

"""Verify completion, scene reuse, error propagation, and restored settings in the shared scenario runner."""

from __future__ import annotations

from contextlib import ExitStack
from types import SimpleNamespace
from unittest.mock import Mock, patch

import _legacy_runner
import _physics_setup
import pytest
from _scenario import DeviceParams, GridScenarioBase, RunnerInMemory, ScenarioBase, SimParams
from common.get_set_contract import DofPositionsFullGetCommon, MetadataCommon
from common.get_set_contract_rigid_body import MassesFullGetCommon
from common.rigid_contact_adapter import RigidContactViewAdapter
from isaacsim.physics import registration


class _CompletionScenario(ScenarioBase):
    """Exercise runner completion without constructing or attaching a simulation."""

    def __init__(self) -> None:
        self.sim_params = SimParams()
        self.finished = False
        self.failed = False
        self.minsteps = 0
        self.maxsteps = 4
        self.steps = []

    def on_start(self, sim: object) -> None:
        """Leave completion flags under test control.

        Args:
            sim: Unused simulation view.
        """

    def on_physics_step(self, sim: object, stepno: int, dt: float) -> None:
        """Complete after the third simulated frame.

        Args:
            sim: Unused simulation view.
            stepno: Zero-based frame index.
            dt: Simulated frame duration.
        """
        self.steps.append(stepno)
        if stepno == 2:
            self.finish()


class _Scenario:
    def __init__(self, test_case: object, device: object) -> None:
        self.test_case = test_case
        self.device = device


class _AttributeErrorRunner:
    def __init__(self, scenario: object, engine: str, frontend: str) -> None:
        self.scenario = scenario
        self.engine = engine
        self.frontend = frontend

    def start(self) -> None:
        raise AttributeError("missing adapter method")

    def simulate(self) -> None:
        raise AssertionError("simulate must not run after start fails")

    def stop(self) -> None:
        return


class TestRunnerContract:
    """Check that runner failures remain visible to pytest."""

    @pytest.mark.parametrize("minsteps", [None, 0])
    def test_startup_completion_still_checks_first_step(self, minsteps: int | None) -> None:
        """Run step-zero assertions even after startup has marked a scenario complete.

        Args:
            minsteps: Minimum-step setting that permits immediate completion.
        """
        scenario = _CompletionScenario()
        scenario.minsteps = minsteps
        scenario.finish()
        runner = RunnerInMemory(scenario)
        runner._sim_iface = Mock()
        runner.simulate()
        runner._sim_iface.simulate_asynchronously.assert_called_once()
        runner._sim_iface.fetch_results.assert_called_once()
        assert scenario.steps == [0]

    @pytest.mark.parametrize("minimum", [None, 0])
    def test_startup_finish_cannot_hide_step_zero_failure(self, minimum: int | None) -> None:
        """Fail when the first physics callback rejects a startup-complete scenario.

        Args:
            minimum: Minimum-step setting that permits startup completion.
        """
        scenario = _CompletionScenario()
        scenario.minsteps = minimum
        scenario.finish()
        scenario.on_physics_step = Mock(side_effect=lambda *args: scenario.fail())
        runner = RunnerInMemory(scenario)
        runner._sim_iface = Mock()
        with pytest.raises(AssertionError, match="scenario reported failure"):
            runner.simulate()
        assert scenario.on_physics_step.call_args.args[1] == 0
        runner._sim_iface.simulate_asynchronously.assert_called_once()

    def test_shared_checks_initialize_fields_added_to_base_constructors(self) -> None:
        """Run constructor-owned initialization for every check without rebuilding the scene."""
        original = DofPositionsFullGetCommon(self, DeviceParams())
        initialize = ScenarioBase.__init__

        def with_new_field(instance: ScenarioBase, *args: object, **kwargs: object) -> None:
            initialize(instance, *args, **kwargs)
            instance.additional_state = []

        with patch.object(ScenarioBase, "__init__", with_new_field):
            first = MetadataCommon(self, DeviceParams(), shared_scene=original)
            second = MetadataCommon(self, DeviceParams(), shared_scene=original)
        first.additional_state.append("first")
        assert second.additional_state == []
        assert first.stage is second.stage is original.stage

    def test_startup_failure_remains_a_failure(self) -> None:
        """Report a failed startup without advancing physics."""
        scenario = _CompletionScenario()
        scenario.fail()
        runner = RunnerInMemory(scenario)
        runner._sim_iface = Mock()
        with pytest.raises(AssertionError, match="scenario reported failure"):
            runner.simulate()
        runner._sim_iface.simulate_asynchronously.assert_not_called()

    @pytest.mark.parametrize("finished, minimum, steps", [(True, 1, [0, 1]), (False, 0, [0, 1, 2])])
    def test_simulation_preserves_requested_steps(self, finished: bool, minimum: int, steps: list[int]) -> None:
        """Honor minimum steps and stop after assertions finish during simulation.

        Args:
            finished: Whether the scenario has already finished during startup.
            minimum: Minimum allowed final frame index.
            steps: Expected simulated frame indices.
        """
        scenario = _CompletionScenario()
        scenario.finished = finished
        scenario.minsteps = minimum
        runner = RunnerInMemory(scenario)
        runner._sim_iface = Mock()
        runner.simulate()
        assert scenario.steps == steps
        assert runner._sim_iface.simulate_asynchronously.call_count == len(steps)
        assert runner._sim_iface.fetch_results.call_count == len(steps)

    def test_batched_check_borrows_scene_without_authoring(self) -> None:
        """Reuse only scene scaffolding and keep per-check state independent."""
        original = DofPositionsFullGetCommon(self, DeviceParams())
        authored = original.stage.GetRootLayer().ExportToString()
        original.finish()
        original.fail()
        owner = object()
        with patch.object(GridScenarioBase, "_create_grid", side_effect=AssertionError("scene rebuilt")):
            check = MetadataCommon(owner, DeviceParams(), shared_scene=original)
        assert check.stage is original.stage
        assert check.env_paths == original.env_paths
        assert check.env_paths is not original.env_paths
        assert check.test_case is owner
        assert not check.finished and not check.failed
        assert check.stage.GetRootLayer().ExportToString() == authored

    def test_batched_check_rejects_different_scene_or_device(self) -> None:
        """Reject incompatible batch settings before using a borrowed scene."""
        original = DofPositionsFullGetCommon(self, DeviceParams())
        with pytest.raises(ValueError, match="same grid, simulation, and device"):
            MassesFullGetCommon(self, DeviceParams(), shared_scene=original)
        with pytest.raises(ValueError, match="same grid, simulation, and device"):
            MetadataCommon(self, DeviceParams(True, True), shared_scene=original)

    def test_physx_run_restores_backend_settings(self) -> None:
        """Leave the process-wide OvPhysX settings as a run found them."""
        original = (_physics_setup.get_suppress_readback(), _physics_setup.get_tensor_device_ordinal())
        # No scenario selects this pair, so a run that leaves its own values behind changes it.
        declared = (True, 2)
        try:
            _physics_setup.set_suppress_readback(declared[0])
            _physics_setup.set_tensor_device_ordinal(declared[1])
            RunnerInMemory(MetadataCommon(self, DeviceParams()), engine="physx").run()
            assert (_physics_setup.get_suppress_readback(), _physics_setup.get_tensor_device_ordinal()) == declared
        finally:
            _physics_setup.set_suppress_readback(original[0])
            _physics_setup.set_tensor_device_ordinal(original[1])

    def test_attribute_error_is_not_converted_to_skip(self) -> None:
        """Verify that adapter attribute errors propagate instead of skipping."""
        with patch.object(_legacy_runner, "RunnerInMemory", _AttributeErrorRunner):
            try:
                _legacy_runner.run_scenario(
                    self,
                    _Scenario,
                    "newton",
                    _legacy_runner.cpu_device(),
                )
            except BaseException as exc:
                assert isinstance(exc, AttributeError)
                assert str(exc) == "missing adapter method"
            else:
                pytest.fail("run_scenario did not propagate the runner failure")


@pytest.mark.parametrize("fail_read", [False, True])
def test_contact_read_restores_active_engines(fail_read: bool) -> None:
    """Keep every attached engine active for stage detach, even after a failed contact read."""
    with ExitStack() as cleanup:

        def register(name: str) -> registration.SimulationId:
            simulation = registration.register_simulation(registration.SimulationBackend(), name)
            cleanup.callback(registration.unregister_simulation, simulation)
            return simulation

        target = register("contact_target")
        other = register("contact_other")
        inactive = register("contact_inactive")
        registration.deactivate_simulation(inactive)
        adapter = RigidContactViewAdapter(SimpleNamespace(engine="contact_target"), None, "/Body")

        def read() -> None:
            assert registration.is_simulation_active(target)
            assert not registration.is_simulation_active(other)
            assert not registration.is_simulation_active(inactive)
            if fail_read:
                raise RuntimeError("contact read failed")

        adapter._contact = SimpleNamespace(get_net_contact_forces=read)
        if fail_read:
            with pytest.raises(RuntimeError, match="contact read failed"):
                adapter.get_data("net-contact-forces")
        else:
            adapter.get_data("net-contact-forces")
        assert registration.is_simulation_active(target)
        assert registration.is_simulation_active(other)
        assert not registration.is_simulation_active(inactive)
