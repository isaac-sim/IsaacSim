# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Contract tests for the clean UI-to-backend boundary."""

import omni.kit.test
from isaacsim.robot_setup.sysid.calibration.optimizers.optimizer_config import OptimizerBackend
from isaacsim.robot_setup.sysid.contracts.actuator_compatibility import (
    ACTUATOR_RUNTIME_EXPLICIT,
    SIMULATION_ENGINE_ISAAC_SIM,
    SIMULATION_ENGINE_NEWTON,
)
from isaacsim.robot_setup.sysid.ingest.trajectory_segments import TelemetryChunkRunSpec
from isaacsim.robot_setup.sysid.run_spec import SysIdRunSpec
from isaacsim.robot_setup.sysid.ui.backend_adapter import (
    ENGINE_OPTIONS,
    OPTIMIZER_OPTIONS,
    SysIdBackendAdapter,
    feedforward_label_for_value,
)


class BackendAdapterTests(omni.kit.test.AsyncTestCase):
    async def test_robot_step_controls_update_public_run_spec(self) -> None:
        adapter = SysIdBackendAdapter()
        adapter.set_robot_prim_path("/World/Robot")
        adapter.set_source_env_path("/World/SourceEnv")
        adapter.set_env_paths_root("/World/Envs")
        adapter.set_engine_label("Newton - MuJoCo")
        adapter.set_device(use_gpu=True)
        adapter.set_cuda_graph_capture(False)
        adapter.set_feedforward_label("Inverse Dynamics")
        adapter.set_effort_clamp_label("DC Motor")
        adapter.set_featherstone_substeps(8)
        adapter.set_controller("PID")
        adapter.set_parallel_rollouts(False)
        adapter.set_clone_layout(co_located=False, spacing=2.5)
        adapter.set_fabric_clones(True)
        adapter.set_explicit_joint_control(True)
        adapter.set_offline_stepping(False)

        simulation = adapter.spec.simulation
        self.assertEqual(simulation.robot_prim_path, "/World/Robot")
        self.assertEqual(simulation.source_env_path, "/World/SourceEnv")
        self.assertEqual(simulation.env_paths_root, "/World/Envs")
        self.assertEqual(simulation.engine, SIMULATION_ENGINE_NEWTON)
        self.assertEqual(simulation.newton.device, "cuda")
        self.assertFalse(simulation.newton.cuda_graph_capture)
        self.assertEqual(simulation.newton.feedforward, "inverse_dynamics")
        self.assertEqual(simulation.newton.effort_clamp, "dc_motor")
        self.assertEqual(simulation.newton.featherstone_substeps, 8)
        self.assertEqual(simulation.newton.controller, "pid")
        self.assertFalse(simulation.parallel_clones)
        self.assertFalse(simulation.co_locate_clones)
        self.assertEqual(simulation.clone_spacing, 2.5)
        self.assertTrue(simulation.fabric_clones)
        self.assertEqual(simulation.actuator_runtime, ACTUATOR_RUNTIME_EXPLICIT)
        self.assertFalse(simulation.offline_stepping)

    async def test_reset_restores_initial_simulation_contract(self) -> None:
        adapter = SysIdBackendAdapter()
        adapter.set_engine_label("Newton - Featherstone (Differentiable)")
        adapter.set_explicit_joint_control(True)
        adapter.reset_simulation()

        self.assertEqual(adapter.spec.simulation.engine, SIMULATION_ENGINE_ISAAC_SIM)
        self.assertEqual(adapter.spec.simulation.actuator_runtime, adapter.defaults.simulation.actuator_runtime)

    async def test_cpu_device_disables_cuda_graph_capture(self) -> None:
        adapter = SysIdBackendAdapter()
        adapter.set_device(use_gpu=True)
        adapter.set_cuda_graph_capture(True)
        adapter.set_device(use_gpu=False)

        self.assertEqual(adapter.spec.simulation.newton.device, "cpu")
        self.assertFalse(adapter.spec.simulation.newton.cuda_graph_capture)

    async def test_featherstone_enforces_compatible_controller_and_effort_clamp(self) -> None:
        adapter = SysIdBackendAdapter()
        adapter.set_controller("pid")
        adapter.set_effort_clamp_label("DC Motor")
        adapter.set_engine_label("Newton - Featherstone (Differentiable)")

        self.assertEqual(adapter.spec.simulation.newton.controller, "pd")
        self.assertEqual(adapter.spec.simulation.newton.effort_clamp, "max_effort")

    async def test_integral_gain_is_offered_only_with_the_pid_controller(self) -> None:
        adapter = SysIdBackendAdapter()
        self.assertFalse(adapter.integral_gain_is_available())

        adapter.set_engine_label("Newton - MuJoCo")
        self.assertFalse(adapter.integral_gain_is_available())

        adapter.set_controller("PID")
        self.assertTrue(adapter.integral_gain_is_available())

        # Featherstone runs the PD controller only.
        adapter.set_engine_label("Newton - Featherstone (Differentiable)")
        self.assertFalse(adapter.integral_gain_is_available())

    async def test_bounded_robot_values_are_clamped_at_backend_boundary(self) -> None:
        adapter = SysIdBackendAdapter()

        adapter.set_featherstone_substeps(0)
        self.assertEqual(adapter.spec.simulation.newton.featherstone_substeps, 1)
        adapter.set_featherstone_substeps(1000)
        self.assertEqual(adapter.spec.simulation.newton.featherstone_substeps, 64)

        adapter.set_clone_layout(co_located=False, spacing=-1.0)
        self.assertEqual(adapter.spec.simulation.clone_spacing, 0.01)
        adapter.set_clone_layout(co_located=False, spacing=2000.0)
        self.assertEqual(adapter.spec.simulation.clone_spacing, 1000.0)

    async def test_motion_data_controls_update_public_run_spec(self) -> None:
        adapter = SysIdBackendAdapter()
        adapter.set_telemetry_config(
            source_type="mcap",
            source_path="C:/data/run.mcap",
            mapping_path="C:/data/topics.yaml",
            chunk_manifest_path="C:/data/collection_manifest.json",
            command_alignment_seconds=0.012,
            start_time=1.5,
            end_time=8.0,
            auto_split=True,
            train_fraction=0.75,
            minimum_chunk_seconds=0.5,
        )

        telemetry = adapter.spec.telemetry
        self.assertEqual(telemetry.source_type, "mcap")
        self.assertEqual(telemetry.source_path, "C:/data/run.mcap")
        self.assertEqual(telemetry.mapping_path, "C:/data/topics.yaml")
        self.assertEqual(
            telemetry.chunk_manifest_path,
            "C:/data/collection_manifest.json",
        )
        self.assertEqual(telemetry.command_alignment_seconds, 0.012)
        self.assertEqual(telemetry.time_window.start, 1.5)
        self.assertEqual(telemetry.time_window.end, 8.0)
        self.assertTrue(telemetry.auto_split)
        self.assertEqual(telemetry.auto_split_train_fraction, 0.75)
        self.assertEqual(telemetry.auto_split_min_chunk_seconds, 0.5)

    async def test_bounded_telemetry_values_are_clamped_at_backend_boundary(self) -> None:
        adapter = SysIdBackendAdapter()
        adapter.set_telemetry_config(
            source_type="csv",
            source_path="C:/data/run.csv",
            mapping_path="",
            chunk_manifest_path="",
            command_alignment_seconds=100.0,
            start_time=0.0,
            end_time=1.0,
            auto_split=True,
            train_fraction=-1.0,
            minimum_chunk_seconds=-1.0,
        )

        telemetry = adapter.spec.telemetry
        self.assertEqual(telemetry.command_alignment_seconds, 60.0)
        self.assertEqual(telemetry.auto_split_train_fraction, 0.0)
        self.assertEqual(telemetry.auto_split_min_chunk_seconds, 0.0)

    async def test_solve_step_controls_update_solver_and_outputs(self) -> None:
        adapter = SysIdBackendAdapter()
        adapter.set_optimizer_label("CMA-ES")
        adapter.set_max_iterations(0)
        adapter.set_max_rollout_steps(1)
        adapter.set_apply_parameters_to_usd(False)
        adapter.set_write_usd_provenance(False)
        adapter.set_export_provenance_sidecar(False)
        adapter.set_compute_parameter_confidence(False)

        self.assertEqual(adapter.spec.solver.optimizer, OptimizerBackend.CMA_ES.value)
        self.assertEqual(adapter.optimizer_label(), "CMA-ES")
        self.assertEqual(adapter.spec.solver.max_iterations, 1)
        self.assertEqual(adapter.spec.solver.max_rollout_steps, 2)
        outputs = adapter.spec.outputs
        self.assertFalse(outputs.apply_parameters_to_usd)
        self.assertFalse(outputs.write_usd_provenance)
        self.assertFalse(outputs.export_provenance_sidecar)
        self.assertFalse(outputs.compute_parameter_confidence)

    async def test_every_optimizer_label_maps_to_its_backend(self) -> None:
        adapter = SysIdBackendAdapter()
        expected = ("auto", "levenberg_marquardt", "cma_es", "bayesian", "gradient_descent")
        for label, value in zip(OPTIMIZER_OPTIONS, expected, strict=True):
            adapter.set_optimizer_label(label)
            self.assertEqual(adapter.spec.solver.optimizer, value)

    async def test_only_check_inputs_invalidate_review(self) -> None:
        changes: list[object] = []
        adapter = SysIdBackendAdapter(on_changed=changes.append)
        adapter.set_optimizer_label("Bayesian")
        adapter.set_max_iterations(5)
        adapter.set_apply_parameters_to_usd(False)
        self.assertEqual(changes, [])

        adapter.set_max_rollout_steps(120)
        self.assertEqual(len(changes), 1)

    async def test_writing_the_value_already_set_reports_nothing(self) -> None:
        changes: list[object] = []
        adapter = SysIdBackendAdapter(on_changed=changes.append)
        simulation = adapter.spec.simulation
        telemetry = adapter.spec.telemetry

        # Every keystroke and drag tick writes the field; only a different value is a change.
        adapter.set_robot_prim_path(simulation.robot_prim_path)
        adapter.set_source_env_path(f" {simulation.source_env_path} ")
        adapter.set_env_paths_root(simulation.env_paths_root)
        adapter.set_engine_label(adapter.engine_label())
        adapter.set_device(use_gpu=False)
        adapter.set_cuda_graph_capture(False)
        adapter.set_feedforward_label(adapter.feedforward_label())
        adapter.set_effort_clamp_label(adapter.effort_clamp_label())
        adapter.set_featherstone_substeps(simulation.newton.featherstone_substeps)
        adapter.set_controller(simulation.newton.controller)
        adapter.set_parallel_rollouts(simulation.parallel_clones)
        adapter.set_clone_layout(co_located=simulation.co_locate_clones, spacing=simulation.clone_spacing)
        adapter.set_fabric_clones(simulation.fabric_clones)
        adapter.set_offline_stepping(simulation.offline_stepping)
        adapter.set_sampling_mode_label(adapter.sampling_mode_label())
        adapter.set_residual_weight("position_weight", adapter.residual_weight("position_weight"))
        adapter.set_max_rollout_steps(adapter.spec.solver.max_rollout_steps)
        adapter.set_telemetry_config(
            source_type=telemetry.source_type,
            source_path=telemetry.source_path,
            mapping_path=telemetry.mapping_path,
            chunk_manifest_path=telemetry.chunk_manifest_path,
            command_alignment_seconds=telemetry.command_alignment_seconds,
            start_time=telemetry.time_window.start,
            end_time=telemetry.time_window.end,
            auto_split=telemetry.auto_split,
            train_fraction=telemetry.auto_split_train_fraction,
            minimum_chunk_seconds=telemetry.auto_split_min_chunk_seconds,
        )
        adapter.set_telemetry_chunks(list(telemetry.chunks))
        self.assertEqual(changes, [])

        adapter.set_source_env_path("/World/SourceEnv")
        adapter.set_source_env_path("/World/SourceEnv")
        self.assertEqual(len(changes), 1)
        # One edit that moves two fields is one change.
        adapter.set_robot_prim_path("/World/Robot")
        self.assertEqual(len(changes), 2)
        adapter.set_clone_layout(co_located=simulation.co_locate_clones, spacing=simulation.clone_spacing + 0.5)
        self.assertEqual(len(changes), 3)

    async def test_segment_edits_are_reported_even_when_made_in_place(self) -> None:
        changes: list[object] = []
        adapter = SysIdBackendAdapter(on_changed=changes.append)
        segments = [TelemetryChunkRunSpec(name="Train", role="train", start=0.0, end=2.0)]

        adapter.set_telemetry_chunks(segments)
        self.assertEqual(len(changes), 1)
        self.assertEqual(adapter.spec.telemetry.chunks, segments)
        self.assertIsNot(adapter.spec.telemetry.chunks, segments)

        adapter.set_telemetry_chunks(segments)
        self.assertEqual(len(changes), 1)

        # The run specification holds the same segment objects, so an edited one equals itself.
        segments[0].role = "validation"
        adapter.set_telemetry_chunks(segments)
        self.assertEqual(len(changes), 2)

    async def test_defaults_are_what_the_controls_reset_to(self) -> None:
        restored = SysIdRunSpec()
        restored.solver.max_iterations = 77
        restored.simulation.newton.cuda_graph_capture = True

        # Without separate defaults, the initial values are the defaults.
        self.assertEqual(SysIdBackendAdapter(restored).defaults.solver.max_iterations, 77)

        defaults = SysIdRunSpec()
        defaults.simulation.newton.cuda_graph_capture = True
        adapter = SysIdBackendAdapter(restored, defaults=defaults)
        self.assertEqual(adapter.spec.solver.max_iterations, 77)
        self.assertEqual(adapter.defaults.solver.max_iterations, SysIdRunSpec().solver.max_iterations)
        # Graph capture needs the GPU, in the defaults as in the run specification.
        self.assertFalse(adapter.defaults.simulation.newton.cuda_graph_capture)
        # The defaults are a copy: editing the run specification or the returned copy leaves them alone.
        adapter.set_max_iterations(5)
        adapter.defaults.solver.max_iterations = 9
        self.assertEqual(adapter.defaults.solver.max_iterations, SysIdRunSpec().solver.max_iterations)

    async def test_only_featherstone_is_solved_headlessly(self) -> None:
        adapter = SysIdBackendAdapter()
        expected = {ENGINE_OPTIONS[0]: False, ENGINE_OPTIONS[1]: False, ENGINE_OPTIONS[2]: True}
        for label, headless_only in expected.items():
            adapter.set_engine_label(label)
            self.assertEqual(adapter.solve_is_headless_only(), headless_only)

    async def test_optimizer_settings_are_bounded_and_keep_the_check(self) -> None:
        changes: list[object] = []
        adapter = SysIdBackendAdapter(on_changed=changes.append)

        adapter.set_solver_setting("cma_sigma", 0.5)
        adapter.set_solver_setting("cma_seed", -4)
        adapter.set_solver_setting("gd_num_restarts", 3.0)
        adapter.set_solver_setting("epsilon", float("nan"))
        self.assertEqual(adapter.spec.solver.cma_sigma, 0.5)
        self.assertEqual(adapter.spec.solver.cma_seed, 0)
        self.assertEqual(adapter.spec.solver.gd_num_restarts, 3)
        self.assertEqual(adapter.spec.solver.epsilon, 1e-4)

        # A batch size of zero means the whole population, which the run spec stores as unset.
        adapter.set_solver_setting("cma_batch_size", 8)
        self.assertEqual(adapter.solver_setting("cma_batch_size"), 8)
        adapter.set_solver_setting("cma_batch_size", 0)
        self.assertIsNone(adapter.spec.solver.cma_batch_size)
        self.assertEqual(adapter.solver_setting("cma_batch_size"), 0)
        self.assertEqual(changes, [])

    async def test_residual_weights_are_bounded_and_are_checked_again(self) -> None:
        changes: list[object] = []
        adapter = SysIdBackendAdapter(on_changed=changes.append)
        self.assertEqual(adapter.residual_weight("torque_weight"), 0.0)

        adapter.set_residual_weight("torque_weight", 0.01)
        adapter.set_residual_weight("velocity_weight", -2.0)
        adapter.set_residual_weight("position_weight", float("inf"))

        self.assertEqual(adapter.spec.residuals.torque_weight, 0.01)
        self.assertEqual(adapter.spec.residuals.velocity_weight, 0.0)
        self.assertEqual(adapter.spec.residuals.position_weight, 1.0)
        # The weights change the cost the check evaluates, so each accepted edit is announced.
        self.assertEqual(len(changes), 2)
        with self.assertRaises(KeyError):
            adapter.set_residual_weight("contact_force_weight", 1.0)

    async def test_sampling_mode_follows_its_label_and_is_checked_again(self) -> None:
        changes: list[object] = []
        adapter = SysIdBackendAdapter(on_changed=changes.append)
        self.assertEqual(adapter.sampling_mode_label(), "Auto")

        adapter.set_sampling_mode_label("Always")
        self.assertEqual(adapter.spec.sampling.mode, "always")
        self.assertEqual(adapter.sampling_mode_label(), "Always")
        self.assertEqual(len(changes), 1)

        adapter.set_sampling_mode_label("Sometimes")
        self.assertEqual(adapter.spec.sampling.mode, "always")
        self.assertEqual(len(changes), 1)

    async def test_optimizer_config_round_trips_through_the_run_spec(self) -> None:
        adapter = SysIdBackendAdapter()
        adapter.set_optimizer_label("Gradient Descent (Adam)")
        adapter.spec.solver.gd_learning_rate = 0.2
        adapter.spec.solver.cma_batch_size = 6
        config = adapter.optimizer_config()

        restored = SysIdBackendAdapter()
        restored.set_optimizer_config(config)
        self.assertEqual(restored.spec.solver.optimizer, OptimizerBackend.GRADIENT_DESCENT.value)
        self.assertEqual(restored.spec.solver.gd_learning_rate, 0.2)
        self.assertEqual(restored.spec.solver.cma_batch_size, 6)

    async def test_feedforward_label_for_value(self) -> None:
        self.assertEqual(feedforward_label_for_value("inverse_dynamics"), "Inverse Dynamics")
        self.assertEqual(feedforward_label_for_value("unknown"), "None")
