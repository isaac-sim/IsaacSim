# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check result identity and setup behavior without advancing a simulator."""

from __future__ import annotations

import io
import os
import sys
import unittest
from unittest import mock

import main as entry
from isaacsim.robot_motion.motion_generation import RobotSpec

DEFAULT_ID = "benchmarks.robot_motion.policy.h1.no_publication"
RENDER_ID = "benchmarks.robot_motion.policy.h1.render"


class TestResultIdentity(unittest.TestCase):
    """Parse real arguments and record the identity passed to the benchmark runner."""

    def _launch(self, *arguments: str) -> tuple[mock.Mock, mock.Mock]:
        """Run the real entry point and return the workflow and run calls it made to the benchmark runner."""
        with (
            mock.patch.object(sys, "argv", ["main.py", *arguments]),
            mock.patch.object(
                entry.benchmark, "workflow", return_value=lambda workload_type: workload_type
            ) as workflow,
            mock.patch.object(entry.benchmark, "run", return_value={"status": {"valid": True}}) as run,
        ):
            entry.main()
        run.assert_called_once()
        return workflow, run

    def _identity(self, *arguments: str) -> str:
        workflow, _ = self._launch(*arguments)
        (identity,) = workflow.call_args.args
        return identity

    def test_default_run_uses_the_no_publication_id(self) -> None:
        self.assertEqual(self._identity(), DEFAULT_ID)

    def test_each_non_default_option_adds_its_suffix(self) -> None:
        for arguments, suffix in (
            (("--runtime", "warp-nn"), ""),
            (("--runtime", "onnxruntime"), ".onnxruntime"),
            (("--profile-components",), ".components"),
            (("--profile-components", "--runtime", "onnxruntime"), ".onnxruntime.components"),
        ):
            with self.subTest(arguments=arguments):
                self.assertEqual(self._identity(*arguments), DEFAULT_ID + suffix)

    def test_cuda_has_a_separate_result_identity(self) -> None:
        self.assertEqual(self._identity("--device", "cuda:0"), DEFAULT_ID + ".cuda")
        self.assertEqual(self._identity("--device", "cpu"), DEFAULT_ID)
        self.assertEqual(
            self._identity("--device", "cuda:0", "--profile-components"),
            DEFAULT_ID + ".cuda.components",
        )

    def test_only_cuda_runs_declare_the_gpu_resource(self) -> None:
        for device, resources in (("cpu", ("cpu",)), ("cuda:0", ("cpu", "gpu"))):
            with self.subTest(device=device), mock.patch.dict(os.environ):
                workflow, _ = self._launch("--device", device)
                self.assertEqual(workflow.call_args.kwargs["resources"], resources)

    def test_multi_robot_count_selects_the_batched_result_identity(self) -> None:
        self.assertEqual(self._identity("--num-robots", "1"), DEFAULT_ID)
        self.assertEqual(
            self._identity("--num-robots", "16", "--profile-components"), DEFAULT_ID + ".scale_n16.io_both.components"
        )
        self.assertEqual(
            self._identity("--device", "cuda:0", "--num-robots", "16"),
            DEFAULT_ID + ".scale_n16.io_both.cuda",
        )

    def test_io_mode_is_not_a_cli_option(self) -> None:
        with (
            mock.patch.object(sys, "argv", ["main.py", "--num-robots", "16", "--batch-io", "serial"]),
            mock.patch.object(entry.benchmark, "run") as run,
            mock.patch.object(sys, "stderr", new_callable=io.StringIO) as stderr,
            self.assertRaises(SystemExit) as error,
        ):
            entry.main()
        self.assertEqual(error.exception.code, 2)
        self.assertIn("unrecognized arguments: --batch-io serial", stderr.getvalue())
        run.assert_not_called()

    def test_invalid_robot_count_is_rejected_before_running(self) -> None:
        for count in ("0", "33"):
            with (
                self.subTest(count=count),
                mock.patch.object(sys, "argv", ["main.py", "--num-robots", count]),
                mock.patch.object(entry.benchmark, "run") as run,
                mock.patch.object(sys, "stderr", new_callable=io.StringIO) as stderr,
                self.assertRaises(SystemExit) as error,
            ):
                entry.main()
            self.assertEqual(error.exception.code, 2)
            self.assertIn("between 1 and 32", stderr.getvalue())
            run.assert_not_called()

    def test_cuda_onnxruntime_has_a_separate_result_identity(self) -> None:
        self.assertEqual(
            self._identity("--device", "cuda:0", "--runtime", "onnxruntime"), DEFAULT_ID + ".cuda.onnxruntime"
        )

    def test_torchscript_has_separate_result_identities(self) -> None:
        for device, count, suffix in (
            ("cpu", "1", ".torchscript"),
            ("cuda:0", "1", ".cuda.torchscript"),
            ("cuda:0", "16", ".scale_n16.io_both.cuda.torchscript"),
        ):
            with self.subTest(device=device, count=count):
                self.assertEqual(
                    self._identity(
                        "--device", device, "--num-robots", count, "--runtime", "torch", "--torchscript", "policy.PT"
                    ),
                    DEFAULT_ID + suffix,
                )

    def test_torchscript_path_is_only_accepted_for_torch(self) -> None:
        for options in (
            ("--runtime", "torch"),
            ("--torchscript", "policy.pt"),
            ("--runtime", "torch", "--torchscript", "policy.onnx"),
        ):
            with (
                self.subTest(options=options),
                mock.patch.object(sys, "argv", ["main.py", *options]),
                mock.patch.object(entry.benchmark, "run") as run,
                mock.patch.object(sys, "stderr", new_callable=io.StringIO) as stderr,
                self.assertRaises(SystemExit) as error,
            ):
                entry.main()
            self.assertEqual(error.exception.code, 2)
            self.assertIn("--torchscript", stderr.getvalue())
            run.assert_not_called()

    def test_torchscript_path_reaches_the_workload_only_when_given(self) -> None:
        _, run = self._launch("--runtime", "torch", "--torchscript", "policy.PT")
        self.assertEqual(run.call_args.kwargs["parameters"]["torchscript"], "policy.PT")
        _, run = self._launch()
        self.assertNotIn("torchscript", run.call_args.kwargs["parameters"])

    def test_cuda_without_a_device_does_not_fall_back(self) -> None:
        with (
            mock.patch.object(entry.wp, "is_cuda_available", return_value=False),
            mock.patch.object(entry, "make_physics") as make_physics,
            self.assertRaisesRegex(RuntimeError, "requires a CUDA device"),
        ):
            entry.Workload(device="cuda:0").setup()
        make_physics.assert_not_called()

    def test_prepare_inference_before_starting_the_simulation(self) -> None:
        for device, runtime, num_robots in (
            ("cuda:0", "warp-nn", 1),
            ("cpu", "onnxruntime", 2),
            ("cuda:0", "torch", 2),
        ):
            with self.subTest(device=device, runtime=runtime, num_robots=num_robots):
                models = [mock.Mock() for _ in range(num_robots)]
                roots = tuple(f"/Robot_{index}" for index in range(num_robots))

                def stop_before_start(stage_id: int) -> None:
                    self.assertEqual(load.call_count, num_robots)
                    self.assertTrue(all(call.kwargs["runtime"] == runtime for call in load.call_args_list))
                    if runtime == "torch":
                        for call in load.call_args_list:
                            self.assertEqual(call.args[0].model_path, "policy.pt")
                            self.assertEqual(
                                call.args[0].model_sha256,
                                "a734d8ae13b8c3690138baf8d01d7d497f987616da2c53e00a43e0ceb31452d7",
                            )
                    raise RuntimeError("stop before activation")

                with (
                    mock.patch.object(entry.wp, "is_cuda_available", return_value=True),
                    mock.patch.object(entry, "make_physics"),
                    mock.patch.object(entry, "PhysicsManager"),
                    mock.patch.object(entry, "make_local_context"),
                    mock.patch.object(entry, "_prepare_stage", return_value=roots),
                    mock.patch.object(entry, "bind_policy"),
                    mock.patch.object(entry, "load_policy_model", side_effect=models) as load,
                    mock.patch.object(entry, "make_simulation", side_effect=stop_before_start),
                ):
                    workload = entry.Workload(
                        device=device,
                        runtime=runtime,
                        num_robots=num_robots,
                        torchscript="policy.pt" if runtime == "torch" else None,
                    )
                    try:
                        with self.assertRaisesRegex(RuntimeError, "stop before activation"):
                            workload.setup()
                    finally:
                        workload.teardown()
                for model in models:
                    model.close.assert_called_once_with()

    def test_models_close_once_when_a_later_controller_fails_to_start(self) -> None:
        workload = entry.Workload(num_robots=2)
        models = [mock.Mock(), mock.Mock()]
        binding = entry.PolicyBinding(observation_terms=(), action_terms=())
        try:
            with (
                mock.patch.object(entry, "bind_policy"),
                mock.patch.object(entry, "load_policy_model", side_effect=models),
                mock.patch.object(entry, "Articulation"),
                mock.patch.object(entry, "configure_articulation", side_effect=[None, RuntimeError("second lane")]),
                mock.patch.object(entry, "reset_articulation"),
                mock.patch.object(entry, "ArticulationPolicyAdapter"),
                mock.patch.object(
                    entry,
                    "IsaacLabPolicyController",
                    # The lane builds its velocity command from the controller's real site layout.
                    return_value=mock.Mock(close=models[0].close, robot_spec=RobotSpec(site_space=["root"])),
                ),
            ):
                prepared = workload._prepare_models(mock.Mock(), binding)
                loop = workload._control_loop(
                    mock.Mock(), ("/Robot1", "/Robot2"), (0.0, 0.0), prepared, binding, mock.Mock()
                )
                with self.assertRaisesRegex(RuntimeError, "second lane"):
                    next(loop)
                models[0].close.assert_called_once_with()
                models[1].close.assert_not_called()
        finally:
            workload.teardown()
        for model in models:
            model.close.assert_called_once_with()

    def test_setup_failure_restores_process_settings(self) -> None:
        for device, previous_readback in (("cpu", True), ("cuda:0", False), ("cuda:0", True)):
            with (
                self.subTest(device=device, previous_readback=previous_readback),
                mock.patch.object(entry.wp, "is_cuda_available", return_value=True),
                mock.patch.object(entry.physx, "get_suppress_readback", return_value=previous_readback),
                mock.patch.object(entry.physx, "set_suppress_readback") as set_readback,
                mock.patch.object(entry.physx, "get_tensor_device_ordinal", return_value=1),
                mock.patch.object(entry.physx, "set_tensor_device_ordinal") as set_ordinal,
                mock.patch.object(entry, "make_physics", side_effect=RuntimeError("setup failed")),
            ):
                workload = entry.Workload(device=device)
                try:
                    with self.assertRaisesRegex(RuntimeError, "setup failed"):
                        workload.setup()
                finally:
                    workload.teardown()
                self.assertEqual(
                    set_readback.call_args_list, [mock.call(device == "cuda:0"), mock.call(previous_readback)]
                )
                self.assertEqual(set_ordinal.call_args_list, [mock.call(-1 if device == "cpu" else 0), mock.call(1)])

    def test_render_replaces_the_no_publication_id(self) -> None:
        for arguments, suffix in (
            ((), ""),
            (("--runtime", "onnxruntime"), ".onnxruntime"),
            (("--profile-components",), ".components"),
        ):
            with self.subTest(arguments=arguments):
                self.assertEqual(self._identity("--render", *arguments), RENDER_ID + suffix)

    def test_render_combines_with_several_robots(self) -> None:
        self.assertEqual(self._identity("--render", "--num-robots", "16"), RENDER_ID + ".scale_n16.io_both")
        workflow, run = self._launch("--render", "--num-robots", "16")
        self.assertEqual(workflow.call_args.kwargs["resources"], ("cpu", "gpu"))
        self.assertTrue(run.call_args.kwargs["parameters"]["render"])

    def test_render_is_rejected_on_cuda_before_running(self) -> None:
        # PhysX does not publish the transforms the renderer draws from a DirectGPU scene.
        with (
            mock.patch.object(sys, "argv", ["main.py", "--render", "--device", "cuda:0"]),
            mock.patch.object(entry.benchmark, "run") as run,
            mock.patch.object(sys, "stderr", new_callable=io.StringIO) as stderr,
            self.assertRaises(SystemExit) as error,
        ):
            entry.main()
        self.assertEqual(error.exception.code, 2)
        self.assertIn("--render needs --device cpu", stderr.getvalue())
        run.assert_not_called()
        with self.assertRaisesRegex(ValueError, "--render needs --device cpu"):
            entry.Workload(device="cuda:0", render=True)

    def test_explicit_identity_is_used_unchanged(self) -> None:
        explicit = "benchmarks.robot_motion.policy.h1.variant"
        for options in ((), ("--runtime", "onnxruntime"), ("--profile-components",), ("--device", "cuda:0")):
            with self.subTest(options=options):
                self.assertEqual(self._identity("--benchmark-id", explicit, *options), explicit)
