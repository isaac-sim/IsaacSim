# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for the Solve page lifecycle controller."""

import omni.kit.test
from isaacsim.robot_setup.sysid.ui.solve_page import SolveController, SolvePage, SolveSnapshot, SolveStatus


class TestSolveController(omni.kit.test.AsyncTestCase):
    async def setUp(self) -> None:
        self.actions: list[str] = []
        self.controller = SolveController(
            on_start=lambda: self.actions.append("start"),
            on_cancel=lambda: self.actions.append("cancel"),
            on_view_results=lambda: self.actions.append("view_results"),
        )

    async def test_readiness_gates_start(self) -> None:
        self.assertEqual(self.controller.snapshot.status, SolveStatus.NOT_READY)
        self.assertFalse(self.controller.start())
        self.assertEqual(self.actions, [])

        self.controller.set_readiness(True, "Inputs are ready.")

        self.assertTrue(self.controller.start())
        self.assertEqual(self.controller.snapshot.status, SolveStatus.RUNNING)
        self.assertEqual(self.actions, ["start"])

    async def test_backend_progress_is_clamped_and_reported(self) -> None:
        observed = []
        self.controller.add_changed_fn(observed.append)
        self.controller.set_readiness(True)
        self.controller.start()

        self.assertTrue(self.controller.update_progress(1.2, "Backend progress"))

        self.assertEqual(self.controller.snapshot.progress, 1.0)
        self.assertEqual(self.controller.snapshot.message, "Backend progress")
        self.assertEqual(observed[-1], self.controller.snapshot)

    async def test_cost_history_follows_the_iterations_of_the_latest_solve(self) -> None:
        self.controller.set_readiness(True)
        self.controller.start()
        self.controller.update_iteration(1, 5.0)
        self.controller.update_iteration(2, 3.0)
        # A second report for the same iteration replaces its point.
        self.controller.update_iteration(2, 2.5)
        self.assertEqual(self.controller.cost_history, ((1, 5.0), (2, 2.5)))

        # The curve stays after the solve ends and starts over with the next one.
        self.controller.complete("Done.")
        self.assertEqual(len(self.controller.cost_history), 2)
        self.controller.start()
        self.assertEqual(self.controller.cost_history, ())

    async def test_cancel_request_waits_for_cancelled_outcome(self) -> None:
        self.controller.set_readiness(True)
        self.controller.start()

        self.assertTrue(self.controller.request_cancel())
        self.assertEqual(self.controller.snapshot.status, SolveStatus.CANCELLING)
        self.assertEqual(self.actions, ["start", "cancel"])

        self.controller.mark_cancelled("Backend confirmed cancellation.")

        self.assertEqual(self.controller.snapshot.status, SolveStatus.CANCELLED)
        self.assertEqual(
            self.controller.snapshot.message,
            "Backend confirmed cancellation.",
        )

    async def test_completed_outcome_enables_view_results_callback(self) -> None:
        self.assertFalse(self.controller.view_results())
        self.controller.set_readiness(True)
        self.controller.start()
        self.controller.complete()

        self.assertTrue(self.controller.view_results())
        self.assertEqual(self.controller.snapshot.status, SolveStatus.COMPLETED)
        self.assertEqual(self.actions, ["start", "view_results"])

    async def test_failed_outcome_preserves_backend_message(self) -> None:
        self.controller.set_readiness(True)
        self.controller.start()

        self.controller.fail("Solver backend failed.")

        self.assertEqual(self.controller.snapshot.status, SolveStatus.FAILED)
        self.assertEqual(self.controller.snapshot.message, "Solver backend failed.")

    async def test_callback_failure_becomes_failed_outcome(self) -> None:
        controller = SolveController(
            on_start=lambda: (_ for _ in ()).throw(RuntimeError("Start failed.")),
            on_cancel=lambda: None,
            on_view_results=lambda: None,
            ready=True,
        )

        self.assertFalse(controller.start())
        self.assertEqual(controller.snapshot.status, SolveStatus.FAILED)
        self.assertEqual(controller.snapshot.message, "Start failed.")

    async def test_iteration_readout_survives_completion_and_resets_on_restart(self) -> None:
        self.assertFalse(self.controller.update_iteration(1, 2.0))
        self.controller.set_readiness(True)
        self.controller.start()

        self.assertTrue(self.controller.update_iteration(4, 0.125))
        self.controller.update_progress(0.5, "Halfway")
        self.assertEqual((self.controller.snapshot.iteration, self.controller.snapshot.cost), (4, 0.125))
        self.assertEqual(self.controller.snapshot.message, "Halfway")

        self.controller.complete()
        self.assertEqual((self.controller.snapshot.iteration, self.controller.snapshot.cost), (4, 0.125))

        self.controller.set_readiness(True)
        self.assertIsNone(self.controller.snapshot.iteration)
        self.assertIsNone(self.controller.snapshot.cost)

    async def test_ended_solve_can_start_again(self) -> None:
        """A failed, cancelled, or completed solve leaves the checked setup startable."""
        self.controller.set_readiness(True)
        for end in (
            lambda: self.controller.fail("Solver backend failed."),
            self.controller.mark_cancelled,
            self.controller.complete,
        ):
            self.assertTrue(self.controller.start())
            self.assertFalse(self.controller.can_start())
            end()
            self.assertTrue(self.controller.can_start())
        self.assertEqual(self.actions, ["start", "start", "start"])

        self.assertTrue(self.controller.start())
        self.assertIsNone(self.controller.snapshot.iteration)

    async def test_setup_change_blocks_restart_until_ready_again(self) -> None:
        self.controller.set_readiness(True)
        self.controller.start()
        self.controller.fail("Solver backend failed.")
        self.controller.set_readiness(False, "Resolve the blocking findings above before solving.")

        self.assertFalse(self.controller.can_start())
        self.assertFalse(self.controller.start())

    async def test_progress_updates_keep_the_run_widgets(self) -> None:
        """Value-only updates must not replace the Cancel button a user is pressing."""
        self.assertEqual(
            SolvePage._layout(SolveSnapshot(SolveStatus.RUNNING, "a", 0.1, 3, 1.0)),
            SolvePage._layout(SolveSnapshot(SolveStatus.RUNNING, "b", 0.9, 40, 0.5)),
        )
        self.assertNotEqual(
            SolvePage._layout(SolveSnapshot(SolveStatus.RUNNING, "a", 0.1)),
            SolvePage._layout(SolveSnapshot(SolveStatus.RUNNING, "a", 0.1, 1, 1.0)),
        )
        self.assertNotEqual(
            SolvePage._layout(SolveSnapshot(SolveStatus.RUNNING, "a", 0.1)),
            SolvePage._layout(SolveSnapshot(SolveStatus.CANCELLING, "a", 0.1)),
        )
