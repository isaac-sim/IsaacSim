# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test Newton registration and engine selection without a running solver."""

from contextlib import ExitStack
from unittest.mock import Mock, patch

import omni.kit.test
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.physics.newton.impl import extension
from omni.physics.core import SimulationRegistryEventType


class TestNewtonExtensionLifecycle(omni.kit.test.AsyncTestCase):
    """Verify engine exclusivity and safe Newton extension lifecycle transitions."""

    async def setUp(self) -> None:
        """Isolate extension globals and emulate the registry's active-on-registration behavior."""
        self._patches = ExitStack()
        self.addCleanup(self._patches.close)
        self._active = {"physx": True, "newton": True}
        self._simulations = {name: Mock() for name in self._active}
        self._physics = Mock()
        self._physics.get_simulation_ids.side_effect = lambda: list(self._active)
        self._physics.get_simulation_name.side_effect = lambda sim_id: sim_id
        self._physics.get_simulation.side_effect = self._simulations.__getitem__
        self._physics.is_simulation_active.side_effect = self._active.__getitem__
        self._physics.activate_simulation.side_effect = lambda sim_id: self._active.__setitem__(sim_id, True)
        self._physics.deactivate_simulation.side_effect = lambda sim_id: self._active.__setitem__(sim_id, False)
        self._registry = Mock()
        self._registry.register_newton.return_value = "newton"
        self._registry.get_simulation_id.return_value = "newton"
        self._settings = Mock()
        self._settings.get.return_value = False
        self._timeline = Mock()
        self._timeline.is_stopped.return_value = True
        self._patches.enter_context(patch.object(extension, "get_physics_interface", return_value=self._physics))
        self._patches.enter_context(patch.object(extension, "k_invalid_simulation_id", "invalid"))
        self._patches.enter_context(patch.object(extension, "NewtonSimulationRegistry", return_value=self._registry))
        self._patches.enter_context(patch.object(extension, "NewtonStage"))
        self._patches.enter_context(patch.object(extension, "NewtonPhysicsInterface"))
        self._patches.enter_context(patch.object(extension, "_install_texture_policy"))
        self._patches.enter_context(patch("carb.settings.get_settings", return_value=self._settings))
        self._patches.enter_context(patch("omni.timeline.get_timeline_interface", return_value=self._timeline))
        self._context = self._patches.enter_context(patch("omni.usd.get_context"))
        self._context.return_value.get_stage_id.return_value = 42
        self._patches.enter_context(
            patch.multiple(extension, _newton_stage=None, _newton_physics_interface=None, _pending_newton_config=None)
        )
        # A lifecycle transition must not call into the higher-level simulation manager.
        self._manager = self._patches.enter_context(patch.object(extension, "SimulationManager", create=True))
        self._extension = extension.NewtonSimExtension()

    async def test_register_inactive_preserves_physx(self) -> None:
        """Keep Newton inactive and PhysX active when automatic selection is disabled."""
        self._extension.on_startup("isaacsim.physics.newton")
        self.assertEqual(self._active, {"physx": True, "newton": False})
        self._manager.switch_physics_engine.assert_not_called()
        self._simulations["physx"].stage_update_fns.on_detach.assert_not_called()

    async def test_auto_switch_uses_physics_registry(self) -> None:
        """Select Newton exclusively without calling the simulation manager."""
        self._settings.get.return_value = True
        self._extension.on_startup("isaacsim.physics.newton")
        self.assertEqual(self._active, {"physx": False, "newton": True})
        self._manager.switch_physics_engine.assert_not_called()
        self._simulations["physx"].stage_update_fns.on_detach.assert_called_once()

    async def test_auto_switch_requires_stopped_timeline(self) -> None:
        """Preserve the running engine when Newton is enabled during playback or pause."""
        self._settings.get.return_value = True
        self._timeline.is_stopped.return_value = False
        self._extension.on_startup("isaacsim.physics.newton")
        self.assertEqual(self._active, {"physx": True, "newton": False})
        self._simulations["physx"].stage_update_fns.on_detach.assert_not_called()
        self._timeline.stop.assert_not_called()
        self._manager.switch_physics_engine.assert_not_called()

    async def test_registration_preserves_playback_with_registry_callback(self) -> None:
        """The manager's deactivation callback must not stop playback or bypass the startup safeguard."""

        def deactivate(simulation_id: str) -> None:
            self._active[simulation_id] = False
            SimulationManager._on_simulation_registry_event(
                SimulationRegistryEventType.SIMULATION_DEACTIVATED, simulation_id, simulation_id
            )

        def stop() -> None:
            self._timeline.is_stopped.return_value = True

        self._physics.deactivate_simulation.side_effect = deactivate
        self._timeline.stop.side_effect = stop
        with patch.multiple(SimulationManager, _engine="physx", _physics_interface=self._physics):
            for auto_switch in (False, True):
                with self.subTest(auto_switch=auto_switch):
                    self._active.update(physx=True, newton=True)
                    self._settings.get.return_value = auto_switch
                    self._timeline.is_stopped.return_value = False
                    self._extension.on_startup("isaacsim.physics.newton")
                    self.assertFalse(self._timeline.is_stopped())
                    self.assertEqual(self._active, {"physx": True, "newton": False})
                    self._simulations["physx"].stage_update_fns.on_detach.assert_not_called()
                    self._timeline.stop.assert_not_called()
                    self._manager.switch_physics_engine.assert_not_called()

    async def test_shutdown_inactive_preserves_selected_engine(self) -> None:
        """Unload inactive Newton without detaching or reselecting another engine."""
        self._extension.on_startup("isaacsim.physics.newton")
        self._active["newton"] = False
        self._extension.on_shutdown()
        self.assertEqual(self._active, {"physx": True, "newton": False})
        self._manager.switch_physics_engine.assert_not_called()
        self._registry.unregister_newton.assert_called_once()
        self._simulations["physx"].stage_update_fns.on_attach.assert_not_called()

    async def test_shutdown_active_restores_physx(self) -> None:
        """Detach active Newton and restore PhysX through the physics registry."""
        self._settings.get.return_value = True
        self._extension.on_startup("isaacsim.physics.newton")
        self._active.update(physx=False, newton=True)
        self._simulations["newton"].reset_mock()
        self._extension.on_shutdown()
        self.assertEqual(self._active, {"physx": True, "newton": False})
        self._manager.switch_physics_engine.assert_not_called()
        self._registry.unregister_newton.assert_called_once()
        self._simulations["newton"].stage_update_fns.on_detach.assert_called_once()
        self._simulations["physx"].stage_update_fns.on_attach.assert_called_once()

    async def test_shutdown_active_stops_before_detaching(self) -> None:
        """Stop and commit the timeline before unloading a running Newton backend."""
        self._settings.get.return_value = True
        self._extension.on_startup("isaacsim.physics.newton")
        self._timeline.is_stopped.return_value = False
        transitions = Mock()
        transitions.attach_mock(self._timeline.stop, "stop")
        transitions.attach_mock(self._timeline.commit, "commit")
        transitions.attach_mock(self._simulations["newton"].stage_update_fns.on_detach, "detach")
        self._extension.on_shutdown()
        self.assertEqual([call[0] for call in transitions.mock_calls], ["stop", "commit", "detach"])
        self.assertEqual(self._active, {"physx": True, "newton": False})
        self.assertIsNone(extension.acquire_stage())
        self.assertIsNone(extension.acquire_physics_interface())

    async def test_failed_registration_does_not_select_an_engine(self) -> None:
        """Leave the active engine untouched if Newton registration fails."""
        self._registry.register_newton.return_value = None
        self._registry.get_simulation_id.return_value = None
        self._settings.get.return_value = True
        with patch.object(extension.carb, "log_error") as log_error:
            self._extension.on_startup("isaacsim.physics.newton")
        log_error.assert_called_once()
        self._physics.deactivate_simulation.assert_not_called()
        self._physics.activate_simulation.assert_not_called()
        self._manager.switch_physics_engine.assert_not_called()
