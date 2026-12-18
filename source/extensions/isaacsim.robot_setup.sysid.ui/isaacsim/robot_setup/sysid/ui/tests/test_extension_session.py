# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Saving the session when the extension shuts down, and restoring it when it starts again."""

from __future__ import annotations

import json
from unittest.mock import patch

import carb.settings
import omni.kit.test
from isaacsim.robot_setup.sysid.run_spec import SysIdRunSpec
from isaacsim.robot_setup.sysid.ui import extension, ui_builder
from isaacsim.robot_setup.sysid.ui.settings import SETTINGS_BACKEND_KEY, SETTINGS_CONFIG_KEY
from isaacsim.robot_setup.sysid.ui.solve_readiness import WorkflowStep

_SESSION_KEYS = (
    extension._SESSION_SPEC_SETTING,
    extension._SESSION_STEP_SETTING,
    extension._SESSION_PARAMETERS_SETTING,
)
# A builder made without a run specification reads the persisted optimizer settings.
_SAVED_KEYS = (*_SESSION_KEYS, SETTINGS_BACKEND_KEY, SETTINGS_CONFIG_KEY)


class ExtensionSessionTests(omni.kit.test.AsyncTestCase):
    async def setUp(self) -> None:
        self._settings = carb.settings.get_settings()
        self._saved = {key: self._settings.get(key) for key in _SAVED_KEYS}
        for key in _SAVED_KEYS:
            self._settings.destroy_item(key)
        self._builders: list[ui_builder.UIBuilder] = []

    async def tearDown(self) -> None:
        for builder in self._builders:
            builder.cleanup()
        for key, value in self._saved.items():
            if value is None:
                self._settings.destroy_item(key)
            else:
                self._settings.set(key, value)

    def _builder(self, spec: SysIdRunSpec | None = None) -> ui_builder.UIBuilder:
        builder = ui_builder.UIBuilder(spec)
        self._builders.append(builder)
        return builder

    def _store(self, spec: str, step: object, parameters: str = "") -> None:
        self._settings.set_string(extension._SESSION_SPEC_SETTING, spec)
        self._settings.set(extension._SESSION_STEP_SETTING, step)
        self._settings.set_string(extension._SESSION_PARAMETERS_SETTING, parameters)

    async def test_nothing_saved_starts_a_new_session(self) -> None:
        self.assertEqual(extension.Extension._restore_session(), (None, 0, None))

    async def test_a_saved_session_is_restored(self) -> None:
        builder = self._builder()
        builder.adapter.set_env_paths_root("/World/custom/env")
        builder.adapter.set_max_iterations(42)
        builder._active_step = int(WorkflowStep.MOTION_DATA)
        instance = extension.Extension()
        instance._builder = builder

        instance._save_session()
        spec, step, parameters = extension.Extension._restore_session()

        self.assertEqual(spec.to_dict(), builder.adapter.spec.to_dict())
        self.assertEqual(step, WorkflowStep.MOTION_DATA)
        self.assertEqual(parameters, json.loads(json.dumps(builder.parameter_edits())))

        restored = self._builder(spec)
        restored.restore_progress(step, parameters)
        self.assertEqual(restored._active_step, WorkflowStep.MOTION_DATA)
        self.assertEqual(restored._validated_steps, {0, 1})

    async def test_saving_without_a_builder_writes_nothing(self) -> None:
        extension.Extension()._save_session()
        self.assertFalse(self._settings.get_as_string(extension._SESSION_SPEC_SETTING))

    async def test_corrupt_json_starts_a_new_session(self) -> None:
        self._store('{"simulation": {', 3)
        self.assertEqual(extension.Extension._restore_session(), (None, 0, None))

    async def test_a_run_spec_that_does_not_load_starts_a_new_session(self) -> None:
        # Valid JSON that is not a run specification.
        self._store("[1, 2, 3]", 3)
        self.assertEqual(extension.Extension._restore_session(), (None, 0, None))

        self._store(json.dumps({"telemetry": "not a mapping"}), 3)
        self.assertEqual(extension.Extension._restore_session(), (None, 0, None))

    async def test_corrupt_parameter_edits_stop_at_the_parameters_step(self) -> None:
        self._store(json.dumps(SysIdRunSpec().to_dict()), int(WorkflowStep.SOLVE), "{not json")
        spec, step, parameters = extension.Extension._restore_session()
        self.assertIsNotNone(spec)
        self.assertIsNone(parameters)

        builder = self._builder(spec)
        builder.restore_progress(step, parameters)
        # Without its edits the Parameters step opens on its defaults and is validated again.
        self.assertEqual(builder._active_step, WorkflowStep.PARAMETERS)
        self.assertEqual(builder._validated_steps, {0})

    async def test_an_out_of_range_step_is_bounded(self) -> None:
        raw_spec = json.dumps(SysIdRunSpec().to_dict())
        for stored, expected in ((-4, 0), (99, len(ui_builder._STEPS) - 1)):
            self._store(raw_spec, stored)
            spec, step, _parameters = extension.Extension._restore_session()
            builder = self._builder(spec)
            builder.restore_progress(step, builder.parameter_edits())
            self.assertEqual(builder._active_step, expected)
            self.assertEqual(builder._validated_steps, set(range(min(expected, 3))))

        # Results are not restored, so a session saved on Results opens on Solve.
        builder._motion_data_state.loaded = True
        with (
            patch.object(builder, "_robot_is_valid", return_value=True),
            patch.object(builder, "_parameter_candidate_count", return_value=1),
        ):
            builder._enforce_workflow_prerequisites()
        self.assertEqual(builder._active_step, WorkflowStep.SOLVE)

    async def test_a_step_that_is_not_a_number_opens_the_first_step(self) -> None:
        self._store(json.dumps(SysIdRunSpec().to_dict()), "third")
        _spec, step, _parameters = extension.Extension._restore_session()
        self.assertEqual(step, 0)
