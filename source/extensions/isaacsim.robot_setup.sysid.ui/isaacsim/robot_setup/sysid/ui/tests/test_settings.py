# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for optimizer settings persistence."""

import carb.settings
import omni.kit.test
from isaacsim.robot_setup.sysid.calibration.optimizers.optimizer_config import (
    OptimizerBackend,
    OptimizerBackendConfig,
)
from isaacsim.robot_setup.sysid.ui.settings import (
    SETTINGS_BACKEND_KEY,
    SETTINGS_CONFIG_KEY,
    CarbOptimizerSettingsStore,
)


class OptimizerSettingsStoreTests(omni.kit.test.AsyncTestCase):
    async def setUp(self) -> None:
        self._settings = carb.settings.get_settings()
        self._saved = {key: self._settings.get(key) for key in (SETTINGS_BACKEND_KEY, SETTINGS_CONFIG_KEY)}

    async def tearDown(self) -> None:
        for key, value in self._saved.items():
            if value is None:
                self._settings.destroy_item(key)
            else:
                self._settings.set(key, value)

    async def test_saved_optimizer_settings_load_back(self) -> None:
        store = CarbOptimizerSettingsStore()
        store.save(OptimizerBackendConfig(backend=OptimizerBackend.CMA_ES, cma_sigma=0.5, bo_batch_size=8))

        loaded = CarbOptimizerSettingsStore().load()

        self.assertEqual(loaded.backend, OptimizerBackend.CMA_ES)
        self.assertEqual(loaded.cma_sigma, 0.5)
        self.assertEqual(loaded.bo_batch_size, 8)
