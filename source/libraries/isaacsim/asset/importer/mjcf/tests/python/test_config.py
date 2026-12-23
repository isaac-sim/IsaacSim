# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for MJCF importer configuration."""

import unittest
from unittest.mock import patch

from isaacsim.asset.importer.mjcf import MJCFImporterConfig
from isaacsim.asset.importer.mjcf.impl.converter import _get_mesh_decimation_max_mean_error_mm


class TestMJCFImporterConfig(unittest.TestCase):
    """Test MJCF importer configuration defaults."""

    def test_mesh_decimation_configuration(self) -> None:
        """Configure error-driven mesh decimation."""
        config = MJCFImporterConfig()
        self.assertFalse(config.decimate_meshes)
        self.assertEqual(config.mesh_decimation_max_mean_error_mm, 1.0)
        configured = MJCFImporterConfig(decimate_meshes=True, mesh_decimation_max_mean_error_mm=0.5)
        self.assertTrue(configured.decimate_meshes)
        self.assertEqual(configured.mesh_decimation_max_mean_error_mm, 0.5)

    def test_invalid_mesh_decimation_error_is_skipped(self) -> None:
        """Log invalid error tolerances and return None without raising."""
        for value in (0, -1, 10.1, "invalid", None):
            with self.subTest(value=value):
                with patch("isaacsim.asset.importer.mjcf.impl.converter._logger", autospec=True) as _captured_logger:
                    self.assertIsNone(_get_mesh_decimation_max_mean_error_mm(value))
                    _captured_logger.error.assert_called()
