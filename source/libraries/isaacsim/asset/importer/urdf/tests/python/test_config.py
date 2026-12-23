# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Tests for URDF importer configuration."""

import unittest
from unittest.mock import patch

from isaacsim.asset.importer.urdf import URDFImporterConfig
from isaacsim.asset.importer.urdf.impl.converter import _get_mesh_decimation_max_mean_error_mm


class TestURDFImporterConfig(unittest.TestCase):
    """Test URDF importer configuration defaults."""

    def test_openpbr_enabled_by_default(self) -> None:
        """Enable OpenPBR material authoring by default and allow opt-out."""
        self.assertTrue(URDFImporterConfig().openpbr)
        self.assertFalse(URDFImporterConfig(openpbr=False).openpbr)

    def test_mesh_decimation_configuration(self) -> None:
        """Configure error-driven mesh decimation."""
        config = URDFImporterConfig()
        self.assertFalse(config.decimate_meshes)
        self.assertEqual(config.mesh_decimation_max_mean_error_mm, 1.0)
        configured = URDFImporterConfig(decimate_meshes=True, mesh_decimation_max_mean_error_mm=0.5)
        self.assertTrue(configured.decimate_meshes)
        self.assertEqual(configured.mesh_decimation_max_mean_error_mm, 0.5)

    def test_invalid_mesh_decimation_error_is_skipped(self) -> None:
        """Log invalid error tolerances and return None without raising."""
        for value in (0, -1, 10.1, "invalid", None):
            with self.subTest(value=value):
                with patch("isaacsim.asset.importer.urdf.impl.converter._logger", autospec=True) as _captured_logger:
                    self.assertIsNone(_get_mesh_decimation_max_mean_error_mm(value))
                    _captured_logger.error.assert_called()
