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

"""Tests for recorder configuration persistence."""

import json
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import omni.kit.test
from isaacsim.replicator.synthetic_recorder.synthetic_recorder_window import (
    SyntheticRecorderWindow,
    _select_startup_config,
)


class TestRecorderConfig(omni.kit.test.AsyncTestCase):
    """Test recorder configuration selection and saving."""

    async def test_startup_config_precedence(self) -> None:
        """Prefer the user config, then the legacy config, then the packaged default."""
        with tempfile.TemporaryDirectory() as directory:
            user = Path(directory) / "user" / "last_config.json"
            legacy = Path(directory) / "extension" / "last_config.json"
            default = Path(directory) / "extension" / "default_config.json"
            self.assertEqual(_select_startup_config(user, legacy, default), default)
            legacy.parent.mkdir()
            legacy.write_text("{}", encoding="utf-8")
            self.assertEqual(_select_startup_config(user, legacy, default), legacy)
            user.parent.mkdir()
            user.write_text("{}", encoding="utf-8")
            self.assertEqual(_select_startup_config(user, legacy, default), user)

    async def test_save_config_creates_user_directory(self) -> None:
        """Save recorder settings without requiring a writable extension directory."""
        recorder = SimpleNamespace(
            num_frames=5,
            rt_subframes=0,
            control_timeline=False,
            rp_data=[],
            writer_name="BasicWriter",
            backend_type="DiskBackend",
            backend_params={},
        )
        window = SimpleNamespace(
            _recorder=recorder,
            _out_working_dir="",
            _out_dir="_out_sdrec",
            _s3_params={},
            _basic_writer_params={},
            _custom_writer_name="",
            _config_file="",
            _custom_params_path="",
        )
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "user" / "last_config.json"
            SyntheticRecorderWindow._save_config(window, str(path))
            with path.open() as file:
                saved = json.load(file)
            self.assertEqual(saved["num_frames"], 5)
            self.assertEqual(saved["backend_type"], "DiskBackend")

    async def test_save_config_handles_directory_creation_failure(self) -> None:
        """Report a directory creation failure without propagating it."""
        with (
            patch("os.makedirs", side_effect=PermissionError("denied")),
            patch(
                "isaacsim.replicator.synthetic_recorder.synthetic_recorder_window.carb.log_warn", new=Mock()
            ) as log_warn,
        ):
            SyntheticRecorderWindow._save_config(SimpleNamespace(), "/unwritable/last_config.json")
        log_warn.assert_called_once()
