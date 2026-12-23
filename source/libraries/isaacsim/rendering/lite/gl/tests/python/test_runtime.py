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

"""Validate how the OmniClient runtime bootstrap reports Windows DLL directory problems."""

from __future__ import annotations

import os
import sys
import types
from pathlib import Path

import pytest
from isaacsim.rendering.lite.gl.impl import runtime


@pytest.fixture
def omni_client_directory(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> Path:
    """Run setup as on Windows against a temporary ``ovstage`` package root."""
    monkeypatch.setattr(runtime, "_is_initialized", False)
    monkeypatch.setattr(runtime, "importlib", types.SimpleNamespace(import_module=lambda name: None))
    monkeypatch.setattr(runtime, "find_package_directory", lambda package: tmp_path)
    monkeypatch.setattr(sys, "platform", "win32")
    return tmp_path / "bin" / "plugins" / "omni.client.lib"


def test_setup_reports_a_missing_omniclient_directory(omni_client_directory: Path) -> None:
    """Name the OmniClient directory when the ``ovstage`` package does not provide it."""
    with pytest.raises(RuntimeError, match="directory was not found"):
        runtime.setup()
    assert not runtime._is_initialized


def test_setup_reports_why_the_omniclient_directory_cannot_be_registered(
    monkeypatch: pytest.MonkeyPatch, omni_client_directory: Path
) -> None:
    """Report the loader's reason when the OmniClient directory exists but cannot be registered."""
    omni_client_directory.mkdir(parents=True)

    def add_dll_directory(directory: Path) -> object:
        raise PermissionError("Access denied")

    monkeypatch.setattr(os, "add_dll_directory", add_dll_directory, raising=False)

    with pytest.raises(RuntimeError, match="Access denied") as error:
        runtime.setup()
    assert isinstance(error.value.__cause__, PermissionError)
    assert not runtime._is_initialized
