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

"""Verify version tokens expand in top-level and included documentation sources."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import ModuleType

import pytest
from sphinx.testing.util import SphinxTestApp, _clean_up_global_state


def test_version_tokens_expand_in_included_inventory(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Use the real Sphinx include-read event to expand both supported tokens."""
    # Loading the configuration should not require native API packages for this source-only test.
    monkeypatch.setitem(sys.modules, "physx_usd_schemas", ModuleType("physx_usd_schemas"))
    path = Path(__file__).resolve().parents[1] / "conf.py"
    specification = importlib.util.spec_from_file_location("version_substitution_config", path)
    assert specification is not None and specification.loader is not None
    configuration = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(configuration)
    source = tmp_path / "source"
    source.mkdir()
    (source / "conf.py").write_text("extensions = []\nhtml_theme = 'basic'\n", encoding="utf-8")
    (source / "index.rst").write_text(
        "About\n=====\n\nSource version ${isaacsim_version}.\n\n.. include:: _library_inventory.txt\n",
        encoding="utf-8",
    )
    (source / "_library_inventory.txt").write_text(
        "Inventory version ${isaacsim_version}; release ${isaacsim_libraries_release}.\n",
        encoding="utf-8",
    )
    app = SphinxTestApp(srcdir=source, buildername="html", freshenv=True, warningiserror=True)
    try:
        configuration.setup(app)
        app.build()
        content = app.env.get_doctree("index").astext()
        assert f"Source version {configuration.version}." in content
        assert f"Inventory version {configuration.version}; release {configuration.release}." in content
        assert "${isaacsim_" not in content
        assert app.statuscode == 0
    finally:
        app.cleanup()
        _clean_up_global_state()
