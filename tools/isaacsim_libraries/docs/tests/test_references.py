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

"""Render abbreviated native links and keep misspelled library types strict."""

import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from tools.isaacsim_libraries.docs.references import resolve_native_reference


@pytest.mark.parametrize("return_type, succeeds", [("Widget", True), ("MisspelledWidget", False)])
def test_native_reference_resolution(tmp_path: Path, return_type: str, succeeds: bool) -> None:
    """Resolve unique public names without suppressing unknown library types."""
    source = tmp_path / "source"
    source.mkdir()
    xml = tmp_path / "xml"
    xml.mkdir()
    (xml / "index.xml").write_text(
        '<doxygenindex><compound kind="namespace"><name>isaacsim::demo</name></compound></doxygenindex>',
        encoding="utf-8",
    )
    (source / "conf.py").write_text(
        "extensions = ['breathe', 'tools.isaacsim_libraries.docs.references']\n"
        f"breathe_projects = {{'demo': {str(xml)!r}}}\n"
        "breathe_default_project = 'demo'\nnitpicky = True\n",
        encoding="utf-8",
    )
    (source / "index.rst").write_text(
        "Demo\n====\n\n.. cpp:class:: isaacsim::demo::Widget\n\n   A public widget.\n\n"
        f".. cpp:function:: demo::{return_type} make_widget()\n",
        encoding="utf-8",
    )
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[4])
    result = subprocess.run(
        [sys.executable, "-m", "sphinx", "-b", "html", "-W", str(source), str(tmp_path / "html")],
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    if succeeds:
        assert result.returncode == 0, result.stdout + result.stderr
        page = (tmp_path / "html/index.html").read_text(encoding="utf-8")
        assert 'title="isaacsim::demo::Widget"' in page
    else:
        assert result.returncode != 0
        assert "demo::MisspelledWidget" in result.stderr


def test_unknown_template_member_does_not_link_to_its_class() -> None:
    """Do not turn Box<int>::Missing into a valid link to Box."""
    env = SimpleNamespace(isaacsim_cpp_namespaces=set(), isaacsim_cpp_aliases={"Box": {("page", "anchor"): "Box"}})
    for target in ("Box<int>::Missing", "Box<int>::Missing<float>"):
        node = {"refdomain": "cpp", "reftype": "identifier", "reftarget": target}
        assert resolve_native_reference(None, env, node, None) is None
