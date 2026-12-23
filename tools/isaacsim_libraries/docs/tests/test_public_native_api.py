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

"""Render native APIs with the public Doxygen, Breathe, and Exhale packages."""

import json
import os
import subprocess
import sys
from pathlib import Path


def test_public_native_api_rendering(tmp_path: Path) -> None:
    """Keep C/C++ references and authored guides usable without Repo extensions."""
    include = tmp_path / "include"
    include.mkdir()
    (include / "Demo.hpp").write_text(
        "/** Demo namespace. */ namespace isaacsim { namespace demo_module {\n"
        "/** A useful widget. */ struct Widget { /** Stored value. */ int value; };\n"
        "/** Add two numbers. */ int add(int first, int second);\n}}\n",
        encoding="utf-8",
    )
    doxyfile = tmp_path / "Doxyfile"
    doxyfile.write_text(
        f'INPUT = "{include}"\nOUTPUT_DIRECTORY = "{tmp_path / "doxygen"}"\n'
        f'STRIP_FROM_PATH = "{include}"\nGENERATE_XML = YES\nGENERATE_HTML = NO\n'
        "GENERATE_LATEX = NO\nQUIET = YES\nEXTRACT_ALL = YES\n",
        encoding="utf-8",
    )
    subprocess.run(["doxygen", str(doxyfile)], check=True, capture_output=True, text=True)
    source = tmp_path / "source"
    guide = source / "libraries/demo/_api_cpp_guide.txt"
    guide.parent.mkdir(parents=True)
    guide.write_text(".. isaacsim-libraries-api-guide-start\n\nUse this widget.\n", encoding="utf-8")
    (source / "index.rst").write_text(
        "Demo\n====\n\n.. toctree::\n\n   libraries/demo/cpp_api/index\n", encoding="utf-8"
    )
    catalog = {
        "schema_version": 1,
        "modules": [
            {
                "module": "isaacsim.demo_module",
                "cpp": {
                    "source": "native-api/namespace_isaacsim__demo_module",
                    "namespace": "isaacsim::demo_module",
                    "headers": ["Demo.hpp"],
                    "destination": "libraries/demo/cpp_api",
                    "guide": "libraries/demo/_api_cpp_guide.txt",
                },
            }
        ],
    }
    (source / "_native_api_pages.json").write_text(json.dumps(catalog), encoding="utf-8")
    (source / "conf.py").write_text(
        "extensions = ['breathe', 'exhale', 'tools.isaacsim_libraries.docs.isaacsim_libraries_native_api']\n"
        f"breathe_projects = {{'demo': {str(tmp_path / 'doxygen/xml')!r}}}\n"
        "breathe_default_project = 'demo'\n"
        f"exhale_args = {{'containmentFolder': './native-api', 'rootFileName': 'EXCLUDE', "
        f"'doxygenStripFromPath': {str(include)!r}, 'exhaleExecutesDoxygen': False, "
        "'pageLevelConfigMeta': ':orphan:'}\n",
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
    assert result.returncode == 0, result.stdout + result.stderr
    page = (tmp_path / "html/libraries/demo/cpp_api/index.html").read_text(encoding="utf-8")
    assert "Use this widget" in page
    assert "Widget" in page
    assert list((tmp_path / "html/libraries/demo/cpp_api").glob("*Widget.html"))
