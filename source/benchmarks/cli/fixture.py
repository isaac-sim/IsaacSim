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

"""Construct the benchmark's one-example offline release."""

from __future__ import annotations

import os
import shutil
import subprocess
import zipfile
from pathlib import Path

import catalog_build


def _wheel_index(root: Path, packaging_wheel: Path) -> None:
    """Stage packaging and the fixed demo wheel in a local index."""
    index = root / "index"
    packaging = index / "packaging"
    packaging.mkdir(parents=True)
    shutil.copyfile(packaging_wheel, packaging / packaging_wheel.name)
    (packaging / "index.html").write_text(f'<a href="{packaging_wheel.name}">{packaging_wheel.name}</a>')
    demo = index / "isaacsim-demo"
    demo.mkdir()
    info = "isaacsim_demo-7.0.0.dev123.dist-info"
    files = {
        "demo/__init__.py": "VALUE = 42\n",
        "isaacsim_demo-7.0.0.dev123.data/data/share/isaacsim/packages/isaacsim_demo/package.json": (
            '{"python_imports":["demo"]}'
        ),
        f"{info}/METADATA": "Metadata-Version: 2.1\nName: isaacsim-demo\nVersion: 7.0.0.dev123\n",
        f"{info}/WHEEL": "Wheel-Version: 1.0\nRoot-Is-Purelib: true\nTag: py3-none-any\n",
    }
    files[f"{info}/RECORD"] = "".join(f"{name},,\n" for name in [*files, f"{info}/RECORD"])
    wheel = demo / "isaacsim_demo-7.0.0.dev123-py3-none-any.whl"
    with zipfile.ZipFile(wheel, "w") as archive:
        for name, data in files.items():
            archive.writestr(name, data)
    (demo / "index.html").write_text(f'<a href="{wheel.name}">{wheel.name}</a>')


def _release(tmp_path: Path, packaging_wheel: Path) -> Path:
    """Create a one-example local release and return its catalog path."""
    _wheel_index(tmp_path, packaging_wheel)
    root, index = tmp_path / "source", tmp_path / "index"
    cli = Path(catalog_build.__file__).parent
    for relative in (
        "source/cli/__init__.py",
        "source/cli/__main__.py",
        "source/cli/_run.py",
        "source/cli/main.py",
        "source/cli/core",
    ):
        target = root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        source = cli / Path(relative).relative_to("source/cli")
        if source.is_dir():
            shutil.copytree(source, target, ignore=shutil.ignore_patterns("__pycache__"))
        else:
            shutil.copyfile(source, target)
    for relative, text in {
        "LICENSE": "Benchmark fixture\n",
        "source/libraries/VERSION": "7.0.0.dev123\n",
        "source/libraries/system_requirements.toml": (
            'cmake_minimum_version="3.26"\ncmake_policy_maximum_version="4.3"\n'
            'c_standard=11\ncpp_standard=17\npython_version="3.12"\n'
        ),
        "source/examples/README.md": "# Examples\n",
        "source/benchmarks/README.md": "# Benchmarks\n",
        "source/applications/README.md": "# Applications\n",
    }.items():
        target = root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(text)
    module = root / "source/libraries/demo/pyproject.toml"
    module.parent.mkdir(parents=True)
    module.write_text('[project]\nname="isaacsim-demo"\n')
    example = root / "source/examples/libraries/alpha"
    example.mkdir(parents=True)
    (example / "README.md").write_text("# Alpha\n")
    (example / "isaacsim.toml").write_text(
        'id="alpha"\ntitle="Alpha"\nsummary="Fixture"\nowners=["test"]\n'
        '[build]\nadapter="none"\n[run]\nadapter="python"\npath="main.py"\n'
        '[requirements]\nmodules=[{name="isaacsim_demo",surfaces=["python"]}]\nsystem=["python"]\n'
    )
    (example / "main.py").write_text('import demo; print("VALUE", demo.VALUE)\n')
    for arguments in (
        ["init", "--quiet", "--initial-branch=main", "--template="],
        ["config", "uploadpack.allowFilter", "true"],
        ["add", "."],
        ["commit", "--quiet", "-m", "Fixture"],
    ):
        subprocess.run(
            ["git", "-c", "user.name=Fixture", "-c", "user.email=fixture@example.invalid", *arguments],
            cwd=root,
            check=True,
            env={**os.environ, "GIT_CONFIG_NOSYSTEM": "1", "GIT_CONFIG_GLOBAL": os.devnull},
        )
    output = tmp_path / "release"
    catalog_build.package(
        root,
        output,
        version="7.0.0.dev123",
        repository=root.as_uri(),
        index_url=index.as_uri(),
        usd_variants=["1usd2505"],
        platforms=["linux_x86_64", "linux_aarch64", "win_amd64"],
    )
    return output / "release.json"
