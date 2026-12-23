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

"""Load the flat source package for installer unit tests."""

import csv
import io
import os
import runpy
import shutil
import subprocess
import zipfile
from collections.abc import Callable
from pathlib import Path

import pytest

from tools.github.ci import package_next_examples

runpy.run_path(str(Path(__file__).resolve().parents[1] / "_run.py"))["load_package"]()


@pytest.fixture(scope="session")
def packages() -> dict[str, dict]:
    """Read the dependency graph the same way the release builder does.

    Returns:
        Dictionary mapping package names to package metadata.
    """
    from isaacsim_cli.core.catalog import _read_wheel_packages

    return _read_wheel_packages(REPOSITORY)


@pytest.fixture(scope="session")
def packaging_wheel(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """Package the active packaging dependency locally, without downloading or installing anything.

    Args:
        tmp_path_factory: Pytest temporary path factory fixture.

    Returns:
        Path to the offline packaging wheel.
    """
    import packaging

    destination = tmp_path_factory.mktemp("packaging-wheel")
    version = packaging.__version__
    wheel = destination / f"packaging-{version}-py3-none-any.whl"
    info = f"packaging-{version}.dist-info"
    files = {
        f"packaging/{path.relative_to(Path(packaging.__file__).parent).as_posix()}": path.read_bytes()
        for path in Path(packaging.__file__).parent.rglob("*")
        if path.is_file() and "__pycache__" not in path.parts
    }
    files[f"{info}/METADATA"] = f"Metadata-Version: 2.1\nName: packaging\nVersion: {version}\n".encode()
    files[f"{info}/WHEEL"] = b"Wheel-Version: 1.0\nRoot-Is-Purelib: true\nTag: py3-none-any\n"
    records = io.StringIO()
    csv.writer(records).writerows((path, "", "") for path in [*files, f"{info}/RECORD"])
    files[f"{info}/RECORD"] = records.getvalue().encode()
    with zipfile.ZipFile(wheel, "w") as archive:
        for path, data in files.items():
            archive.writestr(path, data)
    return wheel


@pytest.fixture
def wheel_index(tmp_path: Path, packaging_wheel: Path) -> tuple[Path, Callable[..., None]]:
    """Build tiny, offline pip artifacts using the same index layout as published wheels.

    Args:
        tmp_path: Pytest temporary directory fixture.
        packaging_wheel: Path to the packaging wheel.

    Returns:
        Tuple of index directory path and wheel writer function.
    """
    index = tmp_path / "index"

    def write_wheel(
        name: str, version: str, files: dict[str, bytes], requires: tuple[str, ...] = (), extras: tuple[str, ...] = ()
    ) -> None:
        normalized = name.replace("-", "_")
        info = f"{normalized}-{version}.dist-info"
        files = dict(files)
        files[f"{info}/METADATA"] = f"Metadata-Version: 2.1\nName: {name}\nVersion: {version}\n".encode()
        files[f"{info}/METADATA"] += "".join(f"Requires-Dist: {item}\n" for item in requires).encode()
        files[f"{info}/METADATA"] += "".join(f"Provides-Extra: {item}\n" for item in extras).encode()
        files[f"{info}/WHEEL"] = b"Wheel-Version: 1.0\nRoot-Is-Purelib: true\nTag: py3-none-any\n"
        records = io.StringIO()
        csv.writer(records).writerows((path, "", "") for path in [*files, f"{info}/RECORD"])
        files[f"{info}/RECORD"] = records.getvalue().encode()
        directory = index / name
        directory.mkdir(parents=True, exist_ok=True)
        wheel = directory / f"{normalized}-{version}-py3-none-any.whl"
        with zipfile.ZipFile(wheel, "w") as archive:
            for path, data in files.items():
                archive.writestr(path, data)
        (directory / "index.html").write_text(
            "\n".join(f'<a href="{item.name}">{item.name}</a>' for item in sorted(directory.glob("*.whl")))
        )

    directory = index / "packaging"
    directory.mkdir(parents=True)
    shutil.copyfile(packaging_wheel, directory / packaging_wheel.name)
    (directory / "index.html").write_text(f'<a href="{packaging_wheel.name}">{packaging_wheel.name}</a>')
    write_wheel(
        "isaacsim-demo",
        "7.0.0.dev123",
        {
            "demo/__init__.py": b"VALUE = 42\n",
            "isaacsim_demo-7.0.0.dev123.data/data/share/isaacsim/packages/isaacsim_demo/package.json": (
                b'{"python_imports":["demo"]}'
            ),
            "demo/client/resources/package.json": b'{"name":"demo-client","type":"module"}',
        },
    )
    return index, write_wheel


REPOSITORY = Path(__file__).resolve().parents[3]


@pytest.fixture(autouse=True)
def _no_native_build_of_this_checkout(monkeypatch: pytest.MonkeyPatch) -> None:
    """Fail a test that would run the real library build of this checkout, which takes minutes and gigabytes.

    Args:
        monkeypatch: Pytest monkeypatch fixture.
    """
    from isaacsim_cli.core.backend import LocalBackend

    prepare = LocalBackend.prepare

    async def guarded(backend: LocalBackend, *args: object, **kwargs: object) -> int:
        if backend.root == REPOSITORY:
            pytest.fail("Test started the native library build of this checkout")
        return await prepare(backend, *args, **kwargs)

    monkeypatch.setattr(LocalBackend, "prepare", guarded)


@pytest.fixture
def release(tmp_path: Path) -> tuple[Path, Path]:
    """Create a minimal release fixture with examples and metadata.

    Args:
        tmp_path: Pytest temporary directory fixture.

    Returns:
        Tuple of source root path and release.json path.
    """
    root, index = tmp_path / "source", tmp_path / "index"
    for relative in (
        "LICENSE",
        "source/cli/__init__.py",
        "source/cli/__main__.py",
        "source/cli/_run.py",
        "source/cli/main.py",
        "source/cli/core",
        "source/libraries/VERSION",
        "source/examples/README.md",
        "source/benchmarks/README.md",
        "source/libraries/system_requirements.toml",
    ):
        target = root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        if (REPOSITORY / relative).is_dir():
            shutil.copytree(REPOSITORY / relative, target, ignore=shutil.ignore_patterns("__pycache__"))
        else:
            shutil.copyfile(REPOSITORY / relative, target)
    applications = root / "source/applications/README.md"
    applications.parent.mkdir(parents=True)
    applications.write_text("# Applications\n")
    for name in ("demo", "unused-schema"):
        path = root / f"source/libraries/{name}/pyproject.toml"
        path.parent.mkdir(parents=True)
        path.write_text(f'[project]\nname="isaacsim-{name}"\n')
    for name in ("alpha", "beta", "unused"):
        path = root / f"source/examples/libraries/{name}"
        path.mkdir(parents=True)
        (path / "README.md").write_text(f"# {name}\n")
        module = "isaacsim_unused_schema" if name == "unused" else "isaacsim_demo"
        dependency = 'python_packages=["extra==2.0"]\n' if name == "beta" else ""
        (path / "isaacsim.toml").write_text(
            f'id="{name}"\ntitle="{name}"\nsummary="Fixture"\nowners=["test"]\n'
            '[build]\nadapter="none"\n[run]\nadapter="python"\npath="main.py"\n'
            f'[requirements]\nmodules=[{{name="{module}",surfaces=["python"]}}]\nsystem=["python"]\n{dependency}'
        )
        (path / "main.py").write_text('import demo; print("VALUE", demo.VALUE)\n')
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
    package_next_examples.package(
        root,
        output,
        version="7.0.0.dev123",
        repository=root.as_uri(),
        index_url=index.as_uri(),
        usd_variants=["1usd2505"],
        platforms=["linux_x86_64", "linux_aarch64", "win_amd64"],
    )
    return root, output / "release.json"
