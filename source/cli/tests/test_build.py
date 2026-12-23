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

"""Test release staging for CLI distributions."""

from __future__ import annotations

import hashlib
import io
import json
import os
import runpy
import shutil
import subprocess
import sys
import venv
import zipfile
from email import message_from_bytes
from pathlib import Path, PurePosixPath
from urllib.parse import urlsplit
from urllib.request import url2pathname

import isaacsim_cli
import pytest
from isaacsim_cli.core.catalog import _serialize_listing
from isaacsim_cli.core.contract import request_file
from isaacsim_cli.core.gitsource import COMMIT_HASH
from isaacsim_cli.core.models import ExampleRequest
from isaacsim_cli.core.project import HELLO_WORLD

REPOSITORY = Path(__file__).resolve().parents[3]
PACKAGE_ROOT = REPOSITORY / "source/cli"


def _snapshot() -> dict[Path, int]:
    """Record CLI source files and modification times, excluding interpreter and pytest caches."""
    return {
        path: path.stat().st_mtime_ns
        for path in PACKAGE_ROOT.rglob("*")
        if path.is_file() and not {"__pycache__", ".pytest_cache"} & set(path.parts)
    }


def test_checkout_uses_live_version() -> None:
    """Report the checkout's library version without generated distribution files."""
    assert isaacsim_cli.__version__ == (REPOSITORY / "source/libraries/VERSION").read_text(encoding="utf-8").strip()


def test_downloadable_catalog_files_do_not_use_git_lfs() -> None:
    """Check the entire release inventory because the CLI downloads Git blobs without LFS filters."""
    if not shutil.which("git") or not (REPOSITORY / ".git").exists():
        pytest.skip("Checking Git attributes requires a Git checkout.")
    catalog = _serialize_listing(REPOSITORY / "source/examples", packaging=True)
    files = set(catalog["common_files"]).union(*(example["files"] for example in catalog["examples"]))
    attributes = subprocess.check_output(
        ["git", "check-attr", "-z", "--stdin", "filter"],
        cwd=REPOSITORY,
        input="\0".join(sorted(files)) + "\0",
        text=True,
        timeout=30,
    ).split("\0")[:-1]
    assert len(attributes) == 3 * len(files)
    assert not [path for path, value in zip(attributes[::3], attributes[2::3], strict=True) if value == "lfs"]


def _catalog_repository(repository: str, revision: str) -> Path:
    """Find the pinned commit offline, including local repositories supplied with --catalog.

    Args:
        repository: Source repository path or URL from the wheel.
        revision: Full source commit hash.

    Returns:
        Local Git repository to read. Default builds always use the checkout.
    """
    custom = os.environ.get("ISAACSIM_TEST_CUSTOM_CATALOG") == "1"
    parsed = urlsplit(repository)
    if parsed.scheme == "file" and parsed.netloc in ("", "localhost"):
        repository = url2pathname(parsed.path)
    candidates = (REPOSITORY, Path(repository)) if custom else (REPOSITORY,)
    for candidate in candidates:
        if not candidate.is_absolute() or candidate.as_posix().startswith("//") or not candidate.is_dir():
            continue
        result = subprocess.run(
            ["git", "cat-file", "-t", revision], cwd=candidate, timeout=30, capture_output=True, text=True
        )
        if result.returncode == 0:
            assert result.stdout.strip() == "commit", f"Catalog revision {revision} is not a commit"
            return candidate
    if not custom or os.environ.get("CI"):
        pytest.fail(f"Required catalog commit {revision} is unavailable offline.")
    pytest.skip(f"Custom catalog commit {revision} is unavailable offline.")


def test_catalog_rejects_noncommit_revision() -> None:
    """Files reachable through a tree object do not prove a commit pin."""
    if not (REPOSITORY / ".git").exists():
        pytest.skip("Checking revision types requires a Git checkout.")
    tree = subprocess.check_output(["git", "rev-parse", "HEAD^{tree}"], cwd=REPOSITORY, text=True, timeout=30).strip()
    with pytest.raises(AssertionError, match="is not a commit"):
        _catalog_repository(str(REPOSITORY), tree)


def _check_catalog_path(name: str) -> None:
    """Require one Git batch request and one safe fixture destination per file."""
    path = PurePosixPath(name)
    assert path.parts and path.parts[0] in ("source", "LICENSE")
    assert path.as_posix() == name and not any(c in name for c in "\\:\r\n\0")
    assert not any(part == ".." or part.lower() == ".git" for part in path.parts)


@pytest.mark.parametrize("name", ["source/x\n/../../../.git/config", "source/../.git/config", "source/.git/config"])
def test_catalog_rejects_unsafe_blob_names(name: str) -> None:
    """Reject control characters and Git metadata paths before staging any blobs."""
    with pytest.raises(AssertionError):
        _check_catalog_path(name)


@pytest.mark.parametrize("scenario", ["committed", "hydrated-pointer", "missing"])
def test_installed_cli_downloads_committed_catalog(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch, scenario: str
) -> None:
    """Check every packaged file through the installed CLI, including a hidden LFS pointer.

    Args:
        release: Local Git repository with partial fetch enabled and a release URL.
        tmp_path: Isolated consumer directory.
        monkeypatch: Isolate Git configuration and the installed Python package.
        scenario: Check the committed files, a hidden pointer, or a missing file.
    """
    if "ISAACSIM_TEST_CLI" not in os.environ:
        pytest.skip("Run ./build.sh cli --test to exercise the installed wheel.")
    command = os.environ["ISAACSIM_TEST_CLI"]
    catalog = json.loads(Path(os.environ["ISAACSIM_TEST_CATALOG"]).read_text(encoding="utf-8"))
    files = set(catalog["common_files"]).union(*(example["files"] for example in catalog["examples"]))
    paths = sorted(files)
    source, path = release
    monkeypatch.setenv("GIT_ALLOW_PROTOCOL", "file")
    monkeypatch.delenv("PYTHONPATH", raising=False)

    # Read raw objects in one process. A checkout or archive can replace pointers with local LFS assets.
    revision = catalog["source_revision"]
    assert COMMIT_HASH.fullmatch(revision)
    for name in paths:
        _check_catalog_path(name)
    repository = _catalog_repository(catalog["repository"], revision)
    # A symlink is also a blob. Copying its target text as a regular file would hide a broken catalog.
    tree = subprocess.check_output(
        ["git", "ls-tree", "-rz", revision, "--", "source", "LICENSE"], cwd=repository, timeout=60
    )
    for record in tree.split(b"\0"):
        metadata, _, filename = record.partition(b"\t")
        if filename.decode("utf-8", errors="surrogateescape") in files:
            assert metadata.split()[0] in (b"100644", b"100755"), f"Not a regular file: {filename!r}"
    blobs = io.BytesIO(
        subprocess.check_output(
            ["git", "cat-file", "--batch"],
            cwd=repository,
            input="".join(f"{revision}:{name}\n" for name in paths).encode(),
            timeout=60,
        )
    )
    # Preserve the checkout's safe.directory settings until the raw objects have been read.
    monkeypatch.setenv("GIT_CONFIG_GLOBAL", os.devnull)
    monkeypatch.setenv("GIT_CONFIG_NOSYSTEM", "1")
    for name in paths:
        header = blobs.readline().split()
        assert header[1:2] == [b"blob"], f"Missing Git blob for {name} at {revision}"
        target = source / name
        assert target.resolve().is_relative_to(source)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(blobs.read(int(header[2])))
        assert blobs.read(1) == b"\n"

    assert not blobs.read(1), "Unexpected extra Git batch response"
    catalog["repository"] = source.as_uri()
    if scenario == "hydrated-pointer":
        # A custom catalog may have no scenes. In that case, exercise another packaged file.
        asset = source / next((name for name in paths if name.endswith((".usda", ".usd", ".usdc"))), paths[0])
        hydrated = asset.read_bytes()
        asset.write_bytes(
            b"version https://git-lfs.github.com/spec/v1\n"
            + f"oid sha256:{hashlib.sha256(hydrated).hexdigest()}\nsize {len(hydrated)}\n".encode()
        )
    subprocess.run(["git", "add", "."], cwd=source, check=True, timeout=30)
    subprocess.run(
        [
            "git",
            "-c",
            "user.name=Fixture",
            "-c",
            "user.email=fixture@example.invalid",
            "commit",
            "--allow-empty",
            "-qm",
            "Catalog",
        ],
        cwd=source,
        check=True,
        timeout=30,
    )
    if scenario == "hydrated-pointer":
        asset.write_bytes(hydrated)
    catalog["source_revision"] = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=source, text=True, timeout=30
    ).strip()
    if scenario == "missing":
        catalog["common_files"].append("source/examples/missing-catalog-file.txt")
    path.write_text(json.dumps(catalog), encoding="utf-8")
    destination = tmp_path / "workspace"
    result = subprocess.run(
        [command, "download", "--release-url", path.as_uri(), "--output", destination, "--all"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=120,
    )
    output = result.stdout + result.stderr
    if scenario != "committed":
        assert result.returncode != 0, output
        expected = "Unresolved Git LFS asset" if scenario == "hydrated-pointer" else "The catalog commit has no file"
        assert expected in output, output
        assert not (destination / "workspace.json").exists()
    else:
        assert result.returncode == 0, output
        downloaded = {p.relative_to(destination).as_posix() for p in destination.rglob("*") if p.is_file()}
        assert downloaded == files | {"workspace.json", "release.json"}
        for name in paths:
            assert (destination / name).read_bytes() == (source / name).read_bytes(), name


def test_distribution_staging_bundles_release_files_without_changing_the_checkout(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Write the catalog, templates, and version only into the staged project.

    Args:
        release: Published release fixture.
        tmp_path: Temporary staging root.
        monkeypatch: Restore the loaded package after staging reloads it.
    """
    monkeypatch.setitem(sys.modules, "isaacsim_cli", sys.modules["isaacsim_cli"])
    before = _snapshot()
    stage_distribution = runpy.run_path(str(PACKAGE_ROOT / "build.py"))["stage_distribution"]
    project = stage_distribution(PACKAGE_ROOT, tmp_path / "staging", release[1])
    assert _snapshot() == before
    catalog = json.loads((project / "release.json").read_text(encoding="utf-8"))
    assert catalog["examples"] == json.loads(release[1].read_text(encoding="utf-8"))["examples"]
    assert (project / "VERSION").read_text(encoding="utf-8") == catalog["version"] + "\n"
    for template in ("c", "cpp", "cpp_python", "python"):
        for source in (REPOSITORY / HELLO_WORLD / template).iterdir():
            assert (project / "_templates" / template / source.name).read_bytes() == source.read_bytes()
    for source in (
        *(PACKAGE_ROOT / name for name in ("__init__.py", "__main__.py", "_run.py", "main.py")),
        *(PACKAGE_ROOT / name for name in ("completion.py", "completion_dispatch.py", "completion_install.py")),
        *(PACKAGE_ROOT / "completions").iterdir(),
        *(PACKAGE_ROOT / "core").glob("*.py"),
    ):
        assert (project / source.relative_to(PACKAGE_ROOT)).read_bytes() == source.read_bytes()
    result = subprocess.run(
        [sys.executable, "-B", "setup.py", "bdist_wheel"],
        cwd=project,
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    wheel_path = next((project / "dist").glob("*.whl"))
    with zipfile.ZipFile(wheel_path) as wheel:
        contents = set(wheel.namelist())
        (license_path,) = (name for name in contents if name.endswith(".dist-info/licenses/LICENSE"))
        assert wheel.read(license_path) == (REPOSITORY / "LICENSE").read_bytes()
        dist_info = license_path.removesuffix("licenses/LICENSE")
        assert wheel.read(dist_info + "licenses/THIRD-PARTY.txt") == (PACKAGE_ROOT / "THIRD-PARTY.txt").read_bytes()
        metadata = message_from_bytes(wheel.read(dist_info + "METADATA"))
        assert set(metadata.get_all("License-File")) == {"LICENSE", "THIRD-PARTY.txt"}
        assert not any("sdk.internal.toml" in name for name in contents)
        for source in (project / "core").glob("*.py"):
            assert f"isaacsim_cli/core/{source.name}" in contents
        for name in ("__init__.py", "__main__.py", "_run.py", "main.py", "VERSION", "release.json"):
            assert f"isaacsim_cli/{name}" in contents
        for name in ("completion.py", "completion_dispatch.py", "completion_install.py"):
            assert f"isaacsim_cli/{name}" in contents
        for source in (project / "completions").iterdir():
            assert f"isaacsim_cli/completions/{source.name}" in contents
        assert (
            wheel.read("isaacsim_cli/core/pixi-bootstrap.json")
            == (PACKAGE_ROOT / "core/pixi-bootstrap.json").read_bytes()
        )
        assert not any("/_runner/" in name for name in contents)
        for source in (project / "_templates").rglob("*"):
            if source.is_file():
                assert f"isaacsim_cli/{source.relative_to(project).as_posix()}" in contents
        extracted = tmp_path / "wheel"
        wheel.extractall(extracted)
    result = subprocess.run(
        [
            sys.executable,
            "-I",
            "-c",
            "import runpy,sys; sys.path.insert(0,sys.argv.pop(1)); "
            "runpy.run_module('isaacsim_cli',run_name='__main__')",
            str(extracted),
            "--version",
        ],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=12,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.strip() == f"isaacsim-cli {catalog['version']}"
    venv.create(tmp_path / "environment", with_pip=False)
    scripts = tmp_path / "environment" / ("Scripts" if os.name == "nt" else "bin")
    python = scripts / ("python.exe" if os.name == "nt" else "python")
    result = subprocess.run(
        [sys.executable, "-m", "pip", "--python", str(python), "install", "--no-index", "--no-deps", str(wheel_path)],
        capture_output=True,
        text=True,
        timeout=120,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    # The installer, not this repository, creates the console script that PowerShell aliases as the bare command.
    result = subprocess.run(
        [str(scripts / "isaacsim-cli-completion"), "--version"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.strip() == f"isaacsim-cli {catalog['version']}"
    with request_file(ExampleRequest("list", str(REPOSITORY))) as path:
        result = subprocess.run(
            [sys.executable, "-I", str(extracted / "isaacsim_cli/core/_worker.py"), str(path)],
            cwd=tmp_path,
            capture_output=True,
            text=True,
            timeout=12,
            check=False,
        )
    assert result.returncode == 0, result.stdout + result.stderr
    assert json.loads(result.stdout)
    assert _snapshot() == before


def test_unprepared_project_refuses_to_build_a_distribution(tmp_path: Path) -> None:
    """Fail a direct build of CLI sources when required distribution files are missing.

    Args:
        tmp_path: Unprepared copy of the CLI project, isolated from files that earlier builds left in the checkout.
    """
    for name in ("setup.py", "pyproject.toml"):
        shutil.copy2(PACKAGE_ROOT / name, tmp_path / name)
    result = subprocess.run(
        [sys.executable, "-B", "setup.py", "--version"], cwd=tmp_path, capture_output=True, text=True
    )
    assert result.returncode
    assert (
        "Missing CLI distribution files: LICENSE, THIRD-PARTY.txt, VERSION, release.json, _templates, "
        "core/system_requirements.toml." in result.stderr
    )


@pytest.mark.parametrize("value", ["", "catalog.json"])
def test_catalog_option_defaults_to_environment_and_treats_empty_as_unset(
    value: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Reuse ISAACSIM_CLI_CATALOG as the --catalog default; an empty value generates a catalog.

    Args:
        value: ISAACSIM_CLI_CATALOG value.
        tmp_path: Directory containing the relative catalog path.
        monkeypatch: Pytest monkeypatch fixture.
    """
    catalogs = []

    def stage_distribution(package_root: Path, staging: Path, catalog: Path | None, *, public: bool = False) -> Path:
        assert not public
        catalogs.append(catalog)
        raise SystemExit(0)

    main = runpy.run_path(str(PACKAGE_ROOT / "build.py"))["main"]
    monkeypatch.setitem(main.__globals__, "stage_distribution", stage_distribution)
    monkeypatch.setattr(sys, "dont_write_bytecode", sys.dont_write_bytecode)
    monkeypatch.setattr(sys, "argv", ["build.py"])
    monkeypatch.setenv("ISAACSIM_CLI_CATALOG", value)
    monkeypatch.chdir(tmp_path)
    with pytest.raises(SystemExit):
        main()
    assert catalogs == [tmp_path / value if value else None]


def test_public_source_staging_generates_catalog_without_ci_tools(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Generate a public catalog from an exported source checkout without CI helpers.

    Args:
        release: Minimal committed source checkout and its existing catalog.
        tmp_path: Temporary directory for staging.
        monkeypatch: Restore the active checkout package after staging loads the fixture.
    """
    root, _ = release
    monkeypatch.setitem(sys.modules, "isaacsim_cli", sys.modules["isaacsim_cli"])
    for key in ("VERSION", "REPOSITORY", "INDEX_URL", "SDK_BASE_URL", "DOCS_URL"):
        monkeypatch.delenv(f"ISAACSIM_CLI_{key}", raising=False)
    package = root / "source/cli"
    shutil.copyfile(REPOSITORY / "LICENSE", root / "LICENSE")
    for name in ("build.py", "catalog_build.py", "sdk_config.py", "sdk.toml"):
        shutil.copyfile(PACKAGE_ROOT / name, package / name)
    templates = root / "source/examples/libraries/isaacsim_common/logging/hello_world"
    templates.mkdir(parents=True)
    (templates / "README.md").write_text("Templates\n")
    assert not (root / "tools/ci").exists()
    assert not (package / "sdk.internal.toml").exists()
    for arguments in (["add", "."], ["commit", "--quiet", "-m", "Public fixture"]):
        subprocess.run(
            ["git", "-c", "user.name=Fixture", "-c", "user.email=fixture@example.invalid", *arguments],
            cwd=root,
            check=True,
        )
    stage = runpy.run_path(str(package / "build.py"))["stage_distribution"]
    project = stage(package, tmp_path / "public-build", None, public=True)
    catalog = json.loads((project / "release.json").read_text())
    assert catalog["repository"] == "https://github.com/isaac-sim/IsaacSim.git"
    assert catalog["index_url"] == "https://pypi.nvidia.com"
    assert (
        catalog["source_revision"] == subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip()
    )
    assert catalog["version"] == "7.0.0a2"
    for artifacts in catalog["sdks"].values():
        assert artifacts
        assert all(
            item["url"].startswith("https://downloads.isaacsim.nvidia.com/sdk/7.0.0a2/") for item in artifacts.values()
        )
    assert "artifactory" not in json.dumps(catalog)
    assert not (project / "sdk.internal.toml").exists()
