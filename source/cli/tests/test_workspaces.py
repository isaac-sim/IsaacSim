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

"""Exercise published, live, and fetched examples through their shared public lifecycle."""

import asyncio
import hashlib
import json
import os
import re
import runpy
import shutil
import subprocess
import sys
import sysconfig
import tarfile
import threading
import venv
from collections.abc import Callable
from pathlib import Path
from typing import Any
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.parse import quote

import packaging
import pytest
from isaacsim_cli.core import process
from isaacsim_cli.core import release as catalogs
from isaacsim_cli.core import wheels, workspace
from isaacsim_cli.core.backend import BackendError
from isaacsim_cli.core.gitsource import fetch_git, validate_repository
from isaacsim_cli.core.models import PYTHON_VERSION, RUNNER_PYTHON
from isaacsim_cli.core.release import _url, decode_release_catalog, validate_release
from isaacsim_cli.core.wheels import _PROBE, WheelBackend, _schema_url
from packaging.tags import Tag, parse_tag, sys_tags

from tools.github.ci import package_next_examples

REPOSITORY = Path(__file__).resolve().parents[3]


def git(root: Path, *arguments: str) -> str:
    """Run a git command in the fixture repository.

    Args:
        root: Checkout root for the fixture.
        *arguments: Git subcommand and arguments.

    Returns:
        The command output.
    """
    return subprocess.check_output(
        [
            "git",
            "-c",
            "user.name=Fixture",
            "-c",
            "user.email=fixture@example.invalid",
            *arguments,
        ],
        cwd=root,
        text=True,
        stderr=subprocess.PIPE,
        env={**os.environ, "GIT_CONFIG_NOSYSTEM": "1", "GIT_CONFIG_GLOBAL": os.devnull},
    ).strip()


async def create_workspace(
    url: str | None,
    destination: Path,
    selectors: list[str] | None = None,
    emit: Callable[[str], None] = lambda text: None,
    *,
    local: Path | None = None,
    **options: Any,
) -> dict:
    """Create a development workspace over ``local``, or a release workspace with the selected examples.

    Args:
        url: Catalog URL, or None for the bundled or saved catalog.
        destination: Workspace destination directory.
        selectors: Example or series IDs for a release workspace.
        emit: Callback receiving literal output chunks.
        local: Live checkout for a development workspace.
        **options: Further workspace options.

    Returns:
        Saved workspace manifest.
    """
    if local is not None:
        return await workspace.init_development_workspace(
            destination, source_root=local, release_url=url, emit=emit, **options
        )
    return await workspace.add_examples(destination, selectors or [], release_url=url, emit=emit, **options)


def read_installed_versions(backend: WheelBackend) -> dict[str, str]:
    """Inspect actual workspace distributions independently of readiness metadata.

    Args:
        backend: Wheel backend opened from the workspace.

    Returns:
        Installed distribution names and versions.
    """
    return json.loads(
        subprocess.check_output(
            [
                backend.python,
                "-I",
                "-c",
                "import importlib.metadata as m, json; "
                "print(json.dumps({d.metadata['Name']: d.version for d in m.distributions()}))",
            ],
            text=True,
        )
    )


async def test_empty_workspace_lists_catalog_then_acquires_only_selected_example(
    release: tuple[Path, Path], tmp_path: Path
) -> None:
    """Check empty workspace lists catalog then acquires only selected example.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    _, release_path = release
    destination = tmp_path / "workspace"
    manifest = await create_workspace(release_path.as_uri(), destination, [])
    assert manifest["examples"] == []
    assert not (destination / "source").exists()
    (destination / "isaacsim.toml").write_text('id = "unrelated"', encoding="utf-8")
    backend = WheelBackend.from_workspace(destination)
    assert not backend.standalone
    catalog = await backend.discover()
    assert {item.id for item in catalog.examples} == {"alpha", "beta", "unused"}
    assert (await backend.check_ready("alpha")).can_prepare
    output = []
    await backend.acquire("alpha", output.append)
    assert "Downloading" in "".join(output)
    assert workspace.load_workspace(destination)["examples"] == ["alpha"]
    assert (destination / "source/examples/libraries/alpha/main.py").is_file()
    assert not (destination / "source/examples/libraries/beta").exists()
    assert {item.id for item in (await WheelBackend.from_workspace(destination).discover()).examples} == {
        "alpha",
        "beta",
        "unused",
    }
    edited = destination / "source/examples/libraries/alpha/main.py"
    edited.write_text("# local edit\n")
    await backend.acquire("beta", output.append)
    assert edited.read_text() == "# local edit\n"
    assert workspace.load_workspace(destination)["examples"] == ["alpha", "beta"]


def test_unusable_workspace_location_is_a_backend_error(tmp_path: Path) -> None:
    """Report an unwritable lock location instead of raising an OSError traceback.

    Args:
        tmp_path: Temporary test directory.
    """
    (tmp_path / "file").write_text("not a directory")
    with pytest.raises(BackendError, match="Cannot lock workspace"), workspace.workspace_lock(tmp_path / "file" / "ws"):
        pass


@pytest.mark.parametrize("key", ["version", "config", "usd_variant"])
async def test_workspace_missing_a_saved_key_reports_a_backend_error(
    release: tuple[Path, Path], tmp_path: Path, key: str
) -> None:
    """Report a hand-edited workspace.json instead of raising a KeyError.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        key: Manifest key to remove.
    """
    _, release_path = release
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, [])
    marker = destination / "workspace.json"
    manifest = json.loads(marker.read_text())
    del manifest[key]
    marker.write_text(json.dumps(manifest))
    with pytest.raises(BackendError, match="Invalid workspace.json"):
        WheelBackend.from_workspace(destination)


@pytest.mark.parametrize(
    "change",
    [
        {"config": None},
        {"version": []},
        {"version": "not-a-version"},
        {"source": {"kind": "local", "path": ""}},
        {"source": {"kind": "local", "path": "bad\0path"}},
        {"wheels": ""},
    ],
)
async def test_invalid_saved_settings(release: tuple[Path, Path], tmp_path: Path, change: dict) -> None:
    """Report malformed settings before constructing a workspace backend.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        change: Saved values to corrupt.
    """
    destination = tmp_path / "workspace"
    manifest = await create_workspace(release[1].as_uri(), destination, [])
    marker = destination / "workspace.json"
    marker.write_text(json.dumps({**manifest, "wheels": str(tmp_path), **change}))
    original = marker.read_bytes()
    with pytest.raises(BackendError, match="Invalid workspace.json"):
        WheelBackend.from_workspace(destination)
    assert marker.read_bytes() == original


@pytest.mark.parametrize("examples", [None, [{}], "alpha", ["missing"]])
async def test_invalid_saved_examples(release: tuple[Path, Path], tmp_path: Path, examples: object) -> None:
    """Reject an invalid saved inventory before acquiring more sources.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        examples: Corrupt list of acquired example IDs.
    """
    destination = tmp_path / "workspace"
    manifest = await create_workspace(release[1].as_uri(), destination, [])
    marker = destination / "workspace.json"
    marker.write_text(json.dumps({**manifest, "examples": examples}))
    original = marker.read_bytes()
    with pytest.raises(BackendError, match="Invalid workspace.json"):
        await workspace.add_examples(destination, ["alpha"])
    assert marker.read_bytes() == original
    assert not (destination / "source").exists()


async def test_unresolvable_saved_source(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Translate a path expansion failure into a workspace diagnostic.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Replace home directory expansion for the saved source.
    """
    source, catalog = release
    destination = tmp_path / "workspace"
    await create_workspace(catalog.as_uri(), destination, local=source)
    expand = Path.expanduser

    def expand_saved(path: Path) -> Path:
        if path == source:
            raise RuntimeError("Cannot determine home")
        return expand(path)

    monkeypatch.setattr(Path, "expanduser", expand_saved)
    with pytest.raises(BackendError, match="Invalid workspace.json: cannot resolve source.path"):
        WheelBackend.from_workspace(destination)


async def test_invalid_wheel_version_preserves_workspace(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Reject malformed local versions on both initial setup and refresh.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    source, catalog = release
    backend, directory, version = await _local_wheel_backend(release, tmp_path)
    marker = backend.workspace_path / "workspace.json"
    original = marker.read_bytes()
    wheel = next(directory.glob("*.whl"))
    wheel.rename(directory / "isaacsim_demo-broken-py3-none-any.whl")
    with pytest.raises(BackendError, match="Invalid library wheel version"):
        await backend.prepare(lambda text: None, "alpha")
    assert marker.read_bytes() == original and backend.version == version
    destination = tmp_path / "other"
    with pytest.raises(BackendError, match="Invalid library wheel version"):
        await create_workspace(catalog.as_uri(), destination, local=source, wheels=directory)
    assert not destination.exists()


@pytest.mark.parametrize("field", ["example", "series", "member"])
async def test_invalid_catalog_ids(release: tuple[Path, Path], tmp_path: Path, field: str) -> None:
    """Reject invalid IDs before a full download creates a workspace.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        field: ID to corrupt.
    """
    _, path = release
    document = json.loads(path.read_text())
    document["series"] = [
        {
            "id": "course",
            "title": "Course",
            "summary": "Fixture",
            "examples": ["alpha"],
            "steps": [{"example": "alpha", "level": "beginner"}],
        }
    ]
    if field == "member":
        document["series"][0]["examples"] = ["missing"]
    else:
        document["examples" if field == "example" else "series"][0]["id"] = 1
    path.write_text(json.dumps(document))
    destination = tmp_path / "workspace"
    with pytest.raises(BackendError, match="Invalid examples release"):
        await workspace.add_examples(destination, [], release_url=path.as_uri(), all_examples=True)
    assert not destination.exists()


async def test_catalog_origin(tmp_path: Path) -> None:
    """Name local inputs in parse errors without exposing remote URL parameters.

    Args:
        tmp_path: Temporary test directory.
    """
    local = tmp_path / "broken catalog.json"
    local.write_text("{")
    with pytest.raises(BackendError, match="broken catalog.json"):
        await catalogs.load_release(local.as_uri())
    with (
        patch.object(catalogs, "_fetch", side_effect=PermissionError("access denied")),
        pytest.raises(BackendError, match="broken catalog.json.*access denied"),
    ):
        await catalogs.load_release(local.as_uri())
    local.rename(tmp_path / "release.json")
    with (
        patch.object(catalogs, "files", return_value=tmp_path),
        pytest.raises(BackendError, match="bundled release.json"),
    ):
        await catalogs.load_release()
    url = "https://example.invalid/catalog?secret=private"
    with patch.object(catalogs, "_fetch", side_effect=OSError(url)), pytest.raises(BackendError) as failure:
        await catalogs.load_release(url)
    assert "private" not in str(failure.value)
    http_error = HTTPError(url, 404, "private", {}, None)
    with (
        patch.object(catalogs, "_fetch", side_effect=http_error),
        pytest.raises(BackendError, match="HTTP 404") as failure,
    ):
        await catalogs.load_release(url)
    assert "private" not in str(failure.value)


async def test_repository_path_error(release: tuple[Path, Path]) -> None:
    """Reject an inaccessible repository field without printing an unvalidated URL.

    Args:
        release: Published release fixture.
    """
    _, catalog = release
    document = json.loads(catalog.read_text())
    document["repository"] = "https://example.invalid/repo?secret=private"
    catalog.write_text(json.dumps(document))
    with (
        patch.object(Path, "exists", side_effect=OSError("private")),
        pytest.raises(BackendError, match="repository path") as failure,
    ):
        await catalogs.load_release(catalog.as_uri())
    assert "private" not in str(failure.value)


async def test_wheel_directory_error(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Explain a failure inspecting the saved wheel directory.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    backend, _, _ = await _local_wheel_backend(release, tmp_path)
    with (
        patch.object(Path, "is_dir", side_effect=PermissionError("access denied")),
        pytest.raises(BackendError, match="wheels directory.*access denied"),
    ):
        WheelBackend.from_workspace(backend.workspace_path)


@pytest.mark.parametrize("saved", [True, False])
async def test_recursive_catalog(tmp_path: Path, saved: bool) -> None:
    """Reject a catalog that exceeds the JSON decoder's nesting limit.

    Args:
        tmp_path: Temporary test directory.
        saved: Read a workspace file instead of a file URL.
    """
    path = tmp_path / "release.json"
    path.write_text("{}")
    with patch.object(json, "loads", side_effect=RecursionError), pytest.raises(BackendError, match="Cannot read"):
        if saved:
            workspace.load_saved_release(tmp_path)
        else:
            await workspace.load_release(path.as_uri())


@pytest.mark.skipif(os.name == "nt", reason="POSIX named pipe")
async def test_catalog_pipe(tmp_path: Path) -> None:
    """Reject a pipe without waiting for a writer.

    Args:
        tmp_path: Temporary test directory.
    """
    path = tmp_path / "release.json"
    os.mkfifo(path)
    # Guard both read paths so a regression fails without waiting for a writer.
    with (
        patch.object(Path, "read_text", side_effect=AssertionError),
        patch("isaacsim_cli.core.release.urlopen", side_effect=AssertionError),
    ):
        with pytest.raises(BackendError, match="regular file"):
            workspace.load_saved_release(tmp_path)
        with pytest.raises(BackendError, match="regular file"):
            await workspace.load_release(path.as_uri())
        with (
            patch.object(catalogs, "files", return_value=tmp_path),
            patch.object(Path, "read_bytes", side_effect=AssertionError),
            pytest.raises(BackendError, match="regular file"),
        ):
            await catalogs.load_release()


@pytest.mark.skipif(os.name == "nt", reason="POSIX named pipe")
async def test_preparation_pipe(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Reject a pipe in place of the active environment state.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    backend, _, _ = await _local_wheel_backend(release, tmp_path)
    backend.active_path.parent.mkdir(exist_ok=True)
    os.mkfifo(backend.active_path)
    with patch.object(Path, "read_text", side_effect=AssertionError), pytest.raises(BackendError, match="regular file"):
        backend._refresh()


async def test_workspace_rejects_other_schema_versions(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Reject workspace.json written with another schema version.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    _, release_path = release
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, [])
    marker = destination / "workspace.json"
    marker.write_text(json.dumps({**json.loads(marker.read_text()), "schema_version": 2}))
    with pytest.raises(BackendError, match="Unsupported schema version"):
        WheelBackend.from_workspace(destination)


@pytest.mark.parametrize(
    "field",
    ["ready", "sdk_prefixes", "python_overrides", "package_extras", "wheels", "allow_incompatible_dependencies"],
)
@pytest.mark.parametrize("invalid", [False, True])
async def test_workspace_ignores_stale_preparation_state(
    release: tuple[Path, Path], tmp_path: Path, field: str, invalid: bool
) -> None:
    """Treat stale preparation state as unprepared without modifying saved files.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        field: Required preparation field to invalidate.
        invalid: Replace the field with an invalid value instead of removing it.
    """
    _, release_path = release
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, [])
    backend = WheelBackend.from_workspace(destination)
    state = {
        "schema_version": 1,
        "environment": "a" * 32,
        "examples": [],
        "ready": True,
        "sdk_prefixes": [],
        "python_overrides": {},
        "package_extras": {},
        "wheels": {},
        "allow_incompatible_dependencies": False,
    }
    backend.storage.mkdir(parents=True, exist_ok=True)
    backend._activate(state)
    assert WheelBackend.from_workspace(destination).state == state
    if invalid:
        state[field] = None
    else:
        del state[field]
    workspace.write_json(backend.active_path, state)
    saved = backend.active_path.read_bytes()
    recovered = WheelBackend.from_workspace(destination)
    assert recovered.state is None
    assert recovered.environment.name == "unprepared"
    assert (await recovered.check_ready("alpha")).can_prepare
    assert {item.id for item in (await recovered.discover()).examples} == {"alpha", "beta", "unused"}
    assert backend.active_path.read_bytes() == saved


async def test_workspace_source_without_a_path_reports_a_backend_error(
    release: tuple[Path, Path], tmp_path: Path
) -> None:
    """Report a saved source that lacks its path instead of raising a KeyError.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    _, release_path = release
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, [])
    marker = destination / "workspace.json"
    marker.write_text(json.dumps({**json.loads(marker.read_text()), "source": {"kind": "local"}}))
    with pytest.raises(BackendError, match="Invalid workspace.json"):
        WheelBackend.from_workspace(destination)


@pytest.mark.parametrize("nonempty", [False, True])
@pytest.mark.parametrize("development", [False, True])
async def test_initialize_current_directory_preserves_inode_and_existing_files(
    release: tuple[Path, Path],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    nonempty: bool,
    development: bool,
) -> None:
    """Explicit approval permits user files without replacing the process's current directory.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        nonempty: Whether the destination has user files.
        development: Whether to use a development source.
    """
    source, release_path = release
    options = {"selectors": []}
    if development:
        options = {"local": source}
    destination = tmp_path / "workspace"
    destination.mkdir()
    original = destination.stat()
    if nonempty:
        (destination / "notes.txt").write_text("Keep my notes\n")
        with pytest.raises(BackendError, match="new or empty"):
            await create_workspace(release_path.as_uri(), destination, **options)
    monkeypatch.chdir(destination)
    await create_workspace(release_path.as_uri(), Path.cwd(), allow_nonempty=nonempty, **options)
    assert Path.cwd() == destination
    assert (destination.stat().st_dev, destination.stat().st_ino) == (
        original.st_dev,
        original.st_ino,
    )
    assert WheelBackend.from_workspace(destination).workspace_path == destination
    if nonempty:
        assert (destination / "notes.txt").read_text() == "Keep my notes\n"
    if development:
        assert workspace.load_workspace(destination)["source"] == {"kind": "local", "path": str(source)}


@pytest.mark.parametrize(
    "collision",
    ["release.json", ".isaacsim", "marker-directory", "marker-symlink", "invalid"],
)
async def test_initialize_nonempty_directory_rejects_existing_metadata(
    release: tuple[Path, Path], tmp_path: Path, collision: str
) -> None:
    """Confirmation never adopts partial, linked, or corrupt workspace metadata.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        collision: Metadata collision to exercise.
    """
    _, release_path = release
    destination = tmp_path / "workspace"
    destination.mkdir()
    if collision == "release.json":
        (destination / collision).write_text("Unrelated release data\n")
    elif collision == ".isaacsim":
        (destination / collision).mkdir()
    elif collision == "marker-directory":
        (destination / "workspace.json").mkdir()
    elif collision == "marker-symlink":
        if os.name == "nt":
            pytest.skip("Fixture symlink needs POSIX")
        target = tmp_path / "external.json"
        target.write_text('{"schema_version": 1}')
        (destination / "workspace.json").symlink_to(target)
        with pytest.raises(BackendError, match="regular file"):
            workspace.load_workspace(destination)
    else:
        shutil.copyfile(release_path, destination / "release.json")
        (destination / "workspace.json").write_text("Invalid JSON\n")
    original = sorted(destination.iterdir())
    with pytest.raises(BackendError):
        await create_workspace(release_path.as_uri(), destination, [], allow_nonempty=True)
    assert sorted(destination.iterdir()) == original
    assert not (destination / "source").exists()


async def test_initialize_nonempty_directory_preserves_conflicting_source_files(
    release: tuple[Path, Path], tmp_path: Path
) -> None:
    """Check initialize nonempty directory preserves conflicting source files.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    source, release_path = release
    destination = tmp_path / "workspace"
    edited = destination / "source/examples/libraries/alpha/main.py"
    edited.parent.mkdir(parents=True)
    edited.write_text("# Local edit\n")
    with pytest.raises(BackendError, match="conflicting file"):
        await create_workspace(release_path.as_uri(), destination, ["alpha"], allow_nonempty=True)
    assert edited.read_text() == "# Local edit\n"
    assert not (destination / "release.json").exists()
    assert not (destination / "workspace.json").exists()
    shutil.copyfile(source / edited.relative_to(destination), edited)
    await create_workspace(release_path.as_uri(), destination, ["alpha"], allow_nonempty=True)
    assert workspace.load_workspace(destination)["examples"] == ["alpha"]


async def test_initialize_nonempty_directory_rolls_back_when_final_manifest_write_fails(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Check initialize nonempty directory rolls back when final manifest write fails.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    _, release_path = release
    destination = tmp_path / "workspace"
    destination.mkdir()
    (destination / "notes.txt").write_text("Keep my notes\n")
    original = destination.stat()
    write_json = workspace.write_json

    def fail_final_manifest(path: Path, document: dict[str, Any]) -> None:
        if path == destination / "workspace.json":
            assert (destination / "release.json").is_file()
            assert (destination / "source/examples/libraries/alpha/main.py").is_file()
            raise OSError("disk full")
        write_json(path, document)

    monkeypatch.setattr(workspace, "write_json", fail_final_manifest)
    with pytest.raises(BackendError, match="disk full"):
        await create_workspace(release_path.as_uri(), destination, ["alpha"], allow_nonempty=True)
    assert list(destination.iterdir()) == [destination / "notes.txt"]
    assert (destination / "notes.txt").read_text() == "Keep my notes\n"
    assert (destination.stat().st_dev, destination.stat().st_ino) == (
        original.st_dev,
        original.st_ino,
    )


async def test_download_all_uses_saved_catalog_and_preserves_edits(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Expand a partial workspace using its saved release and preserve edits on repeated downloads.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    _, release_path = release
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, ["alpha"])
    edited = destination / "source/examples/libraries/alpha/main.py"
    edited.write_text("# Local edit\n")
    helper = destination / "source/examples/README.md"
    helper.write_text("# Local helper\n")
    release_path.unlink()
    await create_workspace(None, destination, all_examples=True)
    assert workspace.load_workspace(destination)["examples"] == [
        "alpha",
        "beta",
        "unused",
    ]
    assert (destination / "source/examples/libraries/beta/main.py").is_file()
    assert (destination / "source/examples/libraries/unused/isaacsim.toml").is_file()
    monkeypatch.setattr(
        workspace,
        "fetch_git",
        lambda *args, **kwargs: pytest.fail("Already downloaded"),
    )
    await create_workspace(None, destination, all_examples=True)
    assert edited.read_text() == "# Local edit\n"
    assert helper.read_text() == "# Local helper\n"


async def test_unavailable_native_example_stays_visible_but_disabled(
    release: tuple[Path, Path], tmp_path: Path
) -> None:
    """Check unavailable native example stays visible but disabled.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    _, release_path = release
    document = json.loads(release_path.read_text())
    entry = next(item for item in document["examples"] if item["id"] == "alpha")
    # The runner requires a native_sdk module surface for every CMake build.
    entry["build_adapter"] = "cmake"
    entry["module_requirements"][0]["surfaces"].append("native_sdk")
    workspace.write_json(release_path, document)
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, [])
    backend = WheelBackend.from_workspace(destination)
    alpha = next(item for item in (await backend.discover()).examples if item.id == "alpha")
    assert backend.capabilities(alpha) == frozenset()
    assert not (await backend.check_ready("alpha")).can_prepare
    with pytest.raises(BackendError, match="native SDK"):
        await backend.acquire("alpha", lambda _: None)
    assert workspace.load_workspace(destination)["examples"] == []


@pytest.mark.parametrize("cached", [False, True])
async def test_ready_environment_requires_new_native_sdks(
    release: tuple[Path, Path],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    cached: bool,
) -> None:
    """Preparing Python or one native SDK does not prepare a newly required SDK.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        cached: Whether the SDK is already cached.
    """
    from unittest.mock import AsyncMock

    _, release_path = release
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, ["alpha"])
    backend = WheelBackend.from_workspace(destination)
    backend.release["packages"]["isaacsim-demo"]["dependencies"] = ["isaacsim-unused-schema"]
    backend.release["sdks"] = {backend.platform_tag: {"isaacsim_demo": {}, "isaacsim_unused_schema": {}}}
    if cached:
        manifest = backend.sdk_directory / "share/isaacsim/packages/isaacsim_demo/package.json"
        manifest.parent.mkdir(parents=True)
        manifest.write_text("{}")
    backend.sdk_prefixes = []
    backend.storage.mkdir(parents=True, exist_ok=True)
    backend._activate(
        {
            "schema_version": 1,
            "environment": "0" * 32,
            "examples": ["alpha"],
            "ready": True,
            "sdk_prefixes": backend._sdk_paths(),
            "python_overrides": {},
            "allow_incompatible_dependencies": False,
        }
    )
    requirements = {"modules": [{"name": "isaacsim_demo", "surfaces": ["native_sdk"]}]}
    monkeypatch.setattr(backend, "_validate", AsyncMock(return_value=0))
    monkeypatch.setattr(backend, "_requirements", AsyncMock(return_value=requirements))
    monkeypatch.setattr(backend, "_read_json", AsyncMock(return_value={"runnable_examples": []}))
    readiness = await backend.check_ready("alpha")
    assert not readiness.ready and readiness.can_prepare
    assert readiness.message == "Native SDKs need preparation"


@pytest.mark.parametrize("remote", [False, True])
async def test_sdk_builds_and_runs_without_library_wheels(
    release: tuple[Path, Path],
    wheel_index: Any,
    tmp_path: Path,
    tmp_path_factory: pytest.TempPathFactory,
    monkeypatch: pytest.MonkeyPatch,
    remote: bool,
) -> None:
    """Check sdk builds and runs without library wheels.

    Args:
        release: Published release fixture.
        wheel_index: Offline wheel index fixture.
        tmp_path: Temporary test directory.
        tmp_path_factory: Factory for a short native build path.
        monkeypatch: Pytest monkeypatch fixture.
        remote: Whether to use a remote source.
    """
    if not shutil.which("cmake"):
        pytest.skip("Native examples require CMake")
    root, release_path = release
    sdk = tmp_path / "sdk"
    sdk.mkdir()
    (sdk / "isaacsim_demoConfig.cmake").write_text("add_library(isaacsim_demo INTERFACE IMPORTED)\n")
    monkeypatch.setenv("CMAKE_PREFIX_PATH", str(sdk))
    example = root / "source/examples/libraries/alpha"
    (example / "isaacsim.toml").write_text(
        'id="alpha"\ntitle="Native"\nsummary="SDK consumer"\nowners=["test"]\n'
        '[build]\nadapter="cmake"\ntargets=["hello"]\n[run]\nadapter="executable"\ntarget="hello"\n'
        '[requirements]\nmodules=[{name="isaacsim_demo",surfaces=["native_sdk"]}]\nsystem=["cmake","cpp"]\n'
        '[[test]]\nname="default"\nstdout_contains=["Hello SDK"]\n'
    )
    (example / "CMakeLists.txt").write_text(
        "cmake_minimum_required(VERSION 3.16...4.3)\nproject(hello LANGUAGES CXX)\n"
        "find_package(isaacsim_demo CONFIG REQUIRED)\nadd_executable(hello main.cpp)\n"
        "target_link_libraries(hello PRIVATE isaacsim_demo)\n"
        'set_target_properties(hello PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/$<0:>")\n'
    )
    (example / "main.cpp").write_text('#include <iostream>\nint main() { std::cout << "Hello SDK\\n"; }\n')
    git(root, "add", ".")
    git(root, "commit", "--quiet", "-m", "Native example")
    output = tmp_path / "native-release"
    package_next_examples.package(root, output, repository=root.as_uri(), sdk_catalog=release_path)
    if remote:
        monkeypatch.delenv("CMAKE_PREFIX_PATH")
        document = json.loads((output / "release.json").read_text())
        document["packages"]["isaacsim-demo"]["dependencies"] = ["isaacsim-unused-schema"]
        artifacts = {}
        for name in ("isaacsim_demo", "isaacsim_unused_schema"):
            prefix = sdk if name == "isaacsim_demo" else tmp_path / "dependency-sdk"
            manifest = prefix / "share/isaacsim/packages" / name / "package.json"
            manifest.parent.mkdir(parents=True)
            manifest.write_text(json.dumps({"name": name, "version": document["version"], "complete": True}))
            archive_path = tmp_path / f"{name}.tar.xz"
            with tarfile.open(archive_path, "w:xz") as archive:
                for item in prefix.iterdir():
                    archive.add(item, arcname=item.name)
            artifacts[name] = {
                "url": archive_path.as_uri(),
                "sha256": hashlib.sha256(archive_path.read_bytes()).hexdigest(),
            }
        document["sdks"] = dict.fromkeys(document["platforms"], artifacts)
        workspace.write_json(output / "release.json", document)
    # MSVC file-tracking logs do not support paths beyond MAX_PATH.
    destination = tmp_path_factory.mktemp("sdk")
    await create_workspace((output / "release.json").as_uri(), destination, [])
    backend, messages = WheelBackend.from_workspace(destination), []
    assert (await backend.check_ready("alpha")).can_prepare
    await backend.acquire("alpha", messages.append)
    assert await backend.prepare(messages.append, "alpha") == 0, "".join(messages)
    assert "isaacsim-demo" not in read_installed_versions(backend)
    assert await backend.run("alpha", (), messages.append) == 0, "".join(messages)
    assert "Hello SDK" in "".join(messages)
    assert await backend.execute("test", "alpha", messages.append) == 0, "".join(messages)
    if remote:
        # Dependency SDKs share one prefix so their libraries resolve relative to each other.
        assert backend._sdk_paths() == [str(backend.sdk_directory)]
        assert backend._sdk_installed("isaacsim_demo") and backend._sdk_installed("isaacsim_unused_schema")
        assert "Downloading native SDK" in "".join(messages)
        for name in artifacts:
            (tmp_path / f"{name}.tar.xz").unlink()
        assert await WheelBackend.from_workspace(destination).run("alpha", (), messages.append) == 0
    monkeypatch.setenv("CMAKE_PREFIX_PATH", str(tmp_path / "missing-sdk"))
    changed = WheelBackend.from_workspace(destination)
    assert not (await changed.check_ready("alpha")).ready
    assert await changed.prepare(messages.append, "alpha") != 0
    assert changed.environment == backend.environment
    assert changed.state["ready"] is False
    assert not (await WheelBackend.from_workspace(destination).check_ready("alpha")).ready
    from isaacsim_cli.main import _run_command

    extra_prefix = tmp_path / "extra-sdk"
    extra_prefix.mkdir()
    assert await _run_command(changed, "run", "alpha", sdk_prefixes=[extra_prefix, sdk]) == 0
    assert changed.sdk_prefixes == [str(extra_prefix), str(sdk)]
    assert WheelBackend.from_workspace(destination).state["sdk_prefixes"] == [
        str(extra_prefix),
        str(sdk),
    ]
    assert changed.environment == backend.environment
    assert os.environ["CMAKE_PREFIX_PATH"] == str(tmp_path / "missing-sdk")
    from isaacsim_cli.core.dependencies import _dependency_build_command

    recovery = _dependency_build_command(changed._request("test", ("alpha",)), "installed", ())
    assert recovery[1:4] == ["build", "--workspace", str(destination)]
    result = subprocess.run(
        [sys.executable, str(Path(__file__).resolve().parents[1] / "_run.py"), *recovery[1:]],
        capture_output=True,
        text=True,
        timeout=120,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    recovered = WheelBackend.from_workspace(destination)
    assert recovered.release == changed.release
    assert recovered.config == changed.config == "Release"
    assert recovered.overrides == changed.overrides
    assert recovered.state["sdk_prefixes"] == [str(extra_prefix), str(sdk)]
    assert recovered.environment == changed.environment


@pytest.mark.parametrize("with_checksum", [False, True])
async def test_sdk_installs_into_shared_prefix(release: tuple[Path, Path], tmp_path: Path, with_checksum: bool) -> None:
    """Install SDKs into one prefix so native libraries find their dependency SDKs relative to themselves.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        with_checksum: Include the publisher's checksum in the download metadata.
    """
    _, release_path = release
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, [])
    backend = WheelBackend.from_workspace(destination)
    manifest = tmp_path / "sdk/share/isaacsim/packages/isaacsim_demo/package.json"
    manifest.parent.mkdir(parents=True)
    manifest.write_text(json.dumps({"name": "isaacsim_demo", "version": backend.version, "complete": True}))
    archive_path = tmp_path / "sdk.tar.xz"
    with tarfile.open(archive_path, "w:xz") as archive:
        archive.add(tmp_path / "sdk/share", arcname="share")
    artifact = {"url": archive_path.as_uri()}
    if with_checksum:
        artifact["sha256"] = hashlib.sha256(archive_path.read_bytes()).hexdigest()
    backend._install_sdk("isaacsim_demo", artifact)
    assert backend._sdk_installed("isaacsim_demo")
    assert not (backend.sdk_directory / "isaacsim_demo").exists()


@pytest.mark.parametrize(
    "fault",
    ["checksum", "checksum_format", "version", "incomplete", "path", "download", "members", "expanded", "manifest"],
)
async def test_failed_sdk_download_leaves_no_installed_prefix(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch, fault: str
) -> None:
    """Reject corrupt or unsafe SDKs without caching a partial installation.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Override resource limits with small values for ordinary test files.
        fault: Injected failure mode.
    """
    _, release_path = release
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, [])
    backend = WheelBackend.from_workspace(destination)
    prefix = tmp_path / "sdk"
    manifest = prefix / "share/isaacsim/packages/isaacsim_demo/package.json"
    manifest.parent.mkdir(parents=True)
    manifest.write_text(
        json.dumps(
            {
                "name": "isaacsim_demo",
                "version": "wrong" if fault == "version" else backend.version,
                "complete": fault != "incomplete",
            }
        )
    )
    archive_path = tmp_path / "sdk.tar.xz"
    with tarfile.open(archive_path, "w:xz") as archive:
        archive.add(prefix / "share", arcname="share")
        if fault == "path":
            archive.addfile(tarfile.TarInfo("../../escape"))
    artifact = {"url": archive_path.as_uri()}
    if fault == "checksum":
        artifact["sha256"] = "0" * 64
    elif fault == "checksum_format":
        artifact["sha256"] = "invalid"
    limits = {
        "download": ("_SDK_MAX_DOWNLOAD_BYTES", archive_path.stat().st_size - 1),
        "members": ("_SDK_MAX_MEMBERS", 1),
        "expanded": ("_SDK_MAX_EXPANDED_BYTES", manifest.stat().st_size - 1),
        "manifest": ("_SDK_MAX_MANIFEST_BYTES", manifest.stat().st_size - 1),
    }
    if fault in limits:
        constant, value = limits[fault]
        monkeypatch.setattr(wheels, constant, value)
    reason = {
        "checksum": "checksum mismatch",
        "checksum_format": "Invalid SDK SHA-256",
        "version": "manifest does not match",
        "incomplete": "manifest does not match",
        "download": "download exceeds its size limit",
        "members": "exceeds its member count or expanded size limit",
        "expanded": "exceeds its member count or expanded size limit",
        "manifest": "invalid or duplicate manifest",
    }.get(fault, "Cannot install native SDK")
    with pytest.raises(BackendError, match=reason):
        backend._install_sdk("isaacsim_demo", artifact)
    assert not backend._sdk_installed("isaacsim_demo")
    assert not list(backend.sdk_directory.iterdir())
    assert not (tmp_path / "escape").exists()


@pytest.mark.parametrize("worker_fails", [False, True])
async def test_cancelled_sdk_download_keeps_workspace_locked_until_worker_stops(
    release: tuple[Path, Path],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    worker_fails: bool,
) -> None:
    """A cancelled preparation must join its SDK worker before releasing the workspace lock.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        worker_fails: Whether the worker raises after cancellation.
    """
    _, release_path = release
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, [])
    backend = WheelBackend.from_workspace(destination)
    backend.release["sdks"] = {backend.platform_tag: {"isaacsim_demo": {"url": "file:///unused"}}}
    requirements = {"modules": [{"name": "isaacsim_demo", "surfaces": ["native_sdk"]}]}
    started = asyncio.Event()
    release_worker = threading.Event()
    loop = asyncio.get_running_loop()

    def install(name: str, artifact: dict) -> None:
        loop.call_soon_threadsafe(started.set)
        release_worker.wait(5)
        if worker_fails:
            raise RuntimeError("Worker failed after cancellation")

    monkeypatch.setattr(backend, "_install_sdk", install)

    async def prepare() -> None:
        with backend.operation():
            await backend._prepare_sdks(requirements, lambda text: None)

    task = asyncio.create_task(prepare())
    try:
        await asyncio.wait_for(started.wait(), 5)
        task.cancel()
        await asyncio.sleep(0)
        assert not task.done()
        with pytest.raises(BackendError, match="busy"):
            with WheelBackend.from_workspace(destination).operation():
                pass
        task.cancel()
        await asyncio.sleep(0)
        assert not task.done()
        with pytest.raises(BackendError, match="busy"):
            with WheelBackend.from_workspace(destination).operation():
                pass
    finally:
        release_worker.set()
    with pytest.raises(asyncio.CancelledError):
        await task
    with WheelBackend.from_workspace(destination).operation():
        pass


@pytest.mark.parametrize("mode", ["selected", "local"])
async def test_real_wheels_sources_and_in_place_union(
    release: tuple[Path, Path],
    wheel_index: Any,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    mode: str,
) -> None:
    """Check real wheels sources and in place union.

    Args:
        release: Published release fixture.
        wheel_index: Offline wheel index fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        mode: Execution mode.
    """
    if sys.version_info[:2] != (3, 12) and not shutil.which("python3.12"):
        pytest.skip("Published wheels require Python 3.12")
    source, release_path = release
    if mode == "selected":
        extra_index = tmp_path / "extra-index"
        extra_index.mkdir()
        shutil.move(wheel_index[0] / "packaging", extra_index / "packaging")
        catalog = json.loads(release_path.read_text())
        catalog["extra_index_urls"] = [extra_index.as_uri()]
        workspace.write_json(release_path, catalog)
    destination = tmp_path / "workspace"
    if mode == "local":
        await create_workspace(release_path.as_uri(), destination, local=source)
        shutil.rmtree(source / "source/libraries/demo")
    elif mode == "selected":
        await create_workspace(release_path.as_uri(), destination, ["alpha", "beta"])

    def reopen() -> WheelBackend:
        return WheelBackend.from_workspace(destination)

    backend, output = reopen(), []
    assert "alpha" in {item.id for item in (await backend.discover()).examples}
    assert not (await backend.check_ready("alpha")).ready
    run_command = backend._stream_command

    async def observe_bootstrap(command: list[str], emit: Callable[[str], None]) -> int:
        creation = len(command) > 3 and "venv.create(" in command[3]
        if creation:
            command = list(command)
            command[3] = (
                "import venv; seed = venv.EnvBuilder._setup_pip; "
                "venv.EnvBuilder._setup_pip = lambda builder, context: "
                "(print('CLI_TEST_PIP_SEEDED', flush=True), seed(builder, context))[-1]; " + command[3]
            )
        code = await run_command(command, emit)
        if creation and code == 0:
            prefix = backend.environment / "venv"
            assert (prefix / "pyvenv.cfg").is_file()
            python_prefix = subprocess.check_output(
                [backend.python, "-I", "-c", "import sys; print(sys.prefix)"], text=True
            )
            assert Path(python_prefix.strip()).resolve() == prefix.resolve()
        return code

    monkeypatch.setattr(backend, "_stream_command", observe_bootstrap)
    if mode == "local":
        stream = backend._stream_command

        async def interrupt_bootstrap(command: str, emit: Callable[[str], None]) -> int:
            subprocess.run(
                [
                    backend.bootstrap_python,
                    "-I",
                    "-c",
                    "import sys, venv; venv.create(sys.argv[1], with_pip=False)",
                    str(backend.environment / "venv"),
                ],
                check=True,
            )
            raise asyncio.CancelledError

        monkeypatch.setattr(backend, "_stream_command", interrupt_bootstrap)
        with pytest.raises(asyncio.CancelledError):
            await backend.prepare(output.append, "alpha")
        assert Path(backend.python).is_file()
        assert backend.state["ready"] is False
        monkeypatch.setattr(backend, "_stream_command", stream)
    assert await backend.prepare(output.append, "alpha") == 0, "".join(output)
    assert "".join(output).count("CLI_TEST_PIP_SEEDED") == 1
    assert await backend.run("alpha", (), output.append) == 0, "".join(output)
    if mode == "local":
        (backend.environment / "venv/pyvenv.cfg").unlink()
        workspace.write_json(backend.active_path, {**backend.state, "ready": False})
        assert await backend.prepare(output.append, "alpha") == 0, "".join(output)
        assert "".join(output).count("CLI_TEST_PIP_SEEDED") == 1
    environment = backend.environment
    timestamp = backend.active_path.stat().st_mtime_ns
    assert await reopen().run("alpha", (), output.append) == 0
    assert backend.active_path.stat().st_mtime_ns == timestamp
    if mode == "selected":
        assert await backend.prepare(output.append, "beta") != 0
        assert backend.state["ready"] is False
        assert set(backend.state["examples"]) == {"alpha", "beta"}
        assert list(environment.parent.iterdir()) == [environment]
        with pytest.raises(BackendError, match="need preparation"):
            await reopen().run("alpha", (), output.append)
        # The release stays exact; pip may reuse compatible external packages.
        index = wheel_index[0] / "isaacsim-demo/index.html"
        original = index.read_text()
        wheel_index[1]("isaacsim-demo", "7.0.0.dev123+other", {"demo/__init__.py": b"VALUE = 99\n"})
        index.write_text(original + index.read_text())
        packaging_version = packaging.__version__
        next_major = int(packaging_version.split(".")[0]) + 1
        wheel_index[1]("packaging", f"{packaging_version}+other", {})
        wheel_index[1]("extra", "2.0", {"extra/__init__.py": b""}, requires=[f"packaging>=20,<{next_major}"])
        assert await backend.prepare(output.append, "beta") == 0, "".join(output)
        assert set(reopen().state["examples"]) == {"alpha", "beta"}
        versions = read_installed_versions(reopen())
        assert versions["extra"] == "2.0"
        assert versions["packaging"] == packaging_version
        assert reopen().environment == environment
        assert await reopen().run("beta", (), output.append) == 0
    script = backend.root / "source/examples/libraries/alpha/main.py"
    script.write_text('print("LIVE EDIT")\n')
    assert await backend.execute("build", "alpha", output.append) == 0
    assert await backend.run("alpha", (), output.append) == 0
    assert "LIVE EDIT" in "".join(output) and "VALUE 42" in "".join(output)
    if mode == "local":
        assert backend.environment.is_relative_to(destination / ".isaacsim")
        assert not (backend.root / ".isaacsim").exists()


def test_feature_bearing_release_uses_schema_three(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Publish schema 3, which older CLIs reject, and reject older release schemas.

    Args:
        release: Published release fixture.
        tmp_path: Temporary release directory.
    """
    source, release_path = release
    legacy = json.loads(release_path.read_text())
    assert legacy["schema_version"] == 3
    legacy["schema_version"] = 2
    with pytest.raises(BackendError, match="schema 3"):
        validate_release(legacy)
    metadata = source / "source/libraries/demo/pyproject.toml"
    metadata.write_text(metadata.read_text() + "\n[project.optional-dependencies]\nopengl = []\n")
    git(source, "add", ".")
    git(source, "commit", "--quiet", "-m", "Declare optional rendering capability")
    document = package_next_examples.package(
        source,
        tmp_path / "feature-release",
        repository=source.as_uri(),
        version=legacy["version"],
        index_url=legacy["index_url"],
        usd_variants=legacy["usd_variants"],
        platforms=legacy["platforms"],
    )
    assert document["schema_version"] == 3
    assert validate_release(document)["schema_version"] == 3
    destination = tmp_path / "feature-workspace"
    asyncio.run(create_workspace((tmp_path / "feature-release/release.json").as_uri(), destination, []))
    assert WheelBackend.from_workspace(destination).release["schema_version"] == 3


@pytest.mark.parametrize("declared", [False, True])
def test_source_only_release_checks_extras_in_reused_catalog(
    release: tuple[Path, Path], tmp_path: Path, declared: bool
) -> None:
    """Reject a source update that requests features absent from the reused wheel metadata.

    Args:
        release: Existing release without renderer extras.
        tmp_path: Temporary release directory.
        declared: Whether the reused catalog provides the feature requested by the new source.
    """
    source, release_path = release
    manifest = source / "source/examples/libraries/alpha/isaacsim.toml"
    manifest.write_text(manifest.read_text().replace('surfaces=["python"]', 'surfaces=["python"],extras=["lite-gl"]'))
    git(source, "add", ".")
    git(source, "commit", "--quiet", "-m", "Request optional rendering capability")
    catalog = json.loads(release_path.read_text())
    if declared:
        catalog["packages"]["isaacsim-demo"]["optional_dependencies"] = {"lite-gl": []}
        release_path.write_text(json.dumps(catalog))
    output = tmp_path / "source-only-release"
    if declared:
        result = package_next_examples.package(source, output, repository=source.as_uri(), sdk_catalog=release_path)
        assert result["schema_version"] == 3
        assert result["packages"] == catalog["packages"]
    else:
        with pytest.raises(ValueError, match="Example alpha requests undeclared extras for isaacsim-demo: lite-gl"):
            package_next_examples.package(source, output, repository=source.as_uri(), sdk_catalog=release_path)
        assert not output.exists()


@pytest.mark.parametrize("prepared", [False, True])
async def test_undeclared_extra_returns_failed_readiness(
    release: tuple[Path, Path], tmp_path: Path, prepared: bool
) -> None:
    """Report a manifest typo without letting dependency resolution escape the readiness check.

    Args:
        release: Published release fixture.
        tmp_path: Temporary workspace directory.
        prepared: Whether the workspace already has a saved prepared selection.
    """
    source, release_path = release
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, local=source)
    backend = WheelBackend.from_workspace(destination)
    if prepared:
        backend.storage.mkdir(parents=True, exist_ok=True)
        backend._activate(
            {
                "schema_version": 1,
                "environment": "0" * 32,
                "examples": ["alpha"],
                "ready": True,
                "sdk_prefixes": backend._sdk_paths(),
                "python_overrides": {},
                "allow_incompatible_dependencies": False,
            }
        )
    manifest = source / "source/examples/libraries/alpha/isaacsim.toml"
    manifest.write_text(manifest.read_text().replace('surfaces=["python"]', 'surfaces=["python"],extras=["typo"]'))

    for _ in range(2):
        readiness = await backend.check_ready("alpha")
        assert not readiness.ready and not readiness.can_prepare
        assert readiness.message == "Package isaacsim-demo does not declare extras: typo."


async def test_renderer_extras_install_and_reprepare_without_changing_package_version(
    release: tuple[Path, Path], wheel_index: Any, tmp_path: Path
) -> None:
    """Keep an OpenGL environment lean and install RTX when the selected extra changes.

    Args:
        release: Published release fixture.
        wheel_index: Offline wheel index fixture.
        tmp_path: Temporary workspace directory.
    """
    source, release_path = release
    _, write_wheel = wheel_index
    write_wheel("ovrtx", "1.0", {"ovrtx/__init__.py": b""})
    write_wheel(
        "isaacsim-demo",
        "7.0.0.dev123",
        {
            "demo/__init__.py": b"VALUE = 42\n",
            "share/isaacsim/packages/isaacsim_demo/package.json": b'{"python_imports":["demo"]}',
        },
        requires=('ovrtx==1.0; extra == "full-rtx"',),
        extras=("lite-gl", "full-rtx"),
    )
    catalog = json.loads(release_path.read_text())
    catalog["packages"]["isaacsim-demo"]["optional_dependencies"] = {"lite-gl": [], "full-rtx": []}
    workspace.write_json(release_path, catalog)
    manifest = source / "source/examples/libraries/alpha/isaacsim.toml"
    manifest.write_text(manifest.read_text().replace('surfaces=["python"]', 'surfaces=["python"],extras=["lite-gl"]'))
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, local=source)
    backend, output = WheelBackend.from_workspace(destination), []
    assert await backend.prepare(output.append, "alpha") == 0, "".join(output)
    assert "ovrtx" not in read_installed_versions(backend)
    assert backend.state["package_extras"] == {"isaacsim-demo": ["lite-gl"]}
    manifest.write_text(manifest.read_text().replace('extras=["lite-gl"]', 'extras=["full-rtx"]'))
    readiness = await backend.check_ready("alpha")
    assert not readiness.ready and readiness.can_prepare
    assert "extras changed" in readiness.message
    assert await backend.prepare(output.append, "alpha") == 0, "".join(output)
    assert read_installed_versions(backend)["ovrtx"] == "1.0"
    assert (await backend.check_ready("alpha")).ready
    subprocess.run(backend._pip("uninstall", "--yes", "ovrtx"), check=True, capture_output=True)
    reopened = WheelBackend.from_workspace(destination)
    assert not (await reopened.check_ready("alpha")).ready


@pytest.mark.parametrize("mode", ["local", "selected"])
async def test_transitive_overrides_reuse_environment_and_require_explicit_force(
    release: tuple[Path, Path],
    wheel_index: Any,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    mode: str,
) -> None:
    """Resolve normally, force only named replacements, and retry in the same environment.

    Args:
        release: Published release fixture.
        wheel_index: Offline wheel index fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        mode: Execution mode.
    """
    source, release_path = release
    index, write_wheel = wheel_index
    write_wheel("engine", "1.0", {"engine/__init__.py": b"VALUE = 1\n"})
    write_wheel(
        "isaacsim-demo",
        "7.0.0.dev123",
        {
            "demo/__init__.py": b"import engine\nVALUE = engine.VALUE\n",
            "share/isaacsim/packages/isaacsim_demo/package.json": b'{"python_imports":["demo"]}',
        },
        requires=["engine<3"],
    )
    write_wheel("extra", "2.0", {"extra/__init__.py": b""})
    destination = tmp_path / "workspace"
    if mode == "local":
        await create_workspace(release_path.as_uri(), destination, local=source)
    else:
        await create_workspace(release_path.as_uri(), destination, ["alpha", "beta"])
    backend, output = WheelBackend.from_workspace(destination), []
    assert backend.worker == REPOSITORY / "source/cli/core/_worker.py"
    backend.storage.mkdir(parents=True, exist_ok=True)
    workspace.write_json(backend.active_path, {"schema_version": 0, "environment": "a" * 32})
    backend = WheelBackend.from_workspace(destination)
    assert backend.state is None
    assert await backend.prepare(output.append, "alpha") == 0, "".join(output)
    assert backend.state["ready"]
    assert backend.state["environment"] != "a" * 32
    environment = backend.environment
    first_link = (index / "engine/index.html").read_text()
    write_wheel("support", "2.0", {"support/__init__.py": b""})
    write_wheel(
        "engine",
        "2.0",
        {"engine/__init__.py": b"VALUE = 2\n"},
        requires=["support==2.0"],
    )
    links = first_link + (index / "engine/index.html").read_text()
    write_wheel("engine", "3.0", {"engine/__init__.py": b"VALUE = 3\n"})
    (index / "engine/index.html").write_text(links + (index / "engine/index.html").read_text())
    backend.overrides = ("engine==2.0",)
    assert await backend.prepare(output.append, "alpha") == 0, "".join(output)
    versions = read_installed_versions(backend)
    assert versions["engine"] == "2.0"
    assert versions["support"] == "2.0"
    backend.overrides = ("engine==3.0",)
    assert await backend.prepare(output.append, "alpha") != 0
    assert backend.state["ready"] is False

    commands, stream = [], backend._stream_command

    async def record(command: str, emit: Callable[[str], None]) -> int:
        commands.append(command)
        return await stream(command, emit)

    monkeypatch.setattr(backend, "_stream_command", record)
    backend.allow_incompatible = True
    assert await backend.prepare(output.append, "alpha") == 0, "".join(output)
    assert sum(command[-1:] == ["check"] for command in commands) == 1
    assert "Continuing despite dependency conflicts" in "".join(output)
    assert read_installed_versions(backend)["engine"] == "3.0"
    assert not (await WheelBackend.from_workspace(destination).check_ready("alpha")).ready

    # A previously forced pin must not constrain the next compatible baseline.
    commands.clear()
    assert await backend.prepare(output.append, "beta") == 0, "".join(output)
    assert sum(command[-1:] == ["check"] for command in commands) == 1
    assert set(backend.state["examples"]) == {"alpha", "beta"}
    assert read_installed_versions(backend)["engine"] == "3.0"
    assert backend.environment == environment
    assert list(environment.parent.iterdir()) == [environment]

    backend.overrides = ()
    backend.allow_incompatible = False
    assert await backend.prepare(output.append, "alpha") == 0, "".join(output)
    assert read_installed_versions(backend)["engine"] == "2.0"
    assert (await WheelBackend.from_workspace(destination).check_ready("alpha")).ready


@pytest.mark.parametrize("version", ["1.0", "1.0a1"])
async def test_same_version_local_override_replaces_files_and_failed_probe_stays_unready(
    release: tuple[Path, Path], wheel_index: Any, tmp_path: Path, version: str
) -> None:
    """Stable and prerelease local wheels validate and replace obsolete modules in place.

    Args:
        release: Published release fixture.
        wheel_index: Offline wheel index fixture.
        tmp_path: Temporary test directory.
        version: Local wheel version.
    """
    source, release_path = release
    index, write_wheel = wheel_index
    write_wheel(
        "engine",
        version,
        {"engine/__init__.py": b"VALUE = 1\n", "engine/obsolete.py": b""},
    )
    wheel = index / f"engine/engine-{version}-py3-none-any.whl"
    write_wheel(
        "isaacsim-demo",
        "7.0.0.dev123",
        {
            "demo/__init__.py": b"import engine\nVALUE = engine.VALUE\n",
            "share/isaacsim/packages/isaacsim_demo/package.json": b'{"python_imports":["demo"]}',
        },
        requires=["engine<2"],
    )
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, local=source)
    backend, output = WheelBackend.from_workspace(destination), []
    backend.overrides = (f"engine @ {wheel.as_uri()}",)
    orphan = backend.storage / "envs" / "orphan"
    orphan.mkdir(parents=True)
    assert await backend.prepare(output.append, "alpha") == 0, "".join(output)
    assert not orphan.exists()
    assert backend.environment.is_dir()
    orphan.mkdir()
    assert await backend.prepare(output.append, "alpha") == 0, "".join(output)
    assert not orphan.exists()
    assert read_installed_versions(backend)["packaging"] == packaging.__version__
    environment = backend.environment
    stale = backend.build_root / "stale/CMakeCache.txt"
    stale.parent.mkdir(parents=True)
    stale.write_text("old SDK path")
    write_wheel("engine", version, {"engine/__init__.py": b"VALUE = 2\n"})
    assert not (await backend.check_ready("alpha")).ready
    assert await backend.prepare(output.append, "alpha") == 0, "".join(output)
    assert backend.environment == environment
    assert not stale.exists()
    assert await backend.run("alpha", (), output.append) == 0
    assert "VALUE 2" in "".join(output)
    subprocess.run(
        [
            backend.python,
            "-I",
            "-c",
            "import importlib.util; assert importlib.util.find_spec('engine.obsolete') is None",
        ],
        check=True,
    )

    write_wheel(
        "engine",
        version,
        {"engine/__init__.py": b"raise RuntimeError('broken override')\n"},
    )
    orphan.mkdir()
    assert await backend.prepare(output.append, "alpha") != 0
    assert orphan.is_dir()
    assert backend.state["ready"] is False
    reopened = WheelBackend.from_workspace(destination)
    reopened.overrides = backend.overrides
    assert not (await reopened.check_ready("alpha")).ready
    assert reopened.environment == environment
    assert set(environment.parent.iterdir()) == {environment, orphan}
    write_wheel("engine", version, {"engine/__init__.py": b"VALUE = 3\n"})
    assert await reopened.prepare(output.append, "alpha") == 0, "".join(output)
    assert not orphan.exists()
    assert reopened.environment == environment
    assert await reopened.run("alpha", (), output.append) == 0
    assert "VALUE 3" in "".join(output)


@pytest.mark.parametrize(
    "fault",
    [
        "empty-inventory",
        "missing-file",
        "escape",
        "changed-release",
        "copy",
        "manifest",
    ],
)
async def test_download_fault_preserves_existing_workspace(
    release: tuple[Path, Path],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    fault: str,
) -> None:
    """Check download fault preserves existing workspace.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        fault: Injected failure mode.
    """
    _, path = release
    destination = tmp_path / "workspace"
    await create_workspace(path.as_uri(), destination, ["alpha"])
    document = json.loads(path.read_text())
    if fault == "empty-inventory":
        document["common_files"] = []
        path.write_text(json.dumps(document))
    elif fault in {"escape", "missing-file"}:
        next(item for item in document["examples"] if item["id"] == "beta")["files"].append(
            "../escape" if fault == "escape" else "source/examples/absent"
        )
        path.write_text(json.dumps(document))
        workspace.write_json(destination / "release.json", document)
    elif fault == "changed-release":
        document["version"] = "7.0.0.dev124"
        path.write_text(json.dumps(document))
    elif fault == "copy":
        copy = workspace.shutil.copy2

        def fail_second_file(source: Path, target: Path) -> None:
            if target.name == "isaacsim.toml" and target.is_relative_to(destination):
                raise OSError("disk full")
            return copy(source, target)

        monkeypatch.setattr(workspace.shutil, "copy2", fail_second_file)
    else:
        monkeypatch.setattr(
            workspace,
            "write_json",
            lambda *args: (_ for _ in ()).throw(OSError("disk full")),
        )
    original = {p.relative_to(destination): p.read_bytes() for p in destination.rglob("*") if p.is_file()}
    with pytest.raises((BackendError, OSError)):
        await create_workspace(path.as_uri(), destination, ["beta"])
    assert original == {p.relative_to(destination): p.read_bytes() for p in destination.rglob("*") if p.is_file()}


async def test_local_sources_lock_and_cancel_preserve_destination(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Check local sources lock and cancel preserve destination.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    source, path = release
    destination = tmp_path / "workspace"
    await create_workspace(path.as_uri(), destination, local=source)
    with (
        workspace.workspace_lock(destination),
        pytest.raises(BackendError, match="busy"),
    ):
        await WheelBackend.from_workspace(destination).discover()
    with pytest.raises(BackendError):
        await create_workspace(path.as_uri(), destination, ["alpha"])
    manifest = source / "source/examples/libraries/unused/isaacsim.toml"
    manifest.write_text(manifest.read_text().replace('surfaces=["python"]', 'surfaces=["native_sdk"]'))
    readiness = await WheelBackend.from_workspace(destination).check_ready("unused")
    assert not readiness.ready and not readiness.can_prepare

    async def cancel(*args: Any, **kwargs: Any) -> None:
        raise asyncio.CancelledError

    monkeypatch.setattr(workspace, "fetch_git", cancel)
    empty = tmp_path / "empty"
    empty.mkdir()
    with pytest.raises(asyncio.CancelledError):
        await create_workspace(path.as_uri(), empty, ["alpha"])
    assert empty.is_dir() and not list(empty.iterdir())


@pytest.mark.parametrize("fault", ["missing-commit", "missing-file", "lfs", "no-filter"])
async def test_git_acquisition_faults_are_backend_errors(
    release: tuple[Path, Path],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    fault: str,
) -> None:
    """Reject absent commits and files, LFS pointers, and servers without partial clone.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        fault: Injected failure mode.
    """
    source, _ = release
    monkeypatch.setenv("GIT_CONFIG_GLOBAL", os.devnull)
    git(source, "init", "--quiet", "--initial-branch=main", "--template=")
    git(source, "config", "uploadpack.allowFilter", "false" if fault == "no-filter" else "true")
    asset = source / "source/examples/asset"
    asset.write_text("version https://git-lfs.github.com/spec/v1\n" if fault == "lfs" else "data\n")
    git(source, "add", ".")
    git(source, "commit", "--quiet", "-m", "Fixture")
    commit = "0" * 40 if fault == "missing-commit" else git(source, "rev-parse", "HEAD").strip()
    paths = ["source/examples/absent" if fault == "missing-file" else "source/examples/asset"]
    with pytest.raises(BackendError):
        await fetch_git(str(source), commit, tmp_path / "checkout", paths=paths)


def test_staging_directory_removes_read_only_entries(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Check staging cleanup removes read-only files and directories, and entries that vanish while it runs.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    unlink = os.unlink

    def vanish(path: str, *args: Any, **kwargs: Any) -> None:
        # A lingering process removes its temporary file just before cleanup does.
        unlink(path, *args, **kwargs)
        if str(path).endswith("tmp_pack"):
            raise FileNotFoundError(path)

    with process.staging_directory(".isaacsim-source-", tmp_path) as temporary:
        pack = Path(temporary) / "objects/pack.pack"
        pack.parent.mkdir()
        pack.write_bytes(b"pack")
        pack.chmod(0o444)
        (pack.parent / "tmp_pack").write_bytes(b"partial")
        locked = Path(temporary) / "locked"
        locked.mkdir()
        (locked / "file").write_bytes(b"file")
        locked.chmod(0o500)
        monkeypatch.setattr(os, "unlink", vanish)
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize(
    "error",
    [
        PermissionError(13, "The process cannot access the file because it is being used by another process"),
        OSError(39, "The directory is not empty"),
        RecursionError(),
    ],
)
@pytest.mark.parametrize(("windows", "failures", "removed"), [(True, 2, True), (True, 1000, False), (False, 1, False)])
def test_staging_directory_retries_held_files_on_windows(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    windows: bool,
    failures: int,
    removed: bool,
    error: BaseException,
) -> None:
    """Check staging cleanup waits for killed processes to release files only on Windows, and only for a bounded time.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        windows: Whether cleanup runs on Windows.
        failures: Number of removal attempts that find a file still held open.
        removed: Whether cleanup succeeds.
        error: Error a removal attempt raises while a file is held.
    """
    attempts: list[str] = []
    rmtree = shutil.rmtree

    def held(path: str, *args: Any, **kwargs: Any) -> None:
        attempts.append(path)
        if len(attempts) <= failures:
            raise error
        rmtree(path, *args, **kwargs)

    monkeypatch.setattr(shutil, "rmtree", held)
    monkeypatch.setattr(process, "_REMOVAL_RETRY_SECONDS", 0.5)
    monkeypatch.setattr(process, "_WINDOWS", windows)
    if removed:
        with process.staging_directory(".isaacsim-source-", tmp_path):
            pass
        assert len(attempts) == failures + 1
        assert not list(tmp_path.iterdir())
    else:
        with pytest.raises(type(error)):
            with process.staging_directory(".isaacsim-source-", tmp_path):
                pass
        if windows:
            assert len(attempts) > 2
        else:
            # Removal errors are not transient elsewhere.
            assert len(attempts) == 1
        assert list(tmp_path.iterdir())


def test_schema_wheel_selection_requires_exact_usd_build(tmp_path: Path) -> None:
    """Check schema wheel selection requires exact usd build.

    Args:
        tmp_path: Temporary test directory.
    """
    project = tmp_path / "isaacsim-demo-schema"
    project.mkdir()
    wheels = [f"isaacsim_demo_schema-7.0.0-1usd{usd}-py3-none-any.whl" for usd in (2505, 2511)]
    (project / "index.html").write_text("\n".join(f'<a href="{wheel}">{wheel}</a>' for wheel in wheels))
    assert _schema_url(tmp_path.as_uri(), project.name, "7.0.0", "1usd2505") == (project / wheels[0]).as_uri()
    with pytest.raises(BackendError, match="found 0"):
        _schema_url(tmp_path.as_uri(), project.name, "7.0.0", "1usd2605")
    (project / "index.html").write_text(f'<a href="http://wheels.invalid/{wheels[0]}">wheel</a>')
    with pytest.raises(BackendError):
        _schema_url(tmp_path.as_uri(), project.name, "7.0.0", "1usd2505")


def test_artifact_download_uses_only_explicit_host_credentials(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Use netrc for the selected HTTPS host and omit authorization on redirects."""
    from urllib.request import HTTPRedirectHandler

    credentials = tmp_path / "netrc"
    credentials.write_text(
        "machine packages.example login user password fixture\ndefault login other password fixture\n"
    )
    monkeypatch.setenv("NETRC", str(credentials))
    monkeypatch.setattr(wheels, "urlopen", lambda request, timeout: request)

    request = wheels._open_artifact("https://packages.example/sdk")
    assert request.get_header("Authorization") == "Basic dXNlcjpmaXh0dXJl"
    redirected = HTTPRedirectHandler().redirect_request(request, None, 302, "", {}, "https://downloads.example/sdk")
    assert redirected.get_header("Authorization") is None
    assert wheels._open_artifact("https://downloads.example/sdk").get_header("Authorization") is None


def test_artifact_download_reports_missing_explicit_credential_file(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Report a missing explicit file before making a download request."""
    monkeypatch.setenv("NETRC", str(tmp_path / "missing.netrc"))
    monkeypatch.setattr(wheels, "urlopen", lambda *_args, **_kwargs: pytest.fail("Unexpected download request"))

    with pytest.raises(BackendError, match="Cannot read the download credentials file"):
        wheels._open_artifact("https://packages.example/sdk")


def test_plaintext_sources_and_wheel_indexes_are_rejected(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Check plaintext sources and wheel indexes are rejected.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    source, path = release
    with pytest.raises(BackendError):
        _url("http://catalog.invalid/release.json")
    for repository in (
        "http://repository.invalid/repo.git",
        "git://repository.invalid/repo.git",
    ):
        with pytest.raises(BackendError):
            validate_repository(repository)
    catalog = json.loads(path.read_text())
    catalog["index_url"] = "http://wheels.invalid/simple"
    with pytest.raises(BackendError):
        validate_release(catalog)


@pytest.mark.parametrize(
    "spec,actual,valid,wheel_versions",
    [
        ("==1", "1.0", True, {}),
        ("==1.0", "1.0+cuda", True, {}),
        ("==1.0", "1.1", False, {}),
        ("==1.0+cuda", "1.0+other", False, {}),
        (" @ file:///demo-1-py3-none-any.whl", "1.0", True, {"demo": "1"}),
        (" @ file:///demo-1-py3-none-any.whl", "1.0+cuda", False, {"demo": "1"}),
    ],
)
def test_external_requirements_and_wheel_versions(
    spec: str, actual: str, valid: bool, wheel_versions: list[str]
) -> None:
    """Check external requirements and wheel versions.

    Args:
        spec: Requirement specification.
        actual: Installed package version.
        valid: Whether the requirement is valid.
        wheel_versions: Available wheel versions.
    """
    setup = f"import sys, importlib.metadata as m; sys.version_info=(3,12); m.version=lambda _: {actual!r}\n"
    result = subprocess.run(
        [
            sys.executable,
            "-I",
            "-c",
            setup + _PROBE,
            json.dumps(["7.0", "1usd2505", {}, ["demo" + spec], wheel_versions, False]),
        ],
        capture_output=True,
    )
    assert (result.returncode == 0) == valid


@pytest.mark.parametrize(
    "extras,actual,allow_incompatible,error",
    [
        (["lite-gl", "typo"], "1.0", False, "isaacsim-demo does not provide requested extras: typo"),
        (["full-rtx"], "2.0", False, 'Unsatisfied dependency: provider==1.0; extra == "full-rtx"'),
        (["lite-gl"], "2.0", False, None),
        (["full-rtx"], "1.0", False, None),
        (["full-rtx"], "2.0", True, None),
    ],
)
def test_probe_checks_selected_extra_dependencies(
    tmp_path: Path, extras: list[str], actual: str, allow_incompatible: bool, error: str | None
) -> None:
    """Validate declared extras and only the dependencies activated by the selection.

    Args:
        tmp_path: Temporary installed distribution metadata.
        extras: Requested rendering capabilities.
        actual: Installed provider version.
        allow_incompatible: Whether conflicting dependency versions are permitted.
        error: Expected diagnostic, or None for success.
    """
    distribution = tmp_path / "isaacsim_demo-7.0.dist-info"
    distribution.mkdir()
    (distribution / "METADATA").write_text(
        "Metadata-Version: 2.1\nName: isaacsim-demo\nVersion: 7.0\n"
        "Provides-Extra: lite-gl\nProvides-Extra: full-rtx\n"
        'Requires-Dist: provider==1.0; extra == "full-rtx"\n'
    )
    manifest = tmp_path / "share/isaacsim/packages/isaacsim_demo/package.json"
    manifest.parent.mkdir(parents=True)
    manifest.write_text('{"python_imports": []}')
    (distribution / "RECORD").write_text(f"{manifest.relative_to(tmp_path).as_posix()},,\n")
    provider = tmp_path / f"provider-{actual}.dist-info"
    provider.mkdir()
    (provider / "METADATA").write_text(f"Metadata-Version: 2.1\nName: provider\nVersion: {actual}\n")
    setup = f"import sys; sys.version_info=(3,12); sys.path.insert(0, {str(tmp_path)!r})\n"
    payload = ["7.0", "1usd2505", {"isaacsim-demo": extras}, [], {}, allow_incompatible]
    result = subprocess.run(
        [sys.executable, "-I", "-c", setup + _PROBE, json.dumps(payload)], capture_output=True, text=True
    )
    if error:
        assert result.returncode != 0
        assert result.stderr.splitlines()[-1] == "RuntimeError: " + error
    else:
        assert result.returncode == 0, result.stderr


async def test_selective_git_preserves_edits_and_saved_identity(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Check selective git preserves edits and saved identity.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    root, path = release
    catalog = json.loads(path.read_text())
    catalog["repository"] = str(root)
    path.write_text(json.dumps(catalog))
    commit = catalog["source_revision"]
    checkout = tmp_path / "sparse"
    selected = next(item["files"] for item in catalog["examples"] if item["id"] == "alpha")
    await fetch_git(root.as_uri(), commit, checkout, paths=selected)
    unused = git(root, "rev-parse", f"{commit}:source/examples/libraries/unused/isaacsim.toml")
    objects = git(checkout, "cat-file", "--batch-all-objects", "--batch-check=%(objectname)").splitlines()
    assert unused not in objects
    destination = tmp_path / "workspace"
    await create_workspace(path.as_uri(), destination, ["alpha"])
    edited = destination / "source/examples/libraries/alpha/main.py"
    edited.write_text("# Edited locally\n")
    helper = destination / "source/examples/README.md"
    helper.write_text("# Edited helper\n")
    (root / "source/examples/libraries/beta/main.py").write_text("# Later branch content\n")
    git(root, "add", ".")
    git(root, "commit", "--quiet", "-m", "Advance branch")
    path.unlink()
    await create_workspace(None, destination, ["beta"])
    assert edited.read_text() == "# Edited locally\n" and helper.read_text() == "# Edited helper\n"
    assert "VALUE" in (destination / "source/examples/libraries/beta/main.py").read_text()
    assert workspace.load_saved_release(destination)["source_revision"] == commit
    assert not (destination / ".git").exists()
    root.rename(root.with_name("unavailable-source"))
    assert {item.id for item in (await WheelBackend.from_workspace(destination).discover()).examples} == {
        "alpha",
        "beta",
        "unused",
    }


async def test_sparse_inventory_paths_are_literal(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Check sparse inventory paths are literal.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    root, _ = release
    selected = "source/examples/libraries/alpha/notes [x] #!.txt"
    (root / selected).write_text("Selected")
    (root / selected.replace("[x]", "x")).write_text("version https://git-lfs.github.com/spec/v1\n")
    git(root, "add", ".")
    git(root, "commit", "--quiet", "-m", "Literal names")
    destination = tmp_path / "literal"
    await fetch_git(root.as_uri(), git(root, "rev-parse", "HEAD"), destination, paths=[selected])
    assert (destination / selected).read_text() == "Selected"
    assert not (destination / selected.replace("[x]", "x")).exists()
    with pytest.raises(BackendError, match="LFS"):
        await fetch_git(
            root.as_uri(),
            git(root, "rev-parse", "HEAD"),
            tmp_path / "lfs",
            paths=[selected.replace("[x]", "x")],
        )


async def test_self_contained_application_files_are_fetchable(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Fetch an application's own files, but no unrelated repository-root files.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    root, _ = release
    selected = [
        "source/applications/apps/viewer/isaacsim.toml",
        "source/applications/apps/viewer/client/build.mjs",
    ]
    for relative in [*selected, "secrets.txt", "tools/bootstrap.py"]:
        (root / relative).parent.mkdir(parents=True, exist_ok=True)
        (root / relative).write_text("{}")
    git(root, "add", ".")
    git(root, "commit", "--quiet", "-m", "Self-contained application")
    commit = git(root, "rev-parse", "HEAD")
    await fetch_git(root.as_uri(), commit, tmp_path / "npm", paths=selected)
    assert all((tmp_path / "npm" / relative).read_text() == "{}" for relative in selected)
    for relative in ("secrets.txt", "tools/bootstrap.py"):
        destination = tmp_path / relative
        with pytest.raises(BackendError, match="Unsafe source path"):
            await fetch_git(root.as_uri(), commit, destination, paths=[relative])
        assert not destination.exists()


@pytest.mark.parametrize(
    "field", ["path", "build_adapter", "run_adapter", "module_requirements", "system_requirements"]
)
@pytest.mark.parametrize("mode", ["examples", "development"])
async def test_invalid_release_metadata_does_not_create_workspace(
    release: tuple[Path, Path], tmp_path: Path, field: str, mode: str
) -> None:
    """Reject old catalogs before creating any workspace or downloading sources.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        field: Current display field to remove.
        mode: Workspace creation entry point to exercise.
    """
    source, path = release
    document = json.loads(path.read_text())
    del document["examples"][0][field]
    path.write_text(json.dumps(document))
    saved = path.read_bytes()
    destination = tmp_path / "workspace"
    with pytest.raises(BackendError, match="Use a current release catalog"):
        if mode == "examples":
            await workspace.add_examples(destination, ["alpha"], release_url=path.as_uri())
        else:
            await workspace.init_development_workspace(destination, source_root=source, release_url=path.as_uri())
    assert not destination.exists()
    assert path.read_bytes() == saved


async def test_saved_old_release_reports_recovery_without_modifying_workspace(
    release: tuple[Path, Path], tmp_path: Path
) -> None:
    """Leave an old saved catalog and user files intact while explaining recovery.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    _, path = release
    destination = tmp_path / "workspace"
    await workspace.add_examples(destination, [], release_url=path.as_uri())
    marker = destination / "release.json"
    document = json.loads(marker.read_text())
    del document["examples"][0]["build_adapter"]
    marker.write_text(json.dumps(document))
    (destination / "notes.txt").write_text("Keep my notes")
    saved = {file: file.read_bytes() for file in destination.rglob("*") if file.is_file()}
    with pytest.raises(BackendError, match="Create a new workspace from a current release"):
        WheelBackend.from_workspace(destination)
    with pytest.raises(BackendError, match="Create a new workspace from a current release"):
        await workspace.add_examples(destination, ["alpha"])
    assert {file: file.read_bytes() for file in destination.rglob("*") if file.is_file()} == saved


def test_release_catalog_requires_series_steps(release: tuple[Path, Path]) -> None:
    """Keep published learning levels and reject old example-only series metadata.

    Args:
        release: Published release fixture.
    """
    _, path = release
    document = json.loads(path.read_text())
    document["series"] = [
        {
            "id": "course",
            "title": "Course",
            "summary": "Fixture",
            "examples": ["alpha"],
            "steps": [{"example": "alpha", "level": "beginner"}],
        }
    ]
    assert decode_release_catalog(document).series[0].steps[0].level == "beginner"
    del document["series"][0]["steps"]
    with pytest.raises(BackendError, match="Use a current release catalog"):
        validate_release(document)


def test_release_rejects_old_manifest_names(release: tuple[Path, Path]) -> None:
    """Reject catalogs whose examples still use example.toml.

    Args:
        release: Published release fixture.
    """
    document = json.loads(release[1].read_text())
    document["examples"][0]["files"] = ["source/examples/libraries/alpha/example.toml"]
    with pytest.raises(BackendError, match="predates isaacsim.toml"):
        validate_release(document)


def test_release_link_roots(release: tuple[Path, Path]) -> None:
    """Derive documentation and source roots only from validated HTTPS release metadata.

    Args:
        release: Published release fixture.
    """
    _, path = release
    document = json.loads(path.read_text())
    assert all("description" in example for example in document["examples"])
    for docs_url in ("http://docs.invalid", "https://docs.invalid/\x1b]8;;"):
        with pytest.raises(BackendError):
            validate_release({**document, "docs_url": docs_url})
    catalog = decode_release_catalog(
        {
            **document,
            "docs_url": "https://docs.invalid",
            "repository": "https://gitlab.invalid/group/repo.git",
            "source_revision": "abc",
        }
    )
    assert catalog.docs_url == "https://docs.invalid"
    assert catalog.source_url == "https://gitlab.invalid/group/repo/-/tree/abc/source/examples"
    github = decode_release_catalog({**document, "repository": "https://github.com/o/r", "source_revision": "abc"})
    assert github.source_url == "https://github.com/o/r/tree/abc/source/examples"
    assert decode_release_catalog({**document, "repository": "git@host:o/r.git"}).source_url == ""


def test_catalog_generation_uses_the_committed_runner(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Generate the catalog with the runner of the requested commit, not an edited runner in the checkout.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    root, published = release
    packager = root / "tools/github/ci/package_next_examples.py"
    packager.parent.mkdir(parents=True)
    shutil.copyfile(REPOSITORY / "tools/github/ci/package_next_examples.py", packager)
    shutil.copyfile(REPOSITORY / "source/cli/catalog_build.py", root / "source/cli/catalog_build.py")
    (root / "source/cli/core/catalog.py").write_text('raise RuntimeError("uncommitted runner")\n')
    generated = runpy.run_path(str(packager))["package"](
        root,
        tmp_path / "dirty",
        version="7.0.0.dev123",
        repository=root.as_uri(),
        index_url=(tmp_path / "index").as_uri(),
        usd_variants=["1usd2505"],
        platforms=["linux_x86_64", "linux_aarch64", "win_amd64"],
    )
    assert generated == json.loads(published.read_text())


async def test_catalog_generation_preserves_sdk_metadata_and_series(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Check catalog generation preserves sdk metadata and series.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    root, sdk = release
    sdk_document = json.loads(sdk.read_text())
    sdk_document["extra_index_urls"] = ["https://pypi.org/simple"]
    sdk_document["sdks"] = {
        "linux_x86_64": {
            "isaacsim_demo": {
                "url": "https://example.invalid/isaacsim_demo-sdk.tar.xz",
                "sha256": "a" * 64,
                "version": sdk_document["version"],
                "dependencies": {},
            }
        }
    }
    sdk.write_text(json.dumps(sdk_document))
    series = root / "source/examples/series/demo"
    series.mkdir(parents=True)
    for name in ("alpha", "beta"):
        shutil.move(root / f"source/examples/libraries/{name}", series / name)
    (series / "README.md").write_text("# Demo\n")
    (series / "series.toml").write_text(
        'id="demo"\ntitle="Demo"\nsummary="Demo"\nkind="sequence"\n'
        '[[step]]\nexample="alpha"\nlevel="beginner"\n[[step]]\nexample="beta"\nlevel="beginner"\n'
    )
    later = root / "source/libraries/later/pyproject.toml"
    later.parent.mkdir()
    later.write_text('[project]\nname="isaacsim-later"\n')
    unchanged = package_next_examples.package(
        root,
        tmp_path / "dirty",
        repository=root.as_uri(),
        sdk_catalog=sdk,
        sdk_base_url="https://example.invalid/sdk",
    )
    assert unchanged == json.loads(sdk.read_text())
    git(root, "add", ".")
    git(root, "commit", "--quiet", "-m", "Series and source-only library")
    output = tmp_path / "updated"
    updated = package_next_examples.package(root, output, repository=root.as_uri(), sdk_catalog=sdk)
    assert updated == package_next_examples.package(
        root, tmp_path / "repeated", repository=root.as_uri(), sdk_catalog=sdk
    )
    assert updated["packages"] == json.loads(sdk.read_text())["packages"]
    artifacts = tmp_path / "sdks.json"
    artifacts.write_text("{}")
    assert {**updated, "sdks": {}} == package_next_examples.package(
        root,
        tmp_path / "published",
        repository=root.as_uri(),
        sdk_catalog=sdk,
        sdk_artifacts=artifacts,
    )
    sdk_base_url = "https://example.invalid/artifactory/pypi-local/sdk/develop"
    unlinked = tmp_path / "unlinked.json"
    unlinked.write_text(
        json.dumps(
            {
                **{key: value for key, value in sdk_document.items() if key != "sdks"},
                "version": "7.0.0a2.dev53679+gl.1bc5d31",
            }
        )
    )
    linked = package_next_examples.package(
        root,
        tmp_path / "linked",
        repository=root.as_uri(),
        sdk_catalog=unlinked,
        sdk_base_url=sdk_base_url,
    )
    for platform, packages in linked["sdks"].items():
        for name, artifact in packages.items():
            filename = f"{name}-{linked['version']}-{platform}-sdk.tar.xz"
            expected_path = quote(f"{linked['version']}/{platform}/{filename}")
            assert artifact["url"] == f"{sdk_base_url}/{expected_path}"
    destination = tmp_path / "workspace"
    await create_workspace((output / "release.json").as_uri(), destination, ["alpha"])
    assert workspace.load_saved_release(destination)["sdks"] == sdk_document["sdks"]
    catalog = await WheelBackend.from_workspace(destination).discover()
    assert {item.id for item in catalog.examples} == {"alpha", "beta", "unused"}
    assert len(catalog.series[0].steps) == 2
    await create_workspace(None, destination, ["demo"])
    catalog = await WheelBackend.from_workspace(destination).discover()
    assert {item.id for item in catalog.examples} == {"alpha", "beta", "unused"}
    assert len(catalog.series[0].steps) == 2
    metadata = json.loads(sdk.read_text())
    metadata["packages"]["isaacsim-demo"]["dependencies"] = ["isaacsim-missing"]
    sdk.write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match="isaacsim-missing"):
        package_next_examples.package(
            root,
            tmp_path / "missing-dependency",
            repository=root.as_uri(),
            sdk_catalog=sdk,
        )
    metadata["python_version"] = "3.13"
    sdk.write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match="Python 3.12"):
        package_next_examples.package(root, tmp_path / "incompatible", repository=root.as_uri(), sdk_catalog=sdk)


def test_usd_variant_is_checked_by_shape(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Reject malformed USD variants in releases.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    source, path = release
    catalog = json.loads(path.read_text())
    for invalid in ([], ["bad"], "1usd2505"):
        catalog["usd_variants"] = invalid
        with pytest.raises(BackendError, match="USD variants"):
            validate_release(catalog)
    with pytest.raises(ValueError, match="USD variants"):
        package_next_examples.package(
            source,
            tmp_path / "out",
            version="1.0.0",
            repository=source.as_uri(),
            index_url="file:///index",
            usd_variants=["bad"],
            platforms=["linux_x86_64"],
        )


def test_release_titles_are_validated(release: tuple[Path, Path]) -> None:
    """Reject a release whose catalog rows lack a title instead of failing later with KeyError.

    Args:
        release: Published release fixture.
    """
    _, path = release
    catalog = json.loads(path.read_text())
    del catalog["examples"][0]["title"]
    with pytest.raises(BackendError, match="title"):
        validate_release(catalog)


def test_pip_config_file_is_opt_in(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Ignore pip configuration unless the caller names a file.

    Args:
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    backend = WheelBackend(tmp_path, workspace=tmp_path, release={"index_url": "file:///index"}, version="1.0.0")
    monkeypatch.delenv("ISAACSIM_PIP_CONFIG_FILE", raising=False)
    assert backend._environment()["PIP_CONFIG_FILE"] == os.devnull
    monkeypatch.setenv("ISAACSIM_PIP_CONFIG_FILE", "/etc/custom-pip.conf")
    assert backend._environment()["PIP_CONFIG_FILE"] == "/etc/custom-pip.conf"


async def test_validation_uses_the_named_timeout(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Bound published wheel validation by one generous constant.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
    """
    assert wheels._VALIDATE_TIMEOUT_SECONDS == 600
    _, catalog = release
    await create_workspace(catalog.as_uri(), tmp_path / "workspace", [])
    backend = WheelBackend.from_workspace(tmp_path / "workspace")

    async def stall(*args: Any, **kwargs: Any) -> int:
        await asyncio.sleep(60)
        return 0

    monkeypatch.setattr(wheels, "_VALIDATE_TIMEOUT_SECONDS", 0.01)
    monkeypatch.setattr(backend, "_stream_command", stall)
    requirements = {"python_packages": [], "modules": []}
    with pytest.raises(BackendError, match="timed out"):
        await backend._validate(requirements, {}, lambda text: None)


async def test_prepare_does_not_acquire_sources_again(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Leave source acquisition to the caller, which runs before the workspace lock is held.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    _, catalog = release
    await create_workspace(catalog.as_uri(), tmp_path / "workspace", [])
    backend = WheelBackend.from_workspace(tmp_path / "workspace")

    async def acquire(*args: Any, **kwargs: Any) -> None:
        pytest.fail("prepare must not acquire sources")

    async def requirements(*args: Any, **kwargs: Any) -> dict:
        raise BackendError("stop after acquisition point")

    backend.acquire, backend._requirements = acquire, requirements
    with pytest.raises(BackendError, match="stop after acquisition point"):
        await backend.prepare(lambda text: None, "alpha")


async def test_local_wheel_version_refreshes_before_preparation(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    source, catalog = release
    wheel_directory = tmp_path / "wheels"
    wheel_directory.mkdir()
    version = json.loads(catalog.read_text())["version"]
    wheel = wheel_directory / f"isaacsim_demo-{version}-py3-none-any.whl"
    wheel.touch()
    destination = tmp_path / "workspace"
    await create_workspace(catalog.as_uri(), destination, local=source, wheels=wheel_directory)
    backend = WheelBackend.from_workspace(destination)

    constraint_files: list[str] = []
    probed_versions: list[str] = []

    async def stream(command: list[str], emit: Callable[[str], None]) -> int:
        for argument in command:
            if argument.startswith("--constraint="):
                constraint_files.append(Path(argument.partition("=")[2]).read_text())
        if _PROBE in command:
            probed_versions.append(json.loads(command[-1])[0])
        return 0

    monkeypatch.setattr(backend, "_stream_command", stream)
    assert await backend.prepare(lambda text: None, "alpha") == 0
    assert any(f"isaacsim-demo @ {wheel.as_uri()}" in text for text in constraint_files)
    assert probed_versions == [version]
    wheel.unlink()
    version = "7.0.0.dev124"
    wheel = wheel_directory / f"isaacsim_demo-{version}-py3-none-any.whl"
    wheel.touch()
    assert not (await backend.check_ready("alpha")).ready
    constraint_files.clear()
    probed_versions.clear()
    assert await backend.prepare(lambda text: None, "alpha") == 0
    assert any(f"isaacsim-demo @ {wheel.as_uri()}" in text for text in constraint_files)
    assert probed_versions == [version]
    assert backend.version == workspace.load_workspace(destination)["version"] == version
    assert backend.sdk_directory == backend.storage / "sdks" / version / backend.platform_tag
    assert f" · {version} · " in backend.label
    assert WheelBackend.from_workspace(destination).version == version


# Tags of a CPython 3.12 interpreter on Linux x86_64, most preferred first, as pip orders them.
_LINUX_CP312 = tuple(
    tag
    for text in ("cp312-cp312-linux_x86_64", "cp312-abi3-linux_x86_64", "py3-none-linux_x86_64", "py3-none-any")
    for tag in parse_tag(text)
)
_MIXED_WHEELS = (
    "isaacsim_pure-7.0.0-py3-none-any.whl",
    "isaacsim_native-7.0.0-cp312-abi3-linux_x86_64.whl",
    "isaacsim_native-7.0.0-cp312-abi3-win_amd64.whl",
    "isaacsim_native-7.0.1-cp312-abi3-linux_x86_64.whl",
    "isaacsim_native-7.0.1rc1-cp312-abi3-linux_x86_64.whl",
    "isaacsim_platform-7.0.0-py3-none-linux_x86_64.whl",
    "isaacsim_schema-7.0.0-1usd2505-py3-none-any.whl",
    "isaacsim_schema-7.0.0-1usd2608-py3-none-any.whl",
    "isaacsim_windows-7.0.0-cp312-abi3-win_amd64.whl",
    "isaacsim_twice-7.0.0-cp312-abi3-linux_x86_64.whl",
    "isaacsim_twice-7.0.0-py3-none-any.whl",
    "isaacsim_local-7.0.0-py3-none-any.whl",
    "isaacsim_local-7.0.0+gl.abc-py3-none-any.whl",
    "isaacsim_unpacked-7.0.0-cp312-abi3-linux_x86_64.whl",
    "not-a-wheel.whl",
)


@pytest.fixture
def mixed_wheels(tmp_path: Path) -> Path:
    for name in _MIXED_WHEELS:
        (tmp_path / name).touch()
    # A directory named like an installable wheel is not a wheel.
    (tmp_path / "isaacsim_unpacked-7.0.0-py3-none-any.whl").mkdir()
    return tmp_path


@pytest.mark.parametrize(
    ("name", "build", "expected"),
    [
        ("isaacsim-pure", "", "isaacsim_pure-7.0.0-py3-none-any.whl"),
        ("isaacsim-native", "", "isaacsim_native-7.0.0-cp312-abi3-linux_x86_64.whl"),
        ("isaacsim_native", "", "isaacsim_native-7.0.0-cp312-abi3-linux_x86_64.whl"),
        ("isaacsim-platform", "", "isaacsim_platform-7.0.0-py3-none-linux_x86_64.whl"),
        ("isaacsim-schema", "1usd2505", "isaacsim_schema-7.0.0-1usd2505-py3-none-any.whl"),
        ("isaacsim-schema", "1usd2608", "isaacsim_schema-7.0.0-1usd2608-py3-none-any.whl"),
        ("isaacsim-unpacked", "", "isaacsim_unpacked-7.0.0-cp312-abi3-linux_x86_64.whl"),
    ],
)
def test_local_wheel_selects_the_installable_file(mixed_wheels: Path, name: str, build: str, expected: str) -> None:
    assert wheels.local_wheel(mixed_wheels, name, "7.0.0", build, _LINUX_CP312) == mixed_wheels / expected


@pytest.mark.parametrize(
    ("name", "build", "message"),
    [
        ("isaacsim-missing", "", "No wheel for isaacsim-missing 7.0.0 without a build tag in .*; found no wheels"),
        ("isaacsim-schema", "", "No wheel for isaacsim-schema 7.0.0 without a build tag .*found .*1usd2505"),
        ("isaacsim-schema", "1usd2511", "No wheel for isaacsim-schema 7.0.0 with build tag 1usd2511 .*1usd2608"),
        ("isaacsim-pure", "1usd2505", "No wheel for isaacsim-pure 7.0.0 with build tag 1usd2505 .*py3-none-any"),
        (
            "isaacsim-windows",
            "",
            r"isaacsim-windows 7.0.0 .* installs on the workspace Python \(preferred tag cp312-cp312-linux_x86_64\); "
            "found isaacsim_windows-7.0.0-cp312-abi3-win_amd64.whl",
        ),
        ("isaacsim-twice", "", "Expected one installable wheel for isaacsim-twice 7.0.0 .*abi3.*py3-none-any"),
    ],
)
def test_local_wheel_rejects_missing_incompatible_and_ambiguous_wheels(
    mixed_wheels: Path, name: str, build: str, message: str
) -> None:
    with pytest.raises(BackendError, match=message):
        wheels.local_wheel(mixed_wheels, name, "7.0.0", build, _LINUX_CP312)


def test_local_wheel_matches_versions_exactly(mixed_wheels: Path) -> None:
    assert wheels.local_wheel(mixed_wheels, "isaacsim-native", "7.0.1", "", _LINUX_CP312).name == (
        "isaacsim_native-7.0.1-cp312-abi3-linux_x86_64.whl"
    )
    assert wheels.local_wheel(mixed_wheels, "isaacsim-native", "7.0.1rc1", "", _LINUX_CP312).name == (
        "isaacsim_native-7.0.1rc1-cp312-abi3-linux_x86_64.whl"
    )
    with pytest.raises(BackendError, match="isaacsim-native 7.0.2 without a build tag"):
        wheels.local_wheel(mixed_wheels, "isaacsim-native", "7.0.2", "", _LINUX_CP312)
    for version, expected in (("7.0.0", "isaacsim_local-7.0.0-"), ("7.0.0+gl.abc", "isaacsim_local-7.0.0+gl.abc-")):
        assert wheels.local_wheel(mixed_wheels, "isaacsim-local", version, "", _LINUX_CP312).name.startswith(expected)


def _other_interpreter(tmp_path: Path, environment: Path) -> Path:
    """Return a path to a venv interpreter that does not resolve to the test interpreter.

    Args:
        tmp_path: Directory for a POSIX wrapper script.
        environment: Virtual environment directory.

    Returns:
        Interpreter path.
    """
    if os.name == "nt":
        return environment / "Scripts" / "python.exe"
    # A POSIX venv interpreter is a symlink to the test interpreter; a wrapper keeps the venv but not the link.
    wrapper = tmp_path / "python"
    wrapper.write_text(f'#!/bin/sh\nexec "{environment / "bin" / "python"}" "$@"\n')
    wrapper.chmod(0o755)
    return wrapper


async def test_interpreter_tags_uses_the_cli_packaging_in_other_interpreters(tmp_path: Path) -> None:
    environment = tmp_path / "venv"
    venv.EnvBuilder(with_pip=False).create(environment)
    # The interpreter's own packaging is a stub without packaging.tags.
    site = Path(sysconfig.get_path("purelib", scheme="venv", vars={"base": environment, "platbase": environment}))
    (site / "packaging").mkdir(parents=True)
    (site / "packaging" / "__init__.py").write_text('__version__ = "0"\n')
    python = _other_interpreter(tmp_path, environment)
    assert await wheels.interpreter_tags(str(python)) == (sys.version_info[:2], tuple(sys_tags()))


@pytest.mark.skipif(os.name == "nt", reason="Uses a POSIX shell script as a failing interpreter")
async def test_interpreter_tags_reports_interpreter_failures(tmp_path: Path) -> None:
    with pytest.raises(BackendError, match="Cannot start .*missing"):
        await wheels.interpreter_tags(str(tmp_path / "missing"))
    broken = tmp_path / "broken"
    broken.write_text("#!/bin/sh\necho 'interpreter exploded' >&2\nexit 3\n")
    broken.chmod(0o755)
    with pytest.raises(BackendError, match="Cannot run Python .*broken: interpreter exploded"):
        await wheels.interpreter_tags(str(broken))


def _script(path: Path, body: str) -> str:
    """Write an executable POSIX shell script.

    Args:
        path: Script path.
        body: Shell commands after the interpreter line.

    Returns:
        Script path as a string.
    """
    path.write_text(f"#!/bin/sh\n{body}\n")
    path.chmod(0o755)
    return str(path)


@pytest.mark.skipif(os.name == "nt", reason="Uses POSIX shell scripts as interpreters")
async def test_interpreter_tags_ignores_startup_output_and_rejects_missing_results(tmp_path: Path) -> None:
    banner = _script(tmp_path / "banner", f'echo "Using workspace interpreter"\nexec "{sys.executable}" "$@"')
    assert await wheels.interpreter_tags(banner) == (sys.version_info[:2], tuple(sys_tags()))
    # A valid-looking result without the marker is not the probe's result.
    silent = _script(tmp_path / "silent", """echo '{"version": [3, 12], "tags": ["py3-none-any"]}'""")
    with pytest.raises(BackendError, match="silent did not report its version and wheel tags"):
        await wheels.interpreter_tags(silent)
    malformed = _script(tmp_path / "malformed", f'echo "{wheels._TAGS_MARKER}{{\\"version\\": [3]}}"')
    with pytest.raises(BackendError, match="malformed did not report its version and wheel tags"):
        await wheels.interpreter_tags(malformed)


@pytest.mark.skipif(os.name == "nt", reason="Uses a POSIX shell script as a hanging interpreter")
async def test_interpreter_tags_stops_a_hanging_interpreter(tmp_path: Path) -> None:
    pid_file = tmp_path / "pid"
    hanging = _script(tmp_path / "hanging", f'echo $$ > "{pid_file}"\nexec sleep 60')
    with pytest.raises(BackendError, match="hanging did not report its wheel tags within 0.5 seconds"):
        await asyncio.wait_for(wheels.interpreter_tags(hanging, timeout=0.5), timeout=30)
    with pytest.raises(ProcessLookupError):
        os.kill(int(pid_file.read_text()), 0)


async def _local_wheel_backend(
    release: tuple[Path, Path], tmp_path: Path, version: str | None = None
) -> tuple[WheelBackend, Path, str]:
    """Create a workspace over a local wheel directory holding one pure demo wheel.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
        version: Library version of the wheel, or None for the catalog release.

    Returns:
        Backend, wheel directory and library version.
    """
    source, catalog = release
    wheel_directory = tmp_path / "wheels"
    wheel_directory.mkdir()
    version = version or json.loads(catalog.read_text())["version"]
    (wheel_directory / f"isaacsim_demo-{version}-py3-none-any.whl").touch()
    destination = tmp_path / "workspace"
    await create_workspace(catalog.as_uri(), destination, local=source, wheels=wheel_directory)
    return WheelBackend.from_workspace(destination), wheel_directory, version


async def test_local_native_and_variant_wheels_are_pinned_by_their_real_files(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    backend, wheel_directory, version = await _local_wheel_backend(release, tmp_path)
    # Native tags of the interpreter the workspace environment is created from, not of pytest's interpreter.
    native = str((await wheels.interpreter_tags(backend.bootstrap_python))[1][0])
    for name in (f"1usd2505-{native}", "1usd2608-py3-none-any", native):
        (wheel_directory / f"isaacsim_demo-{version}-{name}.whl").touch()
    backend.release["packages"]["isaacsim-demo"]["variants"] = ["usd2505"]
    requirement_files: list[str] = []

    async def stream(command: list[str], emit: Callable[[str], None]) -> int:
        requirement_files.extend(
            Path(argument.partition("=")[2]).read_text() for argument in command if argument.startswith("--constraint=")
        )
        if "--force-reinstall" in command:
            requirement_files.append("\n".join(command))
        return 0

    monkeypatch.setattr(backend, "_stream_command", stream)
    assert await backend.prepare(lambda text: None, "alpha") == 0
    expected = f"isaacsim-demo @ {(wheel_directory / f'isaacsim_demo-{version}-1usd2505-{native}.whl').as_uri()}"
    assert len(requirement_files) == 2 and all(expected in text for text in requirement_files)


async def test_local_wheels_report_the_required_python_before_wheel_tags(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    backend, _, _ = await _local_wheel_backend(release, tmp_path)
    other = (RUNNER_PYTHON[0], RUNNER_PYTHON[1] - 1)
    # The wheel directory has a pure wheel every interpreter installs, so only the version check can fail.

    async def interpreter_tags(python: str, **kwargs: Any) -> tuple[tuple[int, int], tuple[Tag, ...]]:
        return other, tuple(sys_tags())

    monkeypatch.setattr(wheels, "interpreter_tags", interpreter_tags)

    async def stream(command: list[str], emit: Callable[[str], None]) -> int:
        return 0

    monkeypatch.setattr(backend, "_stream_command", stream)
    with pytest.raises(BackendError, match=f"Published wheels require Python {re.escape(PYTHON_VERSION)}"):
        await backend.prepare(lambda text: None, "alpha")


async def test_native_sdk_version_guard_applies_only_to_selections_that_download_sdks(
    release: tuple[Path, Path], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    backend, _, version = await _local_wheel_backend(release, tmp_path, "7.0.0.dev999")
    assert backend.version == version != backend.release["version"]
    # The catalog lists an SDK for this platform, but the Python-only selection downloads none.
    backend.release["sdks"] = {backend.platform_tag: {"isaacsim_demo": {"url": "file:///unused"}}}

    downloads: list[str] = []

    async def stream(command: list[str], emit: Callable[[str], None]) -> int:
        return 0

    monkeypatch.setattr(backend, "_install_sdk", lambda name, artifact: downloads.append(name))
    monkeypatch.setattr(backend, "_stream_command", stream)
    assert await backend.prepare(lambda text: None, "alpha") == 0
    assert downloads == []
    native = {"modules": [{"name": "isaacsim_demo", "surfaces": ["native_sdk"]}]}
    message = (
        f"Native SDK downloads match release {re.escape(backend.release['version'])}, not wheels version "
        f"{re.escape(version)}. Set CMAKE_PREFIX_PATH to SDKs that match the wheels."
    )
    with backend.operation(), pytest.raises(BackendError, match=message):
        await backend._prepare_sdks(native, lambda text: None)
    assert downloads == []
    # Wheels of the catalog release download the SDK.
    backend.version = backend.release["version"]
    with backend.operation():
        await backend._prepare_sdks(native, lambda text: None)
    assert downloads == ["isaacsim_demo"]


async def test_explicit_workspace_operations_replace_mode_flags(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Select empty, example, and development workspaces by function instead of by selectors value.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    source, release_path = release
    url = release_path.as_uri()
    empty = await workspace.add_examples(tmp_path / "empty", [], release_url=url)
    assert empty["examples"] == [] and "source" not in empty
    with pytest.raises(BackendError, match="all examples"):
        await workspace.add_examples(tmp_path / "both", ["alpha"], release_url=url, all_examples=True)
    development = await workspace.init_development_workspace(
        tmp_path / "development", source_root=source, release_url=url
    )
    assert development["source"]["kind"] == "local"


def test_saved_release_read_and_validation_errors(release, tmp_path):
    with pytest.raises(BackendError) as missing:
        workspace.load_saved_release(tmp_path)
    assert "Create a new workspace from a current release" not in str(missing.value)

    document = json.loads(release[1].read_text())
    del document["examples"][0]["summary"]
    path = tmp_path / "release.json"
    path.write_text(json.dumps(document))
    original = path.read_bytes()
    with pytest.raises(BackendError) as invalid:
        workspace.load_saved_release(tmp_path)
    assert "summary" in str(invalid.value)
    assert "Create a new workspace from a current release" in str(invalid.value)
    assert path.read_bytes() == original


@pytest.mark.parametrize(
    "content,reason", [("{", "Expecting"), ('{"schema_version": 2}', "Unsupported schema version")]
)
def test_saved_release_invalid_encoding_or_schema(tmp_path, content, reason):
    (tmp_path / "release.json").write_text(content)
    with pytest.raises(BackendError) as error:
        workspace.load_saved_release(tmp_path)
    assert reason in str(error.value)
    assert "Create a new workspace from a current release" in str(error.value)


def test_run_example_directory_in_place(
    release: tuple[Path, Path],
    wheel_index: Any,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capfd: pytest.CaptureFixture[str],
) -> None:
    """Run an example directory as its own workspace, reading live edits and keeping other selectors unchanged.

    Args:
        release: Published release fixture.
        wheel_index: Offline wheel index fixture.
        tmp_path: Temporary test directory.
        monkeypatch: Pytest monkeypatch fixture.
        capfd: Pytest file-descriptor capture fixture.
    """
    from isaacsim_cli import main as cli

    source, release_path = release
    example = tmp_path / "alpha"
    shutil.copytree(source / "source/examples/libraries/alpha", example)
    load_release = workspace.load_release
    monkeypatch.setattr(workspace, "load_release", lambda url=None: load_release(url or release_path.as_uri()))
    monkeypatch.setattr(workspace, "fetch_git", lambda *args, **kwargs: pytest.fail("fetched example sources"))
    monkeypatch.setattr(cli, "__file__", str(tmp_path / "site-packages/isaacsim_cli/main.py"))
    monkeypatch.chdir(example.parent)
    with pytest.raises(SystemExit):
        cli.main(["run", "--config", "Debug", "./alpha"])
    assert not (example / "workspace.json").exists()
    capfd.readouterr()
    # A bare name stays a catalog ID even beside a matching directory.
    assert cli.main(["run", "--yes", "--workspace", str(tmp_path / "catalog"), "alpha"]) == 1
    assert "No bundled catalog" in capfd.readouterr().err
    assert not (example / "workspace.json").exists()

    assert cli.main(["run", "./alpha"]) == 0
    assert "VALUE 42" in capfd.readouterr().out
    saved = workspace.load_workspace(example)
    assert saved["source"] == {"kind": "local", "path": str(example), "standalone": True}
    # The saved path may have a different spelling without changing its identity.
    saved["source"]["path"] = str(example).lower() if os.name == "nt" else f"{example}/."
    workspace.write_json(example / "workspace.json", saved)
    manifest = example / "isaacsim.toml"
    manifest.write_text(manifest.read_text().replace('id="alpha"', 'id="renamed"'))
    (example / "main.py").write_text('print("LIVE EDIT")\n')
    assert cli.main(["run", str(example)]) == 0
    assert "LIVE EDIT" in capfd.readouterr().out
    assert len(list((example / ".isaacsim/envs").iterdir())) == 1

    other = tmp_path / "other"
    shutil.copytree(example, other, ignore=shutil.ignore_patterns(".isaacsim", "*.json"))
    with pytest.raises(SystemExit):
        cli.main(["run", "--workspace", str(example), str(other)])
    message = capfd.readouterr().err
    assert f"uses {saved['source']['path']}, not {other}" in message
    assert "delete its workspace.json, release.json, and .isaacsim" in message
    (other / "README.md").unlink()
    assert cli.main(["run", str(other)]) == 1
    assert "no README.md" in capfd.readouterr().err
    assert not (other / "workspace.json").exists()


async def test_collection_workspace_keeps_collection_validation(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Keep normal collection validation even if a checkout or its collection contains a root manifest."""
    source, release_path = release
    collection = source / "source/examples"
    manifest = collection / "libraries/alpha/isaacsim.toml"
    shutil.copyfile(manifest, source / "isaacsim.toml")
    destination = tmp_path / "workspace"
    await create_workspace(release_path.as_uri(), destination, local=source)
    backend = WheelBackend.from_workspace(destination)
    assert not backend.standalone
    assert {item.id for item in (await backend.discover()).examples} == {"alpha", "beta", "unused"}
    shutil.copyfile(manifest, collection / "isaacsim.toml")
    with pytest.raises(BackendError, match="Published example must start with one of"):
        await backend.discover()


def test_run_requires_external_workspace_in_managed_collection(release, tmp_path, monkeypatch, capfd):
    """Reject workspace state and its sibling lock before writing into a managed collection."""
    from isaacsim_cli import main as cli

    source, release_path = release
    load_release = workspace.load_release
    monkeypatch.setattr(workspace, "load_release", lambda url=None: load_release(url or release_path.as_uri()))
    monkeypatch.setattr(cli, "__file__", str(tmp_path / "site-packages/isaacsim_cli/main.py"))
    example = source / "source/examples/libraries/alpha"
    for destination in (example, example / "nested", source / "source/examples"):
        assert cli.main(["run", "--workspace", str(destination), str(example)]) == 1
        assert "outside managed source collections" in capfd.readouterr().err
        assert not (destination.parent / f".{destination.name}.isaacsim.lock").exists()
        assert not any((destination / name).exists() for name in ("workspace.json", "release.json", ".isaacsim"))
    destination = tmp_path / "external"
    assert (
        cli.main(
            [
                "init",
                "--source-root",
                str(example),
                "--workspace",
                str(destination),
                "--release-url",
                release_path.as_uri(),
            ]
        )
        == 0
    )
    assert WheelBackend.from_workspace(destination).standalone


def test_init_allows_unrelated_source_examples_tree(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Allow checkout workspace initialization in an unrelated source/examples tree."""
    from isaacsim_cli import main as cli

    source, catalog = release
    destination = tmp_path / "unrelated/source/examples/env"
    assert (
        cli.main(
            ["init", "--source-root", str(source), "--workspace", str(destination), "--release-url", catalog.as_uri()]
        )
        == 0
    )
    assert workspace.load_workspace(destination)["source"]["path"] == str(source.resolve())


@pytest.mark.skipif(os.name == "nt", reason="Fixture symlinks need POSIX")
def test_run_rejects_workspace_aliases_in_managed_collections(
    release: tuple[Path, Path], tmp_path: Path, capfd: pytest.CaptureFixture[str]
) -> None:
    """Reject both directions of aliasing before creating workspace state or a lock."""
    from isaacsim_cli import main as cli

    source, _ = release
    collection = source / "source/examples"
    external = tmp_path / "external"
    shutil.copytree(collection / "libraries/alpha", external)
    outward = collection / "outward"
    outward.symlink_to(external, target_is_directory=True)
    inward = tmp_path / "inward"
    inward.symlink_to(collection, target_is_directory=True)
    for args in (
        [str(outward)],
        ["--workspace", str(outward), str(external)],
        ["--workspace", str(inward / "env"), str(external)],
    ):
        assert cli.main(["run", *args]) == 1
        assert "outside managed source collections" in capfd.readouterr().err
    assert not (external / "workspace.json").exists()
    assert not (collection / "env").exists()
    assert not (tmp_path / ".external.isaacsim.lock").exists()
    assert not (collection / ".env.isaacsim.lock").exists()


@pytest.mark.parametrize("checkout", [False, True])
def test_run_does_not_suggest_resetting_collection_workspaces(
    release: tuple[Path, Path], tmp_path: Path, capfd: pytest.CaptureFixture[str], checkout: bool
) -> None:
    """Keep path runs from suggesting deletion of release or checkout workspace state."""
    from isaacsim_cli import main as cli

    source, catalog = release
    destination = tmp_path / "workspace"
    asyncio.run(create_workspace(catalog.as_uri(), destination, [], local=source if checkout else None))
    example = tmp_path / "example"
    shutil.copytree(source / "source/examples/libraries/alpha", example)
    with pytest.raises(SystemExit) as error:
        cli.main(["run", "--workspace", str(destination), str(example)])
    assert error.value.code == 2
    message = capfd.readouterr().err
    assert "Choose another --workspace." in message
    assert "delete" not in message
    collection = destination / "source/examples"
    collection.mkdir(parents=True)
    assert cli.main(["run", "--workspace", str(collection / "env"), str(example)]) == 1
    assert "outside managed source collections" in capfd.readouterr().err
    assert not (collection / ".env.isaacsim.lock").exists()


@pytest.mark.skipif(os.name == "nt", reason="Fixture symlink needs POSIX")
def test_run_reports_manifest_path_resolution_errors(
    release: tuple[Path, Path], tmp_path: Path, capfd: pytest.CaptureFixture[str]
) -> None:
    """Report a manifest file symlink loop without a traceback or workspace state."""
    from isaacsim_cli import main as cli

    source, _ = release
    example = tmp_path / "example"
    shutil.copytree(source / "source/examples/libraries/alpha", example)
    script = example / "main.py"
    script.unlink()
    script.symlink_to(script.name)
    assert cli.main(["run", str(example)]) == 1
    message = capfd.readouterr().err
    assert "isaacsim.toml.run" in message and "main.py" in message
    assert "Traceback" not in message
    assert not (example / "workspace.json").exists()


def test_run_reports_invalid_example_paths(release, tmp_path, monkeypatch, capfd):
    """Report home expansion and manifest decoding errors without saving workspace state."""
    from isaacsim_cli import main as cli

    monkeypatch.setattr(cli, "__file__", str(tmp_path / "site-packages/isaacsim_cli/main.py"))
    example = tmp_path / "bad"
    example.mkdir()
    (example / "README.md").touch()
    manifest = example / "isaacsim.toml"
    manifest.write_bytes(b"\xff")
    assert cli.main(["run", str(example)]) == 1
    assert f"Cannot read {manifest}:" in capfd.readouterr().err
    assert not (example / "workspace.json").exists()
    unknown_home = "~unknownuser"
    expanduser = Path.expanduser

    def expand(path: Path) -> Path:
        if path.parts[:1] == (unknown_home,):
            raise RuntimeError("Could not determine home directory.")
        return expanduser(path)

    monkeypatch.setattr(Path, "expanduser", expand)
    with pytest.raises(SystemExit) as error:
        cli.main(["run", f"{unknown_home}/example"])
    assert error.value.code == 2
    assert "Cannot expand the home directory" in capfd.readouterr().err

    source, _ = release
    example = tmp_path / "example"
    shutil.copytree(source / "source/examples/libraries/alpha", example)
    monkeypatch.chdir(tmp_path)
    with pytest.raises(SystemExit) as error:
        cli.main(["run", "--workspace", f"{unknown_home}/ws", "./example"])
    assert error.value.code == 2
    message = capfd.readouterr().err
    assert "Cannot resolve --workspace" in message and unknown_home in message
    assert "Traceback" not in message


@pytest.mark.skipif(os.name == "nt", reason="Uses a POSIX script as the selected interpreter.")
def test_host_platform_queries_a_selected_interpreter(tmp_path: Path) -> None:
    """Ask a selected interpreter for its platform instead of using the CLI's own.

    Args:
        tmp_path: Temporary test directory.
    """
    python = tmp_path / "python"
    python.write_text("#!/bin/sh\necho win-amd64\n")
    python.chmod(0o755)
    assert wheels.host_platform(str(python)) == "win_amd64"
    with pytest.raises(BackendError, match="Cannot run Python"):
        wheels.host_platform(str(tmp_path / "missing"))


async def test_source_imports_through_downloaded_and_checkout_installed_workers(
    release: tuple[Path, Path],
    wheel_index: tuple[Path, Callable[..., None]],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Exercise real isolated workers without ambient provider paths.

    Args:
        release: Authored release fixture.
        wheel_index: Offline distribution index.
        tmp_path: Temporary test directory.
        monkeypatch: Environment patch fixture.
    """
    from isaacsim_cli.core.backend import run_in_checkout
    from isaacsim_cli.core.models import ExampleRequest

    root, _ = release
    index, _ = wheel_index
    alpha = root / "source/examples/libraries/alpha"
    beta = root / "source/examples/libraries/beta"
    manifest = alpha / "isaacsim.toml"
    manifest.write_text(
        manifest.read_text().replace("[requirements]", '[requirements]\ndepends=["beta"]')
        + '\n[[test]]\nname="imports"\nstdout_contains=["SHARED 42"]\n'
    )
    manifest = beta / "isaacsim.toml"
    manifest.write_text(manifest.read_text().replace('python_packages=["extra==2.0"]\n', ""))
    package = beta / "sharing_fixture"
    package.mkdir(parents=True)
    (package / "__init__.py").write_text("from demo import VALUE\n")
    (alpha / "main.py").write_text('from sharing_fixture import VALUE\nprint("SHARED", VALUE)\n')
    git(root, "add", ".")
    git(root, "commit", "--quiet", "-m", "Share provider sources")
    output = tmp_path / "sharing-release"
    package_next_examples.package(
        root,
        output,
        version="7.0.0.dev123",
        repository=root.as_uri(),
        index_url=index.as_uri(),
        usd_variants=["1usd2505"],
        platforms=["linux_x86_64", "linux_aarch64", "win_amd64"],
    )
    monkeypatch.delenv("PYTHONPATH", raising=False)
    destination = tmp_path / "sharing-workspace"
    await create_workspace((output / "release.json").as_uri(), destination, ["alpha"])
    backend, messages = WheelBackend.from_workspace(destination), []
    assert await backend.prepare(messages.append, "alpha") == 0, "".join(messages)
    assert await backend.run("alpha", (), messages.append) == 0, "".join(messages)
    assert await backend.execute("test", "alpha", messages.append) == 0, "".join(messages)
    assert "SHARED 42" in "".join(messages)
    for operation in ("run", "test"):
        request = ExampleRequest(
            operation=operation, source_root=str(root), selectors=("alpha",), environment="installed"
        )
        assert run_in_checkout(root, request, python=str(backend.python)) == 0


async def test_preparation_filesystem_errors(release: tuple[Path, Path], tmp_path: Path) -> None:
    """Report an inaccessible state directory or missing wheel as a workspace error.

    Args:
        release: Published release fixture.
        tmp_path: Temporary test directory.
    """
    backend, _, _ = await _local_wheel_backend(release, tmp_path)
    with patch.object(Path, "exists", side_effect=PermissionError), pytest.raises(BackendError, match="preparation"):
        backend._refresh()
    with (
        patch.object(Path, "glob", return_value=[tmp_path / "gone.whl"]),
        pytest.raises(BackendError, match="gone.whl"),
    ):
        backend._wheel_fingerprint()
