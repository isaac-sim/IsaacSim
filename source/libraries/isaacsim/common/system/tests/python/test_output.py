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

"""Check replacement and recovery of complete directory outputs."""

from __future__ import annotations

import io
import os
import shutil
import subprocess
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest
from isaacsim.common.system import output_directory


def test_prevent_unrequested_and_unmarked_replacement(tmp_path: Path) -> None:
    destination = tmp_path / "results"
    with output_directory(destination, owner="example") as folder:
        (folder / "data").write_text("old")
    with pytest.raises(FileExistsError, match="--overwrite"), output_directory(destination, owner="example"):
        pytest.fail("Missing --overwrite")
    with (
        pytest.raises(FileExistsError, match="not marked"),
        output_directory(destination, owner="exam", overwrite=True),
    ):
        pytest.fail("Wrong producer")
    (destination / ".isaacsim-output").unlink()
    with (
        pytest.raises(FileExistsError, match="not marked"),
        output_directory(destination, owner="example", overwrite=True),
    ):
        pytest.fail("Unmarked output")
    assert (destination / "data").read_text() == "old"


def test_reject_links_at_destination_and_marker(tmp_path: Path) -> None:
    target = tmp_path / "original"
    target.mkdir()
    alias = tmp_path / "link"
    try:
        alias.symlink_to(target, target_is_directory=True)
    except OSError as error:
        pytest.skip(f"Creating symbolic links is unavailable: {error}")
    with pytest.raises(FileExistsError, match="link"), output_directory(alias, owner="example", overwrite=True):
        pytest.fail("Linked destination")
    disguised = tmp_path / "missing" / ".." / alias.name
    with pytest.raises(FileExistsError, match="link"), output_directory(disguised, owner="example", overwrite=True):
        pytest.fail("Indirectly linked destination")
    (tmp_path / "name").write_text("example")
    (target / ".isaacsim-output").symlink_to(tmp_path / "name")
    with pytest.raises(FileExistsError, match="not marked"), output_directory(target, owner="example", overwrite=True):
        pytest.fail("Linked marker")
    assert alias.resolve() == target.resolve()


def test_reject_working_directory_and_its_ancestors(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    current = tmp_path / "child"
    current.mkdir()
    monkeypatch.chdir(current)
    alias = tmp_path / "alias"
    alias.mkdir()
    samefile = Path.samefile

    def mounted(path: Path, other: Path) -> bool:
        return samefile(tmp_path if path == alias else path, other)

    monkeypatch.setattr(Path, "samefile", mounted)
    for target in (current, tmp_path, alias):
        with pytest.raises(FileExistsError, match="current"), output_directory(target, owner="example", overwrite=True):
            pytest.fail("Replaced a parent of the working directory")


def test_failed_marker_flush_allows_retry(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    destination = tmp_path / "results"
    open_path = Path.open

    def fail_on_flush(path: Path, mode: str):
        stream = open_path(path, mode)
        if mode == "xb":
            stream.flush = Mock(side_effect=OSError("disk full"))
        return stream

    with monkeypatch.context() as patch:
        patch.setattr(Path, "open", fail_on_flush)
        with pytest.raises(OSError, match="disk full"), output_directory(destination, owner="example"):
            pytest.fail("The marker could not be saved")

    assert not list(destination.iterdir())
    with output_directory(destination, owner="example") as folder:
        (folder / "new").touch()
    assert (destination / "new").is_file()


def test_failed_marker_creation_preserves_existing_file(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    destination = tmp_path / "results"
    open_path = Path.open

    def arrive_first(path: Path, mode: str):
        if mode != "xb":
            return open_path(path, mode)
        with open_path(path, "xb") as stream:
            stream.write(b"foreign")
        return open_path(path, mode)

    with monkeypatch.context() as patch:
        patch.setattr(Path, "open", arrive_first)
        with pytest.raises(FileExistsError), output_directory(destination, owner="example"):
            pytest.fail("An existing marker must not be replaced")

    assert (destination / ".isaacsim-output").read_bytes() == b"foreign"


@pytest.mark.skipif(
    sys.platform == "win32" or getattr(os, "geteuid", lambda: 0)() == 0, reason="Requires POSIX permissions"
)
def test_writable_empty_output_in_read_only_parent(tmp_path: Path) -> None:
    destination = tmp_path / "results"
    destination.mkdir()
    tmp_path.chmod(0o555)
    try:
        with output_directory(destination, owner="example") as folder:
            (folder / "file").touch()
            # A writer with access to the parent still has to respect the active marker.
            tmp_path.chmod(0o755)
            with (
                pytest.raises(FileExistsError, match="locked"),
                output_directory(destination, owner="example", overwrite=True),
            ):
                pytest.fail("Replaced a live writer")
    finally:
        tmp_path.chmod(0o755)
    assert (destination / "file").exists()


def test_writer_death_releases_lock(tmp_path: Path) -> None:
    destination = tmp_path / "results"
    script = """
import os, sys
from pathlib import Path
from isaacsim.common.system import output_directory
with output_directory(Path(sys.argv[1]), owner="example") as folder:
    (folder / "partial").touch()
    os._exit(17)
"""
    process = subprocess.run([sys.executable, "-c", script, str(destination)], timeout=30, check=False)
    assert process.returncode == 17
    with output_directory(destination, owner="example", overwrite=True) as folder:
        (folder / "complete").touch()
    assert (destination / "complete").is_file()
    assert not (destination / "partial").exists()


def test_clear_before_writing_and_retry_after_interrupt(tmp_path: Path) -> None:
    destination = tmp_path / "results"
    with output_directory(destination, owner="example") as folder:
        (folder / "nested").mkdir()
        (folder / "nested" / "stale").touch()
    (destination / "extra").touch()
    with pytest.raises(KeyboardInterrupt):
        with output_directory(destination, owner="example", overwrite=True) as folder:
            assert folder == destination.resolve()
            assert [path.name for path in folder.iterdir()] == [".isaacsim-output"]
            (folder / "partial").touch()
            with (
                pytest.raises(FileExistsError, match="locked"),
                output_directory(destination, owner="example", overwrite=True),
            ):
                pytest.fail("Concurrent writer")
            assert (folder / "partial").exists()
            raise KeyboardInterrupt
    with output_directory(destination, owner="example", overwrite=True) as folder:
        assert not (folder / "partial").exists()
        (folder / "new").touch()
    assert set(tmp_path.iterdir()) == {destination}
    assert {item.name for item in destination.iterdir()} == {".isaacsim-output", "new"}


def test_failed_clear_stops_before_write(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    destination = tmp_path / "results"
    with output_directory(destination, owner="example") as folder:
        (folder / "old").mkdir()
    with monkeypatch.context() as patch:
        patch.setattr(shutil, "rmtree", Mock(side_effect=PermissionError("locked file")))
        with (
            pytest.raises(PermissionError, match="locked file"),
            output_directory(destination, owner="example", overwrite=True),
        ):
            pytest.fail("Generation started before cleanup finished")
    with output_directory(destination, owner="example", overwrite=True) as folder:
        assert not (folder / "old").exists()


def test_clear_removes_links_without_touching_targets(tmp_path: Path) -> None:
    destination = tmp_path / "results"
    target = tmp_path / "other"
    target.mkdir()
    (target / "keep").touch()
    with output_directory(destination, owner="example") as folder:
        try:
            (folder / "linked").symlink_to(target, target_is_directory=True)
        except OSError as error:
            pytest.skip(f"Creating symbolic links is unavailable: {error}")
    with output_directory(destination, owner="example", overwrite=True) as folder:
        assert not (folder / "linked").is_symlink()
    assert (target / "keep").exists()


@pytest.mark.skipif(sys.platform != "linux", reason="Uses Linux mountinfo")
def test_refuse_nested_bind_mount_before_deletion(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    # A carriage return is a legal filename byte and does not separate mountinfo fields.
    destination = tmp_path / "my results\r"
    with output_directory(destination, owner="example") as folder:
        (folder / "old").touch()
    open_path = Path.open

    def mounted(path: Path, mode: str):
        if path == Path("/proc/self/mountinfo"):
            mount = os.fsencode(destination / "nested" / "bind").replace(b" ", b"\\040")
            return io.BytesIO(b"17 10 8:0 / " + mount + b" rw - ext4 /dev/root rw\n")
        return open_path(path, mode)

    monkeypatch.setattr(Path, "open", mounted)
    with (
        pytest.raises(FileExistsError, match="nested mounts"),
        output_directory(destination, owner="example", overwrite=True),
    ):
        pytest.fail("Output contains a mount")
    assert (destination / "old").exists()
