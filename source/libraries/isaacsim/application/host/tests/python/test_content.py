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

"""The content browser: listing and the write operations."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any

import pytest
from isaacsim.application.host.impl import content


@pytest.fixture(scope="session")
def symlinks(tmp_path_factory: pytest.TempPathFactory) -> None:
    """Skip the requesting test when symlinks cannot be created.

    The probe runs under pytest's base temp directory, so it exercises the filesystem selected by ``--basetemp``.
    Windows needs SeCreateSymbolicLinkPrivilege to create symlinks.
    """
    scratch = tmp_path_factory.mktemp("symlink-probe")
    target = scratch / "target"
    target.write_text("")
    try:
        os.symlink(target, scratch / "link")
    except (OSError, NotImplementedError):
        pytest.skip("process cannot create symlinks")


@pytest.fixture
def tree(tmp_path: Path) -> Path:
    """Provide tree behavior for the test.

    Args:
        tmp_path: Temporary directory for this test.

    Returns:
        Value supplied by the test fixture.
    """
    (tmp_path / "scenes").mkdir()
    (tmp_path / "scenes" / "tower.usda").write_bytes(b"#usda 1.0\n")
    (tmp_path / "notes.txt").write_text("hello")
    (tmp_path / ".hidden").write_text("")
    (tmp_path / "Zeta").mkdir()
    return tmp_path


def names(listing: dict) -> list[str]:
    """Provide names behavior for the test.

    Args:
        listing: Test input for listing.

    Returns:
        Value supplied by the test fixture.
    """
    return [entry["name"] for entry in listing["entries"]]


def test_listing_puts_folders_first_and_hides_dot_files(tree: Path) -> None:
    """Verify listing puts folders first and hides dot files.

    Args:
        tree: Test input for tree.
    """
    listing = content.list_directory(str(tree))
    assert names(listing) == ["scenes", "Zeta", "notes.txt"]
    assert listing["path"] == str(tree.resolve()) and listing["parent"] == str(tree.resolve().parent)
    assert ".hidden" in names(content.list_directory(str(tree), show_hidden=True))
    assert names(content.list_directory(str(tree), dirs_only=True)) == ["scenes", "Zeta"]
    scene = content.list_directory(str(tree / "scenes"))["entries"][0]
    assert scene["kind"] == "usd" and scene["openable"] and not scene["is_dir"] and scene["size"] == 10


def test_listing_errors(tree: Path) -> None:
    """Verify listing errors.

    Args:
        tree: Test input for tree.
    """
    with pytest.raises(FileNotFoundError):
        content.list_directory(str(tree / "missing"))
    with pytest.raises(NotADirectoryError):
        content.list_directory(str(tree / "notes.txt"))
    assert content.list_directory("/")["parent"] is None


def test_roots() -> None:
    """Verify roots."""
    assert content.roots()["roots"]


def test_create_rename_copy_move_delete(tree: Path) -> None:
    """Verify create rename copy move delete.

    Args:
        tree: Test input for tree.
    """
    made = Path(content.create_directory(str(tree), "made")["path"])
    assert made.is_dir()
    with pytest.raises(FileExistsError):
        content.create_directory(str(tree), "made")
    renamed = Path(content.rename_entry(str(tree / "notes.txt"), "renamed.txt")["path"])
    assert renamed.read_text() == "hello" and not (tree / "notes.txt").exists()
    copied = Path(content.copy_entry(str(renamed), str(made))["path"])
    assert copied == made / "renamed.txt" and copied.read_text() == "hello"
    second = Path(content.copy_entry(str(renamed), str(tree), name="copy.txt")["path"])
    assert second.read_text() == "hello"
    moved = Path(content.move_entry(str(tree / "scenes"), str(made))["path"])
    assert (moved / "tower.usda").is_file() and not (tree / "scenes").exists()
    assert content.delete_entry(str(made)) == {"path": str(made), "was_dir": True, "was_link": False}
    assert not made.exists()


@pytest.mark.parametrize("name", ["", "  ", "..", ".", "a/b", "a\\b"])
def test_names_are_validated(tree: Path, name: str) -> None:
    """Verify names are validated.

    Args:
        tree: Test input for tree.
        name: Registered resource name.
    """
    with pytest.raises(ValueError):
        content.create_directory(str(tree), name)


def test_refusals(tree: Path) -> None:
    """Verify refusals.

    Args:
        tree: Test input for tree.
    """
    with pytest.raises(ValueError):
        content.copy_entry(str(tree / "Zeta"), str(tree / "Zeta"))
    with pytest.raises(ValueError):
        content.delete_entry("/")
    with pytest.raises(FileNotFoundError):
        content.delete_entry(str(tree / "missing"))
    with pytest.raises(NotADirectoryError):
        content.move_entry(str(tree / "Zeta"), str(tree / "notes.txt"))


@pytest.mark.usefixtures("symlinks")
def test_links_are_removed_not_followed(tree: Path) -> None:
    """Verify links are removed not followed.

    Args:
        tree: Test input for tree.
    """
    link = tree / "link"
    os.symlink(tree / "Zeta", link)
    entries = {entry["name"]: entry for entry in content.list_directory(str(tree))["entries"]}
    assert entries["link"]["is_link"] and not entries["Zeta"]["is_link"]
    with pytest.raises(ValueError):
        content.copy_entry(str(link), str(tree / "scenes"))
    assert content.delete_entry(str(link))["was_link"]
    assert (tree / "Zeta").is_dir()


def test_missing_path_is_not_a_link(tree: Path) -> None:
    """A path that cannot be inspected is reported as not a link."""
    assert not content._is_link(tree / "missing")


@pytest.mark.usefixtures("symlinks")
def test_dangling_link_is_listed_with_empty_metadata(tree: Path) -> None:
    """A link whose target is gone is still listed, as an empty non-directory link."""
    os.symlink(tree / "gone.usda", tree / "dangling.usda")
    entry = next(entry for entry in content.list_directory(str(tree))["entries"] if entry["name"] == "dangling.usda")
    assert entry["is_link"] and not entry["is_dir"]
    assert entry["size"] == 0 and entry["modified"] == 0.0
    assert entry["kind"] == "usd"


def test_roots_lists_drives_where_the_platform_has_them(monkeypatch: pytest.MonkeyPatch) -> None:
    """Platforms with drive letters list one root per drive and tolerate enumeration failures."""
    monkeypatch.setattr(os, "listdrives", lambda: ["C:\\", "D:\\"], raising=False)
    assert content.roots() == {"roots": [{"path": "C:\\", "name": "C:"}, {"path": "D:\\", "name": "D:"}]}

    def unreadable() -> list[str]:
        raise OSError("no drives")

    monkeypatch.setattr(os, "listdrives", unreadable, raising=False)
    assert content.roots() == {"roots": []}


def test_unreadable_directory_reports_permission_denied(tree: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """A directory that cannot be scanned raises a path-bearing permission error."""

    def deny(path: Any) -> Any:
        raise PermissionError("denied")

    monkeypatch.setattr(os, "scandir", deny)
    with pytest.raises(PermissionError, match="permission denied") as info:
        content.list_directory(str(tree))
    assert str(tree.resolve()) in str(info.value)


def test_delete_removes_files_and_directory_links(tree: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Plain files are deleted, and links that unlink cannot remove fall back to rmdir."""
    note = tree / "notes.txt"
    assert content.delete_entry(str(note)) == {"path": str(note.resolve()), "was_dir": False, "was_link": False}
    assert not note.exists()
    junction = tree / "Zeta"
    monkeypatch.setattr(content, "_is_link", lambda path: path == junction.resolve())
    assert content.delete_entry(str(junction)) == {"path": str(junction.resolve()), "was_dir": False, "was_link": True}
    assert not junction.exists()


@pytest.mark.usefixtures("symlinks")
def test_copy_directory_preserves_links_and_contents(tree: Path) -> None:
    """Copying a directory copies its files and keeps inner links as links."""
    os.symlink(tree / "notes.txt", tree / "scenes" / "inner-link")
    (tree / "dest").mkdir()
    copied = Path(content.copy_entry(str(tree / "scenes"), str(tree / "dest"))["path"])
    assert (copied / "tower.usda").read_bytes() == b"#usda 1.0\n"
    assert (copied / "inner-link").is_symlink()
    assert (tree / "scenes" / "tower.usda").is_file()


@pytest.mark.usefixtures("symlinks")
def test_moving_a_link_renames_it_without_following(tree: Path) -> None:
    """A moved link remains a link to the original target."""
    link = tree / "link"
    os.symlink(tree / "notes.txt", link)
    moved = Path(content.move_entry(str(link), str(tree / "Zeta"))["path"])
    assert moved == tree.resolve() / "Zeta" / "link" and moved.is_symlink()
    assert not link.is_symlink() and (tree / "notes.txt").read_text() == "hello"


@pytest.mark.usefixtures("symlinks")
def test_moving_a_link_across_volumes_is_refused(tree: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """A link that cannot be renamed is not copied through; the caller gets a clear refusal."""
    link = tree / "link"
    os.symlink(tree / "notes.txt", link)

    def cross_device(source: Any, destination: Any) -> None:
        raise OSError("cross-device link")

    monkeypatch.setattr(os, "rename", cross_device)
    with pytest.raises(ValueError, match="another volume"):
        content.move_entry(str(link), str(tree / "Zeta"))
    assert link.is_symlink() and not (tree / "Zeta" / "link").exists()
