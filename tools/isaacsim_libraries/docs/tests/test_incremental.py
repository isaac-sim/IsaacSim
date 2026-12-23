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

"""Check cache preservation across complete source regeneration."""

import os
import shutil
from pathlib import Path
from types import SimpleNamespace

from tools.isaacsim_libraries.docs.incremental import capture_source_state, remove_deleted_pages, restore_source_times
from tools.isaacsim_libraries.docs.isaacsim_libraries_native_api import stabilize_reference_lists


def test_regeneration_preserves_only_unchanged_timestamps(tmp_path: Path) -> None:
    """Retain cached pages while exposing edits, additions, and deletions to Sphinx."""
    source = tmp_path / "source"
    source.mkdir()
    old_time = 1_600_000_000_000_000_000
    for name in ("same.rst", "changed.rst", "removed.rst"):
        path = source / name
        path.write_text("original", encoding="utf-8")
        os.utime(path, ns=(old_time, old_time))
    capture_source_state(source)
    shutil.rmtree(source)
    source.mkdir()
    for name, content in (("same.rst", "original"), ("changed.rst", "edited"), ("added.rst", "new")):
        (source / name).write_text(content, encoding="utf-8")
    restore_source_times(source)
    assert (source / "same.rst").stat().st_mtime_ns == old_time
    assert (source / "changed.rst").stat().st_mtime_ns > old_time
    assert (source / "added.rst").stat().st_mtime_ns > old_time
    assert not (source / "removed.rst").exists()
    assert not (tmp_path / "source-state.json").exists()


def test_first_build_without_snapshot(tmp_path: Path) -> None:
    """Allow Sphinx integrations that generate their sources without the driver."""
    restore_source_times(tmp_path / "source")


def test_overload_reference_order_is_deterministic(tmp_path: Path) -> None:
    """Keep function names alphabetical and equal-name overloads stable."""
    xml = tmp_path / "xml"
    xml.mkdir()
    (xml / "index.xml").write_text(
        '<doxygenindex><compound kind="file" refid="header"><name>Demo.hpp</name>'
        '<member kind="function" refid="z"><name>add</name></member>'
        '<member kind="function" refid="y"><name>add</name></member>'
        '<member kind="function" refid="a"><name>subtract</name></member>'
        "</compound></doxygenindex>",
        encoding="utf-8",
    )
    native = tmp_path / "native"
    native.mkdir()
    page = native / "file.rst"
    prefix = "Functions\n---------\n\n"
    for order in (("z", "a", "y"), ("a", "y", "z")):
        page.write_text(prefix + "".join(f"- :ref:`exhale_function_{item}`\n\n" for item in order), encoding="utf-8")
        stabilize_reference_lists(native, xml)
        assert page.read_text(encoding="utf-8") == prefix + "".join(
            f"- :ref:`exhale_function_{item}`\n\n" for item in ("y", "z", "a")
        )


def test_incremental_removes_deleted_html(tmp_path: Path) -> None:
    """Do not keep serving removed pages after a successful incremental build."""
    deleted = tmp_path / "removed.html"
    retained = tmp_path / "retained.html"
    deleted.touch()
    retained.touch()
    app = SimpleNamespace(
        builder=SimpleNamespace(format="html", get_outfilename=lambda name: tmp_path / f"{name}.html")
    )
    assert remove_deleted_pages(app, None, set(), set(), {"removed"}) == []
    assert not deleted.exists()
    assert retained.exists()
