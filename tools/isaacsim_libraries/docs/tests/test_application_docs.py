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

"""Check application discovery and rendering of canonical Markdown references."""

from __future__ import annotations

import ast
import os
import shutil
from pathlib import Path

import pytest
from sphinx.testing.util import SphinxTestApp, _clean_up_global_state

from tools.isaacsim_libraries.docs.incremental import capture_source_state, restore_source_times
from tools.isaacsim_libraries.docs.isaacsim_libraries import GenerationError, _generate_applications


def _read_exclude_patterns() -> list[str]:
    """Read the production exclusions without loading native API dependencies.

    Returns:
        The Sphinx configuration's exclude_patterns value.
    """
    configuration = Path(__file__).resolve().parents[1] / "conf.py"
    for node in ast.parse(configuration.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == "exclude_patterns" for target in node.targets
        ):
            return ast.literal_eval(node.value)
    raise AssertionError("Production Sphinx configuration must define exclude_patterns")


def test_application_docs_render_and_refresh(tmp_path: Path) -> None:
    """Publish documented apps and rebuild includes after their canonical source changes.

    Args:
        tmp_path: Temporary test directory.
    """
    repository = tmp_path / "repo"
    apps = repository / "source/applications/apps"
    app_root = apps / "viewer"
    docs = app_root / "docs"
    docs.mkdir(parents=True)
    (docs / "index.rst").write_text(
        "Viewer\n======\n\n.. toctree::\n\n   controls\n   nested/usage\n", encoding="utf-8"
    )
    (docs / "controls.rst").write_text(
        ".. include:: ../CONTROLS.md\n   :parser: myst_parser.sphinx_\n",
        encoding="utf-8",
    )
    controls = app_root / "CONTROLS.md"
    controls.write_text("# Viewer controls\n\n## Playback\n\nPress **Space** to pause.\n", encoding="utf-8")
    (docs / "nested").mkdir()
    usage = docs / "nested/usage.rst"
    usage.write_text(
        "Use the viewer\n==============\n\nInitial instructions.\n\n.. note::\n\n"
        "   .. include:: ../../NOTES.md\n      :parser: myst_parser.sphinx_\n",
        encoding="utf-8",
    )
    (app_root / "NOTES.md").write_text("Keep the window open.\n", encoding="utf-8")
    original_time = 1_600_000_000_000_000_000
    for page in (controls, usage):
        os.utime(page, ns=(original_time, original_time))
    (app_root / "README_INTERNAL.md").write_text("Private notes\n", encoding="utf-8")
    (docs / "images").mkdir()
    (docs / "images/icon.svg").write_text("<svg/>", encoding="utf-8")
    (apps / "undocumented").mkdir()
    (apps / "undocumented/README.md").write_text("Not a site guide\n", encoding="utf-8")
    source = tmp_path / "source"
    _generate_applications(repository, source)
    assert (source / "applications/viewer/docs/index.rst").is_file()
    assert not (source / "applications/undocumented").exists()
    assert not (source / "applications/viewer/README_INTERNAL.md").exists()
    assert (source / "applications/viewer/docs/images/icon.svg").is_file()
    (source / "conf.py").write_text(
        "extensions = ['myst_parser']\nhtml_theme = 'basic'\n" f"exclude_patterns = {_read_exclude_patterns()!r}\n",
        encoding="utf-8",
    )
    (source / "index.rst").write_text(
        "Guides\n======\n\n.. toctree::\n\n   applications/viewer/docs/index\n", encoding="utf-8"
    )
    _clean_up_global_state()
    app = SphinxTestApp(srcdir=source)
    try:
        app.build()
        assert not app.warning.getvalue()
        output = app.outdir / "applications/viewer/docs/controls.html"
        assert "Space" in output.read_text(encoding="utf-8")
        assert not (app.outdir / "applications/viewer/CONTROLS.html").exists()
        usage_output = app.outdir / "applications/viewer/docs/nested/usage.html"
        assert "Keep the window open." in usage_output.read_text(encoding="utf-8")
        assert not (app.outdir / "applications/viewer/NOTES.html").exists()

        capture_source_state(source)
        controls.write_text("# Viewer controls\n\n## Playback\n\nPress **Enter** to continue.\n", encoding="utf-8")
        usage.write_text(usage.read_text(encoding="utf-8").replace("Initial", "Updated"), encoding="utf-8")
        # Restored archives and checkouts can change content without increasing its timestamp.
        for page in (controls, usage):
            os.utime(page, ns=(original_time, original_time))
        shutil.rmtree(source / "applications")
        _generate_applications(repository, source)
        restore_source_times(source)
        app.build()
        html = output.read_text(encoding="utf-8")
        assert "Enter" in html
        assert "Space" not in html
        assert "Updated instructions." in usage_output.read_text(encoding="utf-8")
        assert "Initial instructions." not in usage_output.read_text(encoding="utf-8")
        assert not app.warning.getvalue()
    finally:
        app.cleanup()


def test_application_markdown_include_cannot_follow_external_symlink(tmp_path: Path) -> None:
    """Reject app-root Markdown links to files outside the application.

    Args:
        tmp_path: Temporary test directory.
    """
    app_root = tmp_path / "repo/source/applications/apps/viewer"
    docs = app_root / "docs"
    docs.mkdir(parents=True)
    (docs / "index.rst").write_text("Viewer\n======\n\n.. include:: ../NOTES.md\n", encoding="utf-8")
    private = tmp_path / "private.md"
    private.write_text("Private notes", encoding="utf-8")
    (app_root / "NOTES.md").symlink_to(private)
    with pytest.raises(GenerationError, match="Application include escapes"):
        _generate_applications(tmp_path / "repo", tmp_path / "source")


@pytest.mark.parametrize("link_path", ["docs", "docs/index.rst", "docs/nested", "docs/private.txt"])
def test_application_docs_reject_external_symlinks(tmp_path: Path, link_path: str) -> None:
    """Reject escaping file and directory links before copying any documentation.

    Args:
        tmp_path: Temporary test directory.
        link_path: Application-relative path of the escaping symlink.
    """
    repository = tmp_path / "repo"
    app_root = repository / "source/applications/apps/viewer"
    docs = app_root / "docs"
    docs.mkdir(parents=True)
    (docs / "index.rst").write_text("Viewer\n======\n", encoding="utf-8")
    private = tmp_path / "private"
    private.mkdir()
    (private / "index.rst").write_text("Private notes\n=============\n", encoding="utf-8")
    link = app_root / link_path
    if link.is_dir():
        shutil.rmtree(link)
    elif link.exists():
        link.unlink()
    if link.suffix:
        link.symlink_to(private / "index.rst")
    else:
        link.symlink_to(private, target_is_directory=True)
    source = tmp_path / "source"
    with pytest.raises(GenerationError, match="Application documentation escapes"):
        _generate_applications(repository, source)
    assert not (source / "applications/viewer").exists()


@pytest.mark.parametrize("include_path", ["outside", "absolute", "../NOTES.txt", "../notes/details.md"])
def test_application_docs_reject_unsupported_includes(tmp_path: Path, include_path: str) -> None:
    """Report unsupported includes instead of generating a broken or leaking page.

    Args:
        tmp_path: Temporary test directory.
        include_path: Relative include or fixture selecting an outside or absolute path.
    """
    repository = tmp_path / "repo"
    app_root = repository / "source/applications/apps/viewer"
    docs = app_root / "docs"
    docs.mkdir(parents=True)
    private = tmp_path / "private.rst"
    private.write_text("Private notes", encoding="utf-8")
    if include_path == "outside":
        include_path = os.path.relpath(private, docs)
    elif include_path == "absolute":
        include_path = str(private)
    (docs / "index.rst").write_text(f"Viewer\n======\n\n.. include:: {include_path}\n", encoding="utf-8")
    with pytest.raises(GenerationError, match="Application include") as error:
        _generate_applications(repository, tmp_path / "source")
    assert include_path in str(error.value)
    assert "index.rst" in str(error.value)
    assert not (tmp_path / "source/applications/viewer").exists()


def test_application_docs_allow_local_includes_and_symlinks(tmp_path: Path) -> None:
    """Keep local RST includes, standard Docutils includes, and contained links usable.

    Args:
        tmp_path: Temporary test directory.
    """
    repository = tmp_path / "repo"
    app_root = repository / "source/applications/apps/viewer"
    docs = app_root / "docs"
    docs.mkdir(parents=True)
    (docs / "index.rst").write_text(
        "Viewer\n======\n\n.. include:: fragments/usage.rst\n\n.. include:: <isonum.txt>\n", encoding="utf-8"
    )
    fragments = app_root / "fragments"
    fragments.mkdir()
    (fragments / "usage.rst").write_text("Use the viewer.", encoding="utf-8")
    (docs / "fragments").symlink_to(fragments, target_is_directory=True)
    source = tmp_path / "source"
    _generate_applications(repository, source)
    copied = source / "applications/viewer/docs/fragments/usage.rst"
    assert copied.read_text(encoding="utf-8") == "Use the viewer."
    assert not copied.parent.is_symlink()


def test_application_docs_reject_directory_cycles(tmp_path: Path) -> None:
    """Reject a contained directory cycle rather than recursing during staging.

    Args:
        tmp_path: Temporary test directory.
    """
    repository = tmp_path / "repo"
    docs = repository / "source/applications/apps/viewer/docs"
    docs.mkdir(parents=True)
    (docs / "index.rst").write_text("Viewer\n======\n", encoding="utf-8")
    (docs / "loop").symlink_to(docs, target_is_directory=True)
    with pytest.raises(GenerationError, match="directory cycle"):
        _generate_applications(repository, tmp_path / "source")
