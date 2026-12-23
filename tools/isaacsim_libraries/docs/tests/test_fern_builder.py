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

"""Check complete navigation and cross-page reference validation for Fern exports."""

import json
import re
from collections import Counter
from pathlib import Path
from types import SimpleNamespace
from urllib.parse import urlsplit

import pytest
from docutils import nodes
from docutils.utils import new_document
from sphinx import addnodes
from sphinx.errors import SphinxError

from tools.isaacsim_libraries.docs import build_fern
from tools.isaacsim_libraries.docs.fern_builder import (
    FernBuilder,
    make_navigation,
    make_routes,
    validate_pages,
)


def test_routes_disambiguate_normalized_names() -> None:
    routes = make_routes({"index", "api/Foo_bar", "api/foo-bar"})
    assert routes["index"] == "/overview"
    assert len(set(routes.values())) == 3
    assert routes["api/Foo_bar"] != routes["api/foo-bar"]


@pytest.mark.parametrize("added", ["api/Foo_bar", "api/foo_bar", "Overview"])
def test_adding_a_colliding_document_keeps_existing_routes(added: str) -> None:
    existing = make_routes({"index", "api/foo-bar", "overview"})
    routes = make_routes({"index", "api/foo-bar", "overview", added})
    assert {name: routes[name] for name in existing} == existing
    assert routes[added].startswith("/" + make_routes({added})[added].lstrip("/") + "-")


def test_root_document_keeps_overview_route_over_a_page_named_overview() -> None:
    routes = make_routes({"index", "overview"})
    assert routes["index"] == "/overview"
    assert routes["overview"].startswith("/overview-")


def test_navigation_keeps_unlisted_pages_and_shared_targets_once() -> None:
    names = {"index", "guide", "api", "shared", "orphan"}
    nav = make_navigation(
        "index",
        {"index": ["guide", "api"], "guide": ["shared"], "api": ["shared"]},
        {name: name.title() for name in names},
        names,
    )

    def paths(entries: list[dict]) -> list[str]:
        return [
            path
            for item in entries
            for path in ([item["path"]] if "path" in item else []) + paths(item.get("contents", []))
        ]

    assert set(paths(nav)) == {f"site/pages/{name}.mdx" for name in names}
    assert len(paths(nav)) == len(names)
    assert nav[1]["section"] == "Guide"


def test_site_brand_and_sidebar_styles_target_the_published_home_route() -> None:
    configuration = json.loads((build_fern.FERN / "site-config.json").read_text())
    root = "index"
    routes = make_routes({root, "guide"})
    basepath = urlsplit("https://" + configuration["instances"][0]["url"]).path.rstrip("/")
    assert configuration["logo"]["href"] == basepath + routes[root]
    styles = (build_fern.FERN / configuration["css"]).read_text()
    sidebar_hrefs = set(re.findall(r'href="([^"]+)"', styles))
    assert sidebar_hrefs == {configuration["logo"]["href"], configuration["logo"]["href"] + "/"}
    assert "landing-page" not in configuration
    navigation = make_navigation(root, {root: ["guide"]}, {root: "Home", "guide": "Guide"}, set(routes))
    assert navigation == [
        {"page": "Home", "path": "site/pages/index.mdx"},
        {"page": "Guide", "path": "site/pages/guide.mdx"},
    ]


def test_export_navigation_preserves_nested_toctree_labels_without_renaming_pages(tmp_path, monkeypatch) -> None:
    titles = {
        "index": "Docs home",
        "libraries/index": "Libraries",
        "libraries/runtime/index": "Build simulation applications",
        "libraries/runtime/api": "Runtime Python API",
        "examples/index": "Examples",
        "examples/language": "Examples by language",
        "orphan": "Unlisted reference",
    }
    entries = {
        "index": [("Library reference", "libraries/index"), (None, "examples/index")],
        "libraries/index": [("isaacsim_application", "libraries/runtime/index")],
        "libraries/runtime/index": [("Python API", "libraries/runtime/api")],
        "examples/index": [("By language", "examples/language"), ("Runtime shortcut", "libraries/runtime/index")],
    }
    tocs = {parent: nodes.bullet_list("", addnodes.toctree(entries=children)) for parent, children in entries.items()}
    environment = SimpleNamespace(
        found_docs=set(titles),
        titles={name: nodes.title("", title) for name, title in titles.items()},
        toctree_includes={parent: [target for _, target in children] for parent, children in entries.items()},
        tocs=tocs,
    )
    pages = [
        {"docname": name, "title": title, "route": "/" + name, "anchors": [], "links": []}
        for name, title in titles.items()
    ]
    builder = SimpleNamespace(
        env=environment,
        config=SimpleNamespace(root_doc="index"),
        pages=pages,
        assets={},
        node_counts=Counter(),
        api_counts=Counter(),
        outdir=tmp_path,
    )
    monkeypatch.setattr(
        "tools.isaacsim_libraries.docs.fern_builder.subprocess.check_output", lambda *a, **kw: "revision"
    )
    FernBuilder.finish(builder)
    navigation = json.loads((tmp_path / "navigation.json").read_text())
    libraries, examples, additional = navigation[1:]
    assert libraries["section"] == "Library reference"
    assert libraries["collapsed"] is True
    runtime = libraries["contents"][0]
    assert runtime["section"] == "isaacsim_application"
    assert runtime["collapsed"] is True
    assert runtime["path"] == "site/pages/libraries/runtime/index.mdx"
    assert runtime["contents"] == [{"page": "Python API", "path": "site/pages/libraries/runtime/api.mdx"}]
    assert examples["section"] == "Examples"
    assert examples["contents"] == [{"page": "By language", "path": "site/pages/examples/language.mdx"}]
    assert additional["hidden"] is True and additional["collapsed"] is True
    assert additional["contents"] == [{"page": "Unlisted reference", "path": "site/pages/orphan.mdx"}]
    manifest = json.loads((tmp_path / "manifest.json").read_text())
    assert {page["docname"]: page["title"] for page in manifest["pages"]} == titles


@pytest.mark.parametrize("link", ["#missing", "/other#missing", "/absent"])
def test_missing_local_targets_fail(link: str) -> None:
    pages = [
        {
            "docname": "index",
            "route": "/overview",
            "anchors": ["here"],
            "links": [link],
        },
        {"docname": "other", "route": "/other", "anchors": ["there"], "links": []},
    ]
    with pytest.raises(SphinxError):
        validate_pages(pages, {"index", "other"})


def test_complete_export_accepts_fragment_and_external_links() -> None:
    pages = [
        {
            "docname": "index",
            "route": "/overview",
            "anchors": ["a:b"],
            "links": [
                "#a%3Ab",
                "/overview#a:b",
                "https://example.org/other",
                "../assets/image.png",
            ],
        }
    ]
    validate_pages(pages, {"index"})
    with pytest.raises(SphinxError, match="missing"):
        validate_pages(pages, {"index", "unexported"})


def test_rejected_site_restores_working_pages_and_navigation(tmp_path, monkeypatch) -> None:
    import subprocess

    monkeypatch.setattr(build_fern, "FERN", tmp_path)
    old = tmp_path / "site"
    old.mkdir()
    (old / "page.mdx").write_text("Working site")
    (tmp_path / "docs.yml").write_text("Previous navigation")
    (tmp_path / "site-config.json").write_text(json.dumps({"title": "Docs"}))
    pending = tmp_path / ".site-pending"
    pending.mkdir()
    (pending / "navigation.json").write_text("[]")
    (pending / "page.mdx").write_text("Invalid MDX")

    def reject(*args, **kwargs):
        raise subprocess.CalledProcessError(1, "fern")

    monkeypatch.setattr(build_fern.subprocess, "run", reject)
    with pytest.raises(subprocess.CalledProcessError):
        build_fern.install_site(pending)
    assert (old / "page.mdx").read_text() == "Working site"
    assert (tmp_path / "docs.yml").read_text() == "Previous navigation"
    assert (pending / "page.mdx").read_text() == "Invalid MDX"  # Kept for diagnosis.
    assert not (tmp_path / ".site-previous").exists()
    assert not (tmp_path / ".site-previous.json").exists()


def _stub_main(tmp_path, monkeypatch, *, build_result=0, render_result=0):
    """Run build_fern.main against a temporary site with stubbed build and render steps."""
    monkeypatch.setattr(build_fern, "FERN", tmp_path)
    calls = []
    monkeypatch.setattr(build_fern.build_docs, "main", lambda args: calls.append(("build", args)) or build_result)
    monkeypatch.setattr(build_fern.build_docs, "build_environment", dict)
    monkeypatch.setattr(
        build_fern.subprocess,
        "run",
        lambda command, **kwargs: calls.append(("render", command)) or SimpleNamespace(returncode=render_result),
    )
    monkeypatch.setattr(build_fern, "install_site", lambda pending: calls.append(("install", pending)) or 0)
    return calls


def test_failed_source_build_stops_before_rendering(tmp_path, monkeypatch) -> None:
    calls = _stub_main(tmp_path, monkeypatch, build_result=3)
    assert build_fern.main(["--sphinx-only", "--jobs", "2"]) == 3
    assert calls == [("build", ["--jobs", "2", "--sphinx-only"])]


def test_failed_render_keeps_working_site(tmp_path, monkeypatch) -> None:
    (tmp_path / "site").mkdir()
    (tmp_path / "site/page.mdx").write_text("Working site")
    (tmp_path / ".site-pending").mkdir()
    (tmp_path / ".site-pending/stale.mdx").write_text("Stale export")
    calls = _stub_main(tmp_path, monkeypatch, render_result=1)
    assert build_fern.main(["--no-build"]) == 1
    assert [kind for kind, _ in calls] == ["build", "render"]
    assert calls[1][1][-1] == str(tmp_path / ".site-pending")
    assert not (tmp_path / ".site-pending/stale.mdx").exists()
    assert (tmp_path / "site/page.mdx").read_text() == "Working site"


def test_successful_render_installs_pending_site(tmp_path, monkeypatch) -> None:
    calls = _stub_main(tmp_path, monkeypatch)
    assert build_fern.main([]) == 0
    assert calls[-1] == ("install", tmp_path / ".site-pending")


def test_symlinked_pending_site_is_refused(tmp_path, monkeypatch) -> None:
    target = tmp_path / "elsewhere"
    target.mkdir()
    (target / "keep.txt").write_text("Not Fern output")
    (tmp_path / ".site-pending").symlink_to(target)
    calls = _stub_main(tmp_path, monkeypatch)
    with pytest.raises(RuntimeError, match="symlink"):
        build_fern.main([])
    assert [kind for kind, _ in calls] == ["build"]
    assert (target / "keep.txt").read_text() == "Not Fern output"


def test_written_page_frontmatter_is_valid_and_keeps_the_exact_title(tmp_path) -> None:
    title = 'Use isaacsim::core "quoted" titles: a*b'
    document = new_document("api/type.rst")
    document += nodes.section("", nodes.title("", title), nodes.paragraph("", "Body."), ids=["type"])
    builder = SimpleNamespace(
        env=SimpleNamespace(titles={"api/type": nodes.title("", title)}),
        routes={"api/type": "/api/type"},
        outdir=tmp_path,
        asset_url=None,
        pages=[],
        node_counts=Counter(),
        api_counts=Counter(),
    )
    FernBuilder.write_doc(builder, "api/type", document)
    text = (tmp_path / "pages/api/type.mdx").read_text()
    _, frontmatter, body = text.split("---\n", 2)
    fields = dict(line.split(": ", 1) for line in frontmatter.strip().splitlines())
    assert json.loads(fields["title"]) == 'Use `isaacsim::core` "quoted" titles: a*b'
    assert json.loads(fields["headline"]) == title
    assert json.loads(fields["slug"]) == "api/type"
    assert body.strip() == '<span id="type" />\n\nBody.'
    assert builder.pages[0]["route"] == "/api/type"


@pytest.mark.parametrize("had_site", [True, False])
def test_interrupted_install_recovers_on_next_run(tmp_path, monkeypatch, had_site) -> None:
    monkeypatch.setattr(build_fern, "FERN", tmp_path)
    (tmp_path / "site").mkdir()
    (tmp_path / "site/page.mdx").write_text("Unvalidated replacement")
    if had_site:
        (tmp_path / ".site-previous").mkdir()
        (tmp_path / ".site-previous/page.mdx").write_text("Working site")
    (tmp_path / "docs.yml").write_text("Unvalidated navigation")
    (tmp_path / ".site-previous.json").write_text(
        json.dumps({"had_site": had_site, "docs": "Previous navigation" if had_site else None})
    )
    build_fern.recover_site()
    build_fern.recover_site()  # Recovery remains safe when called again at installation.
    if had_site:
        assert (tmp_path / "site/page.mdx").read_text() == "Working site"
        assert (tmp_path / "docs.yml").read_text() == "Previous navigation"
    else:
        assert not (tmp_path / "site").exists()
        assert not (tmp_path / "docs.yml").exists()
    assert not (tmp_path / ".site-previous.json").exists()


def test_interrupt_after_commit_keeps_validated_site(tmp_path, monkeypatch) -> None:
    monkeypatch.setattr(build_fern, "FERN", tmp_path)
    (tmp_path / "site").mkdir()
    (tmp_path / "site/page.mdx").write_text("Old site")
    (tmp_path / "site-config.json").write_text('{"title": "Docs"}')
    pending = tmp_path / ".site-pending"
    pending.mkdir()
    (pending / "navigation.json").write_text("[]")
    (pending / "page.mdx").write_text("Validated site")
    monkeypatch.setattr(build_fern.subprocess, "run", lambda *args, **kwargs: None)
    unlink = Path.unlink

    def interrupt(path, *args, **kwargs):
        unlink(path, *args, **kwargs)
        if path.name == ".site-previous.json":
            raise KeyboardInterrupt

    monkeypatch.setattr(Path, "unlink", interrupt)
    with pytest.raises(KeyboardInterrupt):
        build_fern.install_site(pending)
    build_fern.recover_site()
    assert (tmp_path / "site/page.mdx").read_text() == "Validated site"
    assert json.loads((tmp_path / "docs.yml").read_text())["title"] == "Docs"


def test_download_asset_uses_source_relative_path(tmp_path) -> None:
    source = tmp_path / "source"
    output = tmp_path / "output"
    (source / "guide").mkdir(parents=True)
    (source / "guide/file.zip").write_bytes(b"download")
    builder = SimpleNamespace(srcdir=source, outdir=output, assets={})
    result = FernBuilder.asset_url(builder, "/guide/file.zip", "guide/index")
    assert result.startswith("../../assets/")
    assert (output / "pages/guide" / result).resolve().read_bytes() == b"download"
    with pytest.raises(SphinxError, match="Missing Fern asset"):
        FernBuilder.asset_url(builder, "/file.zip", "guide/index")
