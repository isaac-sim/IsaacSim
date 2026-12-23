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

"""Export the complete resolved Sphinx documentation graph as a Fern site."""

from __future__ import annotations

import hashlib
import json
import posixpath
import re
import shutil
import subprocess
from collections import Counter
from pathlib import Path
from typing import Any
from urllib.parse import unquote, urlsplit

from docutils import nodes
from sphinx import addnodes
from sphinx.builders import Builder
from sphinx.errors import SphinxError

from tools.isaacsim_libraries.docs.fern_renderer import format_title, render_document


def make_routes(docnames: set[str]) -> dict[str, str]:
    """Assign stable, unique Fern URL paths to every source document.

    The root document and documents whose names are already valid slugs claim their
    paths first, so adding a page with a colliding normalized name cannot move them.

    Args:
        docnames: Sphinx document names, without source suffixes.

    Returns:
        Mapping from each document name to its absolute Fern route.

    Raises:
        SphinxError: Two documents still map to the same route after disambiguation.
    """

    def slug(name: str) -> str:
        return "overview" if name == "index" else re.sub(r"[^a-z0-9/-]+", "-", name.lower()).strip("-")

    routes: dict[str, str] = {}
    used: set[str] = set()
    slugs = {name: slug(name) for name in docnames}
    for name in sorted(docnames, key=lambda doc: (doc != "index", slugs[doc] != doc, doc)):
        route = "/" + slugs[name]
        if route in used:
            route += "-" + hashlib.sha256(name.encode()).hexdigest()[:10]
        if route in used:
            raise SphinxError(f"Duplicate Fern route: {name}")
        used.add(route)
        routes[name] = route
    return routes


def make_navigation(
    root: str,
    children: dict[str, list[str]],
    titles: dict[str, str],
    docnames: set[str],
    labels: dict[tuple[str, str], str] | None = None,
) -> list[dict[str, Any]]:
    """Preserve Sphinx's ordered hierarchy and edge labels as collapsible sections."""
    visited: set[str] = set()
    labels = labels or {}

    def entry(name: str, parent: str | None = None) -> dict[str, Any] | None:
        if name in visited or name not in docnames:
            return None
        visited.add(name)
        nested = [item for child in children.get(name, []) if (item := entry(child, name)) is not None]
        title = titles.get(name, name)
        if parent is not None:
            title = labels.get((parent, name), title)
        result: dict[str, Any] = {
            "section" if nested else "page": title,
            "path": f"site/pages/{name}.mdx",
        }
        if nested:
            result["contents"] = nested
            result["collapsed"] = True
        return result

    visited.add(root)
    # Keep the home page in Fern's navigation graph so it receives the same
    # sidebar as other pages. Its redundant sidebar row is hidden by site CSS.
    navigation = [{"page": titles[root], "path": f"site/pages/{root}.mdx"}]
    navigation.extend(item for name in children.get(root, []) if (item := entry(name, root)) is not None)
    remaining = [item for name in sorted(docnames - visited) if (item := entry(name)) is not None]
    if remaining:
        navigation.append({"section": "Additional reference", "hidden": True, "collapsed": True, "contents": remaining})
    return navigation


def validate_pages(pages: list[dict[str, Any]], expected: set[str]) -> None:
    """Require every source document and every linked local anchor in the export.

    Args:
        pages: Exported page records with document names, routes, anchors, and links.
        expected: Every document name Sphinx found.

    Raises:
        SphinxError: A document is missing or duplicated, or a local link has no target.
    """
    actual = {page["docname"] for page in pages}
    if expected != actual or len(pages) != len(actual):
        raise SphinxError(f"Incomplete or duplicate Fern export; missing {sorted(expected - actual)}")
    by_route = {page["route"]: page for page in pages}
    if len(by_route) != len(pages):
        raise SphinxError("Duplicate Fern page routes")
    for page in pages:
        for link in page["links"]:
            parts = urlsplit(link)
            if parts.scheme or parts.netloc:
                continue
            if parts.path and not parts.path.startswith("/"):
                continue  # Copied assets use relative file paths.
            target = by_route.get(parts.path or page["route"])
            if target is None:
                raise SphinxError(f"Unknown Fern route in {page['docname']}: {link}")
            if parts.fragment and unquote(parts.fragment) not in target["anchors"]:
                raise SphinxError(f"Missing Fern anchor in {page['docname']}: {link}")


class FernBuilder(Builder):
    """Render all guides and API descriptions after Sphinx resolves their references."""

    name = "fern"
    format = "html"
    math_renderer_name = "mathjax"
    supported_image_types = [
        "image/svg+xml",
        "image/png",
        "image/jpeg",
        "image/gif",
        "image/webp",
    ]
    allow_parallel = False
    epilog = "Fern pages and coverage manifest are in %(outdir)s."

    def init(self) -> None:
        """Initialize state for an all-document export."""
        self.pages: list[dict[str, Any]] = []
        self.assets: dict[str, str] = {}
        self.routes: dict[str, str] = {}
        self.node_counts: Counter[str] = Counter()
        self.api_counts: Counter[str] = Counter()

    def get_outdated_docs(self) -> set[str]:
        """Revalidate every document, including links to otherwise unchanged pages."""
        return set(self.env.found_docs)

    def get_target_uri(self, docname: str, typ: str | None = None) -> str:
        """Keep Sphinx's relative-link semantics until the MDX renderer rewrites them."""
        return docname + ".html"

    def prepare_writing(self, docnames: set[str]) -> None:
        """Set a complete route map before writing any page."""
        self.routes = make_routes(set(self.env.found_docs))

    def asset_url(self, uri: str, docname: str) -> str:
        """Copy an included asset and return its path relative to the output MDX page.

        Args:
            uri: Image or download URI from the resolved document.
            docname: Document that references the asset.

        Returns:
            The URI unchanged when external, otherwise the copied asset's relative path.

        Raises:
            SphinxError: The local asset file does not exist.
        """
        parts = urlsplit(uri)
        if parts.scheme or parts.netloc:
            return uri
        source = Path(self.srcdir) / unquote(parts.path).lstrip("/")
        if not source.is_file() and not parts.path.startswith("/"):
            source = Path(self.srcdir) / Path(docname).parent / unquote(parts.path)
        source = source.resolve()
        if not source.is_file():
            raise SphinxError(f"Missing Fern asset in {docname}: {uri}")
        digest = hashlib.sha256(source.read_bytes()).hexdigest()
        filename = digest[:16] + "-" + re.sub(r"[^A-Za-z0-9._-]", "-", source.name)
        destination = Path(self.outdir) / "assets" / filename
        destination.parent.mkdir(parents=True, exist_ok=True)
        if not destination.exists():
            shutil.copyfile(source, destination)
        self.assets[str(source)] = "assets/" + filename
        relative = posixpath.relpath("assets/" + filename, "pages/" + posixpath.dirname(docname))
        return relative + ("#" + parts.fragment if parts.fragment else "")

    def write_doc(self, docname: str, doctree: nodes.document) -> None:
        """Write one resolved document and retain its anchors and links for validation."""
        rendered = render_document(doctree, docname, self.routes, asset_url=self.asset_url)
        title = self.env.titles[docname].astext() if docname in self.env.titles else docname
        path = Path(self.outdir) / "pages" / (docname + ".mdx")
        path.parent.mkdir(parents=True, exist_ok=True)
        header = (
            "---\ntitle: "
            + json.dumps(format_title(title))
            + "\nheadline: "
            + json.dumps(title)
            + "\nslug: "
            + json.dumps(self.routes[docname].lstrip("/"))
            + "\n---\n\n"
        )
        path.write_text(header + rendered.body.rstrip() + "\n", encoding="utf-8")
        self.node_counts.update(rendered.node_counts)
        self.api_counts.update(node.get("domain", "unknown") for node in doctree.findall() if node.tagname == "desc")
        self.pages.append(
            {
                "docname": docname,
                "route": self.routes[docname],
                "title": title,
                "file": str(path.relative_to(self.outdir)),
                "anchors": sorted(rendered.anchors),
                "links": sorted(rendered.links),
            }
        )

    def finish(self) -> None:
        """Reject incomplete exports and write navigation and a coverage manifest."""
        expected = set(self.env.found_docs)
        validate_pages(self.pages, expected)
        titles = {name: title.astext() for name, title in self.env.titles.items()}
        labels = {}
        for parent, toc in self.env.tocs.items():
            for tree in toc.findall(addnodes.toctree):
                for label, target in tree["entries"]:
                    if label is not None:
                        labels.setdefault((parent, target), label)
        navigation = make_navigation(self.config.root_doc, self.env.toctree_includes, titles, expected, labels)
        manifest = {
            "schema": 1,
            "pages": sorted(self.pages, key=lambda page: page["docname"]),
            "assets": sorted(set(self.assets.values())),
            "node_counts": dict(sorted(self.node_counts.items())),
            "api_descriptions": dict(sorted(self.api_counts.items())),
            "expected_pages": len(expected),
            "source_revision": subprocess.check_output(
                ["git", "rev-parse", "HEAD"], cwd=Path(__file__).resolve().parents[3], text=True
            ).strip(),
        }
        for filename, data in (
            ("manifest.json", manifest),
            ("navigation.json", navigation),
        ):
            (Path(self.outdir) / filename).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def setup(app: Any) -> dict[str, bool]:
    """Register the Fern output builder with the existing documentation pipeline."""
    app.add_builder(FernBuilder)
    return {"parallel_read_safe": True, "parallel_write_safe": False}
