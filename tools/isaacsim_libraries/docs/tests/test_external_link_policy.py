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

"""Keep internal-only documentation hosts out of published pages.

The documentation build only exercises the passing path, so these tests pin
the failing paths: a regression in the check itself must not disarm it.
"""

from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

import pytest
from docutils import nodes
from sphinx.testing.util import SphinxTestApp, _clean_up_global_state

from tools.isaacsim_libraries.docs.external_link_policy import INTERNAL_HOST, check_doctree, check_url

INTERNAL_URL = f"http://{INTERNAL_HOST}/omni_physics/110.0/index.html"
PUBLIC_URL = "https://docs.omniverse.nvidia.com/kit/docs/omni_physics/latest/index.html"


def document(*children: nodes.Node) -> nodes.document:
    """Create a bare document holding the given nodes."""
    tree = nodes.document(None, None)
    tree.extend(children)
    return tree


@contextmanager
def build(tmp_path: Path, content: str, suffix: str) -> Iterator[SphinxTestApp]:
    """Build a one-page project with the link policy enabled, then restore Sphinx's global state."""
    source = tmp_path / "source"
    source.mkdir()
    (source / "conf.py").write_text(
        "extensions = ['myst_parser', 'tools.isaacsim_libraries.docs.external_link_policy']\nhtml_theme = 'basic'\n",
        encoding="utf-8",
    )
    (source / f"index.{suffix}").write_text(content, encoding="utf-8")
    app = SphinxTestApp(srcdir=source, buildername="html", freshenv=True)
    try:
        app.build(force_all=True)
        yield app
    finally:
        app.cleanup()
        _clean_up_global_state()


@pytest.mark.parametrize("url", [INTERNAL_URL, f"//{INTERNAL_HOST}./index.html"])
def test_internal_host_is_rejected(url: str) -> None:
    """Reject the internal host, including a protocol-relative link with a trailing dot."""
    with pytest.raises(ValueError, match="internal-only host"):
        check_url(url, docname="index")


@pytest.mark.parametrize(
    "url",
    [PUBLIC_URL, f"https://example.com/?next={INTERNAL_URL}", f"https://{INTERNAL_HOST}.example.com/"],
)
def test_only_the_exact_host_is_rejected(url: str) -> None:
    """Ignore mentions of the internal host outside the link target's hostname."""
    check_url(url, docname="index")


def test_reference_to_internal_host_is_rejected() -> None:
    """Name the page, host, and link when a reference targets an internal host."""
    tree = document(nodes.reference("", "Physics", refuri=INTERNAL_URL))
    with pytest.raises(ValueError, match="guides/physics.*internal-only host.*omni_physics/110.0"):
        check_doctree(tree, docname="guides/physics")


def test_public_and_local_references_are_accepted() -> None:
    """Leave public, relative, and internal-target references alone."""
    tree = document(
        nodes.reference("", "Physics", refuri=PUBLIC_URL),
        nodes.reference("", "Guide", refuri="guides/index.html"),
        nodes.reference("", "Section", refid="section"),
    )
    check_doctree(tree, docname="index")


def test_raw_html_href_to_internal_host_is_rejected() -> None:
    """Check hrefs written in raw HTML, which never become reference nodes."""
    with pytest.raises(ValueError, match="internal-only host"):
        check_doctree(
            document(nodes.raw("", f'<a href="{INTERNAL_URL}">Physics</a>', format="html")),
            docname="index",
        )


@pytest.mark.parametrize(
    "suffix, content",
    [
        ("rst", f"Page\n====\n\n`Physics <{INTERNAL_URL}>`__\n"),
        ("md", f'# Page\n\n<a href="{INTERNAL_URL}">Physics</a>\n'),
    ],
)
def test_build_fails_on_internal_host(tmp_path: Path, suffix: str, content: str) -> None:
    """Fail the build for reStructuredText and Markdown pages alike."""
    with (
        pytest.raises(Exception, match="internal-only host"),
        build(tmp_path, content, suffix),
    ):
        pass


def test_library_documentation_enables_the_policy() -> None:
    """Keep the policy enabled for the shared HTML, Fern, and linkcheck configuration."""
    configuration = (Path(__file__).resolve().parents[1] / "conf.py").read_text(encoding="utf-8")
    assert '"tools.isaacsim_libraries.docs.external_link_policy",' in configuration
