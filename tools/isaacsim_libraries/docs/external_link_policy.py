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

"""Reject documentation links to internal-only hosts.

Some NVIDIA documentation is staged on hosts that only answer an authenticated
internal session. A link to one of them works for the author who adds it and
returns 403 for every external reader. Sphinx's link checker cannot close that
gap: it needs network access and cannot tell an internal host from a transient
remote failure. This extension fails the build instead, for every builder.

Links written as ``<a href>`` inside raw HTML never become reference nodes, so
they are scanned separately.
"""

from __future__ import annotations

from collections.abc import Iterator
from html.parser import HTMLParser
from typing import Any, Final
from urllib.parse import urlsplit

from docutils import nodes
from sphinx.application import Sphinx
from sphinx.transforms.post_transforms import SphinxPostTransform

# Exact hostname: a hostname that only appears in a path or query is not a target.
INTERNAL_HOST: Final = "omniverse-docs.s3-website-us-east-1.amazonaws.com"


class _HrefParser(HTMLParser):
    """Collect decoded hrefs using HTML attribute syntax, including unquoted URLs."""

    def __init__(self) -> None:
        super().__init__(convert_charrefs=True)
        self.hrefs: list[str] = []

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        """Record the href of any start tag.

        Args:
            tag: Element name.
            attrs: Decoded attribute pairs.
        """
        for name, value in attrs:
            if name == "href" and value:
                self.hrefs.append(value.strip())


def iter_raw_hrefs(doctree: nodes.document) -> Iterator[str]:
    """Yield each href written inside raw HTML.

    Args:
        doctree: Parsed document to inspect.

    Yields:
        Each href, in document order.
    """
    for raw_node in doctree.findall(nodes.raw):
        parser = _HrefParser()
        parser.feed(raw_node.astext())
        for href in parser.hrefs:
            yield href


def check_url(url: str, *, docname: str) -> None:
    """Reject a link to the internal-only documentation host.

    Args:
        url: Link target to inspect.
        docname: Sphinx document containing the link, for the error message.

    Raises:
        ValueError: The link targets ``INTERNAL_HOST``.
    """
    try:
        hostname = (urlsplit(url).hostname or "").rstrip(".")
    except ValueError:  # A malformed URL has no host to reject.
        return
    if hostname == INTERNAL_HOST:
        raise ValueError(
            f"{docname}: link targets the internal-only host {INTERNAL_HOST!r}, which returns 403 "
            f"for external readers: {url!r}. Link to the public documentation address instead."
        )


def check_doctree(doctree: nodes.document, *, docname: str) -> None:
    """Check every reference and raw HTML href in a document.

    Args:
        doctree: Parsed document to inspect.
        docname: Sphinx document the doctree was built from.

    Raises:
        ValueError: A link targets ``INTERNAL_HOST``.
    """  # noqa: DOC502 - raised by check_url.
    for reference in doctree.findall(nodes.reference):
        if refuri := reference.get("refuri"):
            check_url(refuri, docname=docname)
    for href in iter_raw_hrefs(doctree):
        check_url(href, docname=docname)


class CheckResolvedLinks(SphinxPostTransform):
    """Check resolved references and raw HTML links.

    The check runs here, in the main process, and not while pages are read: parallel
    read workers swallow the error, so the build fails without saying why.
    """

    # After cross-reference resolution.
    default_priority = 799

    def run(self, **kwargs: Any) -> None:
        """Check the resolved document.

        Args:
            **kwargs: Unused transform arguments.
        """
        check_doctree(self.document, docname=self.env.docname)


def setup(app: Sphinx) -> dict[str, Any]:
    """Register the link policy.

    Args:
        app: Sphinx application.

    Returns:
        Parallel-build safety declarations.
    """
    app.add_post_transform(CheckResolvedLinks)
    return {"parallel_read_safe": True, "parallel_write_safe": True}
