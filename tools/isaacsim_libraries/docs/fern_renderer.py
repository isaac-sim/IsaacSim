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

"""Render resolved Sphinx document trees as Fern MDX without reparsing API contracts."""

from __future__ import annotations

import html
import posixpath
import re
from collections import Counter
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from urllib.parse import quote, unquote, urlsplit, urlunsplit

from docutils import nodes


class RenderError(ValueError):
    """Report content that cannot be represented faithfully in the Fern site."""


@dataclass(frozen=True)
class RenderedDocument:
    """A rendered page and the identifiers needed to validate its links."""

    body: str
    anchors: frozenset[str]
    links: tuple[str, ...]
    node_counts: dict[str, int]


def _attribute(value: str) -> str:
    return html.escape(value, quote=True).replace("{", "&#123;").replace("}", "&#125;")


def _text(value: str) -> str:
    """Escape prose so MDX and Markdown render it as the same literal text as Sphinx HTML."""
    # Docutils keeps source line breaks in prose; HTML treats them as spaces. A kept
    # newline would let the next line start a Markdown list, heading, or code fence.
    value = re.sub(r"[ \t]*[\r\n]+[ \t]*", " ", value)
    value = re.sub(r"([\\`*_\[\]#|~])", r"\\\1", value)
    value = (
        _attribute(value)
        .replace("&quot;", '"')
        .replace("&#x27;", "'")
        .replace("$", "&#36;")
        .replace(":", "<span>:</span>")
    )
    # Keep visible non-ASCII spaces (such as U+00A0) as references: str.strip() would
    # otherwise remove them and expose a list marker that follows.
    return re.sub(r"[^\S \t]", lambda match: f"&#{ord(match.group())};", value)


def _block_text(value: str) -> str:
    """Keep a leading list marker or thematic break in rendered prose from starting a Markdown block."""
    value = re.sub(r"^([-+])", r"\\\1", value)
    return re.sub(r"^(\d{1,9})([.)])(?=[ \t]|$)", r"\1\\\2", value)


def _code_text(value: str) -> str:
    """Keep Markdown punctuation and physical newlines inert inside JSX code elements."""
    # Entity-escaped colons are decoded before Fern's emoji transform. Separate
    # text nodes preserve literal namespace separators without invisible characters.
    return "".join(f"&#{ord(char)};" if char in "\\`*_[]#|$\n\r" else _attribute(char) for char in value).replace(
        ":", "<span>:</span>"
    )


def format_title(value: str) -> str:
    """Protect C++ namespace tokens from Fern's Markdown emoji substitutions.

    Args:
        value: Plain page title supplied by Sphinx.

    Returns:
        A Markdown title with namespace tokens marked as literal inline code.
    """
    return re.sub(r"[A-Za-z_]\w*(?:::[A-Za-z_]\w*)+", lambda match: f"`{match.group()}`", value)


def _code(value: str, language: str = "text") -> str:
    longest = max((len(match.group()) for match in re.finditer(r"`+", value)), default=0)
    fence = "`" * max(3, longest + 1)
    language = language if re.fullmatch(r"[\w.+-]+", language) else "text"
    return f"{fence}{language}\n{value}\n{fence}\n\n"


class _Renderer:
    def __init__(
        self,
        docname: str,
        routes: Mapping[str, str],
        asset_url: Callable[[str, str], str] | None,
    ) -> None:
        self.docname = docname
        self.routes = routes
        self.route_paths = frozenset(routes.values())
        self.asset_url = asset_url
        self.anchors: set[str] = set()
        self.links: list[str] = []
        self.title_node: nodes.title | None = None

    def _anchors(self, node: nodes.Node) -> str:
        if not isinstance(node, nodes.Element):
            return ""
        output = []
        for identifier in node.get("ids", []):
            if identifier not in self.anchors:
                self.anchors.add(identifier)
                output.append(f'<span id="{_attribute(identifier)}" />')
        return "".join(output)

    def _asset(self, uri: str) -> str:
        if urlsplit(uri).scheme in {"http", "https"} or uri.startswith("//"):
            return uri
        if self.asset_url is None:
            raise RenderError(f"{self.docname}: Local asset requires an asset_url callback: {uri}")
        return self.asset_url(uri, self.docname)

    def _link(self, uri: str) -> str:
        parsed = urlsplit(uri)
        if parsed.scheme or parsed.netloc:
            if parsed.scheme not in {"", "http", "https", "mailto", "tel", "ftp", "file", "omniverse"}:
                raise RenderError(f"{self.docname}: Unsupported link scheme: {uri}")
            result = uri
        elif not parsed.path:
            result = uri
        else:
            path = unquote(parsed.path)
            if path in self.route_paths:
                route = path
            else:
                candidate = posixpath.normpath(posixpath.join(posixpath.dirname(self.docname), path))
                if path.startswith("/"):
                    candidate = path.lstrip("/")
                for suffix in (".html", ".rst", ".md", ".mdx"):
                    if candidate.endswith(suffix):
                        candidate = candidate[: -len(suffix)]
                        break
                if candidate not in self.routes:
                    raise RenderError(f"{self.docname}: Unmapped document link: {uri} ({candidate})")
                route = self.routes[candidate]
            result = urlunsplit(("", "", route, parsed.query, parsed.fragment))
        self.links.append(result)
        return result

    def _children(self, node: nodes.Node, *, signature: bool = False) -> str:
        return "".join(self.render(child, signature=signature) for child in node.children)

    def _signature(self, node: nodes.Node) -> str:
        anchors = "".join(self._anchors(child) for child in node.findall() if isinstance(child, nodes.Element))
        content = self._children(node, signature=True)
        return f"{anchors}\n<pre><code>{content}</code></pre>\n\n"

    def _container(self, node: nodes.Element) -> str:
        kind = node.get("design_component")
        if kind == "tab-set":
            if len(node.children) % 3:
                raise RenderError(f"{self.docname}: Malformed resolved tab set")
            content = []
            for offset in range(0, len(node.children), 3):
                control, label, body = node.children[offset : offset + 3]
                if (control.tagname, label.tagname, body.get("design_component")) != (
                    "sd_tab_input",
                    "sd_tab_label",
                    "tab-content",
                ):
                    raise RenderError(f"{self.docname}: Malformed resolved tab item")
                content.append(
                    self._anchors(label)
                    + f'<Tab title="{_attribute(label.astext())}">\n\n{self.render(body)}</Tab>\n\n'
                )
            return "<Tabs>\n\n" + "".join(content) + "</Tabs>\n\n"
        if kind in {
            "card",
            "card-body",
            "card-header",
            "card-footer",
            "tab-content",
            "dropdown-body",
        }:
            return self._children(node)
        if kind is not None:
            raise RenderError(f"{self.docname}: Unsupported design component: {kind}")
        return self._children(node)

    def _table(self, node: nodes.Element) -> str:
        title = next((child for child in node.children if isinstance(child, nodes.title)), None)
        output = f"**{_text(title.astext())}**\n\n" if title is not None else ""
        output += "<table>\n"
        for group in node.children:
            if not isinstance(group, nodes.tgroup):
                if group is not title:
                    raise RenderError(f"{self.docname}: Unexpected table child: {group.tagname}")
                continue
            for section in group.children:
                if isinstance(section, nodes.colspec):
                    continue
                if not isinstance(section, (nodes.thead, nodes.tbody)):
                    raise RenderError(f"{self.docname}: Unexpected table section: {section.tagname}")
                output += f"<{section.tagname}>\n"
                for row in section.children:
                    if not isinstance(row, nodes.row):
                        raise RenderError(f"{self.docname}: Unexpected table row: {row.tagname}")
                    output += "<tr>\n"
                    for cell in row.children:
                        tag = "th" if isinstance(section, nodes.thead) else "td"
                        spans = "".join(
                            f' {attribute}="{int(cell[key]) + 1}"'
                            for key, attribute in (("morecols", "colSpan"), ("morerows", "rowSpan"))
                            if cell.get(key, 0)
                        )
                        output += f"<{tag}{spans}>\n\n{self._anchors(cell)}{self._children(cell).strip()}\n\n</{tag}>\n"
                    output += "</tr>\n"
                output += f"</{section.tagname}>\n"
        return output + "</table>\n\n"

    def render(self, node: nodes.Node, *, signature: bool = False) -> str:
        if isinstance(node, nodes.Text):
            # astext() drops docutils' NUL markers for backslash escapes; str() keeps them.
            return _code_text(node.astext()) if signature else _text(node.astext())
        tag = node.tagname
        anchors = self._anchors(node)
        if tag in {"pending_xref", "system_message", "problematic", "pending"}:
            raise RenderError(f"{self.docname}: Unresolved {tag}: {node.astext()[:160]}")
        if tag in {"comment", "substitution_definition", "index", "tabular_col_spec", "colspec", "meta", "target"}:
            return anchors
        if tag == "toctree":
            if not node.get("hidden"):
                raise RenderError(f"{self.docname}: A visible toctree was not resolved")
            return anchors
        if tag == "reference":
            uri = "#" + quote(node["refid"], safe="-._~:") if "refid" in node else node.get("refuri")
            if uri is None:
                raise RenderError(f"{self.docname}: Reference has no target: {node.astext()}")
            # Doxygen auto-links protocol examples even without a destination.
            # Fern treats these incomplete URLs as local paths, producing 404s.
            if uri in {"http://", "https://", "file://", "omniverse://"}:
                return anchors + self._children(node, signature=signature)
            link = _attribute(self._link(uri))
            content = self._children(node, signature=signature)
            # A reference outside running text, such as a linked block image, is its own block.
            separator = "" if isinstance(node.parent, nodes.TextElement) else "\n\n"
            return f'{anchors}<a href="{link}">{content}</a>{separator}'
        if tag == "download_reference":
            uri = node.get("refuri")
            if not uri:
                original = node.get("reftarget")
                if not original:
                    raise RenderError(f"{self.docname}: Download has no original source target")
                # Sphinx's filename is the hashed HTML output name, not an input file.
                # Resolve the authored target using the source document, as its collector does.
                uri = (
                    original if original.startswith("/") else posixpath.join(posixpath.dirname(self.docname), original)
                )
                uri = "/" + posixpath.normpath(uri).lstrip("/")
            target = self._asset(uri)
            self.links.append(target)
            return f'{anchors}<a href="{_attribute(target)}" download>{self._children(node)}</a>'
        if tag == "desc_signature":
            return anchors + self._signature(node)
        if signature:
            if tag == "desc_parameterlist":
                return anchors + "(" + ", ".join(self.render(child, signature=True) for child in node.children) + ")"
            if tag in {"desc_optional", "desc_type_parameter_list"}:
                return (
                    anchors
                    + "&#91;"
                    + ", ".join(self.render(child, signature=True) for child in node.children)
                    + "&#93;"
                )
            if tag == "desc_returns":
                return anchors + " -&gt; " + self._children(node, signature=True)
            if tag.startswith("desc_") or tag in {"inline", "literal", "emphasis", "strong", "abbreviation"}:
                return (
                    anchors + self._children(node, signature=True) + ("&#10;" if tag == "desc_signature_line" else "")
                )
            raise RenderError(f"{self.docname}: Unsupported signature node: {tag}")
        if tag in {"document", "section", "compound", "desc", "desc_content", "autosummary_table", "legend"}:
            return anchors + ("\n\n" if anchors else "") + self._children(node)
        if tag == "container":
            return anchors + self._container(node)
        if tag == "dropdown_main":
            label = next((child for child in node.children if child.tagname == "dropdown_title"), None)
            if label is None:
                raise RenderError(f"{self.docname}: Resolved dropdown has no title")
            title = next(
                (child.astext() for child in label.children if "sd-summary-text" in child.get("classes", [])),
                "Details",
            )
            content = "".join(self.render(child) for child in node.children if child is not label)
            return anchors + f'<Accordion title="{_attribute(title)}">\n\n{content}</Accordion>\n\n'
        if tag in {"paragraph", "compact_paragraph"}:
            parts = []
            run: list[str] = []
            for child in node.children:
                content = self.render(child)
                if isinstance(child, (nodes.Text, nodes.Inline)):
                    run.append(content)
                    continue
                # Breathe can nest block directives in a Doxygen paragraph.
                # MDX requires these to start outside the surrounding paragraph.
                # Each inline run starts a Markdown block, so escape its joined text:
                # a list marker can be split across nodes, as in ``|version|. Notes``.
                parts += [_block_text("".join(run).strip(" \t")), "\n\n" + content.strip() + "\n\n"]
                run = []
            parts.append(_block_text("".join(run).strip(" \t")))
            return anchors + "".join(parts).strip() + "\n\n"
        if tag == "title":
            if node is self.title_node:
                return anchors
            if not isinstance(node.parent, (nodes.section, nodes.document)):
                return anchors + "**" + self._children(node) + "**\n\n"
            level = 0
            parent = node.parent
            while parent is not None:
                level += isinstance(parent, nodes.section)
                parent = parent.parent
            return anchors + "#" * min(max(level, 1), 6) + " " + self._children(node) + "\n\n"
        if tag in {"rubric", "caption"}:
            return anchors + "**" + self._children(node) + "**\n\n"
        if tag in {"literal", "literal_strong", "literal_emphasis", "desc_inline", "title_reference"}:
            return anchors + f"<code>{self._children(node, signature=True)}</code>"
        if tag in {"emphasis", "strong", "subscript", "superscript"}:
            element = {"emphasis": "em", "strong": "strong", "subscript": "sub", "superscript": "sup"}[tag]
            return anchors + f"<{element}>{self._children(node)}</{element}>"
        if tag in {"inline", "abbreviation", "list_item", "field_body", "definition", "topic", "sidebar", "figure"}:
            return anchors + self._children(node)
        if tag in {"literal_block", "doctest_block"}:
            language = node.get("language", "python" if tag == "doctest_block" else "text")
            return anchors + ("\n\n" if anchors else "") + _code(node.astext(), language)
        if tag in {"bullet_list", "enumerated_list"}:
            items = []
            start = int(node.get("start", 1))
            for index, child in enumerate(node.children, start):
                marker = "- " if tag == "bullet_list" else f"{index}. "
                lines = self.render(child).strip().splitlines()
                if lines:
                    items.append(
                        marker
                        + lines[0]
                        + "\n"
                        + "\n".join(" " * len(marker) + line if line else "" for line in lines[1:])
                    )
            return anchors + "\n\n".join(items) + "\n\n"
        if tag == "table":
            return anchors + self._table(node)
        if tag in {"field_list", "definition_list"}:
            return anchors + self._children(node)
        if tag in {"field", "definition_list_item"}:
            return anchors + self._children(node) + "\n"
        if tag in {"field_name", "term", "classifier"}:
            return anchors + "**" + self._children(node) + "**\n\n"
        if isinstance(node, nodes.Admonition) or tag in {"seealso", "versionmodified"}:
            component = (
                "Warning"
                if tag in {"warning", "caution", "danger", "error"} or node.get("type") == "deprecated"
                else "Note"
            )
            return anchors + f"<{component}>\n\n{self._children(node)}</{component}>\n\n"
        if tag == "block_quote":
            return (
                anchors
                + "\n".join("> " + line if line else ">" for line in self._children(node).strip().splitlines())
                + "\n\n"
            )
        if tag == "attribution":
            return anchors + "— " + self._children(node) + "\n\n"
        if tag == "image":
            uri = self._asset(node["uri"])
            attributes = f'src="{_attribute(uri)}" alt="{_attribute(node.get("alt", ""))}"'
            for dimension in ("width", "height"):
                if node.get(dimension):
                    attributes += f' {dimension}="{_attribute(str(node[dimension]))}"'
            # Inline images (substitutions, linked badges) must not split their paragraph or link.
            return anchors + f"<img {attributes} />" + ("" if isinstance(node.parent, nodes.TextElement) else "\n\n")
        if tag == "math":
            return anchors + "$" + node.astext() + "$"
        if tag == "math_block":
            return anchors + "\n\n$$\n" + node.astext() + "\n$$\n\n"
        if tag == "mermaid":
            return anchors + _code(node.get("code", node.astext()), "mermaid")
        if tag == "transition":
            return anchors + "---\n\n"
        if tag == "line":
            return anchors + _block_text(self._children(node)) + "<br />\n"
        if tag == "line_block":
            return anchors + self._children(node) + "\n\n"
        if tag in {"footnote", "citation"}:
            return anchors + self._children(node) + "\n\n"
        if tag == "label":
            return anchors + "[" + self._children(node) + "] "
        if tag in {"footnote_reference", "citation_reference"}:
            target = self._link("#" + quote(node["refid"], safe="-._~:"))
            return anchors + f'<sup><a href="{_attribute(target)}">{self._children(node)}</a></sup>'
        raise RenderError(f"{self.docname}: Unsupported node: {type(node).__module__}.{type(node).__name__}")


def render_document(
    doctree: nodes.document,
    docname: str,
    routes: Mapping[str, str],
    *,
    asset_url: Callable[[str, str], str] | None = None,
) -> RenderedDocument:
    """Render a resolved Sphinx tree into MDX and its link-validation inventory.

    Args:
        doctree: Tree after Sphinx post-transforms and cross-reference resolution.
        docname: Sphinx document name, without its source suffix.
        routes: Complete mapping from Sphinx document names to absolute Fern routes.
        asset_url: Map an image or download URI and source document name to a copied asset URL.
            Sphinx image URIs are relative to the Sphinx source root, not the document directory.
            Local download targets are normalized to that root and prefixed with `/`.

    Returns:
        MDX body, explicit anchors, outgoing links, and input node counts.

    Raises:
        RenderError: A reference, asset, or semantic node cannot be represented.
    """
    if docname not in routes:
        raise RenderError(f"Missing route for {docname}")
    renderer = _Renderer(docname, routes, asset_url)
    renderer.title_node = next(iter(doctree.findall(nodes.title)), None)
    body = renderer.render(doctree).strip() + "\n"
    return RenderedDocument(
        body=body,
        anchors=frozenset(renderer.anchors),
        links=tuple(renderer.links),
        node_counts=dict(Counter(node.tagname for node in doctree.findall())),
    )
