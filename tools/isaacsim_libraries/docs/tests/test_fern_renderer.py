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

"""Verify Fern rendering preserves resolved documentation and API contracts."""

from __future__ import annotations

import pytest
from docutils import nodes
from docutils.utils import new_document
from sphinx import addnodes

from tools.isaacsim_libraries.docs.fern_renderer import RenderError, format_title, render_document

ROUTES = {"guide/start": "/guide/start", "api/type": "/reference/type"}


def test_bare_protocol_examples_remain_text_not_navigation():
    result = render(nodes.paragraph("", "", nodes.reference("", "https://", refuri="https://")))
    assert result.body.strip() == "https<span>:</span>//"
    assert "<a " not in result.body
    assert not result.links


def render(*children: nodes.Node):
    document = new_document("guide/start.rst")
    document.extend(children)
    return render_document(document, "guide/start", ROUTES)


def test_signature_preserves_parameters_returns_and_linked_types():
    signature = addnodes.desc_signature(ids=["module.function"])
    signature += addnodes.desc_name("", "function")
    parameters = addnodes.desc_parameterlist()
    parameters += addnodes.desc_parameter("", "value: int = 3")
    parameters += addnodes.desc_parameter("", "*, enabled: bool = True")
    signature += parameters
    returns = addnodes.desc_returns()
    returns += nodes.reference("", "Type", refuri="../api/type.html#type")
    signature += returns
    description = addnodes.desc(domain="py")
    description += signature
    description += addnodes.desc_content("", nodes.paragraph("", "Return a value."))
    result = render(description)
    assert 'id="module.function"' in result.body
    assert "function(value<span>:</span> int = 3, &#42;, enabled<span>:</span> bool = True) -&gt;" in result.body
    assert '<a href="/reference/type#type">Type</a>' in result.body
    assert "Return a value." in result.body
    assert "module.function" in result.anchors
    assert result.links == ("/reference/type#type",)


def test_code_blocks_preserve_exact_contents_and_embedded_fences():
    code = 'const value = {text: "```", template: "<T>"};\n    return value;'
    result = render(nodes.literal_block("", code, language="cpp"))
    assert f"````cpp\n{code}\n````" in result.body
    assert "&lt;T&gt;" not in result.body


def test_text_cannot_be_interpreted_as_mdx_or_markdown():
    result = render(nodes.paragraph("", "<T> {value} *literal* [label] _name_"))
    assert "&lt;T&gt; &#123;value&#125; \\*literal\\* \\[label\\] \\_name\\_" in result.body


def test_literal_dollars_do_not_become_inline_math():
    paragraph = nodes.paragraph("", "", nodes.literal("", "$VISUAL"), nodes.Text(" or "), nodes.literal("", "$EDITOR"))
    result = render(paragraph, nodes.paragraph("", "Use $HOME or $XDG_RUNTIME_DIR."))
    assert "<code>&#36;VISUAL</code> or <code>&#36;EDITOR</code>" in result.body
    assert "Use &#36;HOME or &#36;XDG\\_RUNTIME\\_DIR." in result.body
    assert "$" not in result.body


def test_nested_list_keeps_continuation_and_code_inside_owning_item():
    inner = nodes.bullet_list("", nodes.list_item("", nodes.paragraph("", "Inner")))
    item = nodes.list_item("", nodes.paragraph("", "First"), nodes.literal_block("", "x = 1", language="python"), inner)
    result = render(nodes.enumerated_list("", item, start=10))
    assert "10. First" in result.body
    assert "    ```python\n    x = 1\n    ```" in result.body
    assert "    - Inner" in result.body


def test_table_preserves_multiline_cells_and_spans():
    header = nodes.thead("", nodes.row("", nodes.entry("", nodes.paragraph("", "Name"))))
    cell = nodes.entry("", nodes.paragraph("", "Description"), nodes.literal_block("", "x = 1\nx += 2"), morecols=1)
    table = nodes.table(
        "", nodes.tgroup("", nodes.colspec(colwidth=1), header, nodes.tbody("", nodes.row("", cell)), cols=2)
    )
    result = render(table)
    assert "<th>" in result.body
    assert '<td colSpan="2">' in result.body
    assert "x = 1\nx += 2" in result.body


def test_anchors_are_emitted_once_even_when_repeated_in_input():
    result = render(
        nodes.target(ids=["target"]), nodes.section("", nodes.title("", "Section"), ids=["target", "alias"])
    )
    assert result.body.count('id="target"') == 1
    assert result.anchors == {"target", "alias"}


def test_images_use_source_root_asset_callback():
    document = new_document("guide/start.rst")
    document += nodes.image(uri="images/diagram.svg", alt="Diagram <T>", width="100%")
    calls = []

    def asset(uri, docname):
        calls.append((uri, docname))
        return "/assets/diagram.svg"

    result = render_document(document, "guide/start", ROUTES, asset_url=asset)
    assert calls == [("images/diagram.svg", "guide/start")]
    assert '<img src="/assets/diagram.svg" alt="Diagram &lt;T&gt;" width="100%" />' in result.body


def test_unmapped_links_and_unresolved_nodes_fail_closed():
    with pytest.raises(RenderError, match="Unmapped document link"):
        render(nodes.reference("", "Missing", refuri="missing.html"))
    with pytest.raises(RenderError, match="Unresolved pending_xref"):
        render(addnodes.pending_xref("", nodes.Text("Missing"), reftarget="missing"))
    with pytest.raises(RenderError, match="Unsupported node"):
        render(nodes.raw("", "<script>alert(1)</script>", format="html"))
    with pytest.raises(RenderError, match="Unsupported link scheme"):
        render(nodes.reference("", "Unsafe", refuri="javascript:alert(1)"))


def test_deprecation_and_math_remain_semantic():
    deprecated = addnodes.versionmodified("", nodes.paragraph("", "Deprecated since 7.0."), type="deprecated")
    result = render(deprecated, nodes.math("", "x_{i}"), nodes.math_block("", r"x = \frac{1}{2}"))
    assert "<Warning>" in result.body
    assert "$x_{i}$" in result.body
    assert "$$\nx = \\frac{1}{2}\n$$" in result.body


def test_frontmatter_title_does_not_repeat_as_h1_but_sections_keep_h2():
    inner = nodes.section("", nodes.title("", "Next step"), nodes.paragraph("", "Proceed."), ids=["next"])
    outer = nodes.section("", nodes.title("", "Guide"), inner, ids=["guide", "guide-alias"])
    result = render(outer)
    assert "# Guide" not in result.body
    assert "## Next step" in result.body
    assert result.anchors == {"guide", "guide-alias", "next"}


def test_inline_api_expression_preserves_type_reference():
    expression = addnodes.desc_inline("cpp")
    expression += nodes.reference("", "Type", refuri="../api/type.html#type")
    result = render(nodes.paragraph("", "", expression))
    assert '<code><a href="/reference/type#type">Type</a></code>' in result.body
    assert result.links == ("/reference/type#type",)


def test_resolved_toctree_compact_paragraph_keeps_link():
    paragraph = addnodes.compact_paragraph()
    paragraph += nodes.reference("", "Type", refuri="../api/type.html")
    result = render(nodes.bullet_list("", nodes.list_item("", paragraph)))
    assert '<a href="/reference/type">Type</a>' in result.body
    assert result.body.startswith("- ")


def test_html_transformed_tabs_render_fern_tabs_without_radio_inputs():
    from sphinx_design.tabs import sd_tab_input, sd_tab_label

    tabs = nodes.container(design_component="tab-set")
    for label, command in (("Linux", "echo hello"), ("Windows", "Write-Output hello")):
        tabs += sd_tab_input(id=label, set_id="platform", type="radio", checked=label == "Linux")
        tabs += sd_tab_label("", label, input_id=label, ids=[f"{label}-label"])
        tabs += nodes.container("", nodes.literal_block("", command), design_component="tab-content")
    result = render(tabs)
    assert '<Tab title="Linux">' in result.body
    assert '<Tab title="Windows">' in result.body
    assert "echo hello" in result.body
    assert "Write-Output hello" in result.body
    assert "<input" not in result.body
    assert result.anchors == {"Linux-label", "Windows-label"}


def test_html_transformed_dropdown_preserves_title_without_decorative_svg():
    from sphinx_design.dropdown import dropdown_main, dropdown_title

    dropdown = dropdown_main(ids=["details"])
    title = dropdown_title()
    title += nodes.inline("", "Useful details", classes=["sd-summary-text"])
    title += nodes.inline("", "", nodes.raw("", "<svg />", format="html"), classes=["sd-summary-state-marker"])
    dropdown += title
    dropdown += nodes.container("", nodes.paragraph("", "Content."), design_component="dropdown-body")
    result = render(dropdown)
    assert '<Accordion title="Useful details">' in result.body
    assert "Content." in result.body
    assert "svg" not in result.body
    assert result.anchors == {"details"}


def test_admonition_title_does_not_add_page_heading():
    custom = nodes.admonition("", nodes.title("", "Optional"), nodes.paragraph("", "Create an environment."))
    section = nodes.section("", nodes.title("", "Setup"), custom)
    result = render(section)
    assert "**Optional**" in result.body
    assert "# Optional" not in result.body


def test_code_text_is_inert_in_mdx_but_decodes_to_exact_signature():
    import html

    signature = addnodes.desc_signature()
    line = addnodes.desc_signature_line()
    original = "T* value_[2] = {nullptr};\n// *.cpp **kwargs `quote`"
    line += addnodes.desc_name("", original)
    signature += line
    result = render(signature)
    serialized = result.body.split("<code>", 1)[1].split("</code>", 1)[0]
    assert "\n" not in serialized
    assert "*" not in serialized
    assert "`" not in serialized
    assert html.unescape(serialized) == original + "\n"
    inline = render(
        nodes.paragraph("", "", nodes.literal("", "*_callback"), nodes.Text(" or "), nodes.literal("", "*.cmake"))
    )
    assert "&#42;&#95;callback" in inline.body
    assert "&#42;.cmake" in inline.body


def test_breathe_nested_blocks_are_separated_from_surrounding_paragraph():
    paragraph = nodes.paragraph("", "Array writes are visible through the other. ")
    paragraph += addnodes.seealso("", nodes.paragraph("", "Use copy() for independent storage."))
    paragraph += nodes.Text("More details follow. ")
    paragraph += nodes.bullet_list("", nodes.list_item("", nodes.paragraph("", "First option")))
    paragraph += nodes.Text("Choose one.")
    result = render(paragraph)
    assert "other.\n\n<Note>" in result.body
    assert "</Note>\n\nMore details follow.\n\n- First option" in result.body
    assert "First option\n\nChoose one." in result.body


@pytest.mark.parametrize(
    ("target", "expected"),
    [
        ("files/sample.zip", "/guide/files/sample.zip"),
        ("../downloads/sample.zip", "/downloads/sample.zip"),
        ("/downloads/sample.zip", "/downloads/sample.zip"),
    ],
)
def test_download_uses_original_source_instead_of_hashed_output_name(target, expected):
    document = new_document("guide/start.rst")
    document += addnodes.download_reference(
        "", "Sample", reftarget=target, filename="65bda2f3/sample.zip", refdoc="guide/start"
    )
    calls = []

    def asset(uri, docname):
        calls.append((uri, docname))
        return "../../assets/copied-sample.zip"

    result = render_document(document, "guide/start", ROUTES, asset_url=asset)
    assert calls == [(expected, "guide/start")]
    assert '<a href="../../assets/copied-sample.zip" download>Sample</a>' in result.body
    assert result.links == ("../../assets/copied-sample.zip",)
    assert "65bda2f3" not in result.body


def test_external_download_keeps_resolved_url():
    result = render(
        addnodes.download_reference(
            "", "Archive", reftarget="https://example.com/data.zip", refuri="https://example.com/data.zip"
        )
    )
    assert '<a href="https://example.com/data.zip" download>Archive</a>' in result.body


def test_download_without_original_source_fails_instead_of_guessing_hashed_path():
    with pytest.raises(RenderError, match="no original source target"):
        render(addnodes.download_reference("", "Sample", filename="65bda2f3/sample.zip"))


def test_untransformed_tabs_and_dropdowns_are_rejected():
    with pytest.raises(RenderError, match="Malformed resolved tab set"):
        render(nodes.container("", nodes.container(design_component="tab-item"), design_component="tab-set"))
    with pytest.raises(RenderError, match="Unsupported design component: dropdown"):
        render(nodes.container(design_component="dropdown"))


def test_namespace_title_is_literal_but_plain_title_is_unchanged():
    assert format_title("Class isaacsim::robot::schema::RobotAPI") == "Class `isaacsim::robot::schema::RobotAPI`"
    assert format_title("Install Isaac Sim") == "Install Isaac Sim"


def test_namespace_body_text_keeps_exact_characters_without_emoji_shortcodes():
    from html.parser import HTMLParser

    class TextCollector(HTMLParser):
        def __init__(self):
            super().__init__()
            self.text = []

        def handle_data(self, value):
            self.text.append(value)

    namespace = "isaacsim::robot::schema::RobotAPI"
    for child in (nodes.Text(namespace), nodes.literal("", namespace)):
        result = render(nodes.paragraph("", "", child))
        assert ":robot:" not in result.body
        collector = TextCollector()
        collector.feed(result.body)
        assert "".join(collector.text).strip() == namespace


def test_multiline_prose_stays_one_paragraph_like_sphinx_html():
    text = "Organized as:\n- Add methods\n1986. A year\nHeading like\n---\n~~~\n+ more and ~~struck~~"
    result = render(nodes.paragraph("", text), nodes.paragraph("", "", nodes.emphasis("", "line one\n- two")))
    first, second = result.body.strip().split("\n\n")
    assert "\n" not in first
    assert first.startswith("Organized as<span>:</span> - Add methods 1986. A year Heading like --- \\~\\~\\~ + more")
    assert "\\~\\~struck\\~\\~" in first
    assert second == "<em>line one - two</em>"


@pytest.mark.parametrize(
    ("text", "expected"),
    [
        ("- item", "\\- item"),
        ("+ item", "\\+ item"),
        ("1986. A year", "1986\\. A year"),
        ("2) Second", "2\\) Second"),
        ("-flag value", "\\-flag value"),
        ("-- -", "\\-- -"),
        ("3.14 is pi", "3.14 is pi"),
    ],
)
def test_leading_list_markers_in_prose_are_escaped(text, expected):
    result = render(nodes.paragraph("", text), nodes.line_block("", nodes.line("", text)))
    assert result.body.startswith(expected + "\n\n")
    assert f"{expected}<br />" in result.body


@pytest.mark.parametrize(
    ("after", "expected"),
    [
        ([nodes.Text(" - after block"), nodes.Text(" - more")], "\\- after block - more"),
        ([nodes.Text(" "), nodes.Text("- spaced")], "\\- spaced"),
        ([nodes.Text("1"), nodes.Text(". split")], "1\\. split"),
        ([nodes.inline("", "1"), nodes.Text(") inline")], "1\\) inline"),
        ([nodes.inline("", "- wrapped")], "\\- wrapped"),
    ],
)
def test_text_after_a_nested_block_cannot_start_a_list(after, expected):
    paragraph = nodes.paragraph("", "Intro ", nodes.literal_block("", "x = 1"), *after)
    result = render(paragraph)
    assert result.body == f"Intro\n\n```text\nx = 1\n```\n\n{expected}\n"


@pytest.mark.parametrize("space", ["\u00a0", "\u3000"])
def test_leading_unicode_space_cannot_expose_a_list_marker(space):
    paragraph = nodes.paragraph("", f"{space}- item")
    table = nodes.table(
        "",
        nodes.tgroup(
            "",
            nodes.colspec(colwidth=1),
            nodes.tbody("", nodes.row("", nodes.entry("", nodes.paragraph("", f"{space}1. cell")))),
            cols=1,
        ),
    )
    items = nodes.bullet_list("", nodes.list_item("", nodes.paragraph("", f"{space}- nested")))
    quote = nodes.block_quote("", nodes.paragraph("", f"{space}1. quoted"))
    lines = nodes.line_block("", nodes.line("", f"{space}- line"))
    result = render(paragraph, table, items, quote, lines)
    reference = f"&#{ord(space)};"
    assert result.body.startswith(f"{reference}- item\n\n")
    assert f"{reference}1. cell" in result.body
    assert f"- {reference}- nested" in result.body
    assert f"> {reference}1. quoted" in result.body
    assert f"{reference}- line<br />" in result.body


def test_marker_split_by_a_substitution_is_escaped():
    result = render(nodes.paragraph("", "", nodes.Text("7"), nodes.Text(". Release notes")))
    assert result.body == "7\\. Release notes\n"


def test_backslash_escapes_do_not_leak_nul_bytes():
    signature = addnodes.desc_signature(ids=["op"])
    signature += addnodes.desc_name("", "operator\x00*")
    result = render(nodes.paragraph("", "Generic\x00 [T]"), addnodes.desc("", signature, domain="cpp"))
    assert "\x00" not in result.body
    # An escaped space is removed, as in Sphinx HTML.
    assert result.body.startswith("Generic\\[T\\]\n\n")
    assert "operator&#42;" in result.body


@pytest.mark.parametrize("component", ["grid-container", "grid-row", "card-title", "card-overlay"])
def test_unsupported_design_components_fail(component):
    with pytest.raises(RenderError, match=f"Unsupported design component: {component}"):
        render(nodes.container("", nodes.paragraph("", "Body"), design_component=component))


def test_line_block_escapes_markers_on_every_line():
    result = render(
        nodes.line_block("", nodes.line("", "First"), nodes.line("", "- second"), nodes.line("", "3. third"))
    )
    assert result.body == "First<br />\n\\- second<br />\n3\\. third<br />\n"


def test_linked_and_inline_images_stay_inside_their_link_and_paragraph():
    def asset(uri, docname):
        return "/assets/" + uri

    linked = nodes.reference("", "", nodes.image(uri="badge.svg", alt="Badge"), refuri="https://example.org")
    inline = nodes.paragraph("", "Press ", nodes.image(uri="icon.png", alt="Icon"), nodes.Text(" to run."))
    linked_inline = nodes.paragraph(
        "",
        "See ",
        nodes.reference("", "", nodes.image(uri="badge.svg", alt="Badge"), refuri="https://example.org"),
        nodes.Text(" now."),
    )
    figure = nodes.figure("", nodes.image(uri="plot.png", alt="Plot"), nodes.caption("", "Plot"))
    document = new_document("guide/start.rst")
    document.extend([linked, inline, linked_inline, figure, nodes.paragraph("", "After.")])
    result = render_document(document, "guide/start", ROUTES, asset_url=asset)
    assert result.body == (
        '<a href="https://example.org"><img src="/assets/badge.svg" alt="Badge" /></a>\n\n'
        'Press <img src="/assets/icon.png" alt="Icon" /> to run.\n\n'
        'See <a href="https://example.org"><img src="/assets/badge.svg" alt="Badge" /></a> now.\n\n'
        '<img src="/assets/plot.png" alt="Plot" />\n\n**Plot**\n\n'
        "After.\n"
    )


def test_type_parameters_keep_brackets_and_separators():
    signature = addnodes.desc_signature(ids=["module.Pair"])
    signature += addnodes.desc_name("", "Pair")
    type_parameters = addnodes.desc_type_parameter_list()
    type_parameters += [addnodes.desc_type_parameter("", "T"), addnodes.desc_type_parameter("", "U")]
    optional = addnodes.desc_optional()
    optional += [addnodes.desc_parameter("", "x"), addnodes.desc_parameter("", "y")]
    parameters = addnodes.desc_parameterlist()
    parameters += [addnodes.desc_parameter("", "a"), optional]
    signature += [type_parameters, parameters]
    result = render(addnodes.desc("", signature, domain="py"))
    assert "Pair&#91;T, U&#93;(a, &#91;x, y&#93;)" in result.body


def test_table_title_and_row_spans_are_preserved():
    cell = nodes.entry("", nodes.paragraph("", "Both rows"), morerows=1)
    body = nodes.tbody("", nodes.row("", cell, nodes.entry("", nodes.paragraph("", "A"))))
    body += nodes.row("", nodes.entry("", nodes.paragraph("", "B")))
    table = nodes.table("", nodes.title("", "Limits *now*"), nodes.tgroup("", nodes.colspec(colwidth=1), body, cols=2))
    result = render(table)
    assert result.body.startswith("**Limits \\*now\\***\n\n<table>")
    assert '<td rowSpan="2">' in result.body


def test_quotes_footnotes_and_definitions_render_semantically():
    quote = nodes.block_quote("", nodes.paragraph("", "Simulate first."), nodes.attribution("", "Team"))
    footnote = nodes.footnote("", nodes.label("", "1"), nodes.paragraph("", "Source."), ids=["note-1"])
    reference = nodes.paragraph("", "Claim", nodes.footnote_reference("", "1", refid="note-1"))
    definitions = nodes.definition_list(
        "",
        nodes.definition_list_item(
            "",
            nodes.term("", "Stage"),
            nodes.classifier("", "USD"),
            nodes.definition("", nodes.paragraph("", "A scene.")),
        ),
    )
    result = render(quote, reference, footnote, definitions, nodes.transition(), nodes.rubric("", "Notes"))
    assert "> Simulate first.\n>\n> — Team" in result.body
    assert 'Claim<sup><a href="#note-1">1</a></sup>' in result.body
    assert '<span id="note-1" />[1] Source.' in result.body
    assert "**Stage**\n\n**USD**\n\nA scene." in result.body
    assert "---\n\n**Notes**" in result.body
    assert "#note-1" in result.links


def test_inline_markup_and_doctest_blocks_keep_their_meaning():
    paragraph = nodes.paragraph("", "H", nodes.subscript("", "2"), nodes.Text("O and x"), nodes.superscript("", "2"))
    result = render(paragraph, nodes.doctest_block("", ">>> 1 + 1\n2"))
    assert "H<sub>2</sub>O and x<sup>2</sup>" in result.body
    assert "```python\n>>> 1 + 1\n2\n```" in result.body
