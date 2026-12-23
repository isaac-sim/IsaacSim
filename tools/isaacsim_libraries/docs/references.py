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

"""Resolve abbreviated native API names without hiding broken library links."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

from docutils import nodes
from sphinx.util.nodes import make_refnode


def load_namespaces(app: Any) -> None:
    """Collect namespace qualifiers that Doxygen emits without linkable anchors.

    Args:
        app: Sphinx application.
    """
    index = Path(app.config.breathe_projects[app.config.breathe_default_project]) / "index.xml"
    namespaces = set()
    for compound in ET.parse(index).getroot().findall("compound[@kind='namespace']"):
        parts = compound.findtext("name", "").split("::")
        namespaces.update(
            "::".join(parts[start:end]) for start in range(len(parts)) for end in range(start + 1, len(parts) + 1)
        )
    app.env.isaacsim_cpp_namespaces = namespaces


def index_public_names(app: Any, env: Any) -> None:
    """Index qualified names once before parallel page rendering.

    Args:
        app: Sphinx application.
        env: Documentation environment.
    """
    aliases = {}
    for qualified, _, _, docname, anchor, _ in env.get_domain("cpp").get_objects():
        parts = qualified.split("::")
        for offset in range(len(parts)):
            aliases.setdefault("::".join(parts[offset:]), {})[(docname, anchor)] = qualified
    env.isaacsim_cpp_aliases = aliases


def resolve_native_reference(app: Any, env: Any, node: Any, content: nodes.Element) -> nodes.Element | None:
    """Link unique abbreviated public names and render namespace qualifiers plainly.

    Args:
        app: Sphinx application.
        env: Documentation environment.
        node: Unresolved reference.
        content: Rendered reference text.

    Returns:
        Resolved link or namespace text, or None for a genuinely missing target.
    """
    if node.get("refdomain") != "cpp" or node.get("reftype") != "identifier":
        return None
    target = node["reftarget"]
    if target in env.isaacsim_cpp_namespaces:
        return content
    # Template instantiations link to the documented primary template.
    name = target
    depth = 0
    for index, character in enumerate(target):
        if character == "<":
            depth += 1
        elif character == ">":
            depth -= 1
            if depth == 0:
                if index == len(target) - 1:
                    name = target[: target.index("<")]
                break
    matches = env.isaacsim_cpp_aliases.get(name, {})
    if len(matches) == 1:
        (docname, anchor), qualified = next(iter(matches.items()))
        return make_refnode(app.builder, node["refdoc"], docname, anchor, content, qualified)
    return None


def setup(app: Any) -> dict[str, bool]:
    """Register native reference resolution after public API generation.

    Args:
        app: Sphinx application.

    Returns:
        Parallel-build safety declarations.
    """
    app.connect("builder-inited", load_namespaces, priority=950)
    app.connect("env-updated", index_public_names)
    app.connect("missing-reference", resolve_native_reference)
    return {"parallel_read_safe": True, "parallel_write_safe": True}
