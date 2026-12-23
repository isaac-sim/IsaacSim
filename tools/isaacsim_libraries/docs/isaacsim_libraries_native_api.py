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

"""Place generated native API trees below their owning Isaac Sim library modules."""

from __future__ import annotations

import json
import re
import shutil
import warnings
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

from tools.isaacsim_libraries.docs.incremental import remove_deleted_pages, restore_source_times

GENERATED_SUFFIX = ".rst"
TOCTREE_ENTRY = re.compile(r"^(?P<indent>\s+)(?P<docname>[A-Za-z0-9_./-]+)\s*$")
API_GUIDE_START = ".. isaacsim-libraries-api-guide-start"
GENERATED_API_START = ".. isaacsim-libraries-generated-api-start"


def _toctree_entries(path: Path) -> list[str]:
    """Return generated document names referenced by toctrees in a page."""
    entries: list[str] = []
    in_toctree = False
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith(".. toctree::"):
            in_toctree = True
            continue
        if in_toctree and line and not line[0].isspace():
            in_toctree = False
        if not in_toctree or not line.strip() or line.lstrip().startswith(":"):
            continue
        match = TOCTREE_ENTRY.fullmatch(line)
        if match:
            entries.append(match.group("docname"))
    return entries


def _collect_api_tree(native_directory: Path, root_docname: str) -> set[str]:
    """Collect a namespace page and every generated page below its toctrees.

    Args:
        native_directory: Directory of the generated native API pages.
        root_docname: Document name of the root page.

    Returns:
        Document names of the root page and every page below its toctrees.

    Raises:
        RuntimeError: A generated API document escapes its output directory or the root C++ API page does not exist.
    """
    pending = [root_docname]
    collected: set[str] = set()
    while pending:
        docname = pending.pop()
        if docname in collected:
            continue
        page = native_directory / f"{docname}{GENERATED_SUFFIX}"
        if not page.resolve().is_relative_to(native_directory.resolve()):
            raise RuntimeError(f"Generated API document escapes its output directory: {docname}")
        if not page.is_file():
            if docname == root_docname:
                raise RuntimeError(f"Generated C++ API page does not exist: {page}")
            warnings.warn(
                f"Generated C++ API child page does not exist; skipping: {page}", RuntimeWarning, stacklevel=2
            )
            continue
        collected.add(docname)
        pending.extend(entry for entry in _toctree_entries(page) if not entry.startswith("/"))
    return collected


def _docname_candidates(kind: str, refid: str) -> tuple[str, ...]:
    """Return possible Exhale-style page names for a Doxygen item."""
    if kind == "namespace" and refid.startswith("namespace"):
        namespace_docname = "namespace_" + refid[9:].replace("_1_1", "__")
        return (namespace_docname, refid)
    return (refid, f"{kind}_{refid}")


def _collect_header_page_metadata(
    native_directory: Path, doxygen_xml: Path, headers: list[str]
) -> dict[str, tuple[str, str]]:
    """Collect generated pages with declaration kinds and names from Doxygen XML."""
    header_set = set(headers)
    root_docnames: dict[str, tuple[str, str]] = {}
    for xml_path in doxygen_xml.glob("*.xml"):
        if xml_path.name == "index.xml":
            continue
        compound = ET.parse(xml_path).getroot().find("compounddef")
        if compound is None:
            continue
        items = [
            (
                compound.get("kind", ""),
                compound.get("id", ""),
                compound.find("location"),
                compound.findtext("compoundname", ""),
            )
        ]
        items.extend(
            (
                member.get("kind", ""),
                member.get("id", ""),
                member.find("location"),
                member.findtext("name", ""),
            )
            for member in compound.iter("memberdef")
        )
        for kind, refid, location, name in items:
            if kind in {"dir", "file", "group", "namespace"}:
                continue
            if location is None or location.get("file") not in header_set:
                continue
            for candidate in _docname_candidates(kind, refid):
                if (native_directory / f"{candidate}{GENERATED_SUFFIX}").is_file():
                    root_docnames[candidate] = (kind, name or candidate)
                    break

    return root_docnames


def _collect_header_pages(native_directory: Path, doxygen_xml: Path, headers: list[str]) -> set[str]:
    """Collect complete generated page trees owned by public headers."""
    collected: set[str] = set()
    for docname in _collect_header_page_metadata(native_directory, doxygen_xml, headers):
        collected.update(_collect_api_tree(native_directory, docname))
    return collected


def _rewrite_toctrees(path: Path, relocated_docnames: dict[str, str], *, keep_relocated: bool) -> None:
    """Update generated toctrees after relocating API pages below library modules."""
    lines = path.read_text(encoding="utf-8").splitlines()
    in_toctree = False
    changed = False
    for index, line in enumerate(lines):
        if line.startswith(".. toctree::"):
            in_toctree = True
            continue
        if in_toctree and line and not line[0].isspace():
            in_toctree = False
        if not in_toctree:
            continue
        match = TOCTREE_ENTRY.fullmatch(line)
        if match and match.group("docname") in relocated_docnames:
            if keep_relocated:
                lines[index] = match.group("indent") + "/" + relocated_docnames[match.group("docname")]
            else:
                lines[index] = ""
            changed = True
    if changed:
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _heading(title: str, *, overline: bool, marker: str = "=") -> str:
    """Create an RST page or section heading."""
    adornment = marker * len(title)
    if overline:
        return f"{adornment}\n{title}\n{adornment}"
    return f"{title}\n{adornment}"


def _guide_include(guide: str) -> str:
    """Create a Sphinx include for the explicitly marked body of an authored guide."""
    if not guide:
        return ""
    return f".. include:: /{guide}\n   :start-after: {API_GUIDE_START}"


def _write_cpp_api_root(path: Path, module_name: str, config: dict[str, Any], generated_reference: Path) -> None:
    """Create a C++ wrapper that lets Sphinx include authored and generated content."""
    reference = generated_reference.read_text(encoding="utf-8")
    if "Fully qualified name:" not in reference:
        reference = f"{GENERATED_API_START}\n\n" + reference
    reference = reference.replace("Fully qualified name:", f"{GENERATED_API_START}\n\nFully qualified namespace:", 1)
    generated_reference.write_text(reference, encoding="utf-8")

    guide = config.get("guide", "")
    title = "C++ guide and API reference" if guide else "C++ API reference"
    sections = [
        ".. WARNING: this file is automatically generated and should not be committed to source control",
        f".. _isaacsim-libraries-{module_name.replace('.', '-').replace('_', '-')}-api-cpp:",
        _heading(title, overline=True),
        _guide_include(guide),
    ]
    if guide:
        sections.append(_heading("API reference", overline=False))
    sections.append(f".. include:: {generated_reference.name}\n   :start-after: {GENERATED_API_START}")
    path.write_text("\n\n".join(section for section in sections if section) + "\n", encoding="utf-8")


C_API_CATEGORIES = {
    "define": "Macros",
    "enum": "Enumerations",
    "function": "Functions",
    "typedef": "Types",
    "struct": "Structures",
    "class": "Structures",
    "union": "Structures",
    "variable": "Variables",
}


def _write_c_api_root(
    path: Path,
    module_name: str,
    guide: str,
    page_metadata: dict[str, tuple[str, str]],
) -> None:
    """Create a module-owned C guide and generated symbol index."""
    title = "C guide and API reference" if guide else "C API reference"
    sections = [
        ".. WARNING: this file is automatically generated and should not be committed to source control",
        f".. _isaacsim-libraries-{module_name.replace('.', '-').replace('_', '-')}-api-c:",
        _heading(title, overline=True),
        _guide_include(guide),
    ]
    if guide:
        sections.append(_heading("API reference", overline=False))
    sections.append(f"Public C declarations owned by ``{module_name}``.")

    categorized: dict[str, list[tuple[str, str]]] = {}
    for docname, (kind, name) in page_metadata.items():
        category = C_API_CATEGORIES.get(kind, "Symbols")
        categorized.setdefault(category, []).append((name, docname))
    for category in ("Functions", "Structures", "Enumerations", "Types", "Macros", "Variables", "Symbols"):
        entries = categorized.get(category)
        if not entries:
            continue
        sections.extend(
            [
                _heading(category, overline=False, marker="-"),
                "\n".join(f"* :doc:`{name} <{docname}>`" for name, docname in sorted(entries)),
            ]
        )
    sections.extend(
        [
            ".. toctree::\n   :hidden:\n   :maxdepth: 1\n\n"
            + "\n".join(f"   {docname}" for docname in sorted(page_metadata))
        ]
    )
    path.write_text("\n\n".join(section for section in sections if section) + "\n", encoding="utf-8")


def _append_hidden_roots(path: Path, docnames: set[str]) -> None:
    """Attach header-owned pages that sit outside the module's primary namespace."""
    if not docnames:
        return
    lines = ["", ".. toctree::", "   :hidden:", "   :maxdepth: 1", "", *(f"   {name}" for name in sorted(docnames))]
    with path.open("a", encoding="utf-8") as stream:
        stream.write("\n".join(lines) + "\n")


def _resolve_catalog_path(
    source_root: Path, value: Any, description: str, *, containment_root: Path | None = None
) -> Path:
    """Resolve a catalog path within the source tree or a caller-selected generated root.

    Args:
        source_root: Generated source tree root.
        value: Catalog path value.
        description: Name of the value used in error messages.
        containment_root: Root the path must stay within, or ``None`` for the source root.

    Returns:
        The resolved path.

    Raises:
        RuntimeError: The catalog path is empty, absolute, or escapes the generated source tree.
    """
    if not isinstance(value, str) or not value:
        raise RuntimeError(f"{description} must be a non-empty relative path")
    relative_path = Path(value)
    if relative_path.is_absolute():
        raise RuntimeError(f"{description} must be relative to the generated source tree: {value}")
    if ".." in relative_path.parts:
        raise RuntimeError(f"{description} escapes the generated source tree: {value}")
    path = source_root.absolute() / relative_path
    root = source_root if containment_root is None else containment_root
    if not path.resolve().is_relative_to(root.resolve()):
        raise RuntimeError(f"{description} escapes the generated source tree: {value}")
    return path


def localize_native_api_pages(source_root: Path, catalog_path: Path, doxygen_xml: Path | None = None) -> None:
    """Combine authored guides with module-owned generated C and C++ API trees.

    Args:
        source_root: Generated source tree root.
        catalog_path: Path of the native API page catalog.
        doxygen_xml: Directory of the Doxygen XML output.

    Raises:
        RuntimeError: The catalog schema is unsupported, an API source or destination path is invalid, a generated
            declaration or authored guide is missing, or a document is assigned more than once.
    """
    catalog = json.loads(catalog_path.read_text(encoding="utf-8"))
    if catalog.get("schema_version") != 1:
        raise RuntimeError(f"Unsupported native API page catalog: {catalog_path}")

    native_directory = source_root / "native-api"
    ownership: dict[str, tuple[str, str]] = {}
    api_trees: list[dict[str, Any]] = []
    destinations: set[Path] = set()
    for module in catalog["modules"]:
        module_name = module["module"]
        cpp = module.get("cpp")
        if cpp is not None:
            # Allow native output in a separately staged directory while validating containment.
            source_page = _resolve_catalog_path(
                source_root,
                cpp["source"],
                f"C++ API source for {module_name}",
                containment_root=native_directory,
            )
            if source_page.parent != native_directory.absolute():
                raise RuntimeError(f"C++ API source for {module_name} must be directly below native-api")
            source_docname = source_page.name
            namespace_tree = _collect_api_tree(native_directory, source_docname)
            tree = set(namespace_tree)
            if doxygen_xml is not None:
                tree.update(_collect_header_pages(native_directory, doxygen_xml, cpp["headers"]))
            additional_pages = tree - namespace_tree
            referenced_additional_pages = {
                child
                for docname in additional_pages
                for child in _toctree_entries(native_directory / f"{docname}{GENERATED_SUFFIX}")
                if child in additional_pages
            }
            api_trees.append(
                {
                    "additional_roots": additional_pages - referenced_additional_pages,
                    "config": cpp,
                    "language": "cpp",
                    "module": module_name,
                    "root": source_docname,
                    "tree": tree,
                }
            )

        c = module.get("c")
        if c is not None:
            if doxygen_xml is None:
                c_page_metadata: dict[str, tuple[str, str]] = {}
            else:
                c_page_metadata = _collect_header_page_metadata(native_directory, doxygen_xml, c["headers"])
                if c["headers"] and not c_page_metadata:
                    raise RuntimeError(f"No generated C declarations were found for {module_name}")
            c_tree: set[str] = set()
            for docname in c_page_metadata:
                c_tree.update(_collect_api_tree(native_directory, docname))
            api_trees.append(
                {
                    "config": c,
                    "language": "c",
                    "module": module_name,
                    "page_metadata": c_page_metadata,
                    "tree": c_tree,
                }
            )

        for language in ("c", "cpp"):
            config = module.get(language)
            if config is None:
                continue
            destination = _resolve_catalog_path(
                source_root,
                config["destination"],
                f"{language.upper()} API destination for {module_name}",
            )
            if not destination.resolve().is_relative_to((source_root / "libraries").resolve()):
                raise RuntimeError(f"{language.upper()} API destination for {module_name} must be below libraries")
            if destination in destinations:
                raise RuntimeError(f"Generated API destination is assigned more than once: {config['destination']}")
            destinations.add(destination)
            guide = config.get("guide", "")
            if (
                guide
                and not _resolve_catalog_path(
                    source_root, guide, f"{language.upper()} guide for {module_name}"
                ).is_file()
            ):
                raise RuntimeError(f"Authored {language.upper()} API guide does not exist: {guide}")

    for api_tree in api_trees:
        for docname in api_tree["tree"]:
            if docname in ownership:
                owner_module, owner_language = ownership[docname]
                raise RuntimeError(
                    f"Generated API page {docname} is owned by both {owner_module} ({owner_language}) and "
                    f"{api_tree['module']} ({api_tree['language']})"
                )
            ownership[docname] = (api_tree["module"], api_tree["language"])

    relocated_docnames: dict[str, str] = {}
    for api_tree in api_trees:
        config = api_tree["config"]
        destination_directory = _resolve_catalog_path(
            source_root,
            config["destination"],
            f"{api_tree['language'].upper()} API destination for {api_tree['module']}",
        )
        if destination_directory.exists():
            shutil.rmtree(destination_directory)
        destination_directory.mkdir(parents=True, exist_ok=True)
        root_docname = api_tree.get("root")
        for docname in sorted(api_tree["tree"]):
            is_cpp_root = api_tree["language"] == "cpp" and docname == root_docname
            destination_name = "index" if is_cpp_root else docname
            relocated_docnames[docname] = f"{config['destination']}/{destination_name}"
            destination_file = (
                destination_directory / "_reference.txt"
                if is_cpp_root
                else destination_directory / f"{destination_name}{GENERATED_SUFFIX}"
            )
            shutil.move(
                native_directory / f"{docname}{GENERATED_SUFFIX}",
                destination_file,
            )
        root_page = destination_directory / f"index{GENERATED_SUFFIX}"
        if api_tree["language"] == "cpp":
            _write_cpp_api_root(root_page, api_tree["module"], config, destination_directory / "_reference.txt")
            _append_hidden_roots(root_page, api_tree["additional_roots"])
        else:
            _write_c_api_root(root_page, api_tree["module"], config.get("guide", ""), api_tree["page_metadata"])

    for page in native_directory.glob(f"*{GENERATED_SUFFIX}"):
        _rewrite_toctrees(page, relocated_docnames, keep_relocated=False)
    for page in source_root.glob(f"libraries/**/*_api/*{GENERATED_SUFFIX}"):
        _rewrite_toctrees(page, relocated_docnames, keep_relocated=True)

    index_lines = [":orphan:", "", _heading("C and C++ API reference", overline=True), ""]
    for tree in api_trees:
        language = "C++" if tree["language"] == "cpp" else "C"
        index_lines.append(f"* :doc:`{tree['module']} ({language}) </{tree['config']['destination']}/index>`")
    native_directory.mkdir(parents=True, exist_ok=True)
    (native_directory / "isaacsim-libraries_api.rst").write_text("\n".join(index_lines) + "\n", encoding="utf-8")


def stabilize_reference_lists(native_directory: Path, doxygen_xml: Path) -> None:
    """Sort generated reference lists by name, using stable IDs to order overloads.

    Exhale sorts equal-name overloads from a set of object identities, so their
    order otherwise changes between processes even when the API is unchanged.

    Args:
        native_directory: Exhale's generated source directory.
        doxygen_xml: Doxygen XML directory containing the public symbol inventory.
    """
    names = {}
    for compound in ET.parse(doxygen_xml / "index.xml").getroot().findall("compound"):
        for symbol in (compound, *compound.findall("member")):
            names[f"exhale_{symbol.get('kind')}_{symbol.get('refid')}"] = symbol.findtext("name", "")
    block_pattern = re.compile(r"(?:^- :ref:`exhale_[^`]+`\n(?:\n|$))+", re.MULTILINE)

    def sort_block(match: re.Match[str]) -> str:
        references = re.findall(r"- :ref:`([^`]+)`", match.group())
        references.sort(key=lambda target: (names.get(target, target).casefold(), target))
        return "".join(f"- :ref:`{target}`\n\n" for target in references)

    for page in native_directory.glob(f"*{GENERATED_SUFFIX}"):
        original = page.read_text(encoding="utf-8")
        updated = block_pattern.sub(sort_block, original)
        if updated != original:
            page.write_text(updated, encoding="utf-8")


def _localize_after_exhale(app: Any) -> None:
    """Run after Exhale has generated and registered its source files."""
    source_root = Path(app.srcdir)
    doxygen_xml = Path(app.config.breathe_projects[app.config.breathe_default_project])
    stabilize_reference_lists(source_root / "native-api", doxygen_xml)
    localize_native_api_pages(source_root, source_root / "_native_api_pages.json", doxygen_xml)
    restore_source_times(source_root)
    app.env.find_files(app.config, app.builder)


def setup(app: Any) -> dict[str, Any]:
    """Register the Isaac Sim native API localization step."""
    app.connect("builder-inited", _localize_after_exhale, priority=900)
    app.connect("env-get-outdated", remove_deleted_pages)
    return {
        "version": "1.0",
        "parallel_read_safe": True,
        "parallel_write_safe": True,
    }
