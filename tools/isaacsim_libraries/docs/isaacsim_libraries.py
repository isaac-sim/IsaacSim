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

"""Prepare the generated Isaac Sim library Sphinx source tree."""

from __future__ import annotations

import argparse
import ast
import hashlib
import importlib.metadata
import json
import os
import posixpath
import re
import shlex
import shutil
import subprocess
from collections import Counter
from pathlib import Path
from typing import Any

from packaging.requirements import Requirement
from packaging.utils import canonicalize_name

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10 compatibility for repository utility tests.
    import tomli as tomllib

REPOSITORY_ROOT = Path(__file__).resolve().parents[3]
AUTHORED_ROOT = REPOSITORY_ROOT / "docs" / "isaacsim_libraries"
BUILD_ROOT = REPOSITORY_ROOT / "_build" / "docs" / "isaacsim-libraries"
SOURCE_ROOT = BUILD_ROOT / "source"
STAGING_PREFIX = BUILD_ROOT / "stage"
WHEELHOUSE = BUILD_ROOT / "wheels"
LIBRARY_BUILD_ROOT = REPOSITORY_ROOT / "_build" / "isaacsim-libraries-release"
LIBRARY_CATALOG = LIBRARY_BUILD_ROOT / "documentation" / "library_catalog.json"
EXAMPLE_CATALOG = BUILD_ROOT / "examples.json"
PIXI_ENVIRONMENTS = REPOSITORY_ROOT / ".pixi" / "envs"
PIXI_BUILD_PREFIX = PIXI_ENVIRONMENTS / "build-driver"
PIXI_EXECUTABLE_DIRECTORY = "Scripts" if os.name == "nt" else "bin"
MODULE_PYTHON = PIXI_BUILD_PREFIX / PIXI_EXECUTABLE_DIRECTORY / ("python.exe" if os.name == "nt" else "python")
MODULE_CMAKE = PIXI_BUILD_PREFIX / PIXI_EXECUTABLE_DIRECTORY / ("cmake.exe" if os.name == "nt" else "cmake")
DOXYGEN_INPUT_ROOT = BUILD_ROOT / "doxygen-input"

NATIVE_NAMESPACE_OVERRIDES = {
    "usd.schema.isaac": "isaacsim::robot::schema",
}
API_GUIDE_START = ".. isaacsim-libraries-api-guide-start"
DISPLAY_METADATA_VALUES = {
    "c": "C",
    "cpp": "C++",
    "cumotion": "cuMotion",
    "grpc": "gRPC",
    "imu": "IMU",
    "json": "JSON",
    "lite_vk": "lite.vk",
    "python": "Python",
    "rmpflow": "RMPflow",
    "usd": "USD",
}


class GenerationError(RuntimeError):
    """Report inconsistent generated documentation inputs."""


def _slug(value: str) -> str:
    return value.replace(".", "-").replace("_", "-")


def _heading(title: str, marker: str = "=") -> str:
    return f"{title}\n{marker * len(title)}\n"


def _write(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content.rstrip() + "\n", encoding="utf-8")


def _include_path(source: Path, page: Path) -> str:
    """Return a portable path from a generated page to an authoritative source file.

    Args:
        source: Authoritative source document.
        page: Generated page that includes the source.

    Returns:
        Relative include path using forward slashes.
    """
    return Path(os.path.relpath(source, page.parent)).as_posix()


def _markdown_body_include(source: Path, page: Path) -> str:
    """Include a Markdown document below its first-level title.

    Args:
        source: Authoritative source document.
        page: Generated page that includes the source.

    Returns:
        RST include directive for the Markdown body.

    Raises:
        GenerationError: The Markdown source has no first-level title.
    """
    try:
        title = next(line for line in source.read_text(encoding="utf-8").splitlines() if line.startswith("# "))
    except (OSError, StopIteration) as error:
        raise GenerationError(f"Markdown source has no first-level title: {source}") from error
    return (
        f"```{{include}} {_include_path(source, page)}\n"
        ":parser: myst_parser.sphinx_\n"
        f":start-after: {json.dumps(title)}\n"
        ":heading-offset: 1\n"
        "```"
    )


def _metadata_values(values: list[str]) -> str:
    """Format a list of metadata values for a generated example page.

    Args:
        values: Values to parse or format.

    Returns:
        Comma-separated metadata values.
    """
    return ", ".join(f"`{value}`" for value in values) + "." if values else "None."


def _display_metadata_value(value: str) -> str:
    """Return a user-facing label for a catalog metadata value.

    Args:
        value: Catalog metadata value.

    Returns:
        Display label for the metadata value.
    """
    return DISPLAY_METADATA_VALUES.get(value, value.replace("_", " "))


def _display_metadata_values(values: list[str]) -> str:
    """Format user-facing catalog metadata values for an example page.

    Args:
        values: Values to parse or format.

    Returns:
        Comma-separated display labels.
    """
    return ", ".join(_display_metadata_value(value) for value in values) + "." if values else "None."


def _display_metadata_heading(value: str) -> str:
    """Return a sentence-case heading while preserving branded capitalization.

    Args:
        value: Catalog metadata value.

    Returns:
        Sentence-case metadata heading.
    """
    label = _display_metadata_value(value)
    return label if value in DISPLAY_METADATA_VALUES else label.capitalize()


def _generate_system_requirements(repository_root: Path, source_root: Path) -> dict[str, Any]:
    """Generate the documented toolchain requirements from their canonical TOML file.

    Args:
        repository_root: Isaac Sim repository root.
        source_root: Generated Sphinx source directory.

    Returns:
        Validated system requirements used by generated example pages.

    Raises:
        GenerationError: The system requirements cannot be read or contain an invalid field.
    """
    requirements_path = repository_root / "source" / "libraries" / "system_requirements.toml"
    try:
        requirements = tomllib.loads(requirements_path.read_text(encoding="utf-8"))
    except (OSError, tomllib.TOMLDecodeError) as error:
        raise GenerationError(f"Could not read system requirements {requirements_path}: {error}") from error

    required_fields = {
        "cmake_minimum_version": str,
        "cmake_policy_maximum_version": str,
        "c_standard": int,
        "cpp_standard": int,
        "python_version": str,
    }
    for field, expected_type in required_fields.items():
        value = requirements.get(field)
        if type(value) is not expected_type or (isinstance(value, str) and not value.strip()):
            raise GenerationError(f"System requirement {field!r} must be a {expected_type.__name__}")

    _write(
        source_root / "_system_requirements.txt",
        ".. list-table::\n"
        "   :header-rows: 1\n"
        "   :widths: 40 60\n\n"
        "   * - Requirement\n"
        "     - Version\n"
        "   * - Python\n"
        f"     - ``{requirements['python_version']}``\n"
        "   * - CMake\n"
        f"     - ``{requirements['cmake_minimum_version']}`` or newer\n"
        "   * - CMake policy compatibility\n"
        f"     - Through ``{requirements['cmake_policy_maximum_version']}``\n"
        "   * - C language standard\n"
        f"     - C{requirements['c_standard']}\n"
        "   * - C++ language standard\n"
        f"     - C++{requirements['cpp_standard']}",
    )
    return requirements


def _load_json(path: Path, *, schema_versions: tuple[int, ...] = (1,)) -> dict[str, Any]:
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise GenerationError(f"Could not read catalog {path}: {error}") from error
    if not isinstance(document, dict) or document.get("schema_version") not in schema_versions:
        raise GenerationError(f"Unsupported catalog schema in {path}")
    return document


def _distribution_metadata(repository_root: Path, distribution: dict[str, Any]) -> dict[str, str]:
    """Load the public package name and summary from its authoritative pyproject.toml.

    Args:
        repository_root: Isaac Sim repository root.
        distribution: Distribution catalog entry.

    Returns:
        Public package name and summary.

    Raises:
        GenerationError: The distribution documentation or metadata is missing, unreadable, or inconsistent.
    """
    documentation_root = distribution.get("documentation_root")
    if not isinstance(documentation_root, str) or not documentation_root:
        raise GenerationError(f"Distribution documentation is missing for {distribution.get('name', '<unknown>')}")
    pyproject = (repository_root / documentation_root).parent / "pyproject.toml"
    try:
        document = tomllib.loads(pyproject.read_text(encoding="utf-8"))
    except (OSError, tomllib.TOMLDecodeError) as error:
        raise GenerationError(f"Could not read distribution metadata {pyproject}: {error}") from error
    project = document.get("project")
    if not isinstance(project, dict):
        raise GenerationError(f"Distribution metadata has no [project] table: {pyproject}")
    package_name = project.get("name")
    description = project.get("description")
    if not isinstance(package_name, str) or not package_name.strip():
        raise GenerationError(f"Distribution metadata has no project.name: {pyproject}")
    if not isinstance(description, str) or not description.strip():
        raise GenerationError(f"Distribution metadata has no project.description: {pyproject}")
    normalized_package_name = package_name.replace("-", "_").replace(".", "_")
    if normalized_package_name != distribution["name"]:
        raise GenerationError(
            f"Distribution catalog name {distribution['name']!r} does not match project.name {package_name!r}: "
            f"{pyproject}"
        )
    return {
        "package_name": package_name.replace("_", "-"),
        "description": description.rstrip("."),
    }


def _api_languages(distribution: dict[str, Any]) -> list[str]:
    languages = {language for module in distribution["modules"] for language in module["api_languages"]}
    labels = {"c": "C", "cpp": "C++", "python": "Python"}
    return [labels[language] for language in ("c", "cpp", "python") if language in languages]


def _inventory_table(
    distributions: list[dict[str, Any]],
    metadata: dict[str, dict[str, str]],
    *,
    link_prefix: str,
) -> str:
    lines = [
        ".. list-table::",
        "   :header-rows: 1",
        "   :widths: 22 43 20 15",
        "",
        "   * - Distribution",
        "     - Purpose",
        "     - Depends on",
        "     - APIs",
    ]
    for distribution in distributions:
        name = distribution["name"]
        package_name = metadata[name]["package_name"]
        dependency_names = [metadata[dependency]["package_name"] for dependency in distribution["dependencies"]]
        dependencies = ", ".join(f"``{dependency}``" for dependency in dependency_names) or "None."
        languages = ", ".join(_api_languages(distribution)) or "Documentation only."
        lines.extend(
            [
                f"   * - :doc:`{package_name} <{link_prefix}{_slug(name)}/index>`",
                f"     - {metadata[name]['description']}.",
                f"     - {dependencies}",
                f"     - {languages}",
            ]
        )
    return "\n".join(lines)


def _directory_digest(root: Path) -> dict[str, str]:
    if not root.is_dir():
        return {}
    return {
        path.relative_to(root).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(root.rglob("*"))
        if path.is_file()
    }


def _copy_documentation(source: Path, destination: Path, installed_source: Path | None, *, description: str) -> None:
    if installed_source is not None:
        source_digest = _directory_digest(source)
        installed_digest = _directory_digest(installed_source)
        installed_source_digest = {name: installed_digest.get(name) for name in source_digest}
        if source_digest != installed_source_digest:
            raise GenerationError(f"Installed {description} documentation does not match {source}")
        destination.mkdir(parents=True, exist_ok=True)
        for relative_path in source_digest:
            destination_file = destination / relative_path
            destination_file.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(installed_source / relative_path, destination_file)
        return
    if source.is_dir():
        shutil.copytree(source, destination)


def _native_namespace(module_name: str) -> str:
    """Return the public C++ namespace associated with a module name.

    Args:
        module_name: Public library module name.

    Returns:
        Public C++ namespace.
    """
    if module_name in NATIVE_NAMESPACE_OVERRIDES:
        return NATIVE_NAMESPACE_OVERRIDES[module_name]
    return module_name.replace(".", "::")


def _native_namespace_page(module_name: str) -> str:
    """Return the Exhale page name for a module's public C++ namespace.

    Args:
        module_name: Public library module name.

    Returns:
        Generated namespace page filename.
    """
    components = _native_namespace(module_name).split("::")
    return "namespace_" + "__".join(components)


def _child_python_modules(python_imports: list[str], modules: list[dict[str, Any]]) -> list[str]:
    """Return the modules of a distribution whose Python packages are below this module's packages.

    Args:
        python_imports: Public Python imports of the module.
        modules: Catalog entries of every module in the distribution.

    Returns:
        Names of the child modules that expose a Python API.
    """
    return [
        module["name"]
        for module in modules
        if "python" in module["api_languages"]
        and any(
            other.startswith(f"{import_name}.") for import_name in python_imports for other in module["python_imports"]
        )
    ]


def _bound_names(node: ast.AST) -> set[str]:
    """Return every name that a top-level statement binds anywhere inside it.

    Nested scopes are included on purpose: treating a name as bound by the module can only leave a re-export
    documented twice, never undocumented. A star import is reported as the name ``*``.

    Args:
        node: Top-level statement to inspect.

    Returns:
        Bound names, including imports, definitions, assignment, ``except``, ``match`` and ``global`` targets.
    """
    names: set[str] = set()
    for child in ast.walk(node):
        if isinstance(child, (ast.Import, ast.ImportFrom)):
            names.update((alias.asname or alias.name).split(".")[0] for alias in child.names)
        elif isinstance(child, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            names.add(child.name)
        elif isinstance(child, ast.Name) and isinstance(child.ctx, ast.Store):
            names.add(child.id)
        elif isinstance(child, (ast.ExceptHandler, ast.MatchAs, ast.MatchStar)) and child.name:
            names.add(child.name)
        elif isinstance(child, ast.MatchMapping) and child.rest:
            names.add(child.rest)
        elif isinstance(child, (ast.Global, ast.Nonlocal)):
            names.update(child.names)
    return names


def _python_exports(source_root: Path) -> tuple[list[str], dict[str, tuple[str, str]]]:
    """Read a library module's public names and the library module that each re-exported name comes from.

    Top-level statements are read in source order. A name that any later statement binds, including inside a block or
    a nested scope, belongs to this module, and a star import anywhere ends the attribution of every earlier import.
    The implementation package is read only when the public package re-exports its ``__all__``, and ``__all__`` only
    when nothing after its literal assignment refers to it again.

    Args:
        source_root: Library module source directory, which holds ``python/impl/__init__.py``.

    Returns:
        The literal ``__all__`` names, and for each name imported from another package, the public module that owns
        it and its name there. Both are empty when the module has no implementation package or does not assign
        ``__all__`` a literal list or tuple of strings that stays unchanged.
    """
    implementation_init = source_root / "python" / "impl" / "__init__.py"
    public_init = source_root / "python" / "__init__.py"
    if not implementation_init.is_file() or not public_init.is_file():
        return [], {}
    # A public package with its own __all__ documents names that the implementation package does not decide.
    public_lines = {line.strip() for line in public_init.read_text(encoding="utf-8").splitlines()}
    if "from .impl import __all__ as __all__" not in public_lines:
        return [], {}
    try:
        tree = ast.parse(implementation_init.read_text(encoding="utf-8"))
    except SyntaxError:
        return [], {}
    exported: list[str] = []
    owners: dict[str, tuple[str, str]] = {}
    for node in tree.body:
        if exported and any(isinstance(child, ast.Name) and child.id == "__all__" for child in ast.walk(node)):
            # A later change to __all__, such as += or remove(), cannot be read statically.
            return [], {}
        if isinstance(node, ast.ImportFrom) and node.level == 0 and node.module and node.names[0].name != "*":
            # Implementation paths such as isaacsim.common.interfaces.bindings._bindings belong to the public module
            # above their first private or implementation component.
            owner: list[str] = []
            for part in node.module.split("."):
                if part in {"impl", "bindings"} or part.startswith("_"):
                    break
                owner.append(part)
            for alias in node.names:
                owners[alias.asname or alias.name] = (".".join(owner), alias.name)
            continue
        targets: list[ast.expr] = []
        if isinstance(node, ast.Assign):
            targets = node.targets
        elif isinstance(node, ast.AnnAssign) and node.value is not None:
            targets = [node.target]
        if any(isinstance(target, ast.Name) and target.id == "__all__" for target in targets):
            try:
                value = ast.literal_eval(node.value)
            except (ValueError, TypeError):
                return [], {}
            if not isinstance(value, (list, tuple)) or not all(isinstance(name, str) for name in value):
                return [], {}
            exported = list(value)
            continue
        bound = _bound_names(node)
        if "*" in bound:
            owners.clear()
        for name in bound:
            owners.pop(name, None)
    return exported, owners


def _autodoc_targets(page: str, module_name: str) -> set[str]:
    """Return the module's public names that an authored page documents with an indexed per-object directive.

    Only ``autoclass``, ``autofunction``, ``autoexception``, ``autodata`` and ``autoattribute`` directives at the start
    of a line that name ``<module>.<name>`` and do not set ``:no-index:`` or ``:no-index-entry:`` count. ``automodule``,
    other directives and ``currentmodule``-relative names are not counted: undercounting can only leave a re-export
    documented twice, never undocumented.

    Args:
        page: Authored page text.
        module_name: Public library module name.

    Returns:
        Documented public names.
    """
    documented: set[str] = set()
    lines = page.splitlines()
    for index, line in enumerate(lines):
        match = re.match(r"\.\. auto(?:class|function|exception|data|attribute)::\s+(\S+)\s*$", line)
        if not match or not match.group(1).startswith(module_name + "."):
            continue
        name = match.group(1)[len(module_name) + 1 :]
        if "." in name:
            continue
        body: list[str] = []
        for body_line in lines[index + 1 :]:
            if body_line.strip() and not body_line[0].isspace():
                break
            body.append(body_line)
        if not any(re.match(r"\s+:no-?index(?:-entry)?:", body_line) for body_line in body):
            documented.add(name)
    return documented


def _documented_python_names(
    module: dict[str, Any], repository_root: Path, exports: dict[str, tuple[list[str], dict[str, tuple[str, str]]]]
) -> set[str]:
    """Return the public names whose documentation a module's Python API page holds.

    Args:
        module: Library catalog entry of the module.
        repository_root: Repository root.
        exports: Literal ``__all__`` names and re-export owners of each module, by module name.

    Returns:
        Names documented on the module's own page: those an authored page's per-object autodoc directives
        document, or the ``__all__`` names a generated page documents for the module's own import name, other than
        those it re-exports from another package. A generated page may also document a re-export whose owner does
        not; such a name is not counted, so a module re-exporting it from this one documents it again rather than
        not at all.
    """
    module_name = module["name"]
    exported, owners = exports.get(module_name, ([], {}))
    module_docs_root = module.get("documentation_root")
    authored_page = repository_root / module_docs_root / "api_python.rst" if module_docs_root else None
    if authored_page is not None and authored_page.is_file():
        return _autodoc_targets(authored_page.read_text(encoding="utf-8"), module_name)
    if module_name not in module.get("python_imports", []):
        return set()
    return {name for name in exported if owners.get(name, (module_name, name))[0] == module_name}


def _python_reexports(
    module_name: str,
    exports: tuple[list[str], dict[str, tuple[str, str]]],
    documented: dict[str, set[str]],
) -> dict[str, list[str]]:
    """Find the public names a module re-exports from other library modules whose pages document them.

    A generated page documents every ``__all__`` name, so a re-exported object would otherwise be described, and
    indexed, a second time beside its owner's page.

    Args:
        module_name: Public library module name.
        exports: The module's literal ``__all__`` names and the owner of each imported name.
        documented: Names that each module's own Python API page documents, by module name.

    Returns:
        Re-exported names, by the module whose page documents them.
    """
    exported, owners = exports
    reexports: dict[str, list[str]] = {}
    for name in exported:
        owner, original_name = owners.get(name, (module_name, name))
        if owner != module_name and original_name in documented.get(owner, set()):
            reexports.setdefault(owner, []).append(name)
    return {owner: sorted(names) for owner, names in sorted(reexports.items())}


def _join_words(words: list[str]) -> str:
    """Join words as an English list.

    Args:
        words: Words to join.

    Returns:
        ``a``, ``a and b``, or ``a, b, and c``.
    """
    if len(words) < 3:
        return " and ".join(words)
    return ", ".join(words[:-1]) + ", and " + words[-1]


def _generate_missing_api_page(
    module_directory: Path,
    module_name: str,
    language: str,
    python_imports: list[str],
    *,
    no_index: bool = False,
    child_modules: list[str] | None = None,
    reexports: dict[str, list[str]] | None = None,
) -> None:
    """Generate an API page when a module does not ship an authored language page.

    Args:
        module_directory: Generated documentation directory for the module.
        module_name: Public library module name.
        language: API documentation language.
        python_imports: Public Python import names.
        no_index: Whether generated API directives should omit index entries.
        child_modules: Modules whose Python packages are below this module's. Their pages document any types that
            this parent package re-exports, so the page declares only the package's module target and links to them.
        reexports: Names the module re-exports from other documented modules, by owner. The page names them and
            leaves their documentation to the owner.
    """
    page = module_directory / f"api_{language}.rst"
    if language == "c":
        language_title = "C"
    else:
        language_title = "Python"
    title = f"{language_title} API reference"
    label = f"isaacsim-libraries-{_slug(module_name)}-api-{language}"
    no_index_option = "\n   :no-index:" if no_index else ""
    if language == "python" and child_modules:
        # Declare the package's module target but not its members: the child pages describe the types it re-exports,
        # and describing them again would duplicate their objects. A parent facade cannot carry its own docstring.
        modules = "\n\n".join(f".. automodule:: {import_name}{no_index_option}" for import_name in python_imports)
        links = "\n".join(f"- :doc:`{child} <../{_slug(child)}/api_python>`" for child in child_modules)
        body = f"{modules}\n\nThe child modules document the types that this package re-exports:\n\n{links}"
    elif language == "python":
        # Re-exports are read from the module's own package, so only its automodule directive can exclude them.
        if reexports is None or module_name not in python_imports:
            reexports = {}
        excluded = sorted(name for names in reexports.values() for name in names)
        directives = "\n\n".join(
            f".. automodule:: {import_name}\n   :members:\n   :undoc-members:\n   :show-inheritance:{no_index_option}"
            + (f"\n   :exclude-members: {', '.join(excluded)}" if excluded and import_name == module_name else "")
            for import_name in python_imports
        )
        body = "This reference is generated from the installed library package and its public docstrings.\n\n"
        if excluded:
            sources = "; ".join(
                _join_words([f"``{name}``" for name in names]) + f" from ``{owner}``"
                for owner, names in reexports.items()
            )
            body += f"``{module_name}`` also re-exports names that their owning modules document: {sources}.\n\n"
        body += directives
    else:
        body = (
            "The public-header Doxygen comments are the authoritative C API contract.\n\n"
            "Browse the generated :doc:`functions <../../../native-api/functions>`, "
            ":doc:`types <../../../native-api/typedefs>`, and "
            ":doc:`macros <../../../native-api/macros>`."
        )
    _write(page, f".. _{label}:\n\n{_heading(title)}\n{body}")


def _append_generated_api_navigation(module_index: Path, generated_pages: list[str]) -> None:
    """Add generated pages to a module landing page without another navigation level.

    Args:
        module_index: Module landing page to update.
        generated_pages: Generated API pages to add to navigation.
    """
    if not generated_pages:
        return
    lines = [
        "",
        ".. toctree::",
        "   :maxdepth: 1",
        "",
        *(f"   {page}" for page in generated_pages),
    ]
    with module_index.open("a", encoding="utf-8") as stream:
        stream.write("\n".join(lines) + "\n")


def _stage_api_guide(module_directory: Path, language: str) -> Path | None:
    """Hide an authored guide from Sphinx until it is combined with generated API content.

    Args:
        module_directory: Generated documentation directory for the module.
        language: API documentation language.

    Returns:
        Staged guide path, or None when no guide exists.

    Raises:
        GenerationError: The authored API guide is missing the start marker.
    """
    authored_page = module_directory / f"api_{language}.rst"
    if not authored_page.is_file():
        return None
    if API_GUIDE_START not in authored_page.read_text(encoding="utf-8"):
        raise GenerationError(f"Authored API guide is missing the {API_GUIDE_START} marker: {authored_page}")
    staged_guide = module_directory / f"_api_{language}_guide.txt"
    authored_page.replace(staged_guide)
    return staged_guide


def _replace_navigation_entry(module_index: Path, old_entry: str, new_entry: str) -> bool:
    """Replace an exact module toctree entry while preserving its indentation.

    Args:
        module_index: Module landing page to update.
        old_entry: Existing toctree entry.
        new_entry: Replacement toctree entry.

    Returns:
        Whether the entry was found and replaced.
    """
    lines = module_index.read_text(encoding="utf-8").splitlines()
    replaced = False
    for index, line in enumerate(lines):
        if line.strip() == old_entry:
            lines[index] = line[: len(line) - len(line.lstrip())] + new_entry
            replaced = True
    if replaced:
        _write(module_index, "\n".join(lines))
    return replaced


def _rewrite_module_doc_target(module_directory: Path, old_target: str, new_target: str) -> None:
    """Redirect module-local document links to a combined API page.

    Args:
        module_directory: Generated documentation directory for the module.
        old_target: Document target to replace.
        new_target: Replacement document target.
    """
    for page in module_directory.iterdir():
        if page.suffix not in {".rst", ".txt"}:
            continue
        content = page.read_text(encoding="utf-8")
        updated = content.replace(f":doc:`{old_target}`", f":doc:`{new_target}`").replace(
            f"<{old_target}>`", f"<{new_target}>`"
        )
        if updated != content:
            _write(page, updated)


def _generate_libraries(
    repository_root: Path,
    source_root: Path,
    library_catalog: dict[str, Any],
    installed_docs_root: Path | None,
) -> None:
    complete_distributions = [
        distribution for distribution in library_catalog["distributions"] if distribution.get("complete", False)
    ]
    schema_distributions = [
        distribution
        for distribution in complete_distributions
        if distribution["name"].startswith("isaacsim_") and distribution["name"].endswith("_schema")
    ]
    library_distributions = [
        distribution for distribution in complete_distributions if distribution not in schema_distributions
    ]
    distribution_metadata = {
        distribution["name"]: _distribution_metadata(repository_root, distribution)
        for distribution in complete_distributions
    }
    distribution_entries: list[str] = []
    schema_distribution_entries: list[str] = []
    python_api_entries: list[str] = []
    native_api_pages: list[dict[str, Any]] = []
    python_modules = [
        module
        for distribution in complete_distributions
        for module in distribution["modules"]
        if "python" in module.get("api_languages", []) and module.get("source_root")
    ]
    python_exports = {
        module["name"]: _python_exports(repository_root / module["source_root"]) for module in python_modules
    }
    # Deprecated pages are not indexed, and a parent package's generated page lists no members, so neither can hold
    # the documentation that a re-export refers to.
    non_owner_modules = {
        module["name"]
        for distribution in complete_distributions
        for module in distribution["modules"]
        if distribution["name"] == "isaacsim_deprecated"
        or _child_python_modules(module["python_imports"], distribution["modules"])
    }
    documented_python_names = {
        module["name"]: _documented_python_names(module, repository_root, python_exports)
        for module in python_modules
        if module["name"] not in non_owner_modules
    }
    for distribution in complete_distributions:
        distribution_name = distribution["name"]
        distribution_slug = _slug(distribution_name)
        distribution_directory = source_root / "libraries" / distribution_slug
        module_entries: list[str] = []
        docs_root = distribution.get("documentation_root")
        if not docs_root:
            raise GenerationError(f"Distribution documentation is missing for {distribution_name}")
        installed = None
        if installed_docs_root is not None:
            installed = installed_docs_root / distribution_name
        _copy_documentation(
            repository_root / docs_root,
            distribution_directory,
            installed,
            description=distribution_name,
        )

        for module in distribution["modules"]:
            module_name = module["name"]
            module_slug = _slug(module_name)
            module_directory = distribution_directory / module_slug
            module_docs_root = module.get("documentation_root")
            is_root_module = module.get("source_root") == Path(docs_root).parent.as_posix()
            if module_docs_root:
                installed = None
                if installed_docs_root is not None:
                    installed = installed_docs_root / distribution_name / "modules" / module_name
                _copy_documentation(
                    repository_root / module_docs_root,
                    module_directory,
                    installed,
                    description=module_name,
                )
                module_index = module_directory / "index.rst"
                if not module_index.is_file():
                    raise GenerationError(f"Module documentation is missing index.rst: {module_docs_root}")
            else:
                exposed_languages = module.get("api_languages", [])
                landing = [
                    f".. _isaacsim-libraries-module-{module_slug}:",
                    "",
                    _heading(module_name),
                    "This module is part of the ``" + distribution_name + "`` distribution.",
                    "",
                    "Exposed API languages: "
                    + (", ".join(f"``{language}``" for language in exposed_languages) or "None."),
                ]
                _write(module_directory / "index.rst", "\n".join(landing))
            module_entries.append(f"   {module_name} <{module_slug}/index>")

            python_imports = module["python_imports"]
            generated_pages: list[str] = []
            native_api_page: dict[str, Any] = {"module": module_name}
            for language in module["api_languages"]:
                if language in {"c", "cpp"}:
                    destination = f"libraries/{distribution_slug}/{module_slug}/{language}_api"
                    guide_directory = distribution_directory if is_root_module else module_directory
                    guide = _stage_api_guide(guide_directory, language)
                    destination_page = f"{language}_api/index"
                    # A root module's authored guide is linked from the distribution page, so the generated module
                    # landing page must not list the same document in a second toctree.
                    linked_from_distribution = False
                    if is_root_module:
                        guide_target = f"{module_slug}/{destination_page}"
                        linked_from_distribution = _replace_navigation_entry(
                            distribution_directory / "index.rst", f"api_{language}", guide_target
                        )
                        _rewrite_module_doc_target(distribution_directory, f"api_{language}", guide_target)
                    native_api_page[language] = {
                        "destination": destination,
                        "guide": guide.relative_to(source_root).as_posix() if guide is not None else "",
                        "headers": [header.split("/include/", 1)[1] for header in module["public_headers"][language]],
                    }
                    if language == "cpp":
                        native_api_page[language].update(
                            {
                                "namespace": _native_namespace(module_name),
                                "source": f"native-api/{_native_namespace_page(module_name)}",
                            }
                        )
                    if not linked_from_distribution and not _replace_navigation_entry(
                        module_directory / "index.rst", f"api_{language}", destination_page
                    ):
                        generated_pages.append(destination_page)
                    _rewrite_module_doc_target(module_directory, f"api_{language}", destination_page)
                    continue
                if is_root_module and (distribution_directory / f"api_{language}.rst").is_file():
                    raise GenerationError(
                        f"Root module {module_name} cannot author api_{language}.rst in its distribution "
                        "documentation because the generated API page would replace it; remove the file and "
                        "document the API in docstrings"
                    )
                owned_api = repository_root / module_docs_root / f"api_{language}.rst" if module_docs_root else None
                if owned_api is None or not owned_api.is_file():
                    no_index = distribution_name == "isaacsim_deprecated"
                    reexports = {}
                    if language == "python" and not no_index:
                        reexports = _python_reexports(
                            module_name, python_exports.get(module_name, ([], {})), documented_python_names
                        )
                    _generate_missing_api_page(
                        module_directory,
                        module_name,
                        language,
                        python_imports,
                        no_index=no_index,
                        reexports=reexports,
                        child_modules=_child_python_modules(python_imports, distribution["modules"]),
                    )
                    generated_pages.append(f"api_{language}")
            if len(native_api_page) > 1:
                native_api_pages.append(native_api_page)
            _append_generated_api_navigation(module_directory / "index.rst", generated_pages)
            if "python" in module["api_languages"] and (module_directory / "api_python.rst").is_file():
                python_api_entries.append(
                    f"   {module_name} <../libraries/{distribution_slug}/{module_slug}/api_python>"
                )

        landing_lines = [f"Release: ``{library_catalog['release_version']}``.\n"]
        dependencies = distribution["dependencies"]
        landing_lines.append("Dependencies: " + (", ".join(f"``{item}``" for item in dependencies) or "None.") + "\n")
        if module_entries:
            landing_lines.extend(
                [
                    "Modules",
                    "-------",
                    "",
                    ".. toctree::",
                    "   :maxdepth: 2",
                    "",
                    *module_entries,
                    "",
                ]
            )
        distribution_index = distribution_directory / "index.rst"
        if not distribution_index.is_file():
            raise GenerationError(f"Distribution documentation is missing index.rst: {docs_root}")
        with distribution_index.open("a", encoding="utf-8") as stream:
            stream.write("\n" + "\n".join(landing_lines))
        distribution_entry = f"   {distribution_name} <{distribution_slug}/index>"
        if distribution_name.startswith("isaacsim_") and distribution_name.endswith("_schema"):
            schema_distribution_entries.append(f"   {distribution_name} <../{distribution_slug}/index>")
        else:
            distribution_entries.append(distribution_entry)

    if schema_distribution_entries:
        schema_family_slug = "isaacsim-usd-schemas"
        _write(
            source_root / "libraries" / schema_family_slug / "index.rst",
            f".. _isaacsim-libraries-library-{schema_family_slug}:\n\n{_heading('isaacsim_usd_schemas')}\n"
            "USD schema distributions are grouped here for navigation. Each child remains an independently "
            "installable distribution.\n\n"
            ".. toctree::\n   :maxdepth: 3\n\n" + "\n".join(schema_distribution_entries),
        )
        distribution_entries.append(f"   isaacsim_usd_schemas <{schema_family_slug}/index>")

    _write(
        source_root / "libraries" / "index.rst",
        f".. _isaacsim-libraries-libraries:\n\n{_heading('Libraries')}\n"
        "Choose a package from the inventory to find its modules, guides, and API references. "
        "Install all packages from the same release. See :ref:`Install and run "
        "<isaacsim-libraries-installation>` for setup instructions.\n\n"
        "Complete API indexes\n--------------------\n\n"
        "Choose a language to browse by module. Use the site search to find a class or function by name.\n\n"
        ".. toctree::\n   :maxdepth: 1\n\n"
        "   All C and C++ symbols <../native-api/isaacsim-libraries_api>\n"
        "   All Python APIs <../api/python>\n\n"
        ".. _library-navigation:\n\n"
        "Library inventory\n-----------------\n\n"
        + _inventory_table(library_distributions, distribution_metadata, link_prefix="")
        + "\n\nSchema inventory\n----------------\n\n"
        + _inventory_table(schema_distributions, distribution_metadata, link_prefix="")
        + "\n\n.. toctree::\n   :hidden:\n   :maxdepth: 3\n\n"
        + "\n".join(distribution_entries),
    )
    _write(
        source_root / "_library_inventory.txt",
        ".. _isaacsim-libraries-current-libraries:\n\n"
        "Current libraries\n=================\n\n"
        "Isaac Sim ${isaacsim_version} includes the distributions shown below.\n\n"
        "Libraries\n---------\n\n"
        + _inventory_table(library_distributions, distribution_metadata, link_prefix="libraries/")
        + "\n\nSchemas\n-------\n\n"
        + _inventory_table(schema_distributions, distribution_metadata, link_prefix="libraries/")
        + "\n\nSee :doc:`Libraries <libraries/index>` for module and API documentation.",
    )
    _generate_api_index(source_root, "python", "All Python APIs", python_api_entries)
    _write(
        source_root / "_native_api_pages.json",
        json.dumps({"schema_version": 1, "modules": native_api_pages}, indent=2, sort_keys=True),
    )


def _generate_api_index(source_root: Path, language: str, title: str, entries: list[str]) -> None:
    navigation = "\n".join(f"* :doc:`{entry.strip()}`" for entry in entries)
    _write(
        source_root / "api" / f"{language}.rst",
        f".. _isaacsim-libraries-api-{language}:\n\n{_heading(title)}\n"
        "These pages are generated from installed Python packages.\n\n" + navigation,
    )


def _load_tutorial_registry(
    registry_path: Path,
    authored_root: Path,
    example_ids: set[str],
) -> dict[str, Any]:
    """Load and validate the authored tutorial-to-example relationships.

    Args:
        registry_path: Authored tutorial registry file.
        authored_root: Authored documentation directory.
        example_ids: Stable example identifiers referenced by the catalog.

    Returns:
        Validated tutorial registry.

    Raises:
        GenerationError: The tutorial registry cannot be read, has an unsupported schema, or contains invalid,
            duplicate, unregistered, or unknown entries.
    """
    try:
        registry = tomllib.loads(registry_path.read_text(encoding="utf-8"))
    except (OSError, tomllib.TOMLDecodeError) as error:
        raise GenerationError(f"Could not read tutorial registry {registry_path}: {error}") from error
    if not isinstance(registry, dict) or registry.get("schema_version") != 1:
        raise GenerationError(f"Unsupported tutorial registry schema in {registry_path}")
    unknown_top_level = set(registry) - {"schema_version", "section", "tutorial"}
    if unknown_top_level:
        raise GenerationError(f"Tutorial registry has unknown fields: {', '.join(sorted(unknown_top_level))}")

    sections = registry.get("section")
    tutorials = registry.get("tutorial")
    if not isinstance(sections, list) or not sections:
        raise GenerationError("Tutorial registry section must be a non-empty array of tables")
    if not isinstance(tutorials, list) or not tutorials:
        raise GenerationError("Tutorial registry tutorial must be a non-empty array of tables")

    identifier_pattern = re.compile(r"[a-z][a-z0-9-]*")
    section_ids: set[str] = set()
    for index, section in enumerate(sections):
        context = f"{registry_path}.section[{index}]"
        if not isinstance(section, dict) or set(section) != {"id", "summary", "title"}:
            raise GenerationError(f"{context} must define exactly id, summary, and title")
        for field in ("id", "summary", "title"):
            if not isinstance(section[field], str) or not section[field].strip():
                raise GenerationError(f"{context}.{field} must be a non-empty string")
        if identifier_pattern.fullmatch(section["id"]) is None:
            raise GenerationError(f"{context}.id is invalid: {section['id']}")
        if section["id"] in section_ids:
            raise GenerationError(f"Tutorial registry contains duplicate section ID: {section['id']}")
        section_ids.add(section["id"])

    tutorial_ids: set[str] = set()
    tutorial_docs: set[str] = set()
    normalized_tutorials: list[dict[str, Any]] = []
    required_fields = {"doc", "examples", "id", "section", "summary", "title"}
    optional_fields = {"prerequisites"}
    for index, tutorial in enumerate(tutorials):
        context = f"{registry_path}.tutorial[{index}]"
        if not isinstance(tutorial, dict):
            raise GenerationError(f"{context} must be a table")
        missing = required_fields - set(tutorial)
        unknown = set(tutorial) - required_fields - optional_fields
        if missing:
            raise GenerationError(f"{context} is missing fields: {', '.join(sorted(missing))}")
        if unknown:
            raise GenerationError(f"{context} has unknown fields: {', '.join(sorted(unknown))}")
        for field in ("doc", "id", "section", "summary", "title"):
            if not isinstance(tutorial[field], str) or not tutorial[field].strip():
                raise GenerationError(f"{context}.{field} must be a non-empty string")
        if identifier_pattern.fullmatch(tutorial["id"]) is None:
            raise GenerationError(f"{context}.id is invalid: {tutorial['id']}")
        if identifier_pattern.fullmatch(tutorial["doc"]) is None:
            raise GenerationError(f"{context}.doc is invalid: {tutorial['doc']}")
        if tutorial["id"] in tutorial_ids:
            raise GenerationError(f"Tutorial registry contains duplicate tutorial ID: {tutorial['id']}")
        if tutorial["doc"] in tutorial_docs:
            raise GenerationError(f"Tutorial registry contains duplicate tutorial document: {tutorial['doc']}")
        if tutorial["section"] not in section_ids:
            raise GenerationError(f"{context}.section is not declared: {tutorial['section']}")
        tutorial_path = authored_root / "tutorials" / f"{tutorial['doc']}.rst"
        if not tutorial_path.is_file():
            raise GenerationError(f"Tutorial document does not exist: {tutorial_path}")
        tutorial_content = tutorial_path.read_text(encoding="utf-8")
        expected_include = f".. include:: _examples/{tutorial['doc']}.txt"
        if expected_include not in tutorial_content:
            raise GenerationError(f"Tutorial document does not include its generated example table: {tutorial_path}")
        if "Estimated time" in tutorial_content:
            raise GenerationError(f"Tutorial document contains an estimated time: {tutorial_path}")

        example_entries = tutorial["examples"]
        if not isinstance(example_entries, list) or not example_entries:
            raise GenerationError(f"{context}.examples must be a non-empty array of tables")
        normalized_examples: list[dict[str, str]] = []
        seen_example_ids: set[str] = set()
        for example_index, example_entry in enumerate(example_entries):
            example_context = f"{context}.examples[{example_index}]"
            if not isinstance(example_entry, dict) or set(example_entry) != {"id", "role"}:
                raise GenerationError(f"{example_context} must define exactly id and role")
            example_id = example_entry["id"]
            role = example_entry["role"]
            if not isinstance(example_id, str) or not example_id:
                raise GenerationError(f"{example_context}.id must be a non-empty string")
            if not isinstance(role, str) or not role.strip():
                raise GenerationError(f"{example_context}.role must be a non-empty string")
            if example_id not in example_ids:
                raise GenerationError(f"{example_context}.id is not an example in the catalog: {example_id}")
            if example_id in seen_example_ids:
                raise GenerationError(f"{context} contains duplicate example ID: {example_id}")
            seen_example_ids.add(example_id)
            normalized_examples.append({"id": example_id, "role": role})

        prerequisites = tutorial.get("prerequisites", [])
        if (
            not isinstance(prerequisites, list)
            or any(not isinstance(value, str) or not value for value in prerequisites)
            or len(set(prerequisites)) != len(prerequisites)
        ):
            raise GenerationError(f"{context}.prerequisites must be an array of unique non-empty strings")
        tutorial_ids.add(tutorial["id"])
        tutorial_docs.add(tutorial["doc"])
        normalized_tutorials.append(
            {
                **tutorial,
                "examples": normalized_examples,
                "prerequisites": prerequisites,
            }
        )

    tutorials_by_id = {tutorial["id"]: tutorial for tutorial in normalized_tutorials}
    sections_without_tutorials = section_ids - {tutorial["section"] for tutorial in normalized_tutorials}
    if sections_without_tutorials:
        raise GenerationError(
            "Tutorial registry contains sections without tutorials: " + ", ".join(sorted(sections_without_tutorials))
        )
    for tutorial in normalized_tutorials:
        for prerequisite in tutorial["prerequisites"]:
            if prerequisite not in tutorials_by_id:
                raise GenerationError(f"Tutorial {tutorial['id']} has an unknown prerequisite: {prerequisite}")

    visit_state: dict[str, int] = {}

    def visit(tutorial_id: str, path: tuple[str, ...]) -> None:
        state = visit_state.get(tutorial_id, 0)
        if state == 1:
            raise GenerationError("Tutorial prerequisite cycle: " + " -> ".join((*path, tutorial_id)))
        if state == 2:
            return
        visit_state[tutorial_id] = 1
        for prerequisite in tutorials_by_id[tutorial_id]["prerequisites"]:
            visit(prerequisite, (*path, tutorial_id))
        visit_state[tutorial_id] = 2

    for tutorial_id in tutorials_by_id:
        visit(tutorial_id, ())

    for tutorial_path in sorted((authored_root / "tutorials").glob("*.rst")):
        if tutorial_path.name == "index.rst" or tutorial_path.stem in tutorial_docs:
            continue
        raise GenerationError(f"Tutorial document is not registered: {tutorial_path}")

    return {"sections": sections, "tutorials": normalized_tutorials}


def _generate_tutorial_support(
    source_root: Path,
    catalog: dict[str, Any],
    registry: dict[str, Any],
) -> dict[str, list[dict[str, Any]]]:
    """Generate tutorial navigation and relationship includes from the registry.

    Args:
        source_root: Generated Sphinx source directory.
        catalog: Validated example catalog.
        registry: Validated tutorial registry.

    Returns:
        Tutorial relationships indexed by example ID.
    """
    examples = {example["id"]: example for example in catalog["examples"]}
    tutorials = registry["tutorials"]
    tutorials_by_id = {tutorial["id"]: tutorial for tutorial in tutorials}
    tutorials_by_example: dict[str, list[dict[str, Any]]] = {}

    for tutorial in tutorials:
        include_lines = [
            ".. list-table::",
            "   :header-rows: 1",
            "   :widths: 35 65",
            "",
            "   * - Example",
            "     - Role in this tutorial",
        ]
        for example_entry in tutorial["examples"]:
            example_id = example_entry["id"]
            example = examples[example_id]
            include_lines.extend(
                [
                    f"   * - :ref:`{example['title']} <isaacsim-libraries-example-{example_id}>`",
                    f"     - {example_entry['role']}",
                ]
            )
            tutorials_by_example.setdefault(example_id, []).append(tutorial)
        _write(
            source_root / "tutorials" / "_examples" / f"{tutorial['doc']}.txt",
            "\n".join(include_lines),
        )

    index_lines: list[str] = []
    for section in registry["sections"]:
        index_lines.extend(
            [
                f".. _isaacsim-libraries-tutorials-{section['id']}:",
                "",
                _heading(section["title"]),
                section["summary"],
                "",
                ".. list-table::",
                "   :header-rows: 1",
                "   :widths: 32 48 20",
                "",
                "   * - Tutorial",
                "     - Outcome",
                "     - Prerequisites",
            ]
        )
        for tutorial in tutorials:
            if tutorial["section"] != section["id"]:
                continue
            if tutorial["prerequisites"]:
                prerequisite_links = ", ".join(
                    f":doc:`{tutorials_by_id[prerequisite]['title']} <{tutorials_by_id[prerequisite]['doc']}>`"
                    for prerequisite in tutorial["prerequisites"]
                )
            else:
                prerequisite_links = "None."
            index_lines.extend(
                [
                    f"   * - :doc:`{tutorial['title']} <{tutorial['doc']}>`",
                    f"     - {tutorial['summary']}",
                    f"     - {prerequisite_links}",
                ]
            )
        index_lines.append("")

    index_lines.extend(
        [
            ".. toctree::",
            "   :hidden:",
            "   :maxdepth: 1",
            "",
            *(f"   {tutorial['doc']}" for tutorial in tutorials),
        ]
    )
    _write(source_root / "tutorials" / "_index.txt", "\n".join(index_lines))
    return tutorials_by_example


def _example_table_page(
    anchor: str,
    heading: str,
    introduction: str,
    examples: dict[str, Any],
    example_ids: list[str],
    directory: str = "/examples/items",
) -> str:
    """Render a group page listing one row per example.

    Args:
        anchor: Page reference label.
        heading: Page title.
        introduction: Opening page text.
        examples: Example metadata indexed by stable ID.
        example_ids: Stable example identifiers referenced by the catalog.
        directory: Directory containing the generated item pages.

    Returns:
        RST page containing the example table.
    """
    unique_ids = list(dict.fromkeys(example_ids))
    lines = [
        f".. _{anchor}:",
        "",
        _heading(heading),
        introduction,
        "",
        ".. list-table::",
        "   :header-rows: 1",
        "   :widths: 28 47 25",
        "",
        "   * - Item",
        "     - Purpose",
        "     - Languages",
    ]
    for example_id in unique_ids:
        example = examples[example_id]
        lines.extend(
            [
                f"   * - :doc:`{example['title']} <{directory}/{example_id}>`",
                f"     - {example['summary']}",
                f"     - {', '.join(_display_metadata_value(value) for value in example['languages'])}",
            ]
        )
    lines.extend(
        [
            "",
            ".. toctree::",
            "   :hidden:",
            "   :maxdepth: 1",
            "",
            *(f"   {directory}/{example_id}" for example_id in unique_ids),
        ]
    )
    return "\n".join(lines)


def _powershell_join(arguments: list[str]) -> str:
    """Quote literal command arguments for PowerShell.

    Args:
        arguments: Tokens to pass to the command.

    Returns:
        Space-separated, shell-quoted tokens.
    """
    return " ".join(
        arg if re.fullmatch(r"[A-Za-z0-9_./:=,+-]+", arg) else "'" + arg.replace("'", "''") + "'" for arg in arguments
    )


def _shell_command_blocks(bash: str, powershell: str, platforms: list[str]) -> list[str]:
    """Render a shared command block or separate Linux and Windows tabs.

    Args:
        bash: Linux commands.
        powershell: Windows commands.
        platforms: Supported catalog platforms, or an empty list for all platforms.

    Returns:
        MyST lines for the command block or tabs.
    """
    if platforms and "win-64" not in platforms:
        return ["~~~bash", *bash.splitlines(), "~~~", ""]
    if platforms and not any(platform.startswith("linux-") for platform in platforms):
        return ["~~~powershell", *powershell.splitlines(), "~~~", ""]
    if bash == powershell:
        return ["~~~text", *bash.splitlines(), "~~~", ""]
    lines = ["````{tab-set}", ":sync-group: example-platform", ""]
    for platform, language, command in (("Linux", "bash", bash), ("Windows", "powershell", powershell)):
        lines.extend(
            [
                f"```{{tab-item}} {platform}",
                f":sync: {platform.lower()}",
                "",
                f"~~~{language}",
                *command.splitlines(),
                "~~~",
                "",
                "```",
                "",
            ]
        )
    return [*lines, "````", ""]


def _checkout_source_path(example: dict[str, Any]) -> str:
    """Return the example directory relative to the repository root."""
    return posixpath.normpath("source/examples/" + example["source_path"])


def _example_command_tabs(example: dict[str, Any], system_requirements: dict[str, Any]) -> list[str]:
    """Render CLI, source, and installed-environment commands from validated run metadata.

    Args:
        example: Validated example catalog entry.
        system_requirements: Published platform and toolchain requirements.

    Returns:
        RST lines for synchronized command tabs.
    """
    run = example["runs"][""]
    documentation_arguments = run.get("documentation_arguments", [])
    direct_arguments = [*run.get("arguments", []), *documentation_arguments]
    cli_arguments = ["--", *documentation_arguments] if documentation_arguments else []
    bash_suffix = " " + shlex.join(cli_arguments) if cli_arguments else ""
    powershell_suffix = " " + _powershell_join(cli_arguments) if cli_arguments else ""
    platforms = example["requirements"].get("platforms", [])
    platform_names = {"linux-64": "Linux x86-64", "linux-aarch64": "Linux aarch64", "win-64": "Windows x86-64"}
    cli_command = f"isaacsim-cli run {example['id']}"
    lines = [
        "## Run the example",
        "",
    ]
    if platforms:
        lines.extend(["**Supported platforms:** " + ", ".join(platform_names[p] for p in platforms) + ".", ""])
    lines += [
        "``````{tab-set}",
        ":sync-group: example-workflow",
        "",
        "`````{tab-item} Isaac Sim CLI",
        ":sync: cli",
        "",
        "Follow {ref}`CLI setup <isaacsim-libraries-cli-install>`.",
        "",
        *_shell_command_blocks(cli_command + bash_suffix, cli_command + powershell_suffix, platforms),
        "`````",
        "",
        "`````{tab-item} Source checkout",
        ":sync: source",
        "",
        "Complete {ref}`Build the libraries <isaacsim-libraries-build-libraries>`, "
        "then run from the repository root. Append `--` before example options.",
        "",
        *_shell_command_blocks(
            f"./isaacsim-cli.sh build {example['id']}\n./isaacsim-cli.sh run {example['id']}{bash_suffix}",
            f".\\isaacsim-cli.bat build {example['id']}\n.\\isaacsim-cli.bat run {example['id']}{powershell_suffix}",
            platforms,
        ),
        "`````",
        "",
    ]
    if example.get("group") == "application":
        return [*lines, "``````", ""]
    native = example["build_adapter"] == "cmake" and run["adapter"] in {"executable", "python"}
    lines.extend(
        [
            "`````{tab-item} " + ("Direct CMake" if native else "Your Python environment"),
            ":sync: installed",
            "",
            (
                "Follow {ref}`Direct CMake setup <isaacsim-libraries-install-cmake>`."
                if native
                else "Follow {ref}`Manual Python setup <isaacsim-libraries-manual-python>`."
            ),
            "",
        ]
    )
    lines.extend(["Run these commands from the root of a complete Isaac Sim source checkout.", ""])
    if example["requirements"].get("depends"):
        lines.extend(
            [
                "Before these commands, follow the dependency setup in **About this example** below.",
                "Python consumers need their dependency directories on the import path.",
                "Native consumers need the dependency source-directory variables shown below.",
                "",
            ]
        )
    source_path = _checkout_source_path(example)
    if native:
        flags = [
            "-DCMAKE_BUILD_TYPE=Release",
            f"-DISAACSIM_CMAKE_MINIMUM_VERSION={system_requirements['cmake_minimum_version']}",
            f"-DISAACSIM_CMAKE_POLICY_MAXIMUM_VERSION={system_requirements['cmake_policy_maximum_version']}",
        ]
        capabilities = example["requirements"]["capabilities"]
        for capability, name, field in (
            ("c", "C_STANDARD", "c_standard"),
            ("cpp", "CXX_STANDARD", "cpp_standard"),
        ):
            if capability in capabilities:
                flags.append(f"-DISAACSIM_{name}={system_requirements[field]}")
        if {"python", "python_development"}.intersection(capabilities):
            flags.extend(
                [
                    f"-DISAACSIM_PYTHON_VERSION={system_requirements['python_version']}",
                    "\"-DPython_EXECUTABLE=$(python -c 'import sys; print(sys.executable)')\"",
                ]
            )
        scripts = []
        for windows in (False, True):
            source = "'" + source_path.replace("'", "''") + "'" if windows else shlex.quote(source_path)
            commands = [
                (
                    f'$example_build = Join-Path $PWD "source/example-build/{example["id"]}"'
                    if windows
                    else f'example_build="$PWD/source/example-build/{example["id"]}"'
                ),
                f"cd {source}",
                (" `\n    " if windows else " \\\n    ").join(['cmake -S . -B "$example_build"', *flags]),
                'cmake --build "$example_build" --config Release --parallel',
            ]
            arguments = (
                " ".join("'" + arg.replace("'", "''") + "'" for arg in direct_arguments)
                if windows
                else shlex.join(direct_arguments)
            )
            if run["adapter"] == "python":
                commands.append(
                    '$env:PYTHONPATH = "$example_build/python;$env:PYTHONPATH"'
                    if windows
                    else 'export PYTHONPATH="$example_build/python${PYTHONPATH:+:$PYTHONPATH}"'
                )
                path = "'" + run["path"].replace("'", "''") + "'" if windows else shlex.quote(run["path"])
                commands.append(f"python {path}")
            else:
                commands.append(
                    f'& "$example_build/bin/{run["target"]}.exe"'
                    if windows
                    else f'"$example_build/bin/{run["target"]}"'
                )
            if arguments:
                commands[-1] += " " + arguments
            scripts.append("\n".join(commands))
        lines.extend(_shell_command_blocks(scripts[0], scripts[1], platforms))
    elif (
        example["build_adapter"] == "none"
        and run["adapter"] == "python"
        and not example["requirements"].get("cpp_packages")
    ):
        arguments = [source_path, "python", run["path"], *direct_arguments]
        bash = f"cd {shlex.quote(arguments[0])}\n" + shlex.join(arguments[1:])
        powershell = f"cd {_powershell_join(arguments[:1])}\n" + _powershell_join(arguments[1:])
        lines.extend(_shell_command_blocks(bash, powershell, platforms))
    else:
        options = f"--source-root . --installed --active-python-dependencies {example['id']}"
        commands = f"python -m isaacsim_cli build {options}\npython -m isaacsim_cli run {options}"
        lines.extend(_shell_command_blocks(commands + bash_suffix, commands + powershell_suffix, platforms))
    lines.extend(["`````", "", "``````", ""])
    return lines


def _generate_examples(
    repository_root: Path,
    source_root: Path,
    catalog: dict[str, Any],
    tutorials_by_example: dict[str, list[dict[str, Any]]],
    system_requirements: dict[str, Any],
    targets: dict[str, tuple[str, str]],
) -> None:
    examples = {entry["id"]: entry for entry in catalog["examples"]}
    series = {entry["id"]: entry for entry in catalog["series"]}
    title_counts = Counter(example["title"] for example in examples.values())
    index_values: dict[str, dict[str, list[str]]] = {
        "language": {},
        "api": {},
        "topic": {},
    }
    grouped_pages: dict[str, list[str]] = {"benchmark": [], "library": []}
    for example_id, example in sorted(examples.items()):
        page = source_root / "examples" / "items" / f"{example_id}.md"
        requirements = example["requirements"]
        series_entry = series.get(example["series_id"])
        series_kind = series_entry.get("kind", "sequence") if series_entry else None
        if example["group"] == "library":
            example_type = "Standalone example"
        elif example["group"] == "benchmark":
            example_type = "Performance benchmark"
        elif example["group"] == "demo":
            example_type = "Demo"
        elif example["group"] == "application":
            example_type = "Application"
        elif series_kind == "sequence":
            example_type = "Sequence step"
        else:
            example_type = "Collection example"
        lines = [
            f"(isaacsim-libraries-example-{example_id})=",
            f"# {example['title']}",
            "",
            example["summary"],
            "",
        ]
        guide = Path("applications") / Path(example["source_path"]).name / "docs" / "index.rst"
        has_guide = example["group"] == "application" and (source_root / guide).is_file()
        if has_guide:
            lines.extend(
                [
                    "## Application guide",
                    "",
                    f"[Setup, usage, and development](../../{guide.as_posix()})",
                    "",
                    "```{toctree}",
                    ":hidden:",
                    "",
                    f"../../{guide.with_suffix('').as_posix()}",
                    "```",
                    "",
                ]
            )
        lines.extend(_example_command_tabs(example, system_requirements))
        lines.extend(
            [
                "## Metadata",
                "",
                f"- Stable ID: `{example_id}`.",
                f"- Example type: {example_type}.",
            ]
        )
        lines.append(f"- Entry point: `{example['entry_point']}`.")
        lines.append(f"- Source directory: `{_checkout_source_path(example)}`.")
        lines.append("- Languages: " + _display_metadata_values(example["languages"]))
        if example["categories"]:
            lines.append("- Categories: " + _display_metadata_values(example["categories"]))
        lines.append("- APIs: " + _metadata_values(example["owners"]))
        lines.append("- Topics: " + _display_metadata_values(example["topics"]))
        if requirements.get("depends"):
            lines.append("- Target dependencies: " + _metadata_values(requirements["depends"]))
        lines.append("- Required distributions: " + _metadata_values(requirements["distributions"]))
        if requirements.get("python_packages"):
            lines.append("- Required external Python packages: " + _metadata_values(requirements["python_packages"]))
        if requirements.get("cpp_packages"):
            lines.append("- Required external C++ packages: " + _metadata_values(requirements["cpp_packages"]))
        if series_entry:
            kind_label = _display_metadata_value(series_kind).capitalize()
            lines.append(f"- Series: [{series_entry['title']}](../series/{series_entry['id']}.md) ({kind_label}).")
            lines.append(f"- Level: `{example['level']}`.")
        if series_entry and series_kind == "sequence":
            lines.append(f"- Series position: {example['series_position']}.")
        lines.append("- Required system capabilities: " + _metadata_values(requirements["capabilities"]))
        if not has_guide:
            readme_path = repository_root / "source" / "examples" / example["readme_path"]
            lines.extend(["## About this example", "", _markdown_body_include(readme_path, page), ""])
            # Shared item pages need the README's relative assets in their own directory.
            asset_root = repository_root / "source" / "examples" / example["source_path"] / "docs"
            for asset in sorted(asset_root.rglob("*")) if asset_root.is_dir() else []:
                if not asset.is_file():
                    continue
                destination = page.parent / "docs" / asset.relative_to(asset_root)
                if destination.exists() and destination.read_bytes() != asset.read_bytes():
                    raise GenerationError(f"Examples disagree on the documentation asset {destination.name}")
                destination.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(asset, destination)
        if example.get("references"):
            lines.extend(["## Related examples", ""])
            for item in example["references"]:
                if item["id"] not in targets or item["id"] == example_id:
                    raise GenerationError(f"Example {example_id} references unknown or self entry: {item['id']}")
                title, target = targets[item["id"]]
                lines.append(f"- {{doc}}`{title} <{target}>`")
            lines.append("")
        related_tutorials = tutorials_by_example.get(example_id, [])
        if related_tutorials:
            heading = "Related tutorial" if len(related_tutorials) == 1 else "Related tutorials"
            lines.extend([f"## {heading}", ""])
            for tutorial in related_tutorials:
                lines.append(f"- [{tutorial['title']}](../../tutorials/{tutorial['doc']}.rst) — {tutorial['summary']}")
            lines.append("")
        if series_entry and series_kind == "sequence" and len(series_entry["steps"]) > 1:
            steps = series_entry["steps"]
            position = steps.index(example_id)
            lines.extend(["## More in this sequence", ""])
            if position > 0:
                previous = examples[steps[position - 1]]
                lines.append(f"Previous: [{previous['title']}]({steps[position - 1]}.md).")
            if position + 1 < len(steps):
                following = examples[steps[position + 1]]
                lines.append(f"Next: [{following['title']}]({steps[position + 1]}.md).")
        _write(page, "\n".join(lines))

        grouped_pages.setdefault(example["group"], []).append(example_id)
        reference_title = example["title"]
        if title_counts[reference_title] > 1 and series_entry:
            reference_title += f" — {series_entry['title']}"
        reference = f"{reference_title} <../items/{example_id}>"
        for index_name, values in (
            ("language", example["languages"]),
            ("api", example["owners"]),
            ("topic", example["topics"]),
        ):
            for value in values:
                index_values[index_name].setdefault(value, []).append(reference)

    for series_id, series_entry in sorted(series.items()):
        page = source_root / "examples" / "series" / f"{series_id}.md"
        lines = [
            f"(isaacsim-libraries-series-{series_id})=",
            "",
            f"# {series_entry['title']}",
            "",
            series_entry["summary"],
            "",
            "## Overview",
            "",
            _markdown_body_include(
                repository_root / "source" / "examples" / series_entry["readme_path"],
                page,
            ),
            "",
            f"- Series type: {_display_metadata_value(series_entry.get('kind', 'sequence')).capitalize()}.",
            "",
            "## Steps" if series_entry.get("kind", "sequence") == "sequence" else "## Examples",
            "",
        ]
        if series_entry.get("kind", "sequence") == "sequence":
            for position, example_id in enumerate(series_entry["steps"], start=1):
                lines.append(f"{position}. [{examples[example_id]['title']}](../items/{example_id}.md)")
        else:
            for example_id in series_entry["steps"]:
                lines.append(f"- [{examples[example_id]['title']}](../items/{example_id}.md)")
        lines.extend(
            [
                "",
                "```{toctree}",
                ":hidden:",
                "",
                *(f"../items/{example_id}" for example_id in series_entry["steps"]),
                "```",
            ]
        )
        _write(page, "\n".join(lines))

    _write(
        source_root / "examples" / "groups" / "focused.rst",
        _example_table_page(
            "isaacsim-libraries-examples-focused",
            "Standalone examples",
            "Use these focused examples when you need one runnable library pattern.",
            examples,
            grouped_pages.get("library", []),
        ),
    )

    _write(
        source_root / "examples" / "groups" / "demos.rst",
        _example_table_page(
            "isaacsim-libraries-examples-demos",
            "Demos",
            "Explore complete workflows with interactive controls and multiple library features.",
            examples,
            grouped_pages.get("demo", []),
        ),
    )

    _write(
        source_root / "benchmarks" / "_catalog.txt",
        _example_table_page(
            "isaacsim-libraries-benchmarking-entries",
            "Runnable benchmarks",
            "Choose a workload below. See :ref:`isaacsim-libraries-benchmarking-run` for run instructions.",
            examples,
            grouped_pages.get("benchmark", []),
        ),
    )

    _write(
        source_root / "applications" / "index.rst",
        _example_table_page(
            "isaacsim-libraries-applications",
            "Applications",
            "Choose an application for its launch commands, related entries, and user and development guides.",
            examples,
            grouped_pages.get("application", []),
        ),
    )

    series_lines = [
        ".. _isaacsim-libraries-examples-learning:",
        "",
        _heading("Example series"),
        "An example series groups related examples by workflow or problem domain. A sequence has a meaningful order; "
        "a collection does not.",
        "",
        ".. list-table::",
        "   :header-rows: 1",
        "   :widths: 28 52 20",
        "",
        "   * - Series",
        "     - Purpose",
        "     - Type",
    ]
    for series_id, series_entry in sorted(series.items()):
        series_lines.extend(
            [
                f"   * - :doc:`{series_entry['title']} <../series/{series_id}>`",
                f"     - {series_entry['summary']}",
                f"     - {_display_metadata_value(series_entry.get('kind', 'sequence')).capitalize()}",
            ]
        )
    series_lines.extend(
        [
            "",
            ".. toctree::",
            "   :hidden:",
            "   :maxdepth: 2",
            "",
            *(f"   ../series/{series_id}" for series_id in sorted(series)),
        ]
    )
    _write(source_root / "examples" / "groups" / "learning.rst", "\n".join(series_lines))

    for tool_id in sorted(targets.keys() - examples.keys()):
        title, target = targets[tool_id]
        index_values["language"].setdefault("python", []).append(f"{title} <{target}>")
    generated_indexes: list[str] = []
    index_links: list[str] = []
    for index_name, groups in index_values.items():
        display_name = {"language": "language", "api": "API", "topic": "topic"}[index_name]
        lines = [
            f".. _isaacsim-libraries-examples-by-{index_name}:",
            f".. _examples-by-{index_name}:",
            "",
            _heading(f"Catalog by {display_name}"),
        ]
        for value, entries in sorted(groups.items()):
            links = [f"* :doc:`{entry.strip()}`" for entry in dict.fromkeys(entries)]
            heading = _display_metadata_heading(value) if index_name in {"language", "topic"} else value
            lines.extend([_heading(heading, "-"), *links, ""])
        _write(source_root / "examples" / "indexes" / f"{index_name}.rst", "\n".join(lines))
        generated_indexes.append(f"   By {display_name} <../examples/indexes/{index_name}>")
        if groups:
            index_links.append(f":ref:`By {display_name} <isaacsim-libraries-examples-by-{index_name}>`")

    browse = " · ".join(index_links) + "\n\n" if index_links else ""

    _write(
        source_root / "examples" / "index.rst",
        f".. _isaacsim-libraries-examples:\n.. _example-catalog:\n\n{_heading('Examples')}\n"
        "Browse runnable library examples. Follow :ref:`Tutorials "
        "<isaacsim-libraries-tutorials>` for step-by-step instructions.\n\n"
        f"{browse}"
        "Run an example with the :ref:`Isaac Sim CLI <isaacsim-libraries-cli>` or from a "
        ":ref:`source checkout <isaacsim-libraries-source-guide>`. To use the libraries in your own project, "
        "see :ref:`isaacsim-libraries-application-guide`.\n\n"
        ".. toctree::\n   :maxdepth: 2\n\n"
        "   Standalone examples <groups/focused>\n"
        "   Demos <groups/demos>\n"
        "   Example series <groups/learning>\n",
    )
    _write(
        source_root / "catalog" / "index.rst",
        ".. _isaacsim-libraries-catalog:\n\n"
        + _heading("Catalog")
        + "\nBrowse runnable examples, performance benchmarks, applications, and tools. "
        "Use :ref:`Tutorials <isaacsim-libraries-tutorials>` for guided workflows.\n\n"
        ".. toctree::\n   :maxdepth: 2\n\n"
        "   Examples <../examples/index>\n"
        "   Benchmarks <../benchmarks>\n"
        "   Applications <../applications/index>\n"
        "   Tools <../tools/index>\n" + "\n".join(generated_indexes),
    )


def _generate_tools(source_root: Path, tools: dict[str, dict[str, Any]], targets: dict[str, tuple[str, str]]) -> None:
    """Write the tool pages and index.

    Args:
        source_root: Generated documentation directory.
        tools: Validated metadata keyed by tool ID.
        targets: Published entry titles and canonical document names keyed by ID.
    """
    for tool_id, tool in tools.items():
        lines = [
            f".. _isaacsim-libraries-tool-{tool_id}:",
            "",
            _heading(tool["title"]),
            tool["summary"],
            "",
            _heading("Usage", "-"),
            "Show the arguments from the source checkout root:",
            "",
            ".. code-block:: text",
            "",
            f"   python source/tools/{tool['path']} --help",
            "",
            _heading("About this tool", "-"),
            tool["body"],
            "",
            _heading("Metadata", "-"),
            f"* Stable ID: ``{tool_id}``.",
            f"* Source file: ``source/tools/{tool['path']}``.",
            "",
        ]
        if tool["references"]:
            lines.append(_heading("Related entries", "-"))
            for item_id in tool["references"]:
                title, target = targets[item_id]
                lines.append(f"* :doc:`{title} <{target}>`")
        _write(source_root / "tools" / f"{tool_id}.rst", "\n".join(lines))
    rows = {item_id: {**item, "languages": ["python"]} for item_id, item in tools.items()}
    _write(
        source_root / "tools" / "index.rst",
        _example_table_page(
            "isaacsim-libraries-tools",
            "Tools",
            "Browse tools available in a source checkout.",
            rows,
            sorted(rows),
            "/tools",
        ),
    )


def _application_doc_files(directory: Path, app_root: Path, ancestors: frozenset[Path] = frozenset()) -> list[Path]:
    """Collect application documentation without following links outside the application.

    Args:
        directory: Documentation directory to inspect.
        app_root: Resolved application directory.
        ancestors: Resolved directories on the current traversal path.

    Returns:
        Files that can be copied into the generated documentation tree.

    Raises:
        GenerationError: A documentation path escapes the application or contains a directory cycle.
    """
    resolved = directory.resolve()
    if not resolved.is_relative_to(app_root):
        raise GenerationError(f"Application documentation escapes its source directory: {directory}")
    if resolved in ancestors:
        raise GenerationError(f"Application documentation contains a directory cycle: {directory}")
    files = []
    for path in sorted(directory.iterdir()):
        if not path.resolve().is_relative_to(app_root):
            raise GenerationError(f"Application documentation escapes its source directory: {path}")
        if path.is_dir():
            files.extend(_application_doc_files(path, app_root, ancestors | {resolved}))
        else:
            files.append(path)
    return files


def _generate_applications(repository_root: Path, output_root: Path) -> None:
    """Stage application guides and the app-root Markdown they explicitly include.

    Args:
        repository_root: Isaac Sim repository root.
        output_root: Destination for the generated Sphinx source tree.

    Raises:
        GenerationError: Documentation escapes its application, contains a directory cycle,
            or includes a file outside the supported documentation locations.
    """
    applications_root = (repository_root / "source" / "applications" / "apps").absolute()
    for index in sorted(applications_root.glob("*/docs/index.rst")):
        app_root = index.parent.parent
        resolved_app = app_root.resolve()
        destination = output_root / "applications" / app_root.name
        pages = _application_doc_files(index.parent, resolved_app)
        markdown_includes = set()
        for page in pages:
            if page.suffix != ".rst":
                continue
            for filename in re.findall(
                r"^[ \t]*\.\. include::[ \t]+([^\r\n]+?)[ \t]*$",
                page.read_text(encoding="utf-8"),
                re.MULTILINE,
            ):
                # Docutils provides standard includes such as `<isonum.txt>`.
                if filename.startswith("<") and filename.endswith(">"):
                    continue
                if Path(filename).is_absolute():
                    raise GenerationError(
                        f"Application include must use an application-relative path: {page}: {filename}"
                    )
                included = Path(os.path.abspath(page.parent / filename))
                if not included.resolve().is_relative_to(resolved_app):
                    raise GenerationError(f"Application include escapes its source directory: {page}: {filename}")
                if included.is_relative_to(index.parent):
                    continue
                if included.suffix == ".md" and included.parent == app_root:
                    markdown_includes.add(included)
                else:
                    raise GenerationError(
                        f"Application include must be inside docs/ or an app-root Markdown file: {page}: {filename}"
                    )
        shutil.copytree(index.parent, destination / "docs", copy_function=shutil.copy)
        for included in sorted(markdown_includes):
            shutil.copy(included, destination / included.name)


def generate_site(
    repository_root: Path,
    authored_root: Path,
    output_root: Path,
    library_catalog_path: Path,
    example_catalog_path: Path,
    installed_docs_root: Path | None = None,
) -> None:
    """Generate a complete independent Sphinx source tree from both catalogs.

    Args:
        repository_root: Isaac Sim repository root.
        authored_root: Authored documentation directory.
        output_root: Destination for the generated Sphinx source tree.
        library_catalog_path: Library catalog JSON file.
        example_catalog_path: Example catalog JSON file.
        installed_docs_root: Installed library documentation directory, or None to use source documents.

    Raises:
        GenerationError: The library catalog release version is invalid or differs from the example catalog version.
    """
    from source.cli.core.catalog import _load_tools
    from source.cli.core.models import ExampleError

    library_catalog = _load_json(library_catalog_path)
    example_catalog = _load_json(example_catalog_path, schema_versions=(6,))
    library_version = library_catalog.get("release_version")
    example_version = example_catalog.get("release_version")
    if not isinstance(library_version, str) or not library_version:
        raise GenerationError("Library catalog release_version must be a non-empty string")
    if example_version != library_version:
        raise GenerationError(
            f"Library and example catalog versions differ: {library_version!r} != {example_version!r}"
        )
    try:
        tools = _load_tools(
            repository_root / "source" / "tools", {entry["id"]: entry["title"] for entry in example_catalog["examples"]}
        )
    except ExampleError as error:
        raise GenerationError(str(error)) from error
    tutorial_registry = _load_tutorial_registry(
        authored_root / "tutorials" / "tutorials.toml",
        authored_root,
        {example["id"] for example in example_catalog["examples"]},
    )
    if output_root.exists():
        shutil.rmtree(output_root)
    shutil.copytree(authored_root, output_root)
    system_requirements = _generate_system_requirements(repository_root, output_root)
    _generate_libraries(repository_root, output_root, library_catalog, installed_docs_root)
    tutorials_by_example = _generate_tutorial_support(output_root, example_catalog, tutorial_registry)
    targets = {item["id"]: (item["title"], f"/examples/items/{item['id']}") for item in example_catalog["examples"]}
    targets.update({item_id: (item["title"], f"/tools/{item_id}") for item_id, item in tools.items()})
    _generate_applications(repository_root, output_root)
    _generate_examples(
        repository_root, output_root, example_catalog, tutorials_by_example, system_requirements, targets
    )
    _generate_tools(output_root, tools, targets)


def _run(command: list[str]) -> None:
    print("+ " + " ".join(command), flush=True)
    subprocess.run(command, cwd=REPOSITORY_ROOT, check=True)


def _pixi_site_packages(environment: str) -> Path:
    """Return the Python package directory in one installed Pixi environment.

    Args:
        environment: Installed Pixi environment name.

    Returns:
        Python site-packages directory for the Pixi environment.

    Raises:
        GenerationError: The Pixi environment has an ambiguous Python package layout.
    """
    prefix = PIXI_ENVIRONMENTS / environment
    if os.name == "nt":
        candidates = [prefix / "Lib" / "site-packages"]
    else:
        candidates = sorted(prefix.glob("lib/python*/site-packages"))
    existing = sorted({path.resolve() for path in candidates if path.is_dir()})
    if len(existing) != 1:
        raise GenerationError(f"Pixi environment has an ambiguous Python package layout: {prefix}")
    return existing[0]


def _install_library_components(cmake: Path, library_catalog: dict[str, Any], kinds: tuple[str, ...]) -> None:
    for distribution in library_catalog["distributions"]:
        if not distribution.get("complete", False):
            continue
        for kind in kinds:
            _run(
                [
                    str(cmake),
                    "--install",
                    str(LIBRARY_BUILD_ROOT),
                    "--config",
                    "Release",
                    "--prefix",
                    str(STAGING_PREFIX),
                    "--component",
                    f"{distribution['name']}-{kind}",
                ]
            )


def _stage_doxygen_input(library_catalog: dict[str, Any]) -> None:
    if DOXYGEN_INPUT_ROOT.exists():
        shutil.rmtree(DOXYGEN_INPUT_ROOT)
    for distribution in library_catalog["distributions"]:
        if not distribution.get("complete", False):
            continue
        for module in distribution["modules"]:
            for language in ("c", "cpp"):
                for header in module["public_headers"][language]:
                    source = REPOSITORY_ROOT / header
                    try:
                        relative_header = Path(header.split("/include/", 1)[1])
                    except IndexError as error:
                        raise GenerationError(f"Public header is not below an include directory: {header}") from error
                    destination = DOXYGEN_INPUT_ROOT / relative_header
                    destination.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(source, destination)


def _stage_distribution_metadata(site_packages: Path, destination: Path, distribution_name: str) -> None:
    normalized_name = re.sub(r"[-_.]+", "-", distribution_name).lower()
    matches = []
    for metadata_source in sorted(site_packages.glob("*.dist-info")):
        installed_name = importlib.metadata.Distribution.at(metadata_source).metadata["Name"]
        if installed_name is not None and re.sub(r"[-_.]+", "-", installed_name).lower() == normalized_name:
            matches.append(metadata_source)

    if len(matches) != 1:
        raise GenerationError(
            f"Expected exactly one {distribution_name} distribution metadata directory in {site_packages}, "
            f"found {len(matches)}"
        )

    metadata_source = matches[0]
    shutil.copytree(metadata_source, destination / metadata_source.name)


def _stage_distribution_dependencies(site_packages: Path, destination: Path, names: tuple[str, ...]) -> None:
    """Copy installed distributions and their dependency closure, including native libraries.

    Args:
        site_packages: Installed locked Python runtime package directory.
        destination: Staged Python dependency directory.
        names: Root distribution requirements to copy.

    Raises:
        GenerationError: If a required distribution or its installed file manifest is missing.
    """
    distributions = {
        canonicalize_name(distribution.metadata["Name"]): distribution
        for distribution in importlib.metadata.distributions(path=[str(site_packages)])
    }
    pending = [Requirement(name) for name in names]
    visited = set()
    while pending:
        requirement = pending.pop()
        key = (canonicalize_name(requirement.name), frozenset(requirement.extras))
        if key in visited:
            continue
        visited.add(key)
        distribution = distributions.get(key[0])
        if distribution is None or distribution.files is None:
            raise GenerationError(f"Missing installed distribution or RECORD for {requirement.name} in {site_packages}")
        for entry in distribution.files:
            relative = Path(str(entry))
            # Console entry points live outside site-packages and are not needed by autodoc.
            if relative.is_absolute() or ".." in relative.parts or "__pycache__" in relative.parts:
                continue
            source = site_packages / relative
            target = destination / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
        for value in distribution.requires or ():
            dependency = Requirement(value)
            if dependency.marker is None or any(
                dependency.marker.evaluate({"extra": extra}) for extra in (requirement.extras or {""})
            ):
                pending.append(dependency)


def _stage_python_dependencies() -> None:
    """Stage Python dependencies and the native libraries needed for API imports.

    Copy the Pink dependency closure, including its native libraries. Link external
    renderer, physics, stage, and profiling packages on POSIX; copy them on Windows.

    Raises:
        GenerationError: A required runtime package, environment, distribution metadata,
            or installed file manifest is missing.
    """
    python_runtime = _pixi_site_packages("runtime")
    native_runtime = _pixi_site_packages("native-runtime")
    dependency_destination = STAGING_PREFIX / "dependencies" / "python"
    pxr = python_runtime / "pxr"
    if not pxr.is_dir():
        raise GenerationError(f"OpenUSD Python package was not generated at {pxr}")
    shutil.copytree(pxr, dependency_destination / "pxr")
    usd_libraries = python_runtime / "usd_exchange.libs"
    if not usd_libraries.is_dir():
        raise GenerationError(f"OpenUSD shared libraries were not generated at {usd_libraries}")
    shutil.copytree(usd_libraries, dependency_destination / "usd_exchange.libs")
    for package_name in ("newton", "numpy", "numpy.libs", "PIL", "pillow.libs", "warp"):
        package_source = python_runtime / package_name
        if not package_source.is_dir():
            raise GenerationError(f"Library Python runtime package was not generated at {package_source}")
        shutil.copytree(package_source, dependency_destination / package_name)
    # Pink 4.2 imports typing_extensions without declaring it in its wheel metadata.
    _stage_distribution_dependencies(
        python_runtime, dependency_destination, ("pin-pink", "pin", "osqp", "typing-extensions")
    )
    for package_name, distribution_name in (
        ("newton_usd_schemas", "newton-usd-schemas"),
        ("physx_usd_schemas", "physx-usd-schemas"),
    ):
        package_source = native_runtime / package_name
        if not package_source.is_dir():
            raise GenerationError(f"Library schema package was not generated at {package_source}")
        shutil.copytree(package_source, dependency_destination / package_name)
        _stage_distribution_metadata(native_runtime, dependency_destination, distribution_name)
    for package_name in ("ovstage", "ovphysx", "ovnewton", "ovrtx", "ovsensors", "ovperf_collector"):
        package_source = python_runtime / package_name
        if not package_source.is_dir():
            raise GenerationError(f"Library Python runtime package was not generated at {package_source}")
        package_destination = dependency_destination / package_name
        if os.name == "nt":
            shutil.copytree(package_source, package_destination)
        else:
            package_destination.symlink_to(package_source, target_is_directory=True)


def _install_python_wheels() -> None:
    """Install the built library wheels into the isolated autodoc prefix.

    Raises:
        GenerationError: No library wheels were generated.
    """
    wheels = sorted(WHEELHOUSE.glob("*.whl"))
    if not wheels:
        raise GenerationError(f"Isaac Sim library wheels were not generated at {WHEELHOUSE}")
    _run(
        [
            str(MODULE_PYTHON),
            "-m",
            "pip",
            "install",
            "--disable-pip-version-check",
            "--no-deps",
            "--upgrade",
            "--target",
            str(STAGING_PREFIX / "python"),
            *(str(wheel) for wheel in wheels),
        ]
    )


def prepare(*, build_libraries: bool = True) -> None:
    """Build, install, catalog, and generate all Isaac Sim library inputs.

    Args:
        build_libraries: Whether to build libraries before preparing documentation.
    """
    if build_libraries:
        if WHEELHOUSE.exists():
            shutil.rmtree(WHEELHOUSE)
        _run(
            [
                str(REPOSITORY_ROOT / "build.sh"),
                "libraries",
                "--release",
                "--profile",
                "standard",
                "--wheel",
                "--output-dir",
                str(WHEELHOUSE),
            ]
        )
    library_catalog = _load_json(LIBRARY_CATALOG)
    _stage_doxygen_input(library_catalog)
    if STAGING_PREFIX.exists():
        shutil.rmtree(STAGING_PREFIX)
    _install_library_components(MODULE_CMAKE, library_catalog, ("development", "documentation", "runtime"))
    _install_python_wheels()
    # Some distributions supplement rather than produce a wheel. Overlay every
    # package's Python component after wheel installation so autodoc sees the
    # complete Isaac Sim library namespace.
    _install_library_components(MODULE_CMAKE, library_catalog, ("python",))
    _stage_python_dependencies()
    examples_script = REPOSITORY_ROOT / "source" / "cli" / "_run.py"
    _run(
        [
            str(MODULE_PYTHON),
            str(examples_script),
            "catalog",
            "--output",
            str(EXAMPLE_CATALOG),
            "--library-catalog",
            str(LIBRARY_CATALOG),
        ]
    )
    generate_site(
        REPOSITORY_ROOT,
        AUTHORED_ROOT,
        SOURCE_ROOT,
        LIBRARY_CATALOG,
        EXAMPLE_CATALOG,
        STAGING_PREFIX / "share" / "isaacsim" / "packages",
    )


def main() -> int:
    """Run the Isaac Sim libraries preparation command.

    Returns:
        Process exit status.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--no-build",
        action="store_true",
        help="Reuse an existing Isaac Sim library build.",
    )
    arguments = parser.parse_args()
    prepare(build_libraries=not arguments.no_build)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
