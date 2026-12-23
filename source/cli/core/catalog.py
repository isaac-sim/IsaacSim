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


"""Select examples and serialize their listings, requirements, and the documentation catalog."""

from __future__ import annotations

import ast
import dataclasses
import json
from pathlib import Path
from typing import Any

from .contract import (
    EXAMPLE_ID_PATTERN,
    GENERATED_DIRECTORY_NAMES,
    GENERATED_FILE_NAMES,
    GENERATED_FILE_SUFFIXES,
    LFS_POINTER,
    SYSTEM_REQUIREMENTS,
)
from .manifest import (
    APPLICATIONS_DIRECTORY,
    EXAMPLE_GROUP_NAMES,
    _collect_cpp_packages,
    _collect_python_packages,
    _DependencyConfig,
    _Example,
    _group_path,
    _load_collection,
    _platform_unavailable_reason,
    _python_override_state,
    _read_string_list,
    _read_toml,
    _relative_example_path,
    _Series,
    _supported_examples,
    _TestConfiguration,
    _validate_keys,
)
from .models import ExampleError
from .targets import expand_targets


def _load_library_catalog(path: Path) -> tuple[str, set[str], set[str]]:
    """Load the release version and valid public library identities.

    Args:
        path: Library documentation catalog file.

    Returns:
        Release version, distribution names, and public module names.

    Raises:
        ExampleError: The catalog cannot be read or contains invalid release or module data.
    """  # noqa: DOC501
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(document, dict) or document.get("schema_version") != 1:
            raise ExampleError(f"Unsupported library documentation catalog schema: {path}")
        release_version = document["release_version"]
        if not isinstance(release_version, str) or not release_version:
            raise TypeError("release_version must be a non-empty string")
        distributions = document["distributions"]
        if not isinstance(distributions, list):
            raise TypeError("distributions must be a list")
        published_distributions = [entry for entry in distributions if entry.get("complete", False)]
        distribution_names = {entry["name"] for entry in published_distributions}
        module_names = {module["name"] for entry in published_distributions for module in entry["modules"]}
    except (AttributeError, KeyError, OSError, TypeError, json.JSONDecodeError) as error:
        raise ExampleError(f"Cannot read library documentation catalog {path}: {error}") from error
    return release_version, distribution_names, module_names


def _readme_body(root: Path) -> str:
    """Return an example README below its first-level title, as the generated documentation includes it."""
    try:
        lines = (root / "README.md").read_text(encoding="utf-8").splitlines()
    except FileNotFoundError:
        return ""
    for index, line in enumerate(lines):
        if line.startswith("# "):
            return "\n".join(lines[index + 1 :]).strip()
    return ""


def _serialize_listing(
    examples_dir: Path, *, allow_partial_series: bool = False, packaging: bool = False, standalone: bool = False
) -> dict[str, Any]:
    """Serialize locally validated examples without requiring a built SDK catalog."""
    examples_dir = examples_dir.resolve()
    examples, series = _load_collection(
        examples_dir,
        validate_package_union=False,
        allow_partial_series=allow_partial_series,
        packaging=packaging,
        standalone=standalone,
    )
    document = {
        "schema_version": 3,
        "examples": [
            {
                "id": example.id,
                "title": example.title,
                "summary": example.summary,
                "description": _readme_body(example.root),
                "path": _relative_example_path(example.root, examples_dir),
                "build_adapter": example.build.adapter,
                "run_adapter": example.run.adapter,
                "owners": list(example.owners),
                "categories": list(example.categories),
                "topics": list(example.topics),
                "system_requirements": list(example.requirements.system),
                "module_requirements": [
                    {
                        "name": item.name,
                        "surfaces": list(item.surfaces),
                        **({"extras": list(item.extras)} if item.extras else {}),
                    }
                    for item in example.requirements.modules
                ],
                "tests": [test.name for test in example.tests],
            }
            for example in examples
        ],
        "series": [
            {
                "id": item.id,
                "title": item.title,
                "summary": item.summary,
                "steps": [dataclasses.asdict(step) for step in item.steps],
            }
            for item in series
        ],
    }
    if packaging:
        root = examples_dir.parents[1]
        common = set()
        for relative in ("LICENSE", "source/examples/README.md", SYSTEM_REQUIREMENTS):
            common.update(_source_files(root / relative))
        document["common_files"] = sorted(path.relative_to(root).as_posix() for path in common)
        document["packages"] = _read_wheel_packages(root)
        for index, example in enumerate(examples):
            dependencies = expand_targets(examples, (example,))
            files = set().union(*(_target_source_files(item) for item in dependencies))
            for item in series:
                if any(dependency.root.is_relative_to(item.root) for dependency in dependencies):
                    files.update(_source_files(item.root / "series.toml"))
                    files.update(_source_files(item.root / "README.md"))
            entry = document["examples"][index]
            document["examples"][index] = {
                **{key: entry[key] for key in ("id", "title", "summary")},
                "files": sorted(path.relative_to(root).as_posix() for path in files),
                "modules": list(
                    dict.fromkeys(module.name for item in dependencies for module in item.requirements.modules)
                ),
            }
        for entry in document["series"]:
            entry["examples"] = [step["example"] for step in entry.pop("steps")]
    return document


def _read_wheel_packages(root: Path) -> dict[str, dict]:
    """Read the package dependency metadata that published releases carry."""
    packages = {}
    for path in sorted((root / "source/libraries").rglob("pyproject.toml")):
        project = _read_toml(path)
        name, tool = project.get("project", {}).get("name", ""), project.get("tool", {})
        if name.startswith("isaacsim-"):
            optional_dependencies = {extra: [] for extra in project["project"].get("optional-dependencies", {})}
            for item in tool.get("dynamic-metadata", []):
                if item.get("field") == "optional-dependencies":
                    optional_dependencies.setdefault(item["extra"], []).extend(item.get("names", []))
            packages[name] = {
                "description": project["project"].get("description", ""),
                "dependencies": [
                    name
                    for item in tool.get("dynamic-metadata", [])
                    if item.get("field") == "dependencies"
                    for name in item.get("names", [])
                ],
                "variants": tool.get("isaacsim-library", {}).get("wheel-variants", []),
                **({"optional_dependencies": optional_dependencies} if optional_dependencies else {}),
            }
    return packages


def _serialize_requirements(
    examples_dir: Path,
    selectors: list[str],
    *,
    allow_partial_series: bool = False,
    action: str | None = None,
    dependency_config: _DependencyConfig = _DependencyConfig(),
    standalone: bool = False,
) -> dict[str, Any]:
    """Validate optional action selectors and report their combined requirements.

    Args:
        examples_dir: Root of the examples collection.
        selectors: Example or series selectors.
        allow_partial_series: Whether downloaded series can omit missing steps.
        action: Action whose selectors must be validated, or None.
        dependency_config: External package overrides and compatibility policy.
        standalone: Whether the root is one explicitly selected example.

    Returns:
        Combined requirements for the selected examples.

    Raises:
        ExampleError: The run action does not receive exactly one selector or requests an unsupported platform.
    """
    overrides = dependency_config.python_overrides
    examples, series = _load_collection(
        examples_dir, validate_package_union=False, allow_partial_series=allow_partial_series, standalone=standalone
    )
    if action == "run":
        if len(selectors) != 1:
            raise ExampleError("Run requires exactly one example selector")
        example = _select_run_example(examples, selectors[0], examples_dir)
        if reason := _platform_unavailable_reason(example, examples):
            raise ExampleError(f"Example {example.id}: {reason}")
        selectors = [example.id]
    else:
        selectors = _expand_series_selectors(series, selectors)
        if action == "build":
            _select_examples(examples, selectors)
        elif action == "test":
            _select_tests(examples, selectors)
            selectors = [selector.partition(":")[0] for selector in selectors]
    selected = {example.id: example for example in _select_examples(examples, list(dict.fromkeys(selectors)))}
    selected_examples = expand_targets(
        examples, _supported_examples(tuple(selected[selector] for selector in dict.fromkeys(selectors)), examples)
    )
    modules: dict[str, set[str]] = {}
    extras: dict[str, set[str]] = {}
    for example in selected_examples:
        for module in example.requirements.modules:
            modules.setdefault(module.name, set()).update(module.surfaces)
            extras.setdefault(module.name, set()).update(module.extras)
    return {
        "schema_version": 2,
        "examples": [example.id for example in selected_examples],
        "modules": [
            {"name": name, "surfaces": sorted(surfaces), **({"extras": sorted(extras[name])} if extras[name] else {})}
            for name, surfaces in sorted(modules.items())
        ],
        "python_packages": [item.specifier for item in _collect_python_packages(selected_examples, overrides)],
        "cpp_packages": [f"{name}=={version}" for name, version in _collect_cpp_packages(selected_examples)],
        "system": sorted({item for example in selected_examples for item in example.requirements.system}),
        **(
            {
                "python_override_state": _python_override_state(overrides),
                **(
                    {
                        "baseline_python_packages": [
                            item.specifier for item in _collect_python_packages(selected_examples)
                        ]
                    }
                    if dependency_config.allow_incompatible
                    else {}
                ),
            }
            if overrides
            else {}
        ),
    }


def _target_source_files(example: _Example) -> set[Path]:
    """Collect target sources without the files generated beside an npm entry point."""
    npm_root = example.build.path if example.build.adapter == "npm" else None
    return _source_files(example.root, npm_root=npm_root)


def _source_files(path: Path, *, nested: bool = False, npm_root: Path | None = None) -> set[Path]:
    """Collect authored source files, rejecting symlinks and unresolved LFS assets.

    Args:
        path: Source file or directory to inspect.
        nested: Whether this path lies below the target root.
        npm_root: Directory where the npm adapter creates its build inputs.

    Returns:
        Authored source files, excluding CLI tests and nested manifest targets.

    Raises:
        ExampleError: The path is redirected, is not a regular file, or is an unresolved Git LFS pointer.
    """
    if any(parent.is_symlink() for parent in (path, *path.parents)):
        raise ExampleError(f"Example sources must not contain symlinks: {path}")
    if path.name in GENERATED_DIRECTORY_NAMES or path.name in GENERATED_FILE_NAMES:
        return set()
    if path.is_dir():
        if path.parts[-3:] == ("source", "cli", "tests") or (nested and (path / "isaacsim.toml").is_file()):
            return set()
        children = sorted(path.iterdir())
        if path == npm_root:
            generated = {"node_modules", "package.json", "package-lock.json"}
            children = [child for child in children if child.name not in generated]
        return {item for child in children for item in _source_files(child, nested=True, npm_root=npm_root)}
    if not path.is_file():
        raise ExampleError(f"Example source is missing or is not a regular file: {path}")
    if path.suffix.lower() in GENERATED_FILE_SUFFIXES:
        return set()
    with path.open("rb") as stream:
        if stream.read(200).startswith(LFS_POINTER):
            raise ExampleError(f"Example source is an unresolved Git LFS pointer: {path}")
    return {path.resolve()}


def _format_examples_table(examples: tuple[_Example, ...]) -> str:
    """Format examples as an aligned table."""
    id_header = "ID"
    title_header = "TITLE"
    id_width = max([len(id_header), *(len(example.id) for example in examples)])
    title_width = max([len(title_header), *(len(example.title) for example in examples)])
    lines = [
        f"{id_header:<{id_width}} | {title_header}",
        f"{'-' * id_width}-+-{'-' * title_width}",
    ]
    lines.extend(f"{example.id:<{id_width}} | {example.title}" for example in examples)
    return "\n".join(lines)


def _load_tools(tools_root: Path, examples: dict[str, str]) -> dict[str, dict[str, Any]]:
    """Load the explicitly published tools without executing their scripts.

    Args:
        tools_root: Directory containing the registry and tool scripts.
        examples: Published workload titles keyed by stable ID.

    Returns:
        Validated tool metadata keyed by stable ID.

    Raises:
        ExampleError: The registry, script, or references are invalid.
    """
    registry = tools_root / "tools.toml"
    if not registry.exists():
        return {}
    document = _read_toml(registry)
    if set(document) != {"tool"} or not isinstance(document["tool"], list):
        raise ExampleError(f"Invalid tool registry: {registry}")
    tools: dict[str, dict[str, Any]] = {}
    for item in document["tool"]:
        if not isinstance(item, dict):
            raise ExampleError(f"Invalid tool entry: {registry}")
        _validate_keys(item, {"id", "title", "path"}, {"references"}, str(registry))
        if any(not isinstance(item[key], str) or not item[key].strip() for key in ("id", "title", "path")):
            raise ExampleError(f"Invalid tool identity or path: {registry}")
        tool_id = item["id"]
        if not EXAMPLE_ID_PATTERN.fullmatch(tool_id) or tool_id in examples or tool_id in tools:
            raise ExampleError(f"Invalid or duplicate tool ID: {tool_id}")
        script = tools_root / item["path"]
        if (
            Path(item["path"]).is_absolute()
            or script.suffix != ".py"
            or not script.resolve().is_relative_to(tools_root.resolve())
            or not script.is_file()
        ):
            raise ExampleError(f"Invalid tool script: {script}")
        try:
            docstring = ast.get_docstring(ast.parse(script.read_text(encoding="utf-8")))
        except (OSError, UnicodeError, SyntaxError) as error:
            raise ExampleError(f"Cannot read tool script {script}: {error}") from error
        if not docstring:
            raise ExampleError(f"Tool script has no docstring: {script}")
        summary, _, body = docstring.partition("\n\n")
        references = list(_read_string_list(item, "references", str(registry), required=False, allow_empty=True))
        if tool_id in references:
            raise ExampleError(f"Invalid tool references: {tool_id}")
        tools[tool_id] = {**item, "summary": " ".join(summary.split()), "body": body, "references": references}
    for tool_id, item in tools.items():
        unknown = set(item["references"]) - examples.keys() - tools.keys()
        if unknown:
            raise ExampleError(f"Tool {tool_id} references unknown published entries: {', '.join(sorted(unknown))}")
    return tools


def _build_catalog(examples_dir: Path, library_catalog: Path) -> dict[str, Any]:
    """Build deterministic documentation data from the runner's validated manifests.

    Args:
        examples_dir: Root of the examples collection.
        library_catalog: Library documentation catalog file.

    Returns:
        Published example, benchmark, and application catalog.

    Raises:
        ExampleError: A workload requires an unknown distribution, names an unknown public API owner, or
            references an unpublished entry, or the tool registry is invalid.
    """
    examples_dir = examples_dir.resolve()
    examples, series = _load_collection(examples_dir)
    titles = {example.id: example.title for example in examples}
    tools = _load_tools(examples_dir.parent / "tools", titles)
    titles.update({tool_id: tool["title"] for tool_id, tool in tools.items()})
    release_version, distribution_names, module_names = _load_library_catalog(library_catalog)
    module_names.add("isaacsim_cli")
    series_membership: dict[str, tuple[str, int, str]] = {}
    serialized_series: list[dict[str, Any]] = []
    for series_entry in series:
        steps = [step.example for step in series_entry.steps]
        for position, step in enumerate(series_entry.steps, start=1):
            series_membership[step.example] = (series_entry.id, position, step.level)
        serialized_series.append(
            {
                "id": series_entry.id,
                "title": series_entry.title,
                "summary": series_entry.summary,
                "kind": series_entry.kind,
                "readme_path": (series_entry.root / "README.md").relative_to(examples_dir).as_posix(),
                "steps": steps,
            }
        )

    serialized_examples: list[dict[str, Any]] = []
    for example in sorted(examples, key=lambda item: item.id):
        dependencies = expand_targets(examples, (example,))
        requirements = sorted({requirement.name for item in dependencies for requirement in item.requirements.modules})
        unknown_distributions = sorted(set(requirements) - distribution_names)
        unknown_owners = sorted(set(example.owners) - module_names)
        if unknown_distributions:
            raise ExampleError(
                f"Example {example.id} requires unknown distributions: {', '.join(unknown_distributions)}"
            )
        if unknown_owners:
            raise ExampleError(f"Example {example.id} has unknown public API owners: {', '.join(unknown_owners)}")
        unknown_references = sorted(set(example.references) - titles.keys())
        if unknown_references:
            raise ExampleError(
                f"Example {example.id} references unknown published examples: {', '.join(unknown_references)}"
            )
        relative_root = _relative_example_path(example.root, examples_dir)
        group = (
            "application"
            if example.root.is_relative_to(examples_dir.parent / APPLICATIONS_DIRECTORY)
            or example.root == examples_dir.parent / "cli"
            else EXAMPLE_GROUP_NAMES[_group_path(example.root, examples_dir)[0]]
        )
        membership = series_membership.get(example.id)
        run_path = example.run.path.relative_to(example.root).as_posix() if example.run.path else None
        serialized_examples.append(
            {
                "id": example.id,
                "title": example.title,
                "summary": example.summary,
                "source_path": relative_root,
                "readme_path": f"{relative_root}/README.md",
                "references": [{"id": item, "title": titles[item]} for item in example.references],
                "owners": list(example.owners),
                "topics": list(example.topics),
                "categories": list(example.categories),
                "group": group,
                "requirements": {
                    "distributions": requirements,
                    "python_packages": [
                        requirement.specifier for requirement in _collect_python_packages(dependencies)
                    ],
                    "cpp_packages": [f"{name}=={version}" for name, version in _collect_cpp_packages(dependencies)],
                    "capabilities": sorted(
                        {capability for item in dependencies for capability in item.requirements.system}
                    ),
                    "depends": list(example.requirements.depends),
                    "platforms": list(example.requirements.platforms),
                },
                "entry_point": run_path or str(example.run.command or example.run.target),
                "build_adapter": example.build.adapter,
                "runs": {
                    "": {
                        "adapter": example.run.adapter,
                        "path": run_path,
                        "target": example.run.target,
                        "arguments": list(example.run.arguments),
                        **(
                            {"documentation_arguments": list(example.run.documentation_arguments)}
                            if example.run.documentation_arguments
                            else {}
                        ),
                    }
                },
                "languages": [language for language in ("c", "cpp") if language in example.requirements.system]
                + (["python"] if example.run.adapter == "python" else []),
                "series_id": membership[0] if membership else None,
                "series_position": membership[1] if membership else None,
                "level": membership[2] if membership else None,
            }
        )
    return {
        "schema_version": 6,
        "release_version": release_version,
        "examples": serialized_examples,
        "series": serialized_series,
    }


def _expand_series_selectors(series: tuple[_Series, ...], selectors: list[str]) -> list[str]:
    """Expand series into ordered example IDs while preserving individual selectors."""
    steps = {item.id: [step.example for step in item.steps] for item in series}
    return [example_id for selector in selectors for example_id in steps.get(selector, [selector])]


def _select_examples(examples: tuple[_Example, ...], selectors: list[str]) -> tuple[_Example, ...]:
    """Select examples by stable ID while preserving discovery order.

    Args:
        examples: Discovered examples.
        selectors: Example IDs, or an empty list for all examples.

    Returns:
        Selected examples in discovery order.

    Raises:
        ExampleError: Selectors are duplicated or unknown.
    """
    if not selectors:
        return examples
    selected_ids = set(selectors)
    if len(selectors) != len(selected_ids):
        raise ExampleError("Example selectors must not contain duplicates")
    unknown = selected_ids - {example.id for example in examples}
    if unknown:
        raise ExampleError(f"Unknown example ID: {', '.join(sorted(unknown))}")
    return tuple(example for example in examples if example.id in selected_ids)


def _select_run_example(examples: tuple[_Example, ...], selector: str, examples_dir: Path) -> _Example:
    """Select a run by example ID, root path, or Python script.

    Args:
        examples: Discovered examples.
        selector: Example ID or relative path.
        examples_dir: Root of the examples collection.

    Returns:
        Selected example.

    Raises:
        ExampleError: The path is absolute or escapes the examples root, or nothing matches the selector.
    """
    examples_by_id = {example.id: example for example in examples}
    if selector in examples_by_id:
        return examples_by_id[selector]

    selector_path = Path(selector)
    if selector_path.is_absolute():
        raise ExampleError(f"Example path must be relative to source/examples: {selector}")
    examples_root = examples_dir.resolve()
    candidate = (examples_root / selector_path).resolve()
    for example in examples:
        if candidate == example.root or candidate == example.run.path:
            return example
    if not candidate.is_relative_to(examples_root):
        raise ExampleError(f"Example path escapes source/examples: {selector}")
    raise ExampleError(f"Unknown example ID or run path: {selector}")


def _select_tests(
    examples: tuple[_Example, ...],
    selectors: list[str],
) -> tuple[tuple[_Example, _TestConfiguration], ...]:
    """Select all or named test configurations.

    Args:
        examples: Discovered examples.
        selectors: Example IDs or example:test selectors, or an empty list for all tests.

    Returns:
        Selected example and test pairs.

    Raises:
        ExampleError: An example or test selector is unknown or duplicated.
    """
    examples_by_id = {example.id: example for example in examples}
    if not selectors:
        return tuple((example, test) for example in examples for test in example.tests)

    selected: dict[tuple[str, str], tuple[_Example, _TestConfiguration]] = {}
    for selector in selectors:
        example_id, separator, test_name = selector.partition(":")
        if example_id not in examples_by_id:
            raise ExampleError(f"Unknown example ID: {example_id}")
        example = examples_by_id[example_id]
        tests = example.tests
        if separator:
            tests = tuple(test for test in tests if test.name == test_name)
            if not tests:
                raise ExampleError(f"Unknown test selector: {selector}")
        for test in tests:
            key = (example.id, test.name)
            if key in selected:
                raise ExampleError(f"Duplicate test selector: {example.id}:{test.name}")
            selected[key] = (example, test)
    return tuple(selected.values())
