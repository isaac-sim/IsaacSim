# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test shared-version dynamic package metadata."""

from __future__ import annotations

import importlib.util
import re
import sys
import tempfile
import textwrap
import tomllib
import unittest
from pathlib import Path

PROVIDER_PATH = Path(__file__).parents[1] / "isaacsim_libraries_metadata.py"
PROVIDER_SPEC = importlib.util.spec_from_file_location("isaacsim_libraries_metadata_tests", PROVIDER_PATH)
if PROVIDER_SPEC is None or PROVIDER_SPEC.loader is None:
    raise RuntimeError(f"Cannot load dynamic metadata provider from {PROVIDER_PATH}")
provider = importlib.util.module_from_spec(PROVIDER_SPEC)
sys.modules[PROVIDER_SPEC.name] = provider
PROVIDER_SPEC.loader.exec_module(provider)


class DynamicMetadataTests(unittest.TestCase):
    """Validate generated internal Python requirements."""

    def test_dynamic_metadata_pins_names_to_the_shared_version(self) -> None:
        """Test pinning internal distribution names to the shared version."""
        version = PROVIDER_PATH.parents[1].joinpath("VERSION").read_text(encoding="utf-8").strip()

        metadata = provider.dynamic_metadata(
            {"field": "dependencies", "names": ["isaacsim-common", "isaacsim_simulation"]},
            {},
        )

        self.assertEqual(
            metadata,
            {"dependencies": [f"isaacsim-common=={version}", f"isaacsim_simulation=={version}"]},
        )

    def test_optional_dependencies_use_the_shared_version(self) -> None:
        """The runtime extra follows the library release without a copied version."""
        version = provider._read_shared_version()
        self.assertEqual(
            provider.dynamic_metadata(
                {"field": "optional-dependencies", "extra": "runtime", "names": ["isaacsim-application-runtime"]}, {}
            ),
            {"optional-dependencies": {"runtime": [f"isaacsim-application-runtime=={version}"]}},
        )
        with self.assertRaisesRegex(RuntimeError, "normalized extra"):
            provider.dynamic_metadata({"field": "optional-dependencies", "names": ["example"]}, {})

    def test_dynamic_metadata_rejects_duplicate_normalized_names(self) -> None:
        """Test rejecting distribution names that normalize to duplicates."""
        with self.assertRaisesRegex(RuntimeError, "must be unique"):
            provider.dynamic_metadata(
                {"field": "dependencies", "names": ["isaacsim-common", "isaacsim_common"]},
                {},
            )

    def test_dynamic_metadata_requires_the_dependencies_field(self) -> None:
        """Test requiring the dynamic dependencies field."""
        with self.assertRaisesRegex(RuntimeError, "field must be 'dependencies'"):
            provider.dynamic_metadata({"field": "version", "names": ["isaacsim-common"]}, {})

    def test_forwarded_extras_preserve_exact_versions(self) -> None:
        """Pin a requested set of dependency features to the library release."""
        version = provider._read_shared_version()
        self.assertEqual(
            provider.dynamic_metadata(
                {
                    "field": "optional-dependencies",
                    "extra": "rendering",
                    "names": ["isaacsim-rendering[lite-gl,full-rtx]"],
                },
                {},
            ),
            {"optional-dependencies": {"rendering": [f"isaacsim-rendering[lite-gl,full-rtx]=={version}"]}},
        )

    def test_invalid_dependency_selectors_are_rejected(self) -> None:
        """Reject copied versions, markers, URLs, and malformed requested extras."""
        for name in (
            "isaacsim-rendering==1.0",
            "isaacsim-rendering; extra == 'lite-gl'",
            "isaacsim-rendering @ https://example.com/wheel.whl",
            "isaacsim-rendering[]",
            "isaacsim-rendering[OpenGL]",
            "isaacsim-rendering[lite-gl,lite-gl]",
        ):
            with self.subTest(name=name), self.assertRaises(RuntimeError):
                provider.dynamic_metadata({"field": "dependencies", "names": [name]}, {})

    @unittest.skipUnless(importlib.util.find_spec("scikit_build_core"), "Requires the wheel-build environment")
    def test_backend_merges_multiple_optional_dependency_providers(self) -> None:
        """Build metadata retains the base and both independently forwarded extras."""
        from scikit_build_core.build.metadata import get_standard_metadata
        from scikit_build_core.settings.skbuild_model import ScikitBuildSettings

        entries = [
            {
                "provider": {"path": str(PROVIDER_PATH.parent), "module": "isaacsim_libraries_metadata"},
                "field": "optional-dependencies",
                "extra": extra,
                "names": [f"isaacsim-rendering[{extra}]"],
            }
            for extra in ("lite-gl", "full-rtx")
        ]
        metadata = get_standard_metadata(
            {
                "project": {
                    "name": "isaacsim-test-consumer",
                    "version": provider._read_shared_version(),
                    "dependencies": [f"isaacsim-rendering=={provider._read_shared_version()}"],
                    "dynamic": ["optional-dependencies"],
                },
                "tool": {"dynamic-metadata": entries},
            },
            ScikitBuildSettings(),
        )
        self.assertEqual(set(metadata.optional_dependencies), {"lite-gl", "full-rtx"})
        for extra in ("lite-gl", "full-rtx"):
            self.assertEqual(
                [str(requirement) for requirement in metadata.optional_dependencies[extra]],
                [f"isaacsim-rendering[{extra}]=={provider._read_shared_version()}"],
            )

    def test_library_metadata_keep_collector_optional_except_benchmarking(self) -> None:
        """Only benchmarking requires the collector; common owns the single profiling extra."""
        manifest = tomllib.loads((Path(__file__).resolve().parents[4] / "pixi.toml").read_text(encoding="utf-8"))
        collector_pin = manifest["feature"]["instrumentation"]["pypi-dependencies"]["ovperf-collector"]["version"]
        collector_requirement = f"ovperf-collector{collector_pin}"
        library_projects = PROVIDER_PATH.parents[1] / "isaacsim"
        libraries = {}
        for project_file in sorted(library_projects.rglob("pyproject.toml")):
            with self.subTest(project=project_file.parent):
                name, requirements, optional_requirements = _read_library_requirements(project_file)
                name = _parse_requirement(name)[0]
                libraries[name] = (requirements, optional_requirements)
                collector_requirements = [
                    requirement
                    for requirement in requirements
                    if _parse_requirement(requirement)[0] == "ovperf-collector"
                ]
                if name == "isaacsim-performance":
                    self.assertEqual(collector_requirements, [collector_requirement])
                else:
                    self.assertEqual(collector_requirements, [])
                if name == "isaacsim-common":
                    self.assertEqual(optional_requirements["profiling"], [collector_requirement])
                else:
                    self.assertNotIn("profiling", optional_requirements)

        self.assertIn("isaacsim-common", libraries)
        for name in libraries.keys() - {"isaacsim-performance"}:
            with self.subTest(dependency_root=name):
                self.assertFalse(_reaches_collector(libraries, name))

    def test_collector_reachability_follows_extras(self) -> None:
        """Requested extras, a root's own extras and unnormalized extra names all reach the collector."""
        common = (["numpy"], {"profiling": ["ovperf-collector==1.0"]})
        cases = [
            ("common alone", {"isaacsim-common": common}, "isaacsim-common", False),
            ("base edge", {"isaacsim-common": common, "a": (["isaacsim-common"], {})}, "a", False),
            ("extra edge", {"isaacsim-common": common, "a": (["isaacsim-common[profiling]"], {})}, "a", True),
            ("spaced extra", {"isaacsim-common": common, "a": (["isaacsim_Common [Profiling]"], {})}, "a", True),
            ("root extra", {"isaacsim-common": common, "a": ([], {"x": ["isaacsim-common[profiling]"]})}, "a", True),
            (
                "transitive extra",
                {
                    "isaacsim-common": common,
                    "a": (["b[x]"], {}),
                    "b": ([], {"x": ["isaacsim-common[profiling]"]}),
                },
                "a",
                True,
            ),
            ("cycle", {"isaacsim-common": common, "a": (["b[x]"], {}), "b": (["a"], {"x": ["c"]})}, "a", False),
            (
                "same library with and without an extra",
                {
                    "isaacsim-common": common,
                    "a": (["b[x]", "b"], {}),
                    "b": ([], {"x": ["isaacsim-common[profiling]"]}),
                },
                "a",
                True,
            ),
        ]
        for label, libraries, root, expected in cases:
            with self.subTest(case=label):
                self.assertEqual(_reaches_collector(libraries, root), expected)

    def test_static_and_provider_extras_merge_under_normalized_names(self) -> None:
        """A static ``Profiling`` extra and a provider ``profiling`` extra resolve to one normalized extra."""
        with tempfile.TemporaryDirectory() as directory:
            project_file = Path(directory) / "pyproject.toml"
            project_file.write_text(
                textwrap.dedent("""
                    [project]
                    name = "Isaacsim_Example"
                    version = "1.0"
                    dynamic = ["optional-dependencies"]
                    dependencies = ["numpy"]

                    [project.optional-dependencies]
                    Profiling = ["ovperf-collector==1.0"]

                    [[tool.dynamic-metadata]]
                    provider = { path = "packaging", module = "isaacsim_libraries_metadata" }
                    field = "optional-dependencies"
                    extra = "profiling"
                    names = ["isaacsim-common"]
                    """),
                encoding="utf-8",
            )
            name, requirements, optional_requirements = _read_library_requirements(project_file)
        self.assertEqual(name, "Isaacsim_Example")
        self.assertEqual(requirements, ["numpy"])
        self.assertEqual(list(optional_requirements), ["profiling"])
        self.assertEqual(
            optional_requirements["profiling"],
            ["ovperf-collector==1.0", f"isaacsim-common=={provider._read_shared_version()}"],
        )


def _reaches_collector(libraries: dict[str, tuple[list[str], dict[str, list[str]]]], root: str) -> bool:
    """Return whether ``root``, with all its own extras, reaches ``ovperf-collector`` through library requirements.

    Each edge follows base requirements plus the extras it requests, so ``isaacsim-common[profiling]`` counts.
    ``isaacsim-common`` owns the profiling extra, so that one extra is not seeded when it is the root.
    """
    root_extras = set(libraries[root][1]) - ({"profiling"} if root == "isaacsim-common" else set())
    pending = [(root, frozenset(root_extras))]
    visited: set[tuple[str, frozenset[str]]] = set()
    while pending:
        node = pending.pop()
        if node in visited:
            continue
        visited.add(node)
        dependency, extras = node
        if dependency == "ovperf-collector":
            return True
        if dependency not in libraries:
            continue
        requirements, optional_requirements = libraries[dependency]
        edges = list(requirements)
        for extra in extras:
            edges.extend(optional_requirements.get(extra, []))
        pending.extend(_parse_requirement(edge) for edge in edges)
    return False


def _parse_requirement(requirement: str) -> tuple[str, frozenset[str]]:
    """Return the normalized distribution name and requested extras of a PEP 508 requirement string."""
    match = re.match(r"\s*([A-Za-z0-9][A-Za-z0-9._-]*)\s*(?:\[([^\]]*)\])?", requirement)
    assert match is not None, requirement
    extras = frozenset(_normalize(extra) for extra in (match.group(2) or "").split(",") if extra.strip())
    return _normalize(match.group(1)), extras


def _normalize(name: str) -> str:
    """Normalize a distribution or extra name as PEP 503 and PEP 685 do."""
    return re.sub(r"[-_.]+", "-", name.strip()).lower()


def _read_library_requirements(project_file: Path) -> tuple[str, list[str], dict[str, list[str]]]:
    """Resolve a library's static and shared-version provider requirements without a build backend."""
    config = tomllib.loads(project_file.read_text(encoding="utf-8"))
    project = config["project"]
    requirements = list(project.get("dependencies", []))
    optional_requirements: dict[str, list[str]] = {}
    for extra, values in project.get("optional-dependencies", {}).items():
        optional_requirements.setdefault(_normalize(extra), []).extend(values)
    for entry in config.get("tool", {}).get("dynamic-metadata", []):
        source = entry.get("provider")
        if not isinstance(source, dict) or source.get("module") != "isaacsim_libraries_metadata":
            continue
        fragment = provider.dynamic_metadata({key: value for key, value in entry.items() if key != "provider"}, {})
        requirements.extend(fragment.get("dependencies", []))
        for extra, values in fragment.get("optional-dependencies", {}).items():
            optional_requirements.setdefault(_normalize(extra), []).extend(values)
    return project["name"], requirements, optional_requirements


if __name__ == "__main__":
    unittest.main()
