# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test that the OV Sim distributions install without the ones they must not depend on.

The client and the server install without each other and without the transport, and the protocol without any of
them. None of the three links gRPC or includes or imports the transport.

The check runs against the dependencies the CMake build computed (the documentation catalog, which covers every
``isaacsim_add_group_dependency`` declaration and the link closure of every module and binding), against the wheel
dependencies declared in each ``pyproject.toml``, and against the non-test sources of the three libraries.
"""

from __future__ import annotations

import json
import os
import re
import tomllib
import unittest
from collections.abc import Mapping
from pathlib import Path

_LIBRARIES = Path(__file__).resolve().parents[2]
_PROTOCOL = "isaacsim-protocol-ovsim"
_TRANSPORT = "isaacsim-transport-grpc"
_SERVER = "isaacsim-server-simulation"
_CLIENT = "isaacsim-context-remote"
_CONTEXT = "isaacsim-context"

# Link items each distribution must not reach, as lowercase substrings: gRPC (which also matches the transport) and,
# for the client and the server, each other.
_FORBIDDEN_LINKS = {
    _PROTOCOL: ("grpc", "server-simulation", "context-remote"),
    _SERVER: ("grpc", "context-remote"),
    _CLIENT: ("grpc", "server-simulation"),
}

# Source roots, relative to source/libraries/isaacsim, and the include prefixes and Python packages they must not use.
_SOURCE_RULES = {
    "protocol/ovsim": (
        ("grpc", "grpcpp", "isaacsim/transport", "isaacsim/server", "isaacsim/context"),
        ("isaacsim.transport", "isaacsim.server", "isaacsim.context"),
    ),
    "server/simulation": (
        ("grpc", "grpcpp", "isaacsim/transport", "isaacsim/context"),
        ("isaacsim.transport", "isaacsim.context"),
    ),
    "context/remote": (
        ("grpc", "grpcpp", "isaacsim/transport", "isaacsim/server"),
        ("isaacsim.transport", "isaacsim.server"),
    ),
}
_SOURCE_SUFFIXES = {".c", ".cc", ".cpp", ".h", ".hpp", ".inl", ".py", ".pyi"}
_INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]', re.MULTILINE)
_FROM_IMPORT = re.compile(r"^\s*from\s+([\w.]+)\s+import\b", re.MULTILINE)
_IMPORT = re.compile(r"^\s*import\s+([\w.]+(?:\s+as\s+\w+)?(?:\s*,\s*[\w.]+(?:\s+as\s+\w+)?)*)", re.MULTILINE)
# Imports by name: importlib.import_module() and __import__() in Python, and nanobind's module_::import_() in bindings.
_DYNAMIC_IMPORT = re.compile(r"""\b(?:import_module|__import__|import_)\(\s*["']([\w.]+)["']""")


def _normalize(name: str) -> str:
    return name.replace("_", "-")


def _closure(start: str, graph: Mapping[str, set[str]]) -> set[str]:
    """Return everything ``start`` transitively depends on; names missing from the graph are leaves."""
    seen: set[str] = set()
    pending = [start]
    while pending:
        for dependency in graph.get(pending.pop(), set()) - seen:
            seen.add(dependency)
            pending.append(dependency)
    return seen


def _pyproject_graph() -> dict[str, set[str]]:
    """Map each library's wheel name to the internal wheel names its pyproject declares."""
    graph: dict[str, set[str]] = {}
    for path in _LIBRARIES.rglob("pyproject.toml"):
        if "_build" in path.relative_to(_LIBRARIES).parts:
            continue
        data = tomllib.loads(path.read_text(encoding="utf-8"))
        name = data.get("project", {}).get("name")
        if name is None:
            continue
        names: set[str] = set()
        for entry in data.get("tool", {}).get("dynamic-metadata", []):
            if entry.get("field") == "dependencies":
                names.update(entry.get("names", []))
        graph[_normalize(name)] = names
    return graph


def _forbidden_uses(text: str, include_prefixes: tuple[str, ...], packages: tuple[str, ...]) -> list[str]:
    """Return the includes and imports in ``text`` that name a forbidden include prefix or Python package."""

    def starts_with(name: str, prefixes: tuple[str, ...], separator: str) -> bool:
        return any(name == prefix or name.startswith(f"{prefix}{separator}") for prefix in prefixes)

    uses = [
        include
        for include in _INCLUDE.findall(text)
        if include.endswith(".grpc.pb.h") or starts_with(include, include_prefixes, "/")
    ]
    modules = _FROM_IMPORT.findall(text) + _DYNAMIC_IMPORT.findall(text)
    for names in _IMPORT.findall(text):
        modules += [name.split()[0] for name in names.split(",")]
    return uses + [module for module in modules if starts_with(module, packages, ".")]


class _IndependenceAssertions(unittest.TestCase):
    """Shared assertions over a ``name -> dependencies`` graph with normalized names."""

    def assert_independent(self, graph: Mapping[str, set[str]]) -> None:
        for name in (_PROTOCOL, _TRANSPORT, _SERVER, _CLIENT):
            self.assertIn(name, graph)
        server = _closure(_SERVER, graph)
        client = _closure(_CLIENT, graph)
        protocol = _closure(_PROTOCOL, graph)
        transport = _closure(_TRANSPORT, graph)
        self.assertIn(_PROTOCOL, server)
        self.assertFalse(server & {_CLIENT, _CONTEXT, _TRANSPORT})
        self.assertIn(_PROTOCOL, client)
        self.assertFalse(client & {_SERVER, _TRANSPORT})
        self.assertFalse(protocol & {_TRANSPORT, _SERVER, _CLIENT})
        self.assertIn(_PROTOCOL, transport)
        self.assertFalse(transport & {_SERVER, _CLIENT, _CONTEXT})


class PyprojectDependencyTests(_IndependenceAssertions):
    """Check the wheel dependencies declared in source."""

    def test_pyproject_dependencies_are_independent(self) -> None:
        self.assert_independent(_pyproject_graph())


class BuildDependencyTests(_IndependenceAssertions):
    """Check the dependencies and link closures the CMake build computed."""

    @classmethod
    def setUpClass(cls) -> None:
        """Load the catalog produced by the CMake tree under test."""
        catalog_path = os.environ.get("ISAACSIM_DOCUMENTATION_CATALOG")
        if catalog_path is None:
            raise unittest.SkipTest("ISAACSIM_DOCUMENTATION_CATALOG is not set")
        catalog = json.loads(Path(catalog_path).read_text(encoding="utf-8"))
        cls.graph = {
            _normalize(item["name"]): {_normalize(dependency) for dependency in item["dependencies"]}
            for item in catalog["distributions"]
        }
        cls.linked_targets = {_normalize(item["name"]): item["linked_targets"] for item in catalog["distributions"]}

    def test_build_dependencies_are_independent(self) -> None:
        self.assert_independent(self.graph)

    def test_build_and_pyproject_agree_on_the_simulation_transport_dependencies(self) -> None:
        pyproject = _pyproject_graph()
        for name in (_PROTOCOL, _TRANSPORT, _SERVER, _CLIENT):
            with self.subTest(name=name):
                self.assertEqual(self.graph[name], pyproject[name])

    def test_simulation_libraries_link_neither_grpc_nor_each_other(self) -> None:
        for name, forbidden in _FORBIDDEN_LINKS.items():
            with self.subTest(name=name):
                self.assertIn(_PROTOCOL, self.linked_targets[name])
                linked = [item for item in self.linked_targets[name] if any(part in item.lower() for part in forbidden)]
                self.assertEqual(linked, [])

    def test_transport_links_grpc(self) -> None:
        # Without this the check above could pass because the catalog stopped recording imported targets.
        self.assertIn("gRPC::grpc++", self.linked_targets[_TRANSPORT])


class SourceIndependenceTests(unittest.TestCase):
    """Check that the non-test sources of the simulation libraries neither include gRPC nor import the transport."""

    def test_sources_include_and_import_only_allowed_libraries(self) -> None:
        for root, (include_prefixes, packages) in _SOURCE_RULES.items():
            library = _LIBRARIES / "isaacsim" / root
            sources = [
                path
                for path in library.rglob("*")
                if path.suffix in _SOURCE_SUFFIXES and not {"tests", "docs"} & set(path.relative_to(library).parts)
            ]
            self.assertTrue(sources, root)
            for path in sources:
                with self.subTest(path=str(path.relative_to(_LIBRARIES))):
                    uses = _forbidden_uses(path.read_text(encoding="utf-8"), include_prefixes, packages)
                    self.assertEqual(uses, [])

    def test_scan_finds_forbidden_uses(self) -> None:
        include_prefixes, packages = _SOURCE_RULES["server/simulation"]
        text = (
            "#include <grpcpp/grpcpp.h>\n"
            '#include "worldstate.grpc.pb.h"\n'
            "#include <isaacsim/transport/grpc/GrpcListener.hpp>\n"
            "#include <isaacsim/context/remote/RemoteContext.hpp>\n"
            "from isaacsim.transport.grpc import GrpcListener\n"
            "import isaacsim.context.remote\n"
            'nb::module_::import_("isaacsim.transport.grpc");\n'
            "#include <isaacsim/context/local/LocalContext.hpp>\n"
            "import os, isaacsim.transport.grpc as transport\n"
            'importlib.import_module("isaacsim.transport.grpc")\n'
            "__import__('isaacsim.context.local')\n"
            "#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>\n"
            "#include <grpc_free_name.h>\n"
            "    >>> from isaacsim.transport.grpc import GrpcListener\n"
            "import isaacsim.protocol.ovsim\n"
            'importlib.import_module("isaacsim.protocol.ovsim")\n'
        )
        self.assertEqual(
            _forbidden_uses(text, include_prefixes, packages),
            [
                "grpcpp/grpcpp.h",
                "worldstate.grpc.pb.h",
                "isaacsim/transport/grpc/GrpcListener.hpp",
                "isaacsim/context/remote/RemoteContext.hpp",
                "isaacsim/context/local/LocalContext.hpp",
                "isaacsim.transport.grpc",
                "isaacsim.transport.grpc",
                "isaacsim.transport.grpc",
                "isaacsim.context.local",
                "isaacsim.context.remote",
                "isaacsim.transport.grpc",
            ],
        )


if __name__ == "__main__":
    unittest.main()
