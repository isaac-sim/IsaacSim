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

"""Keep every library that has docstring examples covered by a ``tests/python/test_docstrings.py`` suite.

The suite runs the examples and checks that it collects each ``>>>`` line of the library's sources. This test reads
sources only, so it finds a library whose examples no suite runs.
"""

import ast
import builtins
import functools
import importlib
import importlib.util
import re
import sys
import types
from collections.abc import Callable
from pathlib import Path

import pytest

LIBRARIES_ROOT = Path(__file__).resolve().parents[4] / "source" / "libraries"
TEST_FILE = Path("tests") / "python" / "test_docstrings.py"

# Libraries whose examples do not run yet. Add a suite and remove the entry; do not add entries.
PENDING = frozenset(
    {
        "isaacsim/asset/importer/heightmap",
        "isaacsim/asset/importer/mjcf",
        "isaacsim/asset/importer/urdf",
        "isaacsim/asset/transformer",
        "isaacsim/performance/benchmarking",
        "isaacsim/rendering/full/rtx",
        "isaacsim/rendering/lite/gl",
        "isaacsim/rendering/manager",
        "isaacsim/rendering/registration",
        "isaacsim/robot_motion/controllers",
        "isaacsim/robot_motion/cumotion",
        "isaacsim/robot_motion/motion_generation",
        "isaacsim/robot_motion/pink",
        "isaacsim/robot_motion/policy",
        "isaacsim/sensors/participant",
        "isaacsim/sensors/rendered",
        "isaacsim/server/simulation",
        "isaacsim/simulation",
        "isaacsim/transport/grpc",
        "isaacsim/viewports/authoring",
        "isaacsim/viewports/visualizers",
        "isaacsim_deprecated/core/experimental/utils",
        "isaacsim_usd_schemas/robot",
        "isaacsim_usd_schemas/robot_motion",
    }
)


@functools.cache
def _load_runner():
    """Import the shared docstring example runner, which owns the rule for which sources hold examples."""
    path = LIBRARIES_ROOT / "testing" / "python" / "isaacsim_doctest.py"
    spec = importlib.util.spec_from_file_location("isaacsim_doctest", path)
    module = importlib.util.module_from_spec(spec)
    # Dataclasses look up their module by name while the module runs.
    sys.modules.setdefault(spec.name, module)
    spec.loader.exec_module(module)
    return module


def libraries_with_examples(root: Path = LIBRARIES_ROOT) -> set[str]:
    """Return the libraries, as paths relative to ``root``, whose sources hold ``>>>`` docstring examples.

    A library is a directory with a ``CHANGELOG.md``; the shared ``testing`` support is not one.
    """
    libraries = set()
    for changelog in root.glob("**/CHANGELOG.md"):
        library = changelog.parent
        relative = library.relative_to(root)
        if relative.parts[:1] == ("testing",) or "tests" in relative.parts:
            continue
        if _load_runner().source_docstrings(library):
            libraries.add(relative.as_posix())
    return libraries


TEST_NAMES = (
    "test_docstring_examples",
    "test_every_docstring_example_is_collected",
    "test_tables_name_docstring_groups",
)


def defines_library_tests(path: Path) -> bool:
    """Return whether a suite defines its docstring tests with ``isaacsim_doctest.library_tests``.

    The helper defines the run and the completeness check together, so a suite cannot keep one and drop the other.
    """
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if not isinstance(node, ast.Assign) or len(node.targets) != 1 or not isinstance(node.targets[0], ast.Tuple):
            continue
        names = tuple(target.id for target in node.targets[0].elts if isinstance(target, ast.Name))
        call = node.value
        if (
            names == TEST_NAMES
            and isinstance(call, ast.Call)
            and isinstance(call.func, ast.Attribute)
            and call.func.attr == "library_tests"
        ):
            return True
    return False


_PYTHON_TESTS_CALL = re.compile(r"^\s*isaacsim_add_python_tests\s*\(", re.MULTILINE)


def registers_python_tests(library: Path) -> bool:
    """Return whether a library's ``CMakeLists.txt`` registers its Python suite, which CTest then runs."""
    cmake = library / "CMakeLists.txt"
    return cmake.is_file() and bool(_PYTHON_TESTS_CALL.search(cmake.read_text(encoding="utf-8")))


def uncovered_libraries(root: Path = LIBRARIES_ROOT, pending: frozenset[str] = PENDING) -> tuple[list[str], list[str]]:
    """Return the libraries whose examples no suite runs, and the pending entries that are stale.

    Args:
        root: Libraries root.
        pending: Pending libraries, as in :data:`PENDING`.

    Returns:
        Libraries with examples, no docstring suite, and no pending entry; and pending libraries that have a suite
        or no examples. A suite is a ``tests/python/test_docstrings.py`` that defines its tests with
        ``isaacsim_doctest.library_tests``, in a library whose ``CMakeLists.txt`` registers its Python tests.
    """
    with_examples = libraries_with_examples(root)
    has_suite = {
        library
        for library in with_examples | set(pending)
        if (root / library / TEST_FILE).is_file()
        and defines_library_tests(root / library / TEST_FILE)
        and registers_python_tests(root / library)
    }
    missing = sorted(with_examples - has_suite - set(pending))
    stale = sorted(library for library in pending if library not in with_examples or library in has_suite)
    return missing, stale


def test_every_library_with_examples_runs_them() -> None:
    """Each library with docstring examples has a docstring suite, or is pending one, and the pending table is current."""
    missing, stale = uncovered_libraries()
    assert not missing, (
        f"Add {TEST_FILE}, defining its tests with isaacsim_doctest.library_tests, and register the Python tests with "
        f"isaacsim_add_python_tests in CMakeLists.txt, in these libraries: {missing}"
    )
    assert not stale, f"Remove these PENDING entries, which have a suite or no examples: {stale}"


# The runner itself: collection, namespaces, output checks, and the completeness check, on packages written to disk.

_PACKAGE = '''
"""Package without examples."""

from .shapes import Box, area
from . import shapes
from collections import OrderedDict as Foreign

__all__ = ["Box", "area", "lazy", "shapes"]


def __getattr__(name):
    """Load ``lazy`` on first use.

    Example:

        >>> import pkg_doctest_example
        >>> pkg_doctest_example.lazy()
        1
    """
    if name == "lazy":
        from ._lazy import lazy

        return lazy
    raise AttributeError(name)
'''

_LAZY = '''
def lazy():
    """Lazy.

    Example:

        >>> 1
        1
    """
    return 1
'''

_SHAPES = '''
"""Shapes.

Example:

    >>> import math
"""


class Base:
    """Base class."""

    def size(self):
        """Return the size.

        Example:

            >>> box.size()
            2
        """
        return 2


class Box(Base):
    """Box.

    Example:

        >>> from pkg_doctest_example import Box
        >>> box = Box()
    """

    def size(self):
        return 3

    def grow(self):
        """Grow.

        Example:

            >>> box.grow()
        """

    def scale(self):
        """Scale.

        Example:

            >>> box.size()
            3
        """

    def _private(self):
        """Private.

        Example:

            >>> raise RuntimeError("private examples do not run")
        """


def area():
    """Area.

    Example:

        >>> side = 2
        >>> side * side
        4
    """


def _hidden():
    """Hidden.

    Example:

        >>> raise RuntimeError("private examples do not run")
    """
'''


def _write_package(root: Path, name: str = "pkg_doctest_example") -> types.ModuleType:
    """Write the example package under ``root``, import it, and return it."""
    package = root / name
    package.mkdir()
    (package / "__init__.py").write_text(_PACKAGE, encoding="utf-8")
    (package / "shapes.py").write_text(_SHAPES, encoding="utf-8")
    (package / "_lazy.py").write_text(_LAZY, encoding="utf-8")
    sys.path.insert(0, str(root))
    try:
        for module in [name, f"{name}.shapes", f"{name}._lazy"]:
            sys.modules.pop(module, None)
        return importlib.import_module(name)
    finally:
        sys.path.remove(str(root))


def _group(groups: list, name: str):
    """Return the group of a dotted name."""
    return next(group for group in groups if group.name == name)


def test_runner_collects_public_own_docstrings_once(tmp_path: Path) -> None:
    """Groups hold public members with their own examples, each object once, and nothing of other packages.

    A module's ``__all__`` names exports that its ``__getattr__`` loads on first use, and ``__getattr__`` counts too.
    """
    runner = _load_runner()
    groups = runner.collect_groups(_write_package(tmp_path))
    assert [group.name for group in groups] == [
        "pkg_doctest_example.Box",
        "pkg_doctest_example.__getattr__",
        "pkg_doctest_example.area",
        "pkg_doctest_example.lazy",
        "pkg_doctest_example.shapes",
        "pkg_doctest_example.shapes.Base",
    ]
    box = _group(groups, "pkg_doctest_example.Box")
    # Box.size has no docstring of its own; Base.size's examples belong to Base.
    assert [name for name, _ in box.members] == [
        "pkg_doctest_example.Box",
        "pkg_doctest_example.Box.grow",
        "pkg_doctest_example.Box.scale",
    ]


def test_runner_shares_a_namespace_within_a_group_only(tmp_path: Path) -> None:
    """A method example uses the class example's instance; another group does not see it."""
    runner = _load_runner()
    groups = runner.collect_groups(_write_package(tmp_path))
    runner.run_group(_group(groups, "pkg_doctest_example.Box"))
    runner.run_group(_group(groups, "pkg_doctest_example.area"))
    # Base.size uses ``box`` from the Box group's class example, which this group does not have.
    with pytest.raises(AssertionError, match="NameError: name 'box' is not defined"):
        runner.run_group(_group(groups, "pkg_doctest_example.shapes.Base"))


def test_runner_sets_fixtures_once_per_group() -> None:
    """A docstring that replaces a fixture does so for the rest of its group, as for a reader, but not for others."""
    runner = _load_runner()

    def replaces() -> None:
        """Replace the fixture.

        Example:

        >>> context = {"value": 2}
        """

    def uses() -> None:
        """Read the fixture.

        Example:

        >>> context["value"]
        2
        """

    runner.run_group(
        runner.DocstringGroup("group", (("replaces", replaces), ("uses", uses))), {"context": {"value": 1}}
    )
    with pytest.raises(AssertionError, match="Expected:\\s+2\\s+Got:\\s+1"):
        runner.run_group(runner.DocstringGroup("other", (("uses", uses),)), {"context": {"value": 1}})


def test_runner_starts_each_group_without_the_last_displayed_value() -> None:
    """``_`` holds the last displayed value within a group; a group cannot read one left by another or by the caller."""
    runner = _load_runner()
    shows = _function("Show.\n\n>>> 5\n5\n>>> _\n5\n")
    reads = _function("Read.\n\n>>> _\nTraceback (most recent call last):\nNameError: name '_' is not defined\n")
    builtins._ = "caller"
    try:
        runner.run_group(runner.DocstringGroup("reads", (("reads", reads),)))
        runner.run_group(runner.DocstringGroup("shows", (("shows", shows),)))
        runner.run_group(runner.DocstringGroup("reads", (("reads", reads),)))
        assert builtins._ == "caller"
    finally:
        del builtins._


def test_runner_compares_output_unless_told_not_to() -> None:
    """Wrong output fails, ``+NO_CHECK`` accepts any output, and ``+SKIP`` does not run."""
    runner = _load_runner()

    def wrong() -> None:
        """Show wrong output.

        Example:

        >>> 1 + 1
        3
        """

    def unchecked() -> None:
        """Show output that is not checked.

        Example:

        >>> 1 + 1  # doctest: +NO_CHECK
        3
        >>> raise RuntimeError("skipped")  # doctest: +SKIP
        """

    with pytest.raises(AssertionError, match="Expected:\\s+3\\s+Got:\\s+2"):
        runner.run_group(runner.DocstringGroup("wrong", (("wrong", wrong),)))
    runner.run_group(runner.DocstringGroup("unchecked", (("unchecked", unchecked),)))


def test_runner_skips_openusd_only_examples_on_other_backends() -> None:
    """``+OPENUSD_ONLY`` examples run on OpenUSD, and do not run on other backends."""
    runner = _load_runner()

    def openusd_only() -> None:
        """Fail where the example runs.

        Example:

        >>> raise RuntimeError("ran on this backend")  # doctest: +OPENUSD_ONLY
        >>> 1 + 1
        2
        """

    group = runner.DocstringGroup("openusd_only", (("openusd_only", openusd_only),))
    runner.run_group(group, openusd=False)
    with pytest.raises(AssertionError, match="ran on this backend"):
        runner.run_group(group)


class _Request:
    """Stand-in for a pytest request that hands out a ``context`` fixture per backend and records the requests."""

    def __init__(self, backend: str | None) -> None:
        self.backend = backend
        self.requested: list[str] = []

    def getfixturevalue(self, name: str) -> dict:
        self.requested.append(name)
        return {"v": 2 if self.backend == "B" else 1}


def test_library_tests_run_per_backend_only_the_groups_that_use_fixtures(monkeypatch: pytest.MonkeyPatch) -> None:
    """A group that mentions a fixture runs per backend and gets its fixtures only after the skip checks.

    A group that does not mention one runs once without fixtures. An excluded group skips before its fixtures are set
    up. On a backend that is not OpenUSD, an ``openusd_only`` group is an expected failure while it
    fails, and its test fails once it passes there.
    """
    runner = _load_runner()
    groups = _groups(
        uses=">>> context['v'] > 0\nTrue\n",
        assigns=">>> context = {'v': 3}\n>>> context['v']\n3\n",
        plain=">>> 1 + 1\n2\n",
        excluded=">>> context['v']\n1\n",
        only=">>> context['v']\n1\n",
        both=">>> context['v'] > 0\nTrue\n",
    )
    monkeypatch.setattr(runner, "collect_groups", lambda package, order=None: groups)
    run, _, tables = runner.library_tests(
        types.ModuleType("pkg"),
        fixtures=("context",),
        excluded={"excluded": "reason"},
        backends=("A", "B"),
        is_openusd=lambda backend: backend == "A",
        openusd_only={"only": "OpenUSD only", "both": "stale"},
    )
    cases = {case.id: case.values for case in run.pytestmark[0].args[1]}
    assert list(cases) == [
        "A-uses",
        "B-uses",
        "A-assigns",
        "B-assigns",
        "plain",
        "A-excluded",
        "B-excluded",
        "A-only",
        "B-only",
        "A-both",
        "B-both",
    ]

    def outcome(case: str) -> tuple[str, list[str]]:
        group, backend = cases[case]
        request = _Request(backend)
        try:
            run(group, backend, request)
        except pytest.skip.Exception:
            return "skipped", request.requested
        except pytest.xfail.Exception:
            return "xfailed", request.requested
        except pytest.fail.Exception as failure:
            return f"failed: {failure}", request.requested
        return "passed", request.requested

    assert outcome("B-uses") == ("passed", ["context"])
    assert outcome("B-assigns") == ("passed", ["context"])
    assert outcome("plain") == ("passed", [])
    assert outcome("B-excluded") == ("skipped", [])
    assert outcome("A-only") == ("passed", ["context"])
    assert outcome("B-only") == ("xfailed", ["context"])
    assert outcome("B-both") == ("failed: both passes on B; remove its openusd_only entry.", ["context"])
    tables()
    # With --runxfail, pytest.xfail returns, and the group's own failure is reported.
    monkeypatch.setattr(pytest, "xfail", lambda reason: None)
    group, backend = cases["B-only"]
    with pytest.raises(AssertionError, match="Docstring example of only failed"):
        run(group, backend, _Request(backend))
    # An example that cannot be parsed counts as mentioning every fixture.
    assert runner._mentions_names(_groups(broken=">>> 1 +\n")[0], ["context"])


def test_library_tests_accept_openusd_only_groups_run_per_backend_only(monkeypatch: pytest.MonkeyPatch) -> None:
    """An ``openusd_only`` entry must name a group that runs per backend; a member or a group run once has no effect."""
    runner = _load_runner()

    def member() -> None:
        """Read the fixture.

        Example:

        >>> context['v']
        1
        """

    groups = [
        runner.DocstringGroup("cls", (("cls", _function(">>> context['v']\n1\n")), ("cls.member", member))),
        *_groups(plain=">>> 1\n1\n"),
    ]
    monkeypatch.setattr(runner, "collect_groups", lambda package, order=None: groups)
    for name in ["cls.member", "plain"]:
        _, _, tables = runner.library_tests(
            types.ModuleType("pkg"), fixtures=("context",), backends=("A", "B"), openusd_only={name: "reason"}
        )
        with pytest.raises(AssertionError, match=f"not groups run once per backend: \\['{name}'\\]"):
            tables()
    _, _, tables = runner.library_tests(
        types.ModuleType("pkg"), fixtures=("context",), backends=("A", "B"), openusd_only={"cls": "reason"}
    )
    tables()


def test_runner_imports_submodules_that_all_lists(tmp_path: Path) -> None:
    """``__all__`` may list a submodule that the package does not import; a failing export names the module."""
    runner = _load_runner()
    package = tmp_path / "pkg_doctest_all"
    _write(package / "__init__.py", '__all__ = ["sub"]\n')
    _write(package / "sub.py", 'def f():\n    """F.\n\n    >>> 1\n    1\n    """\n')
    _write(tmp_path / "pkg_doctest_broken" / "__init__.py", '__all__ = ["missing"]\n')
    sys.path.insert(0, str(tmp_path))
    try:
        groups = runner.collect_groups(importlib.import_module("pkg_doctest_all"))
        with pytest.raises(ImportError, match="pkg_doctest_broken.__all__ lists 'missing'"):
            runner.collect_groups(importlib.import_module("pkg_doctest_broken"))
    finally:
        sys.path.remove(str(tmp_path))
        for name in ["pkg_doctest_all", "pkg_doctest_all.sub", "pkg_doctest_broken"]:
            sys.modules.pop(name, None)
    assert [group.name for group in groups] == ["pkg_doctest_all.sub.f"]


def test_check_group_names_rejects_names_that_are_not_groups_or_members(tmp_path: Path) -> None:
    """A suite table entry must name a collected group or a member with examples."""
    runner = _load_runner()
    groups = runner.collect_groups(_write_package(tmp_path))
    runner.check_group_names(groups, ["pkg_doctest_example.Box", "pkg_doctest_example.Box.scale"])
    # Box.size has no examples of its own, so it is not a member.
    with pytest.raises(AssertionError, match=r"\['pkg_doctest_example.Box.size'\]"):
        runner.check_group_names(groups, ["pkg_doctest_example.Box", "pkg_doctest_example.Box.size"])


def test_group_without_members_drops_only_those_members(tmp_path: Path) -> None:
    """``without`` leaves out the named members and keeps the others in order."""
    runner = _load_runner()
    box = _group(runner.collect_groups(_write_package(tmp_path)), "pkg_doctest_example.Box")
    kept = box.without(["pkg_doctest_example.Box.grow", "pkg_doctest_example.area"])
    assert [name for name, _ in kept.members] == ["pkg_doctest_example.Box", "pkg_doctest_example.Box.scale"]
    assert kept.name == box.name


def test_runner_orders_members_first_and_rejects_unknown_names(tmp_path: Path) -> None:
    """``order`` runs named members right after the class docstring and fails on names without examples."""
    runner = _load_runner()
    package = _write_package(tmp_path)
    groups = runner.collect_groups(package, order={"pkg_doctest_example.Box": ["scale"]})
    assert [name for name, _ in _group(groups, "pkg_doctest_example.Box").members] == [
        "pkg_doctest_example.Box",
        "pkg_doctest_example.Box.scale",
        "pkg_doctest_example.Box.grow",
    ]
    with pytest.raises(ValueError, match="members without examples"):
        runner.collect_groups(package, order={"pkg_doctest_example.Box": ["size"]})
    with pytest.raises(ValueError, match="groups without examples"):
        runner.collect_groups(package, order={"pkg_doctest_example.Missing": ["size"]})
    with pytest.raises(ValueError, match="class groups only"):
        runner.collect_groups(package, order={"pkg_doctest_example.area": ["size"]})
    with pytest.raises(ValueError, match="member twice"):
        runner.collect_groups(package, order={"pkg_doctest_example.Box": ["scale", "scale"]})


def _function(doc: str) -> Callable[[], None]:
    """Return a function with the given docstring."""

    def function() -> None:
        pass

    function.__doc__ = doc
    return function


def _nanobind_function(signature: str, doc: str) -> object:
    """Return an object that looks like a nanobind function: its docstring starts with its signature line."""
    function = type("nb_func", (), {"__call__": lambda self: None})()
    function.__doc__ = f"{signature}\n\n{doc}"
    return function


def _groups(**docs: str) -> list:
    """Return one group per keyword, each holding a function with that docstring."""
    runner = _load_runner()
    return [runner.DocstringGroup(name, ((name, _function(doc)),)) for name, doc in docs.items()]


def _write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


_CONTACT = """Contact sensor.

Example:

    >>> rays = define("/Rays")
    >>> rays.names()
    ['PointCloud']
"""


def test_runner_collects_exactly_the_source_docstrings(tmp_path: Path) -> None:
    """Each source docstring must be collected; each collected docstring must come from a scanned source."""
    runner = _load_runner()
    library = tmp_path / "library"
    _write(library / "python" / "shapes.py", _SHAPES)
    _write(library / "python" / "__init__.py", _PACKAGE)
    _write(library / "python" / "_lazy.py", _LAZY)
    # Sources the check does not read: tests, implementation sources, plain headers, and a nested library.
    for ignored in ["tests/test_x.py", "src/x.cpp", "include/x/x.hpp", "nested/x.py"]:
        _write(library / ignored, '"""\n>>> not_collected()\n"""\n')
    _write(library / "nested" / "CHANGELOG.md", "")
    groups = runner.collect_groups(_write_package(tmp_path))
    # The private examples are in the source and are not collected.
    with pytest.raises(AssertionError, match=r"(?s)no test collects:.*shapes.py:\d+: raise RuntimeError"):
        runner.check_all_examples_collected(groups, library)
    _write(library / "python" / "shapes.py", _SHAPES.replace(">>> raise", "raise"))
    runner.check_all_examples_collected(groups, library)
    # A collected docstring whose source is in no scanned directory is extra.
    (tmp_path / "empty").mkdir()
    with pytest.raises(AssertionError, match=r"(?s)in no scanned source.*pkg_doctest_example.area: side = 2"):
        runner.check_all_examples_collected(groups, (tmp_path / "empty").resolve())


def test_runner_counts_a_shared_docstring_once(tmp_path: Path) -> None:
    """Objects that carry one docstring, such as an alias or a templated binder, do not hide an uncollected one.

    The uncollected docstring differs only in a continuation's expected output, so a check of prompt lines alone would
    not see it.
    """
    runner = _load_runner()
    library = tmp_path / "library"
    # One templated binder docstring, bound on two classes, so nanobind gives each its own signature line.
    _write(library / "bindings" / "python" / "Sensors.cpp", f'm.doc() = R"doc({_CONTACT})doc";\n')
    contact = _nanobind_function("define(cls: Contact) -> Contact", _CONTACT)
    imu = _nanobind_function("define(cls: Imu) -> Imu", _CONTACT)
    groups = [
        runner.DocstringGroup("Contact", (("Contact", contact),)),
        runner.DocstringGroup("Imu", (("Imu", imu), ("Imu.alias", imu))),
    ]
    runner.check_all_examples_collected(groups, library)
    _write(library / "python" / "_unreached.py", '"""' + _CONTACT.replace("PointCloud", "Wrong") + '"""\n')
    with pytest.raises(AssertionError, match=r"(?s)no test collects:.*_unreached.py:1: rays = define"):
        runner.check_all_examples_collected(groups, library)


def test_runner_counts_python_definitions_apart(tmp_path: Path) -> None:
    """Python definitions with copied docstrings each need a collected docstring; an alias or a wrapper does not."""
    runner = _load_runner()
    doc = "Robot spec.\n\n>>> spec()\n"
    _write(tmp_path / "python" / "x.py", f'def a():\n    """{doc}"""\n\ndef b():\n    """{doc}"""\n')
    first, second = _function(doc), _function(doc)
    wrapper = functools.wraps(first)(lambda: None)
    groups = [
        runner.DocstringGroup("A", (("A.spec", property(first)), ("A.wrapped", wrapper))),
        runner.DocstringGroup("B", (("B.spec", staticmethod(second)),)),
    ]
    runner.check_all_examples_collected(groups, tmp_path)
    with pytest.raises(AssertionError, match=r"(?s)no test collects:.*x.py:\d+: spec\(\)"):
        runner.check_all_examples_collected(groups[:1], tmp_path)


def test_runner_compares_expected_output(tmp_path: Path) -> None:
    """A collected docstring whose expected output differs from its source, as in a stale build, does not match it."""
    runner = _load_runner()
    _write(tmp_path / "python" / "x.py", '"""Value.\n\n>>> 1\n1\n"""\n')
    runner.check_all_examples_collected(_groups(value="Value.\n\n>>> 1\n1\n"), tmp_path)
    with pytest.raises(AssertionError, match=r"(?s)no test collects:.*in no scanned source"):
        runner.check_all_examples_collected(_groups(value="Value.\n\n>>> 1\n2\n"), tmp_path)


def test_runner_reads_shared_helpers_and_overloads(tmp_path: Path) -> None:
    """A shared binding helper's docstring needs its directory, and an overload's docstrings may be joined."""
    runner = _load_runner()
    library = tmp_path / "library"
    helper = tmp_path / "other" / "include" / "x" / "nanobind"
    # The raw string closes on a prompt line, and a comment-only prompt is not an example on either side.
    _write(helper / "Bindings.hpp", 'define("op", R"doc(Op.\n\n    >>> # set up\n    >>> context.op())doc");\n')
    _write(
        library / "bindings" / "python" / "Bindings.cpp",
        'R"doc(First.\n\n    >>> 1\n    1\n)doc"\nR"doc(Second.\n\n    >>> 2\n    2\n)doc"\n',
    )
    groups = _groups(op="op(self)\n\nOp.\n\n    >>> context.op()\n")
    # An overloaded function that a template binds on two classes: nanobind numbers each class's own signatures.
    for cls in ["A", "B"]:
        overloads = f"1. ``f(self: {cls})``\n\n    >>> 1\n    1\n\n2. ``f(self: {cls}, x)``\n\n    >>> 2\n    2\n"
        overloaded = _nanobind_function(f"f(self: {cls})\nf(self: {cls}, x)", f"Overloaded function.\n\n{overloads}")
        groups.append(runner.DocstringGroup(cls, ((f"{cls}.f", overloaded),)))
    with pytest.raises(AssertionError, match=r"(?s)in no scanned source.*op: context.op\(\)"):
        runner.check_all_examples_collected(groups, library)
    runner.check_all_examples_collected(groups, library, helper)
    # A numbered literal line that the author wrote is text, not a generated signature, so it keeps two docstrings apart.
    _write(
        library / "bindings" / "python" / "Steps.cpp",
        'R"doc(1. ``a``\n\n    >>> 3\n)doc"\nR"doc(1. ``b``\n\n    >>> 3\n)doc"\n',
    )
    steps = [_nanobind_function("g()", f"1. ``{step}``\n\n    >>> 3\n") for step in "ab"]
    runner.check_all_examples_collected(
        [*groups, runner.DocstringGroup("G", (("G.a", steps[0]), ("G.b", steps[1])))], library, helper
    )
    with pytest.raises(NotADirectoryError):
        runner.check_all_examples_collected(groups, library, tmp_path / "moved")


def test_runner_rejects_prompts_outside_docstrings(tmp_path: Path) -> None:
    """A prompt line that is not in a docstring the scan reads fails, since no test could collect it."""
    runner = _load_runner()
    _write(tmp_path / "python" / "x.py", 'EXAMPLE = """\n>>> 1\n"""\n')
    with pytest.raises(AssertionError, match=r"(?s)outside any docstring.*x.py:2"):
        runner.source_docstrings(tmp_path)


def test_runner_rejects_no_check_on_an_expected_traceback() -> None:
    """``+NO_CHECK`` would accept any exception against a shown traceback, so the runner refuses it."""
    runner = _load_runner()
    doc = "Raise.\n\n>>> int('x')  # doctest: +NO_CHECK\nTraceback (most recent call last):\nValueError: no\n"
    with pytest.raises(AssertionError, match="shows a traceback and marks \\+NO_CHECK"):
        runner.run_group(_groups(raise_=doc)[0])


def test_library_tests_define_the_three_tests(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """``library_tests`` checks completeness against the library sources and the named directories, and the tables."""
    runner = _load_runner()
    root = tmp_path / "source" / "libraries"
    _write(root / "testing" / "python" / "isaacsim_doctest.py", "")
    library = root / "pkg"
    _write(library / "python" / "shapes.py", _SHAPES.replace(">>> raise", "raise"))
    _write(library / "python" / "__init__.py", _PACKAGE)
    _write(library / "python" / "_lazy.py", _LAZY)
    package = _write_package(tmp_path)
    monkeypatch.setenv(runner.SOURCE_DIR_VARIABLE, str(library))
    run, complete, tables = runner.library_tests(package, excluded={"pkg_doctest_example.Box.grow": "reason"})
    assert run.__name__ == "test_docstring_examples"
    complete()
    tables()
    _, complete, _ = runner.library_tests(package, directories=["missing"])
    with pytest.raises(NotADirectoryError):
        complete()
    _, _, tables = runner.library_tests(package, excluded={"pkg_doctest_example.Box.size": "reason"})
    with pytest.raises(AssertionError, match="pkg_doctest_example.Box.size"):
        tables()


def test_libraries_with_examples_ignores_shared_testing_support(tmp_path: Path) -> None:
    """Libraries are CHANGELOG.md directories with examples; nested libraries count on their own."""
    for library in ["isaacsim/a", "isaacsim/a/b", "isaacsim/c", "testing"]:
        (tmp_path / library).mkdir(parents=True, exist_ok=True)
        (tmp_path / library / "CHANGELOG.md").write_text("", encoding="utf-8")
    for source in ["isaacsim/a/b/python/x.py", "testing/python/x.py", "isaacsim/c/python/x.py"]:
        (tmp_path / source).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / source).write_text('"""\n>>> 1\n"""\n', encoding="utf-8")
    (tmp_path / "isaacsim/c/python/x.py").write_text('"""\n>>>\n"""\n', encoding="utf-8")
    assert libraries_with_examples(tmp_path) == {"isaacsim/a/b"}


def test_uncovered_libraries_reports_missing_suites_and_stale_pending_entries(tmp_path: Path) -> None:
    """A library with examples needs a suite or a pending entry; a pending entry needs examples and no suite."""
    for library in ["covered", "missing", "pending", "pending_covered"]:
        (tmp_path / library / "python").mkdir(parents=True)
        (tmp_path / library / "CHANGELOG.md").write_text("", encoding="utf-8")
        (tmp_path / library / "python" / "x.py").write_text('"""\n>>> 1\n"""\n', encoding="utf-8")
    suite = f"{', '.join(TEST_NAMES)} = isaacsim_doctest.library_tests(package)\n"
    for library in ["covered", "pending_covered", "unregistered"]:
        _write(tmp_path / library / TEST_FILE, suite)
    for library in ["covered", "pending_covered", "missing"]:
        _write(tmp_path / library / "CMakeLists.txt", "isaacsim_add_python_tests(\n    MODULE x\n)\n")
    # A suite that does not define its tests with the helper does not cover the library.
    _write(tmp_path / "missing" / TEST_FILE, "def test_docstring_examples():\n    pass\n")
    # Nor does one that CTest never runs, since the library does not register its Python tests.
    (tmp_path / "unregistered" / "python").mkdir(parents=True)
    (tmp_path / "unregistered" / "CHANGELOG.md").write_text("", encoding="utf-8")
    (tmp_path / "unregistered" / "python" / "x.py").write_text('"""\n>>> 1\n"""\n', encoding="utf-8")
    _write(tmp_path / "unregistered" / "CMakeLists.txt", "# isaacsim_add_python_tests(MODULE x)\n")
    pending = frozenset({"pending", "pending_covered", "gone"})
    assert uncovered_libraries(tmp_path, pending) == (["missing", "unregistered"], ["gone", "pending_covered"])
