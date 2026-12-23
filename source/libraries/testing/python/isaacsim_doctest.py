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

"""Run the ``>>>`` examples of a library's public docstrings, Python and nanobind alike.

A library's ``tests/python/test_docstrings.py`` defines its tests with :func:`library_tests`:

.. code-block:: python

    test_docstring_examples, test_every_docstring_example_is_collected, test_tables_name_docstring_groups = (
        isaacsim_doctest.library_tests(isaacsim.client.prims, fixtures=("context",))
    )

The first test runs each docstring group with :func:`run_group` and the pytest fixtures its examples assume, such as an
open ``context``. The second checks with :func:`check_all_examples_collected` that the groups hold exactly the
examples of the library's sources. The third checks that the suite's ``order`` and ``excluded`` tables name collected
groups or members.

A group is a module docstring, a module-level function, or a class with its own members in definition order. The
examples of one group share their namespace, so a method example uses the instance that the class example created.
The fixture names are set once, before the group's first docstring, so a class example that replaces or closes a
fixture, such as ``context``, does so for the method examples too, as it would for a reader who follows them in order.

Directives:

* ``# doctest: +NO_CHECK``: run the example, and do not compare its output. An example that shows a traceback cannot
  use it, since doctest compares the exception through the same check.
* ``# doctest: +SKIP``: do not run the example; say why in the text before it.
* ``# doctest: +OPENUSD_ONLY``: run the example only on an OpenUSD context; say why in the text before it. A suite
  that runs its groups on several backends tells :func:`run_group` whether the context is OpenUSD.
* ``# doctest: +ELLIPSIS`` and ``+NORMALIZE_WHITESPACE`` are on by default.
"""

from __future__ import annotations

import ast
import builtins
import collections
import contextlib
import doctest
import importlib
import inspect
import os
import re
import types
from collections.abc import Callable, Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

NO_CHECK = doctest.register_optionflag("NO_CHECK")
OPENUSD_ONLY = doctest.register_optionflag("OPENUSD_ONLY")
DEFAULT_FLAGS = doctest.NORMALIZE_WHITESPACE | doctest.ELLIPSIS | doctest.FAIL_FAST
SOURCE_DIR_VARIABLE = "ISAACSIM_TEST_MODULE_SOURCE_DIR"

_PARSER = doctest.DocTestParser()
# A prompt line in a source file, used to find prompts outside the docstrings that the scan reads.
_PROMPT_LINE = re.compile(r"^\s*>>>")
# The body of a nanobind raw string docstring.
_RAW_DOCSTRING = re.compile(r'R"doc\((?P<body>.*?)\)doc"', re.DOTALL)
_NANOBIND_FUNCTIONS = {"nb_func", "nb_method"}
_SOURCE_SUFFIXES = {".py", ".cpp", ".hpp", ".h"}
# Directories of a library that hold no public docstrings. Public headers hold docstrings only in nanobind helpers.
_IGNORED_DIRECTORIES = {"tests", "docs", "resources", "src", "__pycache__"}


class _Checker(doctest.OutputChecker):
    """Compare output, and accept any output of an example marked ``+NO_CHECK``."""

    def check_output(self, want: str, got: str, optionflags: int) -> bool:
        """Return whether the output matches, or the example does not check its output.

        Args:
            want: Expected output.
            got: Actual output.
            optionflags: Doctest option flags of the example.

        Returns:
            Whether the example passes.
        """
        return bool(optionflags & NO_CHECK) or super().check_output(want, got, optionflags)


@dataclass(frozen=True)
class DocstringGroup:
    """Docstrings whose examples run in one namespace.

    Attributes:
        name: Public dotted name of the module, function, or class.
        members: Public dotted name and object of each docstring with examples, in run order.
    """

    name: str
    members: tuple[tuple[str, object], ...]

    def __str__(self) -> str:
        """Return the group name, which names the group's pytest case."""
        return self.name

    def without(self, names: Iterable[str]) -> DocstringGroup:
        """Return the group without the members that a suite excludes.

        Args:
            names: Dotted member names to leave out; other names are ignored.

        Returns:
            Group with the remaining members, in the same order.
        """
        names = set(names)
        return DocstringGroup(self.name, tuple(member for member in self.members if member[0] not in names))


def _docstring(obj: object) -> str | None:
    """Return the object's own docstring, without one inherited from a base class."""
    doc = obj.__doc__ if isinstance(obj, (property, types.ModuleType)) or callable(obj) else None
    if isinstance(obj, (staticmethod, classmethod)):
        doc = obj.__func__.__doc__
    return doc if isinstance(doc, str) else None


def _carrier(obj: object) -> object:
    """Return the object that holds the docstring: a property's getter, or the function a decorator wraps."""
    if isinstance(obj, property):
        obj = obj.fget
    if isinstance(obj, (staticmethod, classmethod)):
        obj = obj.__func__
    return inspect.unwrap(obj) if callable(obj) else obj


def _is_nanobind(carrier: object) -> bool:
    """Return whether a docstring carrier is a nanobind function or class."""
    if isinstance(carrier, type):
        return type(carrier).__name__.startswith("nb_type")
    return type(carrier).__name__ in _NANOBIND_FUNCTIONS


def _docstring_key(obj: object) -> tuple[str, object]:
    """Return the key under which the completeness check counts an object's docstring once.

    A Python docstring belongs to one definition, so it is keyed by the object that carries it: an alias or a
    re-export is the same object, and a copied docstring on another definition counts again. A nanobind object cannot
    be traced to its source, and a template or helper binds one docstring on several objects, so nanobind docstrings
    are keyed by their written text: the docstring without the signature lines that nanobind generates, which differ
    by class. A function's docstring starts with its signatures, one per line; an overloaded one also says
    ``Overloaded function.`` and numbers each overload's signature.
    """
    carrier = _carrier(obj)
    if not _is_nanobind(carrier):
        return ("object", id(carrier))
    doc = _docstring(obj) or ""
    # A class or a property has its own docstring, without signature lines.
    if isinstance(obj, property) or isinstance(carrier, type):
        return ("text", doc)
    signatures, _blank, written = doc.partition("\n\n")
    generated = {"Overloaded function."} | {
        f"{number}. ``{signature}``" for number, signature in enumerate(signatures.splitlines(), start=1)
    }
    return ("text", "\n".join(line for line in written.splitlines() if line not in generated))


def _examples(doc: str | None) -> list[doctest.Example]:
    """Return the doctest examples of a docstring."""
    return _PARSER.get_examples(doc) if doc and ">>>" in doc else []


def _owned_by(obj: object, prefix: str) -> bool:
    """Return whether the object belongs to a module of the package."""
    module = getattr(obj, "__module__", None)
    return isinstance(module, str) and (module == prefix or module.startswith(prefix + "."))


def _is_public(name: str) -> bool:
    return not name.startswith("_")


def collect_groups(
    package: types.ModuleType,
    *,
    order: Mapping[str, Iterable[str]] | None = None,
) -> list[DocstringGroup]:
    """Collect the docstring groups of a package's public modules, classes, and functions.

    Modules are walked from the package through public attributes, so nanobind submodules and re-exported Python
    modules count. A module's attributes include the names of its ``__all__``, so exports that a module ``__getattr__``
    loads on first use count, and the module's own ``__getattr__`` and ``__dir__`` count as functions. An object
    reachable under several names is collected once, under the first name found in a breadth-first walk. Only objects
    defined in the package count; re-exported classes of other libraries do not.

    Args:
        package: Imported top-level module of the library, for example ``isaacsim.client.prims``.
        order: Member names, by group name, to run first in the given order, before the other members in definition
            order. The class docstring always runs first.

    Returns:
        Groups with at least one example, sorted by name.

    Raises:
        ValueError: An ``order`` entry names a group or member that has no examples, a group that is not a class, or a
            member twice.
    """
    prefix = package.__name__
    order = dict(order or {})
    seen: set[int] = set()
    groups: list[DocstringGroup] = []
    modules = collections.deque([(prefix, package)])
    while modules:
        module_name, module = modules.popleft()
        if id(module) in seen:
            continue
        seen.add(id(module))
        if _examples(_docstring(module)):
            if module_name in order:
                raise ValueError(f"order applies to class groups only, not to {module_name}")
            groups.append(DocstringGroup(module_name, ((module_name, module),)))
        for name, value in _module_attributes(module):
            if not (_is_public(name) or name in _MODULE_FUNCTIONS) or id(value) in seen:
                continue
            qualified = f"{module_name}.{name}"
            if isinstance(value, types.ModuleType):
                if value.__name__ == prefix or value.__name__.startswith(prefix + "."):
                    modules.append((qualified, value))
                continue
            if not _owned_by(value, prefix):
                continue
            seen.add(id(value))
            if inspect.isclass(value):
                members = [(qualified, value)] if _examples(_docstring(value)) else []
                for member_name, member in vars(value).items():
                    if (_is_public(member_name) or member_name == "__init__") and _examples(_docstring(member)):
                        members.append((f"{qualified}.{member_name}", member))
                if members:
                    groups.append(DocstringGroup(qualified, tuple(_ordered(qualified, members, order))))
            elif callable(value) and _examples(_docstring(value)):
                if qualified in order:
                    raise ValueError(f"order applies to class groups only, not to {qualified}")
                groups.append(DocstringGroup(qualified, ((qualified, value),)))
    if order:
        raise ValueError(f"order names groups without examples: {sorted(order)}")
    return sorted(groups, key=lambda group: group.name)


# Module functions that PEP 562 makes part of a module's interface.
_MODULE_FUNCTIONS = {"__getattr__", "__dir__"}


def _module_attributes(module: types.ModuleType) -> list[tuple[str, object]]:
    """Return a module's attributes and the names of its ``__all__``, sorted by name.

    Args:
        module: Module to read.

    Returns:
        Name and value of each attribute.

    Raises:
        ImportError: A name of ``__all__`` is neither an attribute nor an importable submodule of the module.
    """
    attributes = dict(vars(module))
    for name in getattr(module, "__all__", ()):
        if name in attributes:
            continue
        try:
            try:
                attributes[name] = getattr(module, name)
            except AttributeError:
                # ``from module import *`` imports a submodule that ``__all__`` lists; do the same.
                attributes[name] = importlib.import_module(f"{module.__name__}.{name}")
        except ImportError as error:
            raise ImportError(f"{module.__name__}.__all__ lists {name!r}, which cannot be imported: {error}") from error
    return sorted(attributes.items())


def _ordered(
    group: str, members: list[tuple[str, object]], order: dict[str, Iterable[str]]
) -> list[tuple[str, object]]:
    """Move the members that ``order`` names for the group to the front, after the class docstring.

    Args:
        group: Group name.
        members: Members in definition order, the class itself first when it has examples.
        order: Members to run first by group name; the group's entry is removed.

    Returns:
        Members in run order.

    Raises:
        ValueError: ``order`` names a member without examples, or a member twice.
    """
    first = [f"{group}.{name}" for name in order.pop(group, ())]
    if len(set(first)) != len(first):
        raise ValueError(f"order names a member twice: {first}")
    by_name = dict(members)
    unknown = [name for name in first if name not in by_name]
    if unknown:
        raise ValueError(f"order names members without examples: {unknown}")
    head = [members[0]] if members[0][0] == group else []
    rest = [member for member in members if member[0] not in first and member not in head]
    return head + [(name, by_name[name]) for name in first] + rest


def run_group(
    group: DocstringGroup,
    fixtures: Mapping[str, object] | None = None,
    *,
    openusd: bool = True,
    flags: int = DEFAULT_FLAGS,
) -> None:
    """Run the examples of a group's docstrings in one namespace.

    Args:
        group: Group from :func:`collect_groups`.
        fixtures: Names the examples use without defining them, set once before the group's first docstring.
        openusd: Whether the fixtures use an OpenUSD context. When not, examples marked ``+OPENUSD_ONLY`` do not run.
        flags: Doctest option flags for every example.

    Raises:
        AssertionError: An example raised an unexpected exception or printed unexpected output, or marks ``+NO_CHECK``
            an example that shows a traceback. The message holds the doctest report of the first failing docstring.
    """
    namespace: dict[str, object] = {"__name__": "__main__", **(fixtures or {})}
    runner = doctest.DocTestRunner(checker=_Checker(), optionflags=flags)
    with _quiet_warp(), _fresh_last_value():
        for name, obj in group.members:
            filename, lineno = _location(obj)
            test = _PARSER.get_doctest(_docstring(obj), namespace, name, filename, lineno)
            # DocTest copies its globals; the group's docstrings share one namespace.
            test.globs = namespace
            for example in test.examples:
                if not openusd and example.options.get(OPENUSD_ONLY):
                    example.options[doctest.SKIP] = True
                if example.options.get(NO_CHECK) and example.exc_msg is not None:
                    raise AssertionError(
                        f"Docstring example of {name} shows a traceback and marks +NO_CHECK, which would accept any "
                        f"exception:\n{example.source}"
                    )
            report: list[str] = []
            result = runner.run(test, out=report.append, clear_globs=False)
            if result.failed:
                raise AssertionError(f"Docstring example of {name} failed:\n{''.join(report)}")


@contextlib.contextmanager
def _fresh_last_value() -> Iterator[None]:
    """Start a group without the last displayed value, ``_``, that the previous group left, and restore it after."""
    missing = object()
    saved = builtins.__dict__.pop("_", missing)
    try:
        yield
    finally:
        builtins.__dict__.pop("_", None)
        if saved is not missing:
            builtins._ = saved


@contextlib.contextmanager
def _quiet_warp() -> Iterator[None]:
    """Keep Warp's informational messages out of the examples' output while they run.

    Warp prints its banner when it initializes and a line for each kernel module it loads, at its information level.
    The level is restored afterwards, since the library's other tests share the process.
    """
    try:
        import warp
    except ImportError:
        yield
        return
    level = warp.config.log_level
    warp.config.log_level = max(level, warp.LOG_WARNING)
    try:
        yield
    finally:
        warp.config.log_level = level


def _location(obj: object) -> tuple[str | None, int | None]:
    """Return the source file and the line before the docstring of a Python object, if known."""
    target = obj.fget if isinstance(obj, property) else obj
    target = getattr(target, "__func__", target)
    try:
        _, lineno = inspect.getsourcelines(target)
        return inspect.getsourcefile(target), lineno
    except (OSError, TypeError):
        return None, None


def check_group_names(groups: Iterable[DocstringGroup], names: Iterable[str]) -> None:
    """Check that each name of a suite's table, such as its exclusions, names a collected group or member.

    Args:
        groups: Groups from :func:`collect_groups`.
        names: Dotted group or member names.

    Raises:
        AssertionError: Some names are neither collected groups nor members with examples, for example after a rename
            or once the examples are gone.
    """
    known = set()
    for group in groups:
        known.add(group.name)
        known.update(name for name, _ in group.members)
    unknown = sorted(set(names) - known)
    if unknown:
        raise AssertionError(f"Names that are not docstring groups or members: {unknown}")


def source_dir() -> Path:
    """Return the library source directory that CTest names in ``ISAACSIM_TEST_MODULE_SOURCE_DIR``.

    Returns:
        Source directory of the library whose suite runs.

    Raises:
        RuntimeError: The variable is not set or does not name a directory.
    """
    value = os.environ.get(SOURCE_DIR_VARIABLE, "")
    if not value or not Path(value).is_dir():
        raise RuntimeError(f"{SOURCE_DIR_VARIABLE} must name the library source directory, got {value!r}")
    return Path(value)


def libraries_root(directory: Path) -> Path:
    """Return the ``source/libraries`` directory that holds a library source directory.

    Args:
        directory: Library source directory.

    Returns:
        The nearest ancestor that holds ``testing/python/isaacsim_doctest.py``.

    Raises:
        RuntimeError: No ancestor holds the runner.
    """
    for parent in directory.resolve().parents:
        if (parent / "testing" / "python" / "isaacsim_doctest.py").is_file():
            return parent
    raise RuntimeError(f"{directory} is not under source/libraries")


# One example as both sides parse it: code, expected output, and directives.
ExampleKey = tuple[str, str, tuple[tuple[int, bool], ...]]


@dataclass(frozen=True)
class SourceDocstring:
    """A docstring with examples in a library source file.

    Attributes:
        location: File and line of the docstring.
        examples: Its examples, as :func:`example_keys` gives them.
    """

    location: str
    examples: tuple[ExampleKey, ...]


def example_keys(doc: str | None) -> tuple[ExampleKey, ...]:
    """Return the examples of a docstring in the form that source and collected docstrings are compared.

    Both sides go through the same doctest parser, so continuation lines, expected output and directives count, and
    prompts that doctest drops, such as comment-only prompts, are dropped on both sides.

    Args:
        doc: Docstring text.

    Returns:
        Code, expected output and directives of each example, in order.
    """
    return tuple((example.source, example.want, tuple(sorted(example.options.items()))) for example in _examples(doc))


def _library_files(directory: Path) -> Iterator[Path]:
    """Yield the source files of a library that can hold public docstrings."""
    for path in sorted(directory.rglob("*")):
        parents = path.relative_to(directory).parts[:-1]
        if path.suffix not in _SOURCE_SUFFIXES or _IGNORED_DIRECTORIES.intersection(parents):
            continue
        if "include" in parents and "nanobind" not in parents:
            continue
        if any(
            (directory.joinpath(*parents[:depth]) / "CHANGELOG.md").is_file() for depth in range(1, len(parents) + 1)
        ):
            continue
        yield path


def _file_docstrings(path: Path, text: str) -> list[tuple[int, int, str]]:
    """Return the first line, last line and text of each docstring in a Python or C++ source file."""
    if path.suffix == ".py":
        found = []
        for node in ast.walk(ast.parse(text, filename=str(path))):
            if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)) and node.body:
                first = node.body[0]
                if (
                    isinstance(first, ast.Expr)
                    and isinstance(first.value, ast.Constant)
                    and isinstance(first.value.value, str)
                ):
                    found.append((first.lineno, first.end_lineno, first.value.value))
        return found
    return [
        (text.count("\n", 0, match.start()) + 1, text.count("\n", 0, match.end()) + 1, match["body"])
        for match in _RAW_DOCSTRING.finditer(text)
    ]


def source_docstrings(directory: Path) -> list[SourceDocstring]:
    """Return the docstrings with examples in a library's Python and binding sources.

    Python docstrings are read from the syntax tree, and nanobind docstrings from their ``R"doc(...)doc"`` raw strings.
    Tests, docs, resources, and native implementation sources are not read, nor public headers outside ``nanobind``
    directories, whose binding helpers hold docstrings. A subdirectory with its own ``CHANGELOG.md`` is another library
    and is not read either.

    Args:
        directory: Library source directory.

    Returns:
        Docstrings with at least one example, in file and line order.

    Raises:
        NotADirectoryError: ``directory`` is not a directory.
        AssertionError: A ``>>>`` line is outside every docstring that the scan reads, so no test could collect it.
    """
    if not directory.is_dir():
        raise NotADirectoryError(f"Docstring source directory does not exist: {directory}")
    docstrings = []
    stray = []
    for path in _library_files(directory):
        text = path.read_text(encoding="utf-8")
        if ">>>" not in text:
            continue
        found = _file_docstrings(path, text)
        covered = set()
        for first, last, doc in found:
            covered.update(range(first, last + 1))
            examples = example_keys(doc)
            if examples:
                docstrings.append(SourceDocstring(f"{path}:{first}", examples))
        stray.extend(
            f"{path}:{number}"
            for number, line in enumerate(text.splitlines(), start=1)
            if _PROMPT_LINE.match(line) and number not in covered
        )
    if stray:
        raise AssertionError("Prompt lines outside any docstring that the scan reads:\n  " + "\n  ".join(stray))
    return docstrings


def check_all_examples_collected(groups: Iterable[DocstringGroup], *directories: Path) -> None:
    """Check that the groups hold exactly the docstring examples of the given source directories.

    Each distinct collected docstring counts once, however many objects carry it: an alias, a template that binds one
    docstring on several classes, or a shared binding helper. A Python docstring is the docstring of one definition,
    so two definitions with copied docstrings count twice. Nanobind docstrings are compared by their text without the
    signature lines that nanobind adds, so two nanobind docstrings with the same text count once; give each its own
    text. A collected docstring's examples must consist of whole source docstrings, one or more in order, since
    nanobind joins the docstrings of an overloaded function. Each source docstring must be used once. So a docstring
    that the walk cannot reach, for example on a private module or a class of an unimported submodule, is missing, and
    a collected docstring whose source is in a directory the suite does not name is extra.

    Args:
        groups: Groups from :func:`collect_groups`.
        *directories: Source directories whose examples the groups run; :func:`source_dir` when none are given.

    Raises:
        AssertionError: Some source docstrings are not collected, or some collected docstrings are in no scanned source.
        NotADirectoryError: A directory does not exist.
    """
    sources: list[SourceDocstring] = []
    for directory in directories or (source_dir(),):
        sources.extend(source_docstrings(Path(directory)))
    unused: dict[ExampleKey, list[SourceDocstring]] = collections.defaultdict(list)
    for source in sources:
        unused[source.examples[0]].append(source)
    # An alias counts once, and so do the objects that a binding template gives one docstring; see _docstring_key.
    collected: dict[tuple[str, object], tuple[str, tuple[ExampleKey, ...]]] = {}
    for group in groups:
        for name, obj in group.members:
            collected.setdefault(_docstring_key(obj), (name, example_keys(_docstring(obj))))
    extra = []
    for name, examples in collected.values():
        position = 0
        while position < len(examples):
            candidates = [
                source
                for source in unused.get(examples[position], [])
                if examples[position : position + len(source.examples)] == source.examples
            ]
            if not candidates:
                extra.append(f"{name}: {examples[position][0].strip()}")
                break
            source = max(candidates, key=lambda candidate: len(candidate.examples))
            unused[examples[position]].remove(source)
            position += len(source.examples)
    missing = [f"{source.location}: {source.examples[0][0].strip()}" for left in unused.values() for source in left]
    problems = []
    if missing:
        problems.append("Source docstrings with examples that no test collects:\n  " + "\n  ".join(sorted(missing)))
    if extra:
        problems.append(
            "Collected docstrings whose examples are in no scanned source; name the source directory:\n  "
            + "\n  ".join(sorted(extra))
        )
    if problems:
        raise AssertionError("\n".join(problems))


def _mentions_names(group: DocstringGroup, names: Iterable[str]) -> bool:
    """Return whether any example of a group mentions one of the names.

    An example that cannot be parsed counts as a mention. A group that assigns a name before it reads it still
    mentions it; it then gets the fixture it does not need, which costs one extra run, and never misses one.

    Args:
        group: Group from :func:`collect_groups`.
        names: Names to look for, such as the suite's fixtures.

    Returns:
        Whether an example of the group uses one of the names as a variable.
    """
    names = set(names)
    for _name, obj in group.members:
        for example in _examples(_docstring(obj)):
            try:
                tree = ast.parse(example.source)
            except SyntaxError:
                return True
            if any(isinstance(node, ast.Name) and node.id in names for node in ast.walk(tree)):
                return True
    return False


def library_tests(
    package: types.ModuleType,
    *,
    fixtures: Sequence[str] = (),
    directories: Sequence[str] = (),
    order: Mapping[str, Iterable[str]] | None = None,
    excluded: Mapping[str, str] | None = None,
    backends: Sequence[object] = (),
    is_openusd: Callable[[object], bool] | None = None,
    openusd_only: Mapping[str, str] | None = None,
) -> tuple[Callable[..., None], Callable[[], None], Callable[[], None]]:
    """Define a library's docstring tests.

    Assign the result to ``test_docstring_examples``, ``test_every_docstring_example_is_collected`` and
    ``test_tables_name_docstring_groups`` in the library's ``tests/python/test_docstrings.py``.

    A group whose examples mention a fixture name uses the fixtures: it runs once per backend, and its test requests
    the fixtures after the ``excluded`` and ``openusd_only`` checks. Any other group runs once, without fixtures. On a
    backend that is not OpenUSD, a group in ``openusd_only`` still runs: its test is an expected failure while the
    group fails, and fails once the group passes, so a stale entry does not hide a passing case.

    Args:
        package: Imported top-level module of the library.
        fixtures: Names of pytest fixtures that the examples use without defining them, such as ``context``.
        directories: Other source directories whose examples the groups hold, relative to ``source/libraries``, such
            as the nanobind helpers of another library that the library's classes bind.
        order: Members to run first, by class group name; see :func:`collect_groups`.
        excluded: Groups or members that the suite does not run, by dotted name, with the reason. They still count as
            collected.
        backends: Values of the ``backend`` argument that the fixtures may take, such as
            ``isaacsim.context.usd.Backend`` members; each group that uses the fixtures runs once per backend. Without
            backends, it runs once and its fixtures take no ``backend`` argument.
        is_openusd: Whether a backend is OpenUSD. Without it, every backend counts as OpenUSD.
        openusd_only: Groups that pass on an OpenUSD backend only, by dotted group name, with the reason. An entry
            covers every failure of the group on another backend, not only the documented one, so keep such groups
            small, or mark the one example ``+OPENUSD_ONLY`` instead.

    Returns:
        The test that runs each group, the completeness test, and the test of the tables.
    """
    import pytest

    groups = collect_groups(package, order=order)
    excluded = dict(excluded or {})
    order = dict(order or {})
    openusd_only = dict(openusd_only or {})
    users = {group.name for group in groups if fixtures and _mentions_names(group, fixtures)}
    cases = []
    for group in groups:
        for backend in backends if group.name in users and backends else (None,):
            label = str(group) if backend is None else f"{getattr(backend, 'name', backend)}-{group}"
            cases.append(pytest.param(group, backend, id=label))

    @pytest.mark.parametrize(("group", "backend"), cases)
    def test_docstring_examples(group: DocstringGroup, backend: object, request: pytest.FixtureRequest) -> None:
        """Each group's examples run and print what they show.

        Args:
            group: Group to run.
            backend: Backend of the fixtures, or None for a group that runs once.
            request: Request that supplies the fixtures.

        Raises:
            AssertionError: An example failed, including one of an ``openusd_only`` group under ``--runxfail``.
        """
        if group.name in excluded:
            pytest.skip(excluded[group.name])
        openusd = backend is None or is_openusd is None or is_openusd(backend)
        values = {name: request.getfixturevalue(name) for name in fixtures} if group.name in users else {}
        if openusd or group.name not in openusd_only:
            run_group(group.without(excluded), values, openusd=openusd)
            return
        try:
            run_group(group.without(excluded), values, openusd=openusd)
        except AssertionError:
            pytest.xfail(openusd_only[group.name])
            # With --runxfail, pytest.xfail returns; report the failure itself.
            raise
        pytest.fail(f"{group.name} passes on {getattr(backend, 'name', backend)}; remove its openusd_only entry.")

    def test_every_docstring_example_is_collected() -> None:
        """The groups hold exactly the docstring examples of the library's sources and the named directories."""
        source = source_dir()
        root = libraries_root(source)
        check_all_examples_collected(groups, source, *(root / directory for directory in directories))

    def test_tables_name_docstring_groups() -> None:
        """Each table entry names a collected group or member; each ``openusd_only`` entry a group run per backend.

        Raises:
            AssertionError: An ``openusd_only`` entry names no group that runs once per backend.
        """
        check_group_names(groups, [*excluded, *order])
        per_backend = users if backends else set()
        wrong = sorted(set(openusd_only) - per_backend)
        if wrong:
            raise AssertionError(f"openusd_only names that are not groups run once per backend: {wrong}")

    return test_docstring_examples, test_every_docstring_example_is_collected, test_tables_name_docstring_groups
