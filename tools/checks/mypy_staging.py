# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Stage standalone-library Python packages under their import names for mypy.

Library sources keep each package in ``<library>/python``, while installed code imports it as
``isaacsim.<group>.<name>`` with compiled bindings beside it. Checking the source tree directly
gives mypy the wrong module names, so this module mirrors the packages into their import layout
and overlays binding stubs from any configured build.
"""

from __future__ import annotations

import configparser
import os
import re
import shutil
import tomllib
from dataclasses import dataclass
from pathlib import Path

from repo_helpers import LIBRARIES_DIR, REPO_ROOT

STAGING_DIR = REPO_ROOT / "_build" / "lint" / "mypy"
_STAGED_SUFFIXES = {".py", ".pyi"}
_MODULE_CALL = re.compile(r"\bisaacsim_add_(?:compat_python_|python_)?module\s*\(([^)]*)\)")
_IMPORT_NAME = re.compile(r"\bIMPORT_NAME\s+([A-Za-z_][\w.]*)")
_NAME = re.compile(r"\bNAME\s+([A-Za-z_][\w.]*)")
_CMAKE_COMMENT = re.compile(r"#.*$", re.MULTILINE)
_IDENTIFIER = re.compile(r"^[A-Za-z_]\w*$")


@dataclass(frozen=True)
class LibraryPackage:
    """A library Python package and the name it is imported under.

    Args:
        source: The library's ``python`` directory.
        import_name: Dotted import name of the package.
    """

    source: Path
    import_name: str

    @property
    def import_path(self) -> Path:
        """Relative directory of the package in an import layout."""
        return Path(*self.import_name.split("."))


@dataclass
class StagedTree:
    """Library packages mirrored into their import layout.

    Args:
        root: Base directory containing the staged packages.
        config: Generated mypy configuration for the staged tree.
        sources: Source file for each staged file, keyed by POSIX path relative to ``root``.
    """

    root: Path
    config: Path
    sources: dict[str, Path]

    def remap(self, line: str, base: Path) -> str:
        """Replace a staged path at the start of a diagnostic with its source path.

        Args:
            line: Diagnostic line in ``path:line: ...`` form, with a path relative to ``root``.
            base: Directory that reported source paths are made relative to.

        Returns:
            The line with its path rewritten, or unchanged when the path was not staged.
        """
        path, separator, rest = line.partition(":")
        source = self.sources.get(Path(path.strip()).as_posix()) if separator else None
        if source is None:
            return line
        indent = line[: len(line) - len(line.lstrip())]
        try:
            shown = source.relative_to(base)
        except ValueError:
            shown = source
        return f"{indent}{shown.as_posix()}:{rest}"


def import_name_for(python_dir: Path, libraries_root: Path = LIBRARIES_DIR) -> str | None:
    """Determine the import name of a library ``python`` directory.

    Args:
        python_dir: A library's ``python`` directory.
        libraries_root: Root of the standalone library sources.

    Returns:
        The ``IMPORT_NAME`` or ``NAME`` declared by the library's CMake module call, else the
        library path joined with dots, or None when the directory is not a valid library package.
    """
    library = python_dir.parent
    cmake = library / "CMakeLists.txt"
    if not cmake.is_file() or not (python_dir / "__init__.py").is_file():
        return None
    calls = _MODULE_CALL.findall(_CMAKE_COMMENT.sub("", cmake.read_text(encoding="utf-8")))
    for pattern in (_IMPORT_NAME, _NAME):
        for arguments in calls:
            declared = pattern.search(arguments)
            if declared:
                return declared.group(1)
    parts = library.relative_to(libraries_root).parts
    return ".".join(parts) if parts and all(_IDENTIFIER.match(part) for part in parts) else None


def _schema_packages(libraries_root: Path) -> list[LibraryPackage]:
    """Find USD schema packages, whose group directories are import roots.

    Each ``isaacsim_usd_schemas/<group>`` directory holds packages in their import layout, such as
    ``robot/usd/schema/isaac`` for ``usd.schema.isaac``.

    Args:
        libraries_root: Root of the standalone library sources.

    Returns:
        Top-level schema packages.
    """
    packages = []
    for group in sorted(path for path in (libraries_root / "isaacsim_usd_schemas").glob("*") if path.is_dir()):
        for init in sorted(group.rglob("__init__.py")):
            package = init.parent
            parts = package.relative_to(group).parts
            if "tests" in parts or (package.parent / "__init__.py").is_file():
                continue
            if all(_IDENTIFIER.match(part) for part in parts):
                packages.append(LibraryPackage(package.resolve(), ".".join(parts)))
    return packages


def discover_packages(libraries_root: Path | None = None) -> list[LibraryPackage]:
    """Find every library and USD schema Python package under the library root.

    Args:
        libraries_root: Root of the standalone library sources; defaults to ``LIBRARIES_DIR``.

    Returns:
        Library packages sorted by source directory, followed by schema packages.
    """
    libraries_root = LIBRARIES_DIR if libraries_root is None else libraries_root
    packages = []
    for init in sorted(libraries_root.rglob("python/__init__.py")):
        python_dir = init.parent
        parts = python_dir.relative_to(libraries_root).parts
        if any(part.startswith((".", "_")) or part in ("tests", "bindings") for part in parts):
            continue
        name = import_name_for(python_dir, libraries_root)
        if name:
            packages.append(LibraryPackage(python_dir.resolve(), name))
    return packages + _schema_packages(libraries_root)


def default_stub_roots(repo_root: Path = REPO_ROOT) -> list[Path]:
    """List configured build Python trees that may hold binding stubs.

    Args:
        repo_root: Repository root containing ``_build``.

    Returns:
        Existing ``_build/isaacsim-libraries-*/python`` directories, sorted by path.
    """
    return sorted(path for path in (repo_root / "_build").glob("isaacsim-libraries-*/python") if path.is_dir())


def _stub_files(directory: Path) -> list[Path]:
    """List the Python and stub files below a directory, ignoring caches.

    Args:
        directory: Directory to search.

    Returns:
        Matching files.
    """
    return [
        file
        for file in directory.rglob("*")
        if file.is_file() and file.suffix in _STAGED_SUFFIXES and "__pycache__" not in file.parts
    ]


def newest_bindings(import_path: Path, stub_roots: list[Path]) -> Path | None:
    """Choose the most recently generated binding stubs for a package.

    Args:
        import_path: Package directory in import layout.
        stub_roots: Build Python trees to search.

    Returns:
        The ``bindings`` directory whose newest stub was written last, or None when no build has
        stubs for the package.
    """
    newest: tuple[float, Path] | None = None
    for stub_root in stub_roots:
        bindings = stub_root / import_path / "bindings"
        stubs = [file for file in _stub_files(bindings) if file.suffix == ".pyi"] if bindings.is_dir() else []
        if stubs:
            written = max(file.stat().st_mtime for file in stubs)
            if newest is None or written > newest[0]:
                newest = (written, bindings)
    return newest[1] if newest else None


def _ini_value(value: object) -> str:
    """Render a TOML configuration value in mypy's INI syntax.

    Args:
        value: Value parsed from TOML.

    Returns:
        The INI form, with lists joined by commas.
    """
    if isinstance(value, bool):
        return str(value)
    if isinstance(value, list):
        return ",".join(_ini_value(item) for item in value)
    return str(value)


def _join_patterns(patterns: list[str]) -> str:
    """Combine regular expressions into one, as INI ``exclude`` accepts a single pattern.

    Args:
        patterns: Non-empty patterns from a TOML ``exclude`` list.

    Returns:
        A pattern matching whatever any of the patterns matches.
    """
    groups = []
    for pattern in patterns:
        # Global inline flags are only valid at the start of a pattern, so scope them to the group.
        flags = re.match(r"\(\?([aiLmsux]+)\)", pattern)
        if not flags:
            groups.append(f"(?:{pattern})")
            continue
        # A verbose pattern may end in a comment, which would swallow a closing parenthesis.
        close = "\n)" if "x" in flags.group(1) else ")"
        groups.append(f"(?{flags.group(1)}:{pattern[flags.end():]}{close}")
    return "|".join(groups)


def _read_toml(config_file: Path, parser: configparser.RawConfigParser) -> None:
    """Translate the ``[tool.mypy]`` table of a TOML file into INI sections.

    Args:
        config_file: TOML configuration file.
        parser: Parser that receives ``[mypy]`` and ``[mypy-<module>]`` sections.

    Raises:
        ValueError: The configuration is malformed.
    """
    with config_file.open("rb") as stream:
        settings = tomllib.load(stream).get("tool", {}).get("mypy")
    if settings is None:
        return
    settings = dict(settings)
    overrides = settings.pop("overrides", [])
    parser.add_section("mypy")
    for key, value in settings.items():
        if isinstance(value, dict):
            continue
        if key == "exclude":
            # An empty INI exclude matches every path, while an empty TOML one excludes nothing.
            patterns = [item for item in ([value] if isinstance(value, str) else value) if item.strip()]
            if patterns:
                parser.set("mypy", key, _join_patterns(patterns))
            continue
        parser.set("mypy", key, _ini_value(value))
    if not isinstance(overrides, list):
        raise ValueError("tool.mypy.overrides must be an array of tables")
    for override in overrides:
        override = dict(override)
        modules = override.pop("module", None)
        if isinstance(modules, str):
            modules = [modules]
        if not isinstance(modules, list) or not modules or not all(isinstance(module, str) for module in modules):
            raise ValueError("every tool.mypy.overrides entry needs a module name or list of names")
        for module in modules:
            section = f"mypy-{module}"
            if not parser.has_section(section):
                parser.add_section(section)
            for key, value in override.items():
                rendered = _ini_value(value)
                if parser.get(section, key, fallback=rendered) != rendered:
                    raise ValueError(f"conflicting {key} values for module {module} in tool.mypy.overrides")
                parser.set(section, key, rendered)


def read_config(config_file: Path | None) -> configparser.RawConfigParser:
    """Read a mypy configuration in INI form, translating ``pyproject.toml`` settings.

    Args:
        config_file: An INI-style mypy configuration or a TOML file with a ``[tool.mypy]`` table.

    Returns:
        The settings, with ``[mypy]`` for global options and ``[mypy-<module>]`` for overrides.

    Raises:
        ValueError: The configuration is malformed.
    """
    parser = configparser.RawConfigParser()
    if not config_file or not config_file.is_file():
        return parser
    try:
        if config_file.suffix == ".toml":
            _read_toml(config_file, parser)
        else:
            parser.read(config_file, encoding="utf-8")
    except (configparser.Error, tomllib.TOMLDecodeError, TypeError, ValueError) as error:
        raise ValueError(f"Invalid mypy configuration {config_file}: {error}") from error
    return parser


def _resolve_path(value: str, config_dir: Path, working_dir: Path) -> Path:
    """Resolve a configured path the way mypy would for the original configuration.

    Args:
        value: Path as written in the configuration.
        config_dir: Directory of the original configuration, which ``$MYPY_CONFIG_FILE_DIR`` names.
        working_dir: Directory mypy would have run in, which relative paths are based on.

    Returns:
        The absolute path.
    """
    variables = {**os.environ, "MYPY_CONFIG_FILE_DIR": str(config_dir)}

    def substitute(match: re.Match[str]) -> str:
        """Look up a matched variable reference.

        Args:
            match: A ``$NAME`` or ``${NAME}`` reference.

        Returns:
            The variable's value, or the reference itself when the variable is unset.
        """
        return variables.get(match.group(1) or match.group(2), match.group(0))

    # Match mypy, which expands the user directory first and then variables.
    expanded = re.sub(r"\$(?:(\w+)|\{([^}]*)\})", substitute, os.path.expanduser(value))
    return working_dir / expanded


def _relative_to_config(path: Path, config_dir: Path) -> str:
    """Express a path relative to the generated configuration, keeping drive letters out.

    Args:
        path: Absolute path.
        config_dir: Directory of the generated configuration.

    Returns:
        A ``$MYPY_CONFIG_FILE_DIR`` path, or the absolute path when no relative form exists.
    """
    try:
        return f"$MYPY_CONFIG_FILE_DIR/{Path(os.path.relpath(path, config_dir)).as_posix()}"
    except ValueError:
        # Paths on different Windows drives have no relative form.
        return path.as_posix()


def _write_config(
    base_config: Path | None, destination: Path, root: Path, stubbed: list[str], working_dir: Path
) -> Path:
    """Write a mypy configuration that resolves imports from the staged tree.

    Paths inherited from the base configuration are resolved against their original location, so
    moving the configuration does not change what they refer to.

    Args:
        base_config: Repository mypy configuration to extend, if any.
        destination: Path of the generated configuration.
        root: Staged package root.
        stubbed: Import names of packages that received generated binding stubs.
        working_dir: Directory mypy would run in with the base configuration.

    Returns:
        The generated configuration path.
    """
    parser = read_config(base_config)
    if not parser.has_section("mypy"):
        parser.add_section("mypy")
    config_dir = (base_config.parent if base_config else working_dir).resolve()
    generated_dir = destination.parent.resolve()
    # mypy splits mypy_path on ":" and ",", so refer to every entry relative to this file, which
    # keeps Windows drive letters out of the value.
    entries = [entry.strip() for entry in re.split("[,:]", parser.get("mypy", "mypy_path", fallback=""))]
    paths = [root.resolve()] + [_resolve_path(entry, config_dir, working_dir) for entry in entries if entry]
    parser.set("mypy", "mypy_path", ",".join(_relative_to_config(path, generated_dir) for path in paths))
    if parser.has_option("mypy", "custom_typeshed_dir"):
        typeshed = _resolve_path(parser.get("mypy", "custom_typeshed_dir").strip(), config_dir, working_dir)
        parser.set("mypy", "custom_typeshed_dir", str(typeshed))
    if parser.has_option("mypy", "plugins"):
        # mypy loads plugin files relative to the configuration, and plugin modules by name.
        plugins = []
        for plugin in (entry.strip() for entry in parser.get("mypy", "plugins").split(",")):
            path, colon, function = plugin.rpartition(":") if ":" in Path(plugin).name else (plugin, "", "")
            if path.endswith(".py"):
                plugin = f"{config_dir / path}{colon}{function}"
            if plugin:
                plugins.append(plugin)
        parser.set("mypy", "plugins", ",".join(plugins))
    parser.set("mypy", "cache_dir", "$MYPY_CONFIG_FILE_DIR/.mypy_cache")
    parser.set("mypy", "explicit_package_bases", "True")
    # Binding stubs are generated. mypy always reports errors in followed stubs, so silence them
    # explicitly while still using them to resolve imports.
    for name in stubbed:
        section = f"mypy-{name}.bindings.*"
        if not parser.has_section(section):
            parser.add_section(section)
        parser.set(section, "ignore_errors", "True")
    with destination.open("w", encoding="utf-8") as stream:
        parser.write(stream)
    return destination


def _sync(files: dict[Path, Path], root: Path) -> None:
    """Make a directory contain exactly the given files, copying only changed ones.

    Unchanged files keep their timestamps so mypy's incremental cache stays valid, and other
    processes reading the tree never see it removed wholesale.

    Args:
        files: Source file for each destination path below ``root``.
        root: Directory to update.
    """
    root.mkdir(parents=True, exist_ok=True)
    for existing in sorted(root.rglob("*"), reverse=True):
        if existing.is_file() and existing not in files:
            existing.unlink()
        elif existing.is_dir() and not any(existing.iterdir()):
            existing.rmdir()
    for staged, source in files.items():
        status = source.stat()
        if staged.is_file():
            current = staged.stat()
            if current.st_size == status.st_size and current.st_mtime == status.st_mtime:
                continue
        staged.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, staged)


def stage(
    packages: list[LibraryPackage],
    base_config: Path | None,
    destination: Path | None = None,
    stub_roots: list[Path] | None = None,
    working_dir: Path | None = None,
) -> StagedTree:
    """Mirror library packages into their import layout with binding stubs.

    Args:
        packages: Packages to stage.
        base_config: Repository mypy configuration to extend.
        destination: Directory that receives the staged tree and mypy cache; defaults to
            ``STAGING_DIR``.
        stub_roots: Build Python trees to take binding stubs from; defaults to every configured build.
        working_dir: Directory mypy would run in with the base configuration, which its relative
            paths are based on; defaults to the current directory.

    Returns:
        The staged tree.

    Raises:
        ValueError: Two packages share an import name, or the base configuration is malformed.
    """
    destination = STAGING_DIR if destination is None else destination
    stub_roots = default_stub_roots() if stub_roots is None else stub_roots
    root = destination / "packages"
    files: dict[Path, Path] = {}
    sources: dict[str, Path] = {}
    seen: dict[str, Path] = {}
    stubbed: list[str] = []
    for package in packages:
        if package.import_name in seen:
            raise ValueError(
                f"Import name {package.import_name} is used by {seen[package.import_name]} and {package.source}"
            )
        seen[package.import_name] = package.source
        target = root / package.import_path
        for file in sorted(package.source.rglob("*")):
            if not file.is_file() or "__pycache__" in file.parts:
                continue
            if file.suffix not in _STAGED_SUFFIXES and file.name != "py.typed":
                continue
            relative = file.relative_to(package.source)
            files[target / relative] = file
            sources[(package.import_path / relative).as_posix()] = file.resolve()
        bindings = None if (package.source / "bindings").exists() else newest_bindings(package.import_path, stub_roots)
        if bindings:
            for file in _stub_files(bindings):
                files[target / "bindings" / file.relative_to(bindings)] = file
            stubbed.append(package.import_name)
    _sync(files, root)
    working_dir = Path.cwd() if working_dir is None else working_dir
    config = _write_config(base_config, destination / "mypy.ini", root, stubbed, working_dir)
    return StagedTree(root=root, config=config, sources=sources)
