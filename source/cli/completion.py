# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Read local example IDs for native shell completion."""

from __future__ import annotations

import argparse
import json
import shlex
import tomllib
from importlib.resources import files
from pathlib import Path

from isaacsim_cli.core.arguments import _nsys_parser, _workload_start
from isaacsim_cli.core.backend import find_checkout_root
from isaacsim_cli.core.contract import EXAMPLE_ID_PATTERN

_COMMANDS = {"run", "doctor", "build", "test", "download", "create"}


def _read_manifest(path: Path) -> dict:
    """Read advisory metadata, ignoring incomplete files during editing."""
    try:
        return tomllib.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def _source_ids(root: Path, series: bool) -> set[str]:
    """Project IDs without importing source code or validating build requirements."""
    examples = root / "source/examples"
    paths = [*examples.rglob("isaacsim.toml"), *(root / "source/benchmarks").rglob("isaacsim.toml")]
    if series:
        paths.extend((examples / "series").glob("*/series.toml"))
    paths.extend((root / "source/applications/apps").glob("*/isaacsim.toml"))
    return {
        document["id"]
        for path in paths
        if (document := _read_manifest(path)).get("published", True) is True
        and isinstance(document.get("id"), str)
        and EXAMPLE_ID_PATTERN.fullmatch(document["id"])
    }


def _catalog_ids(options: dict[str, str], command: str) -> tuple[set[str], bool]:
    """Select the same local metadata and selector cardinality as execution."""
    series = command in {"build", "test", "download"}
    source = options.get("source_root")
    destination = options.get("output", str(Path.cwd())) if command == "download" else options.get("workspace")
    if not source and command != "download" and destination is None:
        if (Path.cwd() / "workspace.json").is_file():
            destination = str(Path.cwd())
        elif (source := find_checkout_root(Path(__file__).parent)) is None and command != "doctor":
            destination = str(Path.cwd())
    root = Path(destination).expanduser() if destination is not None else None
    ids = set()
    if root is not None and (root / "workspace.json").is_file():
        manifest = json.loads((root / "workspace.json").read_text(encoding="utf-8"))
        if binding := manifest.get("source"):
            if command == "download":
                return set(), False
            source_root = Path(binding["path"])
            if binding.get("standalone") is True:
                example_id = _read_manifest(source_root / "isaacsim.toml").get("id")
                if isinstance(example_id, str) and EXAMPLE_ID_PATTERN.fullmatch(example_id):
                    ids.add(example_id)
                return ids, False
            return _source_ids(source_root, series), False
        if command != "download":
            ids = _source_ids(root, series)
        try:
            catalog = json.loads((root / "release.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return ids, command == "download"
    elif root is not None or command in {"download", "doctor"} and not source:
        catalog = json.loads(files("isaacsim_cli").joinpath("release.json").read_text(encoding="utf-8"))
    else:
        return _source_ids(Path(source).expanduser(), series), command in {"build", "test"}
    for group in ("examples", "series") if series else ("examples",):
        ids.update(
            item["id"]
            for item in catalog[group]
            if isinstance(item.get("id"), str) and EXAMPLE_ID_PATTERN.fullmatch(item["id"])
        )
    return ids, command == "download"


def _library_ids(options: dict[str, str], chosen: list[str]) -> set[str]:
    """Get unselected library IDs from the local catalog."""
    from isaacsim_cli.core.selection import available, library_id

    destination = Path(options.get("workspace", str(Path.cwd()))).expanduser()
    saved = destination / "release.json"
    path = saved if (destination / "workspace.json").is_file() else files("isaacsim_cli").joinpath("release.json")
    catalog = json.loads(path.read_text())
    return set(available(catalog["packages"])) - {library_id(item) for item in chosen}


def complete_ids(parser: argparse.ArgumentParser, arguments: list[str]) -> list[str]:
    """Return candidates for the private prefix and completed-word protocol."""
    try:
        prefix = arguments[0].removeprefix("--prefix=")
        if not arguments[0].startswith("--prefix="):
            return []
        if len(arguments) == 2 and arguments[1].startswith("--line="):
            line = arguments[1].removeprefix("--line=")
            if prefix and not line.endswith(prefix):
                return []
            words = shlex.split(line[: -len(prefix)] if prefix else line)[1:]
        elif arguments[1] == "--":
            words = arguments[2:]
        else:
            return []
        return _complete(parser, words, prefix)
    except (OSError, ValueError, KeyError, IndexError, TypeError, AttributeError):
        return []


def _complete(parser: argparse.ArgumentParser, words: list[str], prefix: str) -> list[str]:
    subparsers = next(action for action in parser._actions if isinstance(action, argparse._SubParsersAction))
    visible = {action.dest for action in subparsers._choices_actions if action.help is not argparse.SUPPRESS}
    active = parser
    command = None
    options: dict[str, str] = {}
    selected: list[str] = []
    libraries: list[str] = []
    pending = None
    literal = False
    library = False
    nsys = False
    index = 0
    while index < len(words):
        word = words[index]
        index += 1
        if pending is not None:
            options[pending.dest] = word
            pending = None
            continue
        if command == "run" and selected and not nsys:
            if _workload_start(parser, words[:index]) < index:
                return []
        if nsys:
            profiler_options = _nsys_parser(parser)._option_string_actions
            if word in profiler_options and profiler_options[word].nargs != 0:
                pending = profiler_options[word]
            elif word.startswith("--") and "=" in word:
                continue
            else:
                return []
            continue
        if not literal and word == "--":
            literal = True
            library = False
            continue
        if not literal and word.startswith("-"):
            flag, equal, value = word.partition("=")
            action = active._option_string_actions.get(flag)
            if action is None or equal and action.nargs == 0:
                return []
            library = action.dest == "lib"
            if action.nargs != 0:
                if equal:
                    options[action.dest] = value
                    if library:
                        libraries.append(value)
                        library = False  # --libs=ID takes only that one value
                elif action.nargs in ("+", "*"):
                    pending = None
                else:
                    pending = action
            else:
                options[action.dest] = "true"
            continue
        if command is None:
            if word not in visible:
                return []
            command = word
            active = subparsers.choices[word]
        elif library:
            libraries.append(word)
        elif command == "run" and word == "nsys" and not selected:
            nsys = True
        else:
            selected.append(word)
    if pending is not None:
        return sorted(choice for choice in (pending.choices or ()) if choice.startswith(prefix))
    if nsys:
        if prefix.startswith("-"):
            profiler_options = _nsys_parser(parser)._option_string_actions
            flag, equal, value = prefix.partition("=")
            if equal:
                action = profiler_options.get(flag)
                return (
                    [f"{flag}={choice}" for choice in (action.choices or ()) if choice.startswith(value)]
                    if action
                    else []
                )
            return sorted(option for option in profiler_options if option.startswith(prefix))
        selected = []
    if not literal and prefix.startswith("-"):
        flag, equal, value = prefix.partition("=")
        if equal:
            action = active._option_string_actions.get(flag)
            if action and action.dest == "lib":
                return sorted(f"{flag}={item}" for item in _library_ids(options, libraries) if item.startswith(value))
            return (
                [f"{flag}={choice}" for choice in (action.choices or ()) if choice.startswith(value)] if action else []
            )
        candidates = sorted(
            option
            for option, action in active._option_string_actions.items()
            if option.startswith(prefix) and action.help is not argparse.SUPPRESS
        )
        if command == "run" and selected:
            candidates = [
                option for option in candidates if _workload_start(parser, [*words, option]) >= len(words) + 1
            ]
        return candidates
    if command is None:
        return sorted(name for name in visible if name.startswith(prefix))
    if command == "completion":
        action = next(action for action in active._actions if action.dest == "action")
        return sorted(choice for choice in action.choices if choice.startswith(prefix)) if not selected else []
    if command == "create":
        return sorted(item for item in _library_ids(options, libraries) if item.startswith(prefix)) if library else []
    if command not in _COMMANDS or options.get("release_url") or options.get("all_examples"):
        return []
    if options.get("workspace") and options.get("source_root"):
        return []
    ids, multiple = _catalog_ids(options, command)
    if selected and command != "download" and not multiple:
        return []
    return sorted(item for item in ids.difference(selected) if item.startswith(prefix))
