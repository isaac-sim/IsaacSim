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

"""Shared field checks, ``asset_path`` resolution, and search paths for teleop definitions.

Floating-gripper and arm definitions name their asset the same way, so
the four accepted forms and the rules that separate them live here once. Each
definition kind supplies its own label so an unresolvable path names the kind that
failed. The three kinds also extend their search path the same way, so the
directory list and its per-user record live here once as well.

A ``grasp_controller`` block is shared the same way. A hand is driven by a joint
map whichever definition declares it - a floating gripper, an arm carrying its own
hand - so the block's
fields, their checks, and the ``config_path`` resolution are one schema rather
than one per layer.
"""

from __future__ import annotations

import re
from collections.abc import Iterator, Mapping
from pathlib import Path
from typing import Any

from ._validation import is_finite_number

# A URI scheme is what marks a definition's `asset_path` as a complete location
# rather than a fragment of one. The shipped convention is a fragment such as
# `/Isaac/Robots/<vendor>/<asset>.usd`, which is absolute in POSIX terms, so no
# lexical rule can tell it apart from a local file path.
URL_SCHEME_PATTERN = re.compile(r"^[A-Za-z][A-Za-z0-9+.\-]*://")

# Definition kinds that carry a search path of their own. Each is a key in the
# per-user record and a leaf of the ``definition_dirs`` setting.
DEFINITION_KINDS = ("floating_grippers", "arms")

# Setting holding the directories a deployment pins for one kind, as absolute
# paths. Pinned directories are restored ahead of registered ones and are never
# written to the per-user record.
_PINNED_DIRS_SETTING = "/exts/isaacsim.replicator.teleop/definition_dirs"

# Setting deciding whether a directory registered at runtime is recorded for the
# next session.
_PERSIST_SETTING = "/exts/isaacsim.replicator.teleop/persist_definition_dirs"

# Approach strategies a caller may declare. Which one an end effector needs is
# neither readable from the asset nor measurable in simulation, so it can only
# be stated: an open parallel jaw is narrow enough to lower around an object,
# while an open anthropomorphic hand is splayed wider than the gap it closes to
# and topples a tall object on the way down.
GRASP_APPROACH_STRATEGIES = ("top_down", "side", "wrap")

# URI scheme naming a grasp joint map that ships with the extension.
BUILTIN_GRASP_CONFIG_SCHEME = "builtin://"

# Optional arm solver settings and the controller setter each one drives.
# Absent settings retain the controller defaults. Validation, normalization,
# controller setup, and profile serialization use this same field list.
ARM_IK_NUMERIC_SETTINGS = (
    ("scale", "set_scale"),
    ("damping", "set_damping"),
    ("gain", "set_gain"),
    ("target_smoothing_time", "set_target_smoothing_time"),
    ("max_joint_speed", "set_max_joint_speed"),
    ("pink_response_rate", "set_pink_response_rate"),
    ("pink_posture_cost", "set_pink_posture_cost"),
    ("pink_lm_damping", "set_pink_lm_damping"),
)


# Removed settings are recognized only to report actionable schema errors.
# Values cannot be converted without knowing the original control interval.
REMOVED_TIMING_SETTINGS = {
    old: f"Use '{new}' in {units} (default {default}). Choose a physical value explicitly; "
    "old step-based values are not converted."
    for old, new, units, default in (
        ("vr_target_filter", "target_smoothing_time", "seconds", 0.0),
        ("max_joint_step", "max_joint_speed", "rad/s or m/s for prismatic joints", 0.0),
        ("max_joint_step_rad", "max_joint_speed", "rad/s or m/s for prismatic joints", 0.0),
        ("pink_task_gain", "pink_response_rate", "1/s", 40.0),
        ("linear_step", "linear_speed", "m/s", 1.0),
        ("angular_step", "angular_speed", "rad/s", 1.0),
    )
}


def removed_timing_settings_issues(settings: Mapping[str, Any], path: str) -> list[str]:
    """Describe removed settings without inferring a past simulation rate."""
    return [
        f"{path}.{key} is no longer supported. {message}"
        for key, message in REMOVED_TIMING_SETTINGS.items()
        if key in settings
    ]


def get_teleop_definition_dirs_path() -> str:
    """Return the user-writable file recording registered definition directories.

    The record lives under Kit's per-user ``${data}`` directory, beside the teleop
    window's autosaved profile, so registering a directory never modifies an
    installed extension or a source checkout.

    Returns:
        Absolute path to the record. The file need not exist yet.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import get_teleop_definition_dirs_path

        >>> get_teleop_definition_dirs_path()  # doctest: +NO_CHECK
        '/home/user/.local/share/ov/data/IsaacSim/teleop/definition_dirs.yaml'
    """
    import carb.tokens

    data_dir = carb.tokens.get_tokens_interface().resolve("${data}")
    return str(Path(data_dir) / "IsaacSim" / "teleop" / "definition_dirs.yaml")


def _read_definition_dirs_record(store_path: Path) -> dict[str, list[str]]:
    """Read the per-user record of registered directories.

    Args:
        store_path: File the record is kept in.

    Returns:
        Directory lists by definition kind. Empty when the record is absent or
        unreadable, because a damaged record must not stop the extension loading.
    """
    import yaml

    if not store_path.is_file():
        return {}
    try:
        with store_path.open(encoding="utf-8") as file_obj:
            data = yaml.safe_load(file_obj)
    except Exception as exc:
        import carb

        carb.log_warn(f"Ignoring unreadable teleop definition-directory record '{store_path}': {exc}")
        return {}
    if not isinstance(data, Mapping):
        return {}
    return {
        str(kind): [str(entry) for entry in entries]
        for kind, entries in data.items()
        if str(kind) in DEFINITION_KINDS and isinstance(entries, (list, tuple))
    }


def _write_definition_dirs_record(store_path: Path, record: Mapping[str, list[str]]) -> None:
    """Write the per-user record of registered directories.

    Args:
        store_path: File the record is kept in.
        record: Directory lists by definition kind. Kinds with no directories are
            dropped, so unregistering the last one leaves no stale key behind.
    """
    import yaml

    populated = {kind: list(entries) for kind, entries in record.items() if entries}
    try:
        if not populated:
            store_path.unlink(missing_ok=True)
            return
        store_path.parent.mkdir(parents=True, exist_ok=True)
        with store_path.open("w", encoding="utf-8") as file_obj:
            file_obj.write(
                "# Directories registered on the isaacsim.replicator.teleop definition search\n"
                "# paths, restored on first use in the next session. Written by\n"
                "# register_floating_gripper_definitions and register_arm_definitions.\n\n"
            )
            yaml.safe_dump(populated, file_obj, sort_keys=True, default_flow_style=False)
    except OSError as exc:
        import carb

        carb.log_warn(f"Could not record teleop definition directories in '{store_path}': {exc}")


def _read_pinned_definition_dirs(kind: str) -> list[str]:
    """Read the directories a deployment pinned for one definition kind.

    Args:
        kind: Definition kind, one of :data:`DEFINITION_KINDS`.

    Returns:
        Directories as authored in the ``definition_dirs`` setting.
    """
    try:
        import carb.settings

        value = carb.settings.get_settings().get(f"{_PINNED_DIRS_SETTING}/{kind}")
    except Exception:
        return []
    if isinstance(value, str):
        return [value]
    if isinstance(value, (list, tuple)):
        return [str(entry) for entry in value]
    return []


def _is_persistence_enabled() -> bool:
    """Return whether a directory registered at runtime is recorded for the next session."""
    try:
        import carb.settings

        value = carb.settings.get_settings().get(_PERSIST_SETTING)
    except Exception:
        return True
    return True if value is None else bool(value)


def _canonical_directory(directory: str | Path) -> Path:
    """Return the absolute path used to identify a definition directory.

    Args:
        directory: Directory path as given by the caller or read from a record.

    Returns:
        Absolute directory path.
    """
    return Path(directory).expanduser().resolve()


class DefinitionDirectorySearchPath:
    """Directories searched for one kind of definition, beyond the built-in one.

    Registration order is preserved, so a later directory shadows an earlier one.
    A directory registered at runtime is recorded under Kit's per-user ``${data}``
    directory and restored on first use in the next session, so bringing up an end
    effector outside the extension survives a restart. Restoration is lazy, so
    importing a definition module performs no I/O.

    Directories named by the ``definition_dirs`` setting are restored ahead of
    recorded ones and are never recorded, which keeps a deployment's pinned
    directory distinguishable from a developer's own.

    Args:
        kind: Definition kind, one of :data:`DEFINITION_KINDS`.
        store_path: File the per-user record is kept in. Defaults to
            :func:`get_teleop_definition_dirs_path`.
    """

    def __init__(self, kind: str, *, store_path: str | Path | None = None) -> None:
        self._kind = kind
        self._store_path = None if store_path is None else Path(store_path)
        self._dirs: list[Path] = []
        self._restored = False

    def __iter__(self) -> Iterator[Path]:
        return iter(self.paths())

    def __len__(self) -> int:
        return len(self.paths())

    def __contains__(self, directory: object) -> bool:
        try:
            resolved = _canonical_directory(str(directory))
        except (OSError, RuntimeError, ValueError):
            return False
        return resolved in self.paths()

    def paths(self) -> tuple[Path, ...]:
        """Return the directories to search, in order.

        Returns:
            Registered directories, restored from the setting and the per-user
            record on the first call.
        """
        self._restore()
        return tuple(self._dirs)

    def add(self, directory: str | Path, *, persist: bool = True) -> Path:
        """Add one directory to the search path.

        Args:
            directory: Directory holding definition files.
            persist: Record the directory so the next session searches it too.
                Ignored when the ``persist_definition_dirs`` setting is off.

        Returns:
            Resolved directory that was added.

        Raises:
            NotADirectoryError: If the path is not an existing directory.
        """
        resolved = _canonical_directory(directory)
        if not resolved.is_dir():
            raise NotADirectoryError(f"Teleop {self._kind} definitions directory not found: {resolved}")
        self._restore()
        if resolved not in self._dirs:
            self._dirs.append(resolved)
        if persist and _is_persistence_enabled():
            self._record(added=resolved)
        return resolved

    def discard(self, directory: str | Path | None = None) -> None:
        """Remove directories from the search path and from the per-user record.

        Args:
            directory: Directory to drop. Removes every registered directory when
                omitted, which also empties this kind's record.
        """
        self._restore()
        if directory is None:
            self._dirs.clear()
            self._record(replace=[])
            return
        resolved = _canonical_directory(directory)
        if resolved in self._dirs:
            self._dirs.remove(resolved)
        self._record(removed=resolved)

    def _resolved_store_path(self) -> Path:
        """Return the file the per-user record is kept in."""
        return self._store_path if self._store_path is not None else Path(get_teleop_definition_dirs_path())

    def _restore(self) -> None:
        """Seed the search path from the setting and the per-user record, once."""
        if self._restored:
            return
        # Set before reading, so a failure part way through does not leave the
        # path re-seeding itself on every later call.
        self._restored = True
        recorded = _read_definition_dirs_record(self._resolved_store_path()).get(self._kind, [])
        for entry in [*_read_pinned_definition_dirs(self._kind), *recorded]:
            try:
                resolved = _canonical_directory(entry)
            except (OSError, RuntimeError, ValueError):
                resolved = None
            if resolved is None or not resolved.is_dir():
                import carb

                carb.log_warn(
                    f"Teleop {self._kind} definitions directory '{entry}' is no longer there, so it was "
                    "dropped from the search path."
                )
                continue
            if resolved not in self._dirs:
                self._dirs.append(resolved)

    def _record(
        self,
        *,
        added: Path | None = None,
        removed: Path | None = None,
        replace: list[str] | None = None,
    ) -> None:
        """Update this kind's entry in the per-user record, leaving other kinds alone.

        Args:
            added: Directory to append when it is not already recorded.
            removed: Directory to drop.
            replace: Entries to store in place of the current ones.
        """
        store_path = self._resolved_store_path()
        record = _read_definition_dirs_record(store_path)
        entries = list(record.get(self._kind, []))
        if replace is not None:
            entries = list(replace)
        if added is not None and str(added) not in entries:
            entries.append(str(added))
        if removed is not None:
            entries = [entry for entry in entries if entry != str(removed)]
        record[self._kind] = entries
        _write_definition_dirs_record(store_path, record)


def is_three_numbers(value: Any) -> bool:
    """Return whether a value is a sequence of exactly three numbers.

    Args:
        value: Value read from a definition.

    Returns:
        Whether the value is a three-element sequence of numbers.
    """
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        return False
    return all(is_finite_number(item, allow_numeric_strings=True) for item in value)


def validate_optional_number(value: Any, field: str) -> list[str]:
    """Return an issue when an optional numeric field is present but not finite.

    Args:
        value: Value read from a definition, or None when absent.
        field: Dotted field name used in the issue text.

    Returns:
        A single-issue list, or an empty list when the field is absent or numeric.
    """
    if value is None:
        return []
    if not is_finite_number(value, allow_numeric_strings=True):
        return [f"'{field}' must be a finite number"]
    return []


def optional_number(container: Mapping[str, Any], key: str) -> float | None:
    """Read an optional numeric field, or None when absent.

    Args:
        container: Mapping holding the field.
        key: Field name.

    Returns:
        The value as a float, or None when the field is absent.
    """
    value = container.get(key)
    return None if value is None else float(value)


def validate_grasp_controller(grasp: Any, *, field: str = "grasp_controller") -> list[str]:
    """Check a ``grasp_controller`` block and return every problem found.

    Args:
        grasp: Value read from a definition.
        field: Dotted field name used in the issue text, so a layer nesting the
            block elsewhere still names the field a caller authored.

    Returns:
        Problem descriptions. Empty when the block is valid.
    """
    if not isinstance(grasp, Mapping):
        return [f"'{field}' must be a mapping"]

    issues: list[str] = []
    if not str(grasp.get("config_path", "")).strip():
        issues.append(f"'{field}.config_path' is missing or empty")
    strategy = grasp.get("approach_strategy")
    if strategy is not None and str(strategy) not in GRASP_APPROACH_STRATEGIES:
        issues.append(f"'{field}.approach_strategy' must be one of {', '.join(GRASP_APPROACH_STRATEGIES)}")
    issues += validate_optional_number(grasp.get("graspable_width"), f"{field}.graspable_width")
    issues += validate_optional_number(grasp.get("preshape"), f"{field}.preshape")
    return issues


def resolve_definition_grasp_config_path(config_path: str, base_dir: Path | None, *, field: str) -> str:
    """Resolve a relative grasp config path against its definition's directory.

    A definition and the joint map beside it are one unit, so naming the map
    relative to the definition is what lets the pair be moved or checked out
    elsewhere and still load.

    Args:
        config_path: Value as authored.
        base_dir: Directory holding the definition, or None for a specification
            registered from memory.
        field: Dotted field name used in the error text.

    Returns:
        The path unchanged when it is a ``builtin://`` URI or already absolute,
        otherwise the absolute path.

    Raises:
        ValueError: If a relative path is used without a base directory, or does
            not exist.
    """
    from isaacsim.storage.native import is_absolute_path

    if config_path.startswith(BUILTIN_GRASP_CONFIG_SCHEME) or is_absolute_path(config_path):
        return config_path
    if base_dir is None:
        raise ValueError(
            f"{field} '{config_path}' is relative, which requires a definition "
            "file to resolve against. Use a 'builtin://<name>' URI or an absolute path."
        )
    resolved = (base_dir / config_path).resolve()
    if not resolved.is_file():
        raise ValueError(f"{field} '{config_path}' does not exist at '{resolved}'")
    return str(resolved)


def normalize_grasp_controller(
    grasp: Mapping[str, Any], base_dir: Path | None, *, field: str = "grasp_controller"
) -> dict[str, Any]:
    """Return a validated ``grasp_controller`` block in resolved, typed form.

    Every field beyond ``config_path`` is descriptive. A person driving in VR
    reads an object's size and a workable approach off the viewport; a script
    cannot, so carrying them with the hand is what lets an autonomous caller pick
    both. An absent key stays absent instead of defaulting, so a caller can tell
    an undeclared value from a declared one.

    Args:
        grasp: Block as authored.
        base_dir: Directory holding the definition, which a relative
            ``config_path`` is resolved against.
        field: Dotted field name used in error text.

    Returns:
        Normalized block.

    Raises:
        ValueError: If the ``config_path`` cannot be resolved.
    """
    normalized: dict[str, Any] = {
        "config_path": resolve_definition_grasp_config_path(
            str(grasp["config_path"]).strip(), base_dir, field=f"{field}.config_path"
        )
    }
    if "is_parallel_jaw" in grasp:
        normalized["is_parallel_jaw"] = bool(grasp["is_parallel_jaw"])
    for descriptive in ("graspable_width", "preshape"):
        value = optional_number(grasp, descriptive)
        if value is not None:
            normalized[descriptive] = value
    if grasp.get("approach_strategy") is not None:
        normalized["approach_strategy"] = str(grasp["approach_strategy"])
    return normalized


def is_complete_asset_location(asset_path: str) -> bool:
    """Return whether an `asset_path` already names a complete asset location.

    Args:
        asset_path: Value as authored, after any definition-relative rewrite.

    Returns:
        Whether the value is a URI or an absolute path naming an existing file.
    """
    from isaacsim.storage.native import is_absolute_path

    if URL_SCHEME_PATTERN.match(asset_path):
        return True
    return is_absolute_path(asset_path) and Path(asset_path).is_file()


def resolve_definition_relative_asset_path(asset_path: str, base_dir: Path | None) -> tuple[str, str | None]:
    """Rewrite an `asset_path` that names a file sitting beside its own definition.

    A definition and an overlay layer next to it are one unit, so naming the
    overlay relative to the definition is what lets the pair be moved, committed,
    or checked out on another machine and still load. The form applies only to a
    relative value, which the shipped assets-root convention never uses, and only
    when the file is there, so an assets-root fragment written without its leading
    slash still falls through to the assets root.

    Args:
        asset_path: Value as authored.
        base_dir: Directory holding the definition, or None for a specification
            registered from memory.

    Returns:
        The absolute path to that file when one is there and `asset_path`
        unchanged otherwise, paired with the location that was looked for, or
        None when the form does not apply.
    """
    from isaacsim.storage.native import is_absolute_path

    if base_dir is None or URL_SCHEME_PATTERN.match(asset_path) or is_absolute_path(asset_path):
        return asset_path, None
    candidate = Path(base_dir).expanduser().joinpath(asset_path).resolve()
    return (str(candidate) if candidate.is_file() else asset_path), str(candidate)


def _join_assets_root(assets_root: str, asset_path: str) -> str:
    """Append an assets-root-relative fragment to the Isaac assets root."""
    fragment = asset_path.replace("\\", "/").lstrip("/")
    return f"{assets_root.rstrip('/')}/{fragment}"


def _unresolvable_asset_path_error(
    label: str, authored: str, tried: list[str], *, relative_form_unavailable: bool
) -> ValueError:
    """Build the error for an `asset_path` that names nothing, listing every location tried."""
    message = (
        f"{label} asset_path '{authored}' does not resolve to an existing file; tried "
        f"{', '.join(repr(location) for location in tried)}. Author it as a path under the Isaac assets "
        "root such as '/Isaac/Robots/<vendor>/<asset>.usd', as a path relative to the definition's own "
        "directory, as an absolute path to a local file, or as a URI such as "
        "'omniverse://<server>/<path>.usda' or 'file:///<path>.usda'."
    )
    if relative_form_unavailable:
        message += " No definition directory was supplied; pass base_dir to resolve a definition-relative file."
    return ValueError(message)


async def resolve_definition_asset_path_async(
    asset_path: str,
    *,
    label: str,
    assets_root: str | None = None,
    base_dir: str | Path | None = None,
    verify: bool = True,
) -> str:
    """Resolve a definition's ``asset_path`` to a location USD can reference.

    Four forms are accepted, and the first that applies decides:

    1. A URI carrying a scheme, such as ``omniverse://server/gripper.usda``,
       ``file:///data/gripper.usda``, or ``https://host/gripper.usda``. Used as
       authored, whichever provider serves it.
    2. An absolute path naming a file on this machine, including a Windows
       drive-letter path when running on Windows. Used as authored.
    3. A relative path naming a file inside `base_dir`, the directory the
       definition was read from. This is the form that keeps a definition and the
       overlay layer beside it loadable after the pair is moved together.
    4. Anything else, appended to the Isaac assets root. This is the shipped
       convention, ``/Isaac/Robots/<vendor>/<asset>.usd``.

    A shipped fragment is itself absolute in POSIX terms, so forms 2 and 4 can
    only be separated by asking whether the file is there, and the same question
    separates forms 3 and 4. Both are answered on the local filesystem and cost
    no network access, and the assets root is not resolved at all for forms 1
    to 3. A definition registered from memory has no directory of its own, so
    form 3 is unavailable to it and a relative value is read as form 4.

    Args:
        asset_path: Value as authored in a definition.
        label: Definition kind named in an unresolvable-path error.
        assets_root: Assets root a fragment is appended to. Resolved on demand
            when omitted.
        base_dir: Directory the definition was read from, which a relative
            `asset_path` is resolved against. Pass None for a definition that has
            no directory of its own, such as one registered from memory.
        verify: Check that the resolved location exists.

    Returns:
        Location that can be passed to a USD reference.

    Raises:
        ValueError: If `asset_path` is empty, or `verify` is set and the resolved
            location does not exist.
        RuntimeError: If the assets root is needed and cannot be resolved.
    """
    from isaacsim.storage.native import is_absolute_path, path_exists

    authored = str(asset_path).strip()
    if not authored:
        raise ValueError(f"{label} 'asset_path' is empty")

    candidate, definition_relative = resolve_definition_relative_asset_path(
        authored, None if base_dir is None else Path(base_dir)
    )
    if is_complete_asset_location(candidate):
        resolved = candidate
    else:
        if assets_root is None:
            from isaacsim.storage.native import get_assets_root_path_async

            assets_root = await get_assets_root_path_async()
        if not assets_root:
            detail = f"; no local file at '{definition_relative}'" if definition_relative is not None else ""
            raise RuntimeError(f"Cannot resolve the Isaac assets root for {label} asset_path '{authored}'{detail}")
        resolved = _join_assets_root(assets_root, candidate)

    if verify and not await path_exists(resolved):
        tried = [resolved] if definition_relative in (None, resolved) else [definition_relative, resolved]
        raise _unresolvable_asset_path_error(
            label,
            authored,
            tried,
            relative_form_unavailable=base_dir is None
            and not URL_SCHEME_PATTERN.match(authored)
            and not is_absolute_path(authored),
        )
    return resolved
