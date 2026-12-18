# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Pure state for the stage-first Parameters workflow."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from enum import Enum

from isaacsim.robot_setup.sysid.contracts.parameter_types import (
    GLOBAL_DOF_INDEX,
    GLOBAL_LINK_INDEX,
    SysIdParameterEntry,
    SysIdParameterType,
    default_category_for_type,
)
from isaacsim.robot_setup.sysid.run_spec import (
    ParameterRunSpec,
    ParameterSpaceRunSpec,
    ParametersRunSpec,
)


class ElementKind(str, Enum):
    """Kind of robot element that carries identifiable parameters."""

    JOINT = "joint"
    LINK = "link"


@dataclass(frozen=True)
class ParameterDefinition:
    """Identifiable parameter offered for a joint or link, with its default selection, initial value, and bounds."""

    key: str
    label: str
    param_type: SysIdParameterType
    initial: float
    minimum: float
    maximum: float
    component_index: int = 0
    help_text: str = ""
    default_use: bool = True
    # Heading the parameter is listed under, when its label alone does not identify it.
    group: str = ""

    @property
    def full_label(self) -> str:
        """Label that identifies the parameter outside its group."""
        return f"{self.group} {self.label}".strip()

    @property
    def default_values(self) -> ParameterValues:
        """Selection, initial value, and bounds the parameter starts from and resets to."""
        return ParameterValues(self.default_use, self.initial, self.minimum, self.maximum)


@dataclass(frozen=True)
class ParameterValues:
    """Selection, initial value, and bounds of one parameter."""

    use: bool
    initial: float
    minimum: float
    maximum: float

    @property
    def valid(self) -> bool:
        """Whether all values are finite, the bounds are ordered, and the initial value lies within them."""
        values = (self.initial, self.minimum, self.maximum)
        return all(math.isfinite(value) for value in values) and (
            self.minimum < self.maximum and self.minimum <= self.initial <= self.maximum
        )


@dataclass
class ElementState:
    """Joint or link listed on the Parameters page, with its inclusion flag and per-parameter overrides."""

    path: str
    kind: ElementKind
    stage_index: int
    included: bool = True
    overrides: dict[str, ParameterValues] = field(default_factory=dict)

    @property
    def name(self) -> str:
        """Last segment of the element's prim path."""
        return self.path.rsplit("/", 1)[-1] or self.path


JOINT_PARAMETERS = (
    ParameterDefinition(
        "friction",
        "Friction Scale",
        SysIdParameterType.JOINT_FRICTION,
        1.0,
        0.0,
        10.0,
        help_text="Multiplier applied to the authored joint friction; 1 preserves the baseline.",
    ),
    ParameterDefinition(
        "stiffness",
        "Stiffness Scale",
        SysIdParameterType.JOINT_STIFFNESS,
        1.0,
        0.01,
        10.0,
        help_text="Multiplier applied to authored drive stiffness; this is not an absolute stiffness.",
    ),
    ParameterDefinition(
        "damping",
        "Damping Scale",
        SysIdParameterType.JOINT_DAMPING,
        1.0,
        0.0,
        100.0,
        help_text="Multiplier applied to authored drive damping; this is not an absolute damping.",
    ),
    ParameterDefinition(
        "integral_gain",
        "Integral Gain",
        SysIdParameterType.JOINT_INTEGRAL_GAIN,
        0.0,
        0.0,
        100.0,
        help_text="Controller integral gain used by supported explicit actuator runtimes.",
    ),
    ParameterDefinition(
        "armature",
        "Armature",
        SysIdParameterType.JOINT_ARMATURE,
        0.01,
        0.0,
        1.0,
        help_text="Joint armature value used by the simulation backend.",
    ),
    ParameterDefinition(
        "limit_lower",
        "Lower Limit Scale",
        SysIdParameterType.JOINT_LIMIT_LOWER_SCALE,
        1.0,
        0.5,
        1.5,
        help_text="Multiplier applied to the authored lower joint limit; 1 preserves the baseline.",
        default_use=False,
    ),
    ParameterDefinition(
        "limit_upper",
        "Upper Limit Scale",
        SysIdParameterType.JOINT_LIMIT_UPPER_SCALE,
        1.0,
        0.5,
        1.5,
        help_text="Multiplier applied to the authored upper joint limit; 1 preserves the baseline.",
        default_use=False,
    ),
)

_INERTIA_COMPONENT_LABELS = ("L00", "L10", "L11", "L20", "L21", "L22")
LINK_PARAMETERS = (
    ParameterDefinition(
        "mass",
        "Scale",
        SysIdParameterType.LINK_MASS,
        1.0,
        0.1,
        10.0,
        help_text="Multiplier applied to authored link mass; 1 preserves the baseline.",
        group="Mass",
    ),
    ParameterDefinition(
        "com_x",
        "Offset X",
        SysIdParameterType.LINK_COM_OFFSET_X,
        0.0,
        -0.05,
        0.05,
        help_text="Delta in meters added to the authored center of mass.",
        group="Center of Mass",
    ),
    ParameterDefinition(
        "com_y",
        "Offset Y",
        SysIdParameterType.LINK_COM_OFFSET_Y,
        0.0,
        -0.05,
        0.05,
        help_text="Delta in meters added to the authored center of mass.",
        group="Center of Mass",
    ),
    ParameterDefinition(
        "com_z",
        "Offset Z",
        SysIdParameterType.LINK_COM_OFFSET_Z,
        0.0,
        -0.05,
        0.05,
        help_text="Delta in meters added to the authored center of mass.",
        group="Center of Mass",
    ),
) + tuple(
    ParameterDefinition(
        f"inertia_{index}",
        label,
        SysIdParameterType.LINK_INERTIA_LOG_CHOLESKY,
        0.0,
        -3.0,
        3.0,
        component_index=index,
        help_text=(
            "Delta in Log-Cholesky inertia coordinates. Components map to "
            "LINK_INERTIA_LOG_CHOLESKY and are not absolute tensor values."
        ),
        group="Inertia Tensor",
    )
    for index, label in enumerate(_INERTIA_COMPONENT_LABELS)
)


def rigid_link_rows(link_paths: list[str], rigid_body_paths: set[str]) -> list[tuple[int, str]]:
    """Return the links a robot is edited through, each with its index in the stage inventory.

    The inventory also lists prims that only carry mass properties beneath a link, such as the
    collision meshes of a rigid body. Those are part of that link, not links of their own.

    Args:
        link_paths: Link prim paths in stage-inventory order, as the solver indexes them.
        rigid_body_paths: Paths in ``link_paths`` that are rigid bodies.

    Returns:
        ``(inventory index, path)`` of each link, in inventory order.
    """
    listed = set(link_paths)
    rows: list[tuple[int, str]] = []
    kept: set[str] = set()
    for index, path in enumerate(link_paths):
        if path in kept:
            continue
        if path not in rigid_body_paths:
            parent = path.rpartition("/")[0]
            while parent and parent not in listed:
                parent = parent.rpartition("/")[0]
            if parent:
                continue
        kept.add(path)
        rows.append((index, path))
    return rows


class ParametersState:
    """State independent of OmniUI and telemetry.

    Element identities are USD paths. ``stage_index`` is materialized into the
    current backend contract, but the path remains authoritative here so a later
    telemetry-name remapping can replace indexing without losing user edits.
    """

    def __init__(self) -> None:
        self.active_kind = ElementKind.JOINT
        self.elements: dict[str, ElementState] = {}
        self.active_path: str | None = None
        self.checked_paths: set[str] = set()
        self.inactive_parameter_keys: set[str] = set()
        # Joints are indexed in telemetry order once motion data is loaded; joints
        # past this count have no telemetry column and cannot be identified.
        self.telemetry_joint_count: int | None = None
        # Values an element without an override uses. They start as the definitions' defaults; a recipe
        # changes their selection, so they are not what a parameter resets to (see ``default_values``).
        self.defaults: dict[ElementKind, dict[str, ParameterValues]] = {
            kind: {definition.key: definition.default_values for definition in self.definitions(kind)}
            for kind in ElementKind
        }

    @staticmethod
    def definitions(kind: ElementKind) -> tuple[ParameterDefinition, ...]:
        """Return the parameter definitions for an element kind.

        Args:
            kind: Joint or link.

        Returns:
            Joint parameter definitions for a joint, link parameter definitions for a link.
        """
        return JOINT_PARAMETERS if kind == ElementKind.JOINT else LINK_PARAMETERS

    def definition(self, key: str) -> ParameterDefinition:
        """Return the active-family definition for one parameter key."""
        return next(definition for definition in self.definitions(self.active_kind) if definition.key == key)

    def applicable_definitions(self, kind: ElementKind) -> tuple[ParameterDefinition, ...]:
        """Return definitions supported by the current engine/controller context."""
        return tuple(
            definition for definition in self.definitions(kind) if definition.key not in self.inactive_parameter_keys
        )

    def refresh_inventory(
        self,
        joint_paths: list[str],
        link_paths: list[str],
        *,
        telemetry_joint_count: int | None = None,
        link_indices: list[int] | None = None,
    ) -> None:
        """Replace the element inventory, keeping edits made to paths that remain.

        Args:
            joint_paths: Joint prim paths, in telemetry order when motion data is loaded.
            link_paths: Link prim paths in stage order.
            telemetry_joint_count: Number of leading joints the loaded telemetry covers.
            link_indices: Solver index of each link, when it is not its position in ``link_paths``.
        """
        if link_indices is not None and len(link_indices) != len(link_paths):
            raise ValueError("link_indices must have one entry per link path.")
        self.telemetry_joint_count = telemetry_joint_count
        refreshed: dict[str, ElementState] = {}
        for kind, paths, indices in (
            (ElementKind.JOINT, joint_paths, range(len(joint_paths))),
            (ElementKind.LINK, link_paths, link_indices if link_indices is not None else range(len(link_paths))),
        ):
            for index, path in zip(indices, paths):
                existing = self.elements.get(path)
                if existing is not None and existing.kind == kind:
                    existing.stage_index = index
                    refreshed[path] = existing
                else:
                    refreshed[path] = ElementState(path, kind, index)
        self.elements = refreshed
        self.checked_paths.intersection_update(refreshed)
        if self.active_path not in refreshed:
            self.active_path = None
        self._ensure_active()

    def elements_for(self, kind: ElementKind | None = None) -> list[ElementState]:
        """Return the elements of one kind in stage order.

        Args:
            kind: Kind to list; the active kind when omitted.

        Returns:
            Elements of that kind sorted by stage index.
        """
        active = kind or self.active_kind
        return sorted(
            (element for element in self.elements.values() if element.kind == active),
            key=lambda element: element.stage_index,
        )

    def set_active_kind(self, kind: ElementKind) -> None:
        """Switch the listed element kind.

        Checked rows of the other kind are dropped, and the active row moves to the first element of the new
        kind when it does not already belong to it.

        Args:
            kind: Kind to list.
        """
        self.active_kind = kind
        self.checked_paths = {path for path in self.checked_paths if self.elements[path].kind == kind}
        if (
            self.active_path is None
            or self.active_path not in self.elements
            or self.elements[self.active_path].kind != kind
        ):
            self.active_path = None
        self._ensure_active()

    def set_included(self, path: str, included: bool) -> None:
        """Include an element in identification or leave it out.

        Args:
            path: Prim path of the element.
            included: Whether the element's parameters are identified.
        """
        self.elements[path].included = bool(included)

    def set_active(self, path: str) -> None:
        """Make an element the active row, switching the active kind to the element's kind when needed.

        Args:
            path: Prim path of the element.
        """
        element = self.elements[path]
        if element.kind != self.active_kind:
            self.set_active_kind(element.kind)
        self.active_path = path

    def set_checked(self, path: str, checked: bool) -> None:
        """Change the bulk-edit set without changing the active row."""
        element = self.elements[path]
        if element.kind != self.active_kind:
            self.set_active_kind(element.kind)
        if checked:
            self.checked_paths.add(path)
        else:
            self.checked_paths.discard(path)

    def check_all(self, kind: ElementKind | None = None) -> None:
        """Check every element in one family for bulk editing."""
        active = kind or self.active_kind
        self.set_active_kind(active)
        self.checked_paths = {element.path for element in self.elements_for(active)}

    def clear_checked(self) -> None:
        """Return editing to the active row without creating an empty state."""
        self.checked_paths.clear()
        self._ensure_active()

    def _ensure_active(self) -> None:
        """Drop checked rows outside the active kind and point the active row at an element of that kind, if any."""
        active_paths = {element.path for element in self.elements_for(self.active_kind)}
        self.checked_paths.intersection_update(active_paths)
        if self.active_path not in active_paths:
            elements = self.elements_for(self.active_kind)
            self.active_path = elements[0].path if elements else None

    @property
    def edit_paths(self) -> set[str]:
        """Bulk-checked rows when present; otherwise the single active row."""
        if self.checked_paths:
            return set(self.checked_paths)
        return {self.active_path} if self.active_path is not None else set()

    def resolved(self, path: str, key: str) -> ParameterValues:
        """Return the values in effect for one parameter of an element.

        Args:
            path: Prim path of the element.
            key: Key of the parameter definition.

        Returns:
            The element's override when it has one, otherwise the default for the element's kind.
        """
        element = self.elements[path]
        return element.overrides.get(key, self.defaults[element.kind][key])

    def set_values(
        self,
        key: str,
        values: ParameterValues,
        paths: set[str] | None = None,
    ) -> None:
        """Store values for one parameter as element overrides or as the default of the active kind.

        Args:
            key: Key of the parameter definition.
            values: Values to store.
            paths: Elements to override; elements of another kind than the active one are skipped. Pass None to
                override the rows being edited, or an empty set to change the default of the active kind.
        """
        if paths is not None and not paths:
            self.defaults[self.active_kind][key] = values
            return
        targets = paths if paths is not None else self.edit_paths
        for path in targets:
            element = self.elements[path]
            if element.kind == self.active_kind:
                element.overrides[key] = values

    def default_values(self, kind: ElementKind, key: str) -> ParameterValues:
        """Return the values a parameter resets to: its definition's, whatever a recipe or an edit selected."""
        return next(definition for definition in self.definitions(kind) if definition.key == key).default_values

    def differs_from_default(self, key: str, paths: set[str] | None = None) -> bool:
        """Return whether any edited element's parameter is not at its definition's default."""
        targets = paths if paths is not None else self.edit_paths
        return any(self.resolved(path, key) != self.default_values(self.elements[path].kind, key) for path in targets)

    def reset_to_default(self, key: str, paths: set[str] | None = None) -> None:
        """Put the edited elements' parameter back to its definition's default."""
        targets = paths if paths is not None else self.edit_paths
        for path in targets:
            element = self.elements[path]
            default = self.default_values(element.kind, key)
            if default == self.defaults[element.kind][key]:
                element.overrides.pop(key, None)
            else:
                # A recipe changed what the elements inherit, so the default has to be stated.
                element.overrides[key] = default

    def field_value(self, key: str, field_name: str) -> tuple[float | bool, bool]:
        """Return one displayed value and whether the edit set is mixed."""
        values = [getattr(self.resolved(path, key), field_name) for path in sorted(self.edit_paths)]
        if not values:
            value = getattr(self.defaults[self.active_kind][key], field_name)
            return value, False
        return values[0], any(value != values[0] for value in values[1:])

    def field_bounds(self, key: str, field_name: str) -> tuple[float, float]:
        """Return bounds that preserve ordering for every edited element."""
        definition = self.definition(key)
        values = [self.resolved(path, key) for path in sorted(self.edit_paths)] or [
            self.defaults[self.active_kind][key]
        ]
        if field_name == "initial":
            return (
                max(value.minimum for value in values),
                min(value.maximum for value in values),
            )
        if field_name == "minimum":
            return (
                definition.minimum,
                min(
                    min(
                        value.initial,
                        math.nextafter(value.maximum, -math.inf),
                    )
                    for value in values
                ),
            )
        if field_name == "maximum":
            return (
                max(
                    max(
                        value.initial,
                        math.nextafter(value.minimum, math.inf),
                    )
                    for value in values
                ),
                definition.maximum,
            )
        raise ValueError(f"Unsupported numeric field: {field_name}")

    def in_telemetry(self, element: ElementState) -> bool:
        """Return whether loaded telemetry, if any, has a column for the element."""
        return (
            element.kind != ElementKind.JOINT
            or self.telemetry_joint_count is None
            or element.stage_index < self.telemetry_joint_count
        )

    def _identified_elements(self) -> list[ElementState]:
        """Return the included elements for which loaded telemetry, if any, has a column."""
        return [element for element in self.elements.values() if element.included and self.in_telemetry(element)]

    @property
    def selected_parameter_count(self) -> int:
        """Count the parameters switched on for identification, valid or not."""
        return sum(
            1
            for element in self._identified_elements()
            for definition in self.applicable_definitions(element.kind)
            if self.resolved(element.path, definition.key).use
        )

    def validation_errors(self) -> list[str]:
        """List the selected parameters whose values are not valid.

        Returns:
            One "element / parameter" label per selected parameter with invalid values, for identified elements only.
        """
        errors: list[str] = []
        for element in self._identified_elements():
            for definition in self.applicable_definitions(element.kind):
                values = self.resolved(element.path, definition.key)
                if values.use and not values.valid:
                    errors.append(f"{element.name} / {definition.full_label}")
        return errors

    def select_parameter_types(self, type_values: set[str]) -> None:
        """Use exactly the parameters whose type a recipe selects, on every element.

        Initial values and bounds are kept; only the ``use`` switch changes.

        Args:
            type_values: ``SysIdParameterType`` values to identify.
        """
        for kind in ElementKind:
            for definition in self.definitions(kind):
                use = definition.param_type.value in type_values
                default = replace(self.defaults[kind][definition.key], use=use)
                self.defaults[kind][definition.key] = default
                for element in self.elements.values():
                    override = element.overrides.get(definition.key)
                    if element.kind != kind or override is None:
                        continue
                    override = replace(override, use=use)
                    if override == default:
                        del element.overrides[definition.key]
                    else:
                        element.overrides[definition.key] = override

    def to_dict(self) -> dict:
        """Return the user's edits, keyed by element path, as JSON-ready data.

        Returns:
            Default values per parameter and each element's inclusion and overrides.
        """

        def encode(values: ParameterValues) -> list:
            """Encode parameter values as a JSON-compatible list."""
            return [values.use, values.initial, values.minimum, values.maximum]

        return {
            "defaults": {
                kind.value: {key: encode(values) for key, values in defaults.items()}
                for kind, defaults in self.defaults.items()
            },
            "elements": {
                path: {
                    "kind": element.kind.value,
                    "included": element.included,
                    "overrides": {key: encode(values) for key, values in element.overrides.items()},
                }
                for path, element in self.elements.items()
            },
        }

    def restore(self, payload: object) -> bool:
        """Take back edits saved with :meth:`to_dict`.

        Elements are restored by path; the next inventory refresh keeps those still on the
        stage and assigns their indices. Parameters this version does not define are ignored.

        Args:
            payload: Data from :meth:`to_dict`.

        Returns:
            Whether the edits were restored. Nothing changes when the data is not usable.
        """

        def decode(raw: object) -> ParameterValues:
            """Decode parameter values from the list written by ``to_dict``."""
            use, initial, minimum, maximum = raw
            return ParameterValues(bool(use), float(initial), float(minimum), float(maximum))

        try:
            defaults = {
                kind: {
                    key: (
                        decode(payload["defaults"][kind.value][key])
                        if key in payload["defaults"][kind.value]
                        else values
                    )
                    for key, values in self.defaults[kind].items()
                }
                for kind in ElementKind
            }
            elements = {}
            for path, saved in payload["elements"].items():
                kind = ElementKind(saved["kind"])
                elements[str(path)] = ElementState(
                    str(path),
                    kind,
                    0,
                    included=bool(saved["included"]),
                    overrides={
                        key: decode(raw) for key, raw in saved["overrides"].items() if key in self.defaults[kind]
                    },
                )
        except (KeyError, TypeError, ValueError, AttributeError):
            return False
        self.defaults = defaults
        self.elements = elements
        self.checked_paths.clear()
        self.active_path = None
        return True

    def materialize(self) -> ParametersRunSpec:
        """Build the run-spec parameter contract from the current selection.

        Only included elements covered by the telemetry contribute, and only their selected parameters with
        valid values. Entries are ordered by element kind, then stage index.

        Returns:
            Parameter contract listing each parameter to identify with its initial value and bounds.
        """
        selected: list[ParameterRunSpec] = []
        for element in sorted(
            self._identified_elements(),
            key=lambda item: (item.kind.value, item.stage_index),
        ):
            for definition in self.applicable_definitions(element.kind):
                values = self.resolved(element.path, definition.key)
                if not values.use or not values.valid:
                    continue
                entry = SysIdParameterEntry(
                    param_type=definition.param_type,
                    dof_index=(element.stage_index if element.kind == ElementKind.JOINT else GLOBAL_DOF_INDEX),
                    link_index=(element.stage_index if element.kind == ElementKind.LINK else GLOBAL_LINK_INDEX),
                    component_index=definition.component_index,
                    category=default_category_for_type(definition.param_type),
                )
                selected.append(
                    ParameterRunSpec.from_entry(
                        entry,
                        initial=values.initial,
                        min_value=values.minimum,
                        max_value=values.maximum,
                    )
                )
        return ParametersRunSpec(
            space=ParameterSpaceRunSpec(
                include_basic=True,
                include_com_offsets=True,
                include_inertia_log_cholesky=True,
                include_joint_limit_scales=True,
                include_per_link_mass=True,
            ),
            selected=selected,
        )

    def update_field(
        self,
        key: str,
        field_name: str,
        value: float | bool,
        paths: set[str] | None = None,
    ) -> bool:
        """Apply a bounded field edit, rejecting invalid manual input."""
        targets = paths if paths is not None else self.edit_paths
        if field_name == "use":
            for path in targets:
                current = self.resolved(path, key)
                candidate = replace(
                    current,
                    use=bool(value),
                )
                element = self.elements[path]
                if candidate == self.defaults[element.kind][key]:
                    element.overrides.pop(key, None)
                else:
                    element.overrides[key] = candidate
            return True

        numeric_value = float(value)
        if not math.isfinite(numeric_value):
            return False
        definition = self.definition(key)
        if not definition.minimum <= numeric_value <= definition.maximum:
            return False

        candidates = {
            path: replace(
                self.resolved(path, key),
                **{field_name: numeric_value},
            )
            for path in targets
        }
        if not all(candidate.valid for candidate in candidates.values()):
            return False
        for path, candidate in candidates.items():
            element = self.elements[path]
            if candidate == self.defaults[element.kind][key]:
                element.overrides.pop(key, None)
            else:
                element.overrides[key] = candidate
        return True
