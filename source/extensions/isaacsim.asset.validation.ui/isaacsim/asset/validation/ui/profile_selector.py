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

"""Shared settings-backed SimReady profile and version selection."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import carb.input
import carb.settings
import omni.ui as ui
from isaacsim.asset.validation.ui.profile_picker import ProfilePicker
from isaacsim.asset.validation.ui.profile_resolver import ProfileResolver
from isaacsim.asset.validation.ui.style import MUTED, SEARCH_GLYPH, build_icon_slot


def _profile_name_overrides(configured: Any) -> dict[str, str]:
    """Normalize the profileNames setting into a profile-id to label map.

    Args:
        configured: Raw ``profileNames`` setting value.

    Returns:
        Mapping of profile IDs to display-name overrides.
    """
    if not isinstance(configured, dict):
        return {}
    return {str(profile_id): str(label) for profile_id, label in configured.items() if str(profile_id) and str(label)}


def _pretty_profile_name(profile_id: str, overrides: dict[str, str] | None = None) -> str:
    """Convert a profile identifier into a readable selector label.

    Args:
        profile_id: Bundled SimReady profile identifier.
        overrides: Optional display-name overrides keyed by profile ID.

    Returns:
        Configured override when present, otherwise a generated pretty name.
    """
    if overrides and profile_id in overrides:
        return overrides[profile_id]
    parts = profile_id.split("-")
    if len(parts) > 1 and parts[-1] in {"Isaac", "Core"}:
        return f"{' '.join(parts[:-1])} ({parts[-1]})"
    return " ".join(parts)


def _filtered_profile_ids(available_ids: tuple[str, ...], configured: Any) -> tuple[str, ...]:
    """Exclude configured profile IDs from the available selector options.

    Args:
        available_ids: All discovered profile IDs.
        configured: Raw ``profileFilter`` setting listing IDs to exclude.

    Returns:
        Profile IDs remaining after exclusion.
    """
    if isinstance(configured, str):
        excluded = {configured}
    elif isinstance(configured, (list, tuple)):
        excluded = {str(profile_id) for profile_id in configured}
    else:
        excluded = set()
    return tuple(profile_id for profile_id in available_ids if profile_id not in excluded)


@dataclass(frozen=True)
class ProfileSelection:
    """Explicit profile and version requested by a UI client.

    Args:
        profile_id: Exact SimReady profile identifier.
        version: Exact profile version.

    Example:

        .. code-block:: python

            selection = ProfileSelection("Robot-Body", "3.1.0")
    """

    profile_id: str
    version: str


class ProfileCatalog:
    """Read permitted profiles and labels from the validator UI settings.

    Args:
        resolver: Resolver supplying available profiles and versions. Pass ``None`` to
            discover profiles using the enabled validator extension.

    Example:

        .. code-block:: python

            catalog = ProfileCatalog()
            for profile_id, label in zip(catalog.ids, catalog.labels):
                print(profile_id, label)
    """

    def __init__(self, resolver: ProfileResolver | None = None) -> None:
        self.resolver = resolver or ProfileResolver()
        settings = carb.settings.get_settings()
        prefix = "/exts/isaacsim.asset.validation.ui/"
        self.ids = _filtered_profile_ids(self.resolver.profile_ids, settings.get(prefix + "profileFilter"))
        names = _profile_name_overrides(settings.get(prefix + "profileNames"))
        self.labels = tuple(_pretty_profile_name(profile_id, names) for profile_id in self.ids)


class ProfileSelector:
    """Reusable searchable profile field with an explicit version selector.

    Args:
        on_changed: Callback receiving a committed selection.
        catalog: Optional shared catalog of permitted profiles.
        popup: Use transparent modal popup ownership inside a modal host.

    Example:

        .. code-block:: python

            window = ui.Window("Profile selection")
            with window.frame:
                selector = ProfileSelector()
    """

    def __init__(
        self,
        on_changed: Callable[[ProfileSelection], None] | None = None,
        catalog: ProfileCatalog | None = None,
        *,
        popup: bool = False,
    ) -> None:
        self._popup = popup
        self.catalog = catalog or ProfileCatalog()
        self._on_changed = on_changed
        self.selection: ProfileSelection | None = None
        self._label_model = ui.SimpleStringModel("Select a profile...")
        self.picker: ProfilePicker | None = None
        self._versions: tuple[str, ...] = ()
        self.frame = ui.Frame(width=517, height=22)
        with self.frame:
            with ui.HStack(height=22, spacing=12):
                with ui.ZStack(width=310, height=22):
                    self.field = ui.StringField(
                        self._label_model,
                        read_only=True,
                        width=310,
                        height=22,
                        identifier="simready_profile",
                        tooltip="Search available profiles",
                        style={"padding": 4},
                    )
                    with ui.HStack():
                        ui.Spacer()
                        self.search_icon = build_icon_slot(SEARCH_GLYPH, MUTED)
                self.field.set_mouse_pressed_fn(lambda x, y, button, modifiers: self.open() if button == 0 else None)
                self.field.set_key_pressed_fn(self._on_field_key)
                ui.Label("Version", width=43, height=22, name="muted")
                self._version_frame = ui.Frame(width=140, height=22)
                self._version_frame.set_build_fn(self._build_versions)
        if self.catalog.ids:
            profile_id = "Robot-Body" if "Robot-Body" in self.catalog.ids else self.catalog.ids[0]
            self.select(profile_id, notify=False)

    def select(self, profile_id: str, version: str | None = None, *, notify: bool = True) -> None:
        """Commit one permitted profile and available version.

        Repeating the current selection leaves the controls and callback unchanged.

        Args:
            profile_id: Profile ID permitted by the selector's catalog.
            version: Available version to select. Pass ``None`` or an empty value to
                select the first version returned by the resolver.
            notify: Whether a changed selection invokes the selection callback.

        Raises:
            ValueError: If the profile is excluded or the requested version is unavailable.

        Example:

            .. code-block:: python

                if selector.catalog.ids:
                    selector.select(selector.catalog.ids[0], notify=False)
        """
        if profile_id not in self.catalog.ids:
            raise ValueError(f"Profile is not available in the selector: {profile_id}")
        versions = self.catalog.resolver.versions(profile_id)
        version = version or versions[0]
        if version not in versions:
            raise ValueError(f"Profile version is unavailable: {profile_id}@{version}")
        selection = ProfileSelection(profile_id, version)
        if selection == self.selection:
            return
        self.selection = selection
        self._versions = versions
        self._label_model.set_value(self.catalog.labels[self.catalog.ids.index(profile_id)])
        self._version_frame.rebuild()
        if notify and self._on_changed is not None:
            self._on_changed(selection)

    def _build_versions(self) -> None:
        index = self._versions.index(self.selection.version) if self.selection is not None else 0
        self.version_combo = ui.ComboBox(
            index,
            *self._versions,
            width=140,
            height=22,
            style={"padding": 4, "margin": 0},
            identifier="simready_version",
        )
        self.version_combo.model.add_item_changed_fn(self._on_version_changed)

    def _on_version_changed(self, model: ui.AbstractItemModel, item: ui.AbstractItem) -> None:
        index = model.get_item_value_model().as_int
        if self.selection is not None and 0 <= index < len(self._versions):
            self.select(self.selection.profile_id, self._versions[index])

    def _on_field_key(self, key: int, modifiers: int, down: bool) -> None:
        if down and carb.input.KeyboardInput(key) in (
            carb.input.KeyboardInput.ENTER,
            carb.input.KeyboardInput.NUMPAD_ENTER,
            carb.input.KeyboardInput.SPACE,
            carb.input.KeyboardInput.DOWN,
        ):
            self.open()

    def open(self) -> None:
        """Open transient search anchored to this field.

        Call after the field is laid out. A disabled selector does not open search.

        Example:

            .. code-block:: python

                selector.open()
        """
        if not self.frame.enabled:
            return
        if self.picker is not None and self.picker.visible:
            self.picker.focus()
            return
        self.close()
        self.picker = ProfilePicker(
            tuple(zip(self.catalog.ids, self.catalog.labels)),
            self.selection.profile_id if self.selection else None,
            self.select,
            self.field,
            popup=self._popup,
        )

    def close(self) -> None:
        """Release any transient search window.

        Dismiss search without changing the committed profile or version.

        Example:

            .. code-block:: python

                selector.close()
        """
        if self.picker is not None:
            self.picker.destroy()
            self.picker = None

    def destroy(self) -> None:
        """Release field callbacks and owned popup resources.

        Call when the owning UI is destroyed. The selector cannot be reused afterward.

        Example:

            .. code-block:: python

                selector.destroy()
        """
        self.close()
        self._on_changed = None
        self.field.set_mouse_pressed_fn(None)
        self.field.set_key_pressed_fn(None)
        self.frame.clear()
