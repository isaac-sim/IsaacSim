# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Export options widget for the URDF exporter UI."""

from __future__ import annotations

from functools import partial
from typing import Any

import omni.ui as ui
import omni.usd
from isaacsim.gui.components import CheckBox, DropDown, StringField
from pxr import Sdf, Usd

from .style import get_option_style


class OptionWidget:
    """Builds and manages the export options panel."""

    _CURRENT_STAGE_VARIANT = "Current Stage"

    def __init__(self) -> None:
        self._make_urdf_1_0_compatible = False
        self._mesh_dir = "meshes"
        self._mesh_path_prefix = "./"
        self._root = None
        self._variant_root = None
        self._visualize_collision_meshes = False
        self._package_name = ""
        self._use_physx_inertia = True
        self._export_duplicate_ghost_links = False
        self._variant_selections: dict[str, str] = {}
        self._variant_dropdowns: dict[str, DropDown] = {}
        self._variant_frame = None

    @property
    def make_urdf_1_0_compatible(self) -> bool:
        """Check whether URDF 1.0 compatibility output is selected.

        Returns:
            True when the exporter emits URDF 1.0 compatibility output, or
            False when it emits URDF 1.2 output.

        Example:

        .. code-block:: python

            >>> options = OptionWidget()
            >>> print(options.make_urdf_1_0_compatible)
            False
        """
        return self._make_urdf_1_0_compatible

    @property
    def mesh_dir_name(self) -> str:
        """Mesh directory name."""
        return self._mesh_dir or "meshes"

    @property
    def mesh_path_prefix(self) -> str:
        """Mesh path prefix."""
        return self._mesh_path_prefix

    @property
    def root_prim_path(self) -> str | None:
        """Root prim path."""
        return self._root

    @property
    def variant_root_prim_path(self) -> str | None:
        """Get the prim path whose variant sets control export composition.

        Returns:
            Configured variant root prim path, or None to use the stage default prim.

        Example:

        .. code-block:: python

            >>> options = OptionWidget()
            >>> print(options.variant_root_prim_path)
            None
        """
        return self._variant_root

    @property
    def visualize_collision_meshes(self) -> bool:
        """Whether to visualize collision meshes."""
        return self._visualize_collision_meshes

    @property
    def package_name(self) -> str:
        """ROS package name."""
        return self._package_name

    @property
    def use_physx_inertia(self) -> bool:
        """Whether to use PhysX-computed inertia."""
        return self._use_physx_inertia

    @property
    def export_duplicate_ghost_links(self) -> bool:
        """Whether to export colliding site ghost links with numeric suffixes."""
        return self._export_duplicate_ghost_links

    @property
    def variant_selections(self) -> dict[str, str]:
        """Get explicit root variant selections requested by the user."""
        return dict(self._variant_selections)

    def cleanup(self) -> None:
        """Reset widget state."""
        self._make_urdf_1_0_compatible = False
        self._mesh_dir = None
        self._mesh_path_prefix = ""
        self._root = None
        self._variant_root = None
        self._visualize_collision_meshes = False
        self._export_duplicate_ghost_links = False
        self._variant_selections.clear()
        self._variant_dropdowns.clear()
        self._variant_frame = None

    def _on_value_changed(self, param_name: str, new_value: Any) -> None:
        setattr(self, f"_{param_name}", new_value)

    def _on_root_changed(self, root_path: str) -> None:
        """Update the articulation root path."""
        self._root = root_path or None

    def _on_variant_root_changed(self, root_path: str) -> None:
        """Update the variant root path and rebuild available controls."""
        normalized_root = root_path or None
        if normalized_root == self._variant_root:
            return
        self._variant_root = normalized_root
        self._variant_selections.clear()
        if self._variant_frame is not None:
            self._variant_frame.rebuild()

    def _get_variant_root_prim(self, stage: Usd.Stage) -> Usd.Prim | None:
        """Get the variant root prim on a stage.

        Args:
            stage: Stage containing the variant root.

        Returns:
            Configured variant root, a stage fallback root, or None when the stage is empty.
        """
        root_path = self._variant_root
        if root_path and not root_path.startswith("/"):
            root_path = f"/{root_path}"
        root_prim = stage.GetPrimAtPath(root_path) if root_path else None
        if not root_prim or not root_prim.IsValid():
            root_prim = stage.GetDefaultPrim()
        if not root_prim or not root_prim.IsValid():
            children = list(stage.GetPseudoRoot().GetChildren())
            root_prim = children[0] if children else None
        return root_prim if root_prim and root_prim.IsValid() else None

    def _get_available_variant_sets(self) -> dict[str, list[str]]:
        """Get variant sets composed by the requested selections without changing the active stage."""
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return {}

        preview_session_layer = Sdf.Layer.CreateAnonymous("urdf_export_variant_preview.usda")
        preview_session_layer.TransferContent(stage.GetSessionLayer())
        preview_stage = Usd.Stage.Open(stage.GetRootLayer(), preview_session_layer)
        if preview_stage is None:
            return {}
        preview_stage.SetLoadRules(stage.GetLoadRules())

        root_prim = self._get_variant_root_prim(preview_stage)
        if root_prim is None:
            return {}
        root_path = root_prim.GetPath()

        for set_name, selection in self._variant_selections.items():
            variant_sets = root_prim.GetVariantSets()
            if set_name not in variant_sets.GetNames():
                continue
            variant_set = variant_sets.GetVariantSet(set_name)
            if selection not in variant_set.GetVariantNames():
                continue
            with Usd.EditContext(preview_stage, preview_session_layer):
                root_prim.GetVariantSet(set_name).SetVariantSelection(selection)
            preview_stage.Load(root_path, Usd.LoadWithDescendants)

        variant_sets = root_prim.GetVariantSets()
        return {
            set_name: list(variant_sets.GetVariantSet(set_name).GetVariantNames())
            for set_name in variant_sets.GetNames()
        }

    def _on_variant_selection_changed(self, set_name: str, selection: str) -> None:
        """Record or clear an explicit selection for one variant set."""
        if selection == self._CURRENT_STAGE_VARIANT:
            self._variant_selections.pop(set_name, None)
        else:
            self._variant_selections[set_name] = selection
        if self._variant_frame is not None:
            self._variant_frame.rebuild()

    def _build_variant_dropdowns(self) -> None:
        """Build one dropdown for each variant set on the selected root."""
        self._variant_dropdowns.clear()
        available_variant_sets = self._get_available_variant_sets()
        self._variant_selections = {
            set_name: selection
            for set_name, selection in self._variant_selections.items()
            if selection in available_variant_sets.get(set_name, ())
        }
        with ui.VStack(spacing=5, height=0):
            for set_name, variant_names in available_variant_sets.items():
                on_selection = partial(self._on_variant_selection_changed, set_name)
                dropdown = DropDown(
                    label=f"{set_name} Variant",
                    tooltip=(
                        f"{set_name} variant to export. Current Stage uses the composed selection, "
                        "or the first non-None variant when unselected."
                    ),
                    populate_fn=lambda names=variant_names: [self._CURRENT_STAGE_VARIANT, *names],
                    on_selection_fn=None,
                    keep_old_selections=False,
                    add_flourish=True,
                )
                self._variant_dropdowns[set_name] = dropdown
                dropdown.repopulate()
                selection = self._variant_selections.get(set_name)
                if selection is not None:
                    dropdown.set_selection(selection)
                dropdown.set_on_selection_fn(on_selection)

    def build(self) -> None:
        """Build the export options UI panel."""
        with ui.VStack(style=get_option_style(), spacing=5, height=0):
            CheckBox(
                "Make URDF 1.0 Compatible",
                default_value=False,
                tooltip="Export URDF 1.0 compatibility output instead of URDF 1.2.",
                on_click_fn=lambda v: self._on_value_changed("make_urdf_1_0_compatible", v),
            )

            StringField(
                "Mesh Folder Name",
                default_value="meshes",
                tooltip="Folder name for mesh files. Defaults to 'meshes'.",
                use_folder_picker=False,
                on_value_changed_fn=lambda v: self._on_value_changed("mesh_dir", v),
            )

            mesh_path_prefix_options = ["./", "file://", "package://"]
            self._mesh_path_prefix = "./"

            def on_mesh_path_prefix_changed(new_value: str) -> None:
                self._on_value_changed("mesh_path_prefix", new_value)
                self._mesh_path_prefix = new_value
                self._package_name_frame.visible = new_value == "package://"

            dropdown = DropDown(
                label="Mesh Path Prefix",
                tooltip="Prefix to add to URDF mesh filename values.",
                populate_fn=lambda: mesh_path_prefix_options,
                on_selection_fn=on_mesh_path_prefix_changed,
                keep_old_selections=False,
                add_flourish=True,
            )

            self._package_name_frame = ui.Frame()
            with self._package_name_frame:
                with ui.HStack():
                    ui.Spacer(width=20)
                    StringField(
                        "Package Name",
                        default_value="",
                        tooltip="Name of the ROS package for 'package://' mesh paths.",
                        on_value_changed_fn=lambda v: setattr(self, "_package_name", v),
                    )
            dropdown.repopulate()

            StringField(
                "Root Prim Path",
                default_value="",
                tooltip="Root prim path of the robot to be exported. Defaults to the default prim.",
                on_value_changed_fn=self._on_root_changed,
            )

            StringField(
                "Variant Root Prim Path",
                default_value="",
                tooltip="Prim path containing variant sets. Defaults to the stage default prim.",
                on_value_changed_fn=self._on_variant_root_changed,
            )

            ui.Label("Variant Sets")
            self._variant_frame = ui.Frame(build_fn=self._build_variant_dropdowns)
            self._variant_frame.rebuild()

            CheckBox(
                "Visualize Collisions",
                default_value=False,
                tooltip="Visualization collider meshes even if their visibility is disabled.",
                on_click_fn=lambda v: self._on_value_changed("visualize_collision_meshes", v),
            )

            CheckBox(
                "Export Duplicate Ghost Links",
                default_value=False,
                tooltip="Export site ghost links that collide with existing link names using numeric suffixes.",
                on_click_fn=lambda v: self._on_value_changed("export_duplicate_ghost_links", v),
            )
