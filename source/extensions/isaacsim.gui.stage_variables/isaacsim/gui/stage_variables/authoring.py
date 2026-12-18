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

"""Configure an existing robot ROS graph layer without rewriting its contents."""

from __future__ import annotations

import json
from typing import Any

import omni.client
import omni.kit.commands
from isaacsim.gui.stage_variables.graph_lifecycle import (
    _compose_preview,
    _graph_paths,
    get_edit_block_reason,
    guard_graph_edit,
)
from isaacsim.gui.stage_variables.usd_workaround import guard_expression_variable_edit
from pxr import Ar, Sdf, Usd


def get_authoring_block_reason(stage: Usd.Stage | None) -> str:
    """Explain why ROS layer setup cannot edit the current asset.

    Args:
        stage: Stage whose root layer will receive the setup.

    Returns:
        A user-facing reason, or an empty string when authoring is available.

    Example:

        .. code-block:: python

            reason = get_authoring_block_reason(stage)
    """
    if stage is None:
        return "Open the robot asset first."
    root = stage.GetRootLayer()
    if root is None:
        return "Open the robot asset first."
    if root.anonymous:
        return "Save the robot asset before configuring its ROS layer."
    file_format = root.GetFileFormat()
    if (
        Ar.IsPackageRelativePath(root.identifier)
        or not file_format.SupportsEditing()
        or not file_format.SupportsWriting()
    ):
        return (
            "The robot root cannot be edited and saved in place. "
            "Create a writable USD stage that references this robot, then configure that stage."
        )
    if not root.permissionToEdit:
        return "The root layer is read-only."
    if "ROS" in stage.GetSessionLayer().expressionVariables:
        return "Remove the session-layer ROS override before configuring the root layer."
    if "ROS" in root.expressionVariables and type(root.expressionVariables["ROS"]) is not bool:
        return "The existing ROS variable must be a boolean."
    return get_edit_block_reason(stage)


def _read_sublayers(layer: Sdf.Layer) -> tuple[tuple[str, Sdf.LayerOffset], ...]:
    """Read ordered sublayer paths and their offsets.

    Args:
        layer: Layer whose sublayer metadata is inspected.

    Returns:
        Ordered path and offset pairs.
    """
    return tuple(zip(layer.subLayerPaths, layer.subLayerOffsets))


def _resolve_layer(root: Sdf.Layer, path: str) -> Sdf.Layer:
    """Open a literal layer path relative to the asset being configured.

    Args:
        root: Anchor layer for relative input paths.
        path: Literal path selected by the user.

    Returns:
        The resolved USD layer.

    Raises:
        ValueError: The path is empty, an expression, unavailable, or the root itself.
    """
    if not isinstance(path, str) or not path.strip() or Sdf.VariableExpression.IsExpression(path):
        raise ValueError("Choose an existing USD graph layer, not an expression.")
    resolved = Sdf.ComputeAssetPathRelativeToLayer(root, path.strip())
    missing_message = f"Could not open ROS layer: {resolved}. Use Browse to choose an existing USD layer."
    try:
        layer = Sdf.Layer.FindOrOpen(resolved)
    except Exception as error:
        raise ValueError(missing_message) from error
    if layer is None:
        raise ValueError(missing_message)
    if layer == root or layer.anonymous:
        raise ValueError("Choose a saved ROS graph layer separate from the robot's root layer.")
    return layer


def get_ros_layer_setup_error(stage: Usd.Stage | None, layer_path: str, enabled: bool = False) -> str:
    """Explain a setup error without authoring USD or adding an undo entry.

    Args:
        stage: Stage whose root anchors relative layer paths.
        layer_path: Existing graph layer selected by the user.
        enabled: Default ROS value requested by the user.

    Returns:
        A user-facing error, or an empty string when both ROS states compose correctly.

    Example:

        .. code-block:: python

            reason = get_ros_layer_setup_error(stage, "../Payloads/ros.usda")
    """
    reason = get_authoring_block_reason(stage)
    if reason:
        return reason
    try:
        ConfigureRosLayerCommand(stage, layer_path, enabled)._prepare()
    except (RuntimeError, ValueError, TypeError) as error:
        return str(error)
    return ""


def _validate_graph_layer(
    stage: Usd.Stage, layer: Sdf.Layer, metadata_root: Sdf.Layer | None = None
) -> tuple[Sdf.Path, ...]:
    """Check that a layer defines only graphs beneath existing robot prims.

    Args:
        stage: Stage containing the unconditional robot.
        layer: Prepared ROS graph layer to include conditionally.
        metadata_root: Original root for checking copied layer metadata during preview composition.
            None uses the stage's root layer.

    Returns:
        Authored graph paths.

    Raises:
        ValueError: The layer is not a self-contained graph layer or conflicts with the robot.
    """
    if layer.subLayerPaths:
        raise ValueError("Choose a graph layer with its complete graphs in this file, without additional sublayers.")
    root = metadata_root if metadata_root is not None else stage.GetRootLayer()
    copied_stage_fields = {
        "upAxis",
        "metersPerUnit",
        "framesPerSecond",
        "timeCodesPerSecond",
        "startTimeCode",
        "endTimeCode",
        "framePrecision",
        "colorConfiguration",
        "colorManagementSystem",
        "renderSettingsPrimPath",
    }
    for key in set(layer.pseudoRoot.ListInfoKeys()) - {"defaultPrim", "comment", "documentation", "customLayerData"}:
        # Create Sublayer copies root metadata. Accept only unchanged settings already owned by the root.
        if key in copied_stage_fields and root.pseudoRoot.HasInfo(key):
            if layer.pseudoRoot.GetInfo(key) == root.pseudoRoot.GetInfo(key):
                continue
        elif key == "expressionVariables":
            values = dict(root.expressionVariables)
            if all(
                name in values
                and (
                    (type(value) is type(values[name]) and value == values[name])
                    or (name == "ROS" and type(value) is bool and type(values[name]) is bool)
                )
                for name, value in layer.expressionVariables.items()
            ):
                # Root ROS overrides its copied default, including after this command changes that default.
                continue
        raise ValueError(
            "Keep changed stage settings, additional variables, and relocation metadata outside the ROS layer."
        )
    prims = []

    def collect(path: Sdf.Path) -> None:
        """Collect authored prim specifications.

        Args:
            path: Path visited in the selected layer.
        """
        spec = layer.GetPrimAtPath(path)
        if spec is not None and path != Sdf.Path.absoluteRootPath:
            prims.append(spec)

    layer.Traverse(Sdf.Path.absoluteRootPath, collect)
    graphs = tuple(spec.path for spec in prims if spec.typeName == "OmniGraph" and spec.specifier == Sdf.SpecifierDef)
    if not graphs:
        raise ValueError("The selected layer must contain defined OmniGraph graphs.")
    # Inspect all non-graph attributes first: playback can also leave empty overs that fail validation earlier.
    joint_state_attributes = {
        "state:angular:physics:position",
        "state:angular:physics:velocity",
        "state:linear:physics:position",
        "state:linear:physics:velocity",
    }
    for spec in prims:
        if any(spec.path.HasPrefix(path) for path in graphs):
            continue
        for attribute in spec.attributes.values():
            if attribute.name in joint_state_attributes:
                raise ValueError(
                    "Did you click Play while the ROS layer was set as the Authoring Layer?\n\n"
                    f"Joint simulation-state attributes were found outside the graphs: {attribute.path}.\n\n"
                    "Stop simulation and set Root Layer as the Authoring Layer before playing again. "
                    "Keep your ROS graphs. Remove unintended joint-state overrides from the ROS layer, "
                    "or move intended state settings to the base layer. "
                    "Use Save Layer for the corrected ROS layer and retry."
                )
    for spec in prims:
        if spec.path.ContainsPrimVariantSelection() or any(
            spec.HasInfo(key)
            for key in (
                "references",
                "payload",
                "inheritPaths",
                "specializes",
                "variantSelection",
                "variantSetNames",
                "relocates",
            )
        ):
            raise ValueError(
                "Use complete graph definitions without references, payloads, or variants in the ROS layer."
            )
        inside_graph = any(spec.path.HasPrefix(path) for path in graphs)
        if inside_graph:
            if spec.typeName not in ("", "OmniGraph", "OmniGraphNode", "Scope"):
                raise ValueError(f"Keep physical content outside the ROS layer: {spec.path}.")
            existing = stage.GetPrimAtPath(spec.path)
            if existing and any(item.layer != layer for item in existing.GetPrimStack()):
                raise ValueError(
                    f"Graph content already exists in another layer at {spec.path}. Move those opinions first."
                )
        else:
            is_graph_container = (
                spec.specifier == Sdf.SpecifierDef
                and spec.typeName in ("", "Scope", "Xform")
                and not spec.properties
                and not (set(spec.ListInfoKeys()) - {"specifier", "typeName"})
                and spec.path.GetParentPath() != Sdf.Path.absoluteRootPath
                and any(path.HasPrefix(spec.path) for path in graphs)
            )
            if is_graph_container:
                # Native graph tools define empty organizational parents in the graph layer.
                existing = stage.GetPrimAtPath(spec.path)
                if existing and any(item.layer != layer for item in existing.GetPrimStack()):
                    raise ValueError(f"The ROS graph container conflicts with existing content at {spec.path}.")
                continue
            if (
                spec.specifier != Sdf.SpecifierOver
                or spec.typeName
                or spec.properties
                or set(spec.ListInfoKeys()) - {"specifier"}
                or not any(path.HasPrefix(spec.path) for path in graphs)
            ):
                raise ValueError(f"Keep robot definitions and non-graph opinions outside the ROS layer: {spec.path}.")
            existing = stage.GetPrimAtPath(spec.path)
            if not existing or not existing.IsDefined() or not existing.IsActive():
                raise ValueError(f"The robot must already contain the graph ancestor {spec.path}.")
    for path in graphs:
        if path.GetParentPath() == Sdf.Path.absoluteRootPath:
            raise ValueError("Place the ROS graphs beneath the robot's existing prim hierarchy.")
    return graphs


def _find_layer_entry(
    root: Sdf.Layer, layer: Sdf.Layer, entries: tuple[tuple[str, Sdf.LayerOffset], ...]
) -> int | None:
    """Find one existing direct or ROS-conditional inclusion of a graph layer.

    Args:
        root: Anchor for the authored paths.
        layer: Selected graph layer.
        entries: Current ordered root sublayers.

    Returns:
        Matching index, or None when this is a new inclusion.

    Raises:
        ValueError: The layer occurs more than once or has an unsupported condition.
    """
    matches = []
    for index, (path, _) in enumerate(entries):
        candidate = path
        if Sdf.VariableExpression.IsExpression(path):
            expression = Sdf.VariableExpression(path)
            on = expression.Evaluate({**dict(root.expressionVariables), "ROS": True})
            if on.errors or not isinstance(on.value, str) or not on.value:
                continue
            candidate = on.value
        resolved = Sdf.ComputeAssetPathRelativeToLayer(root, candidate)
        if resolved not in (layer.identifier, layer.realPath, layer.resolvedPath):
            found = Sdf.Layer.Find(resolved)
            if found != layer:
                continue
        if Sdf.VariableExpression.IsExpression(path):
            off = expression.Evaluate({"ROS": False})
            on = expression.Evaluate({"ROS": True})
            if off.errors or on.errors or off.value not in (None, "") or on.value != candidate:
                raise ValueError(
                    "The selected layer already uses another condition. Preserve or edit that setup first."
                )
        matches.append(index)
    if len(matches) > 1:
        raise ValueError("The ROS layer is included more than once. Remove duplicate inclusions first.")
    return matches[0] if matches else None


class ConfigureRosLayerCommand(omni.kit.commands.Command):
    """Add a conditional ROS sublayer and default to the open asset without saving.

    Args:
        stage: Stage whose root layer receives the setup.
        layer_path: Existing graph-only USD layer, absolute or relative to the root.
        enabled: Default ROS value to author on the root layer.

    Example:

        .. code-block:: python

            omni.kit.commands.execute(
                "ConfigureRosLayer", stage=stage, layer_path="./Payloads/Ros/ros.usd", enabled=False
            )
    """

    def __init__(self, stage: Usd.Stage, layer_path: str, enabled: bool = False) -> None:
        if type(enabled) is not bool:
            raise TypeError("The default ROS value must be a boolean.")
        self._stage: Usd.Stage = stage
        #: Stage whose root layer owns this configuration.
        self._layer_path: str = layer_path
        #: Literal path to the existing graph layer.
        self._enabled: bool = enabled
        #: ROS default requested by the author.
        self._root: Sdf.Layer | None = stage.GetRootLayer() if stage is not None else None
        #: Original root retained to detect stage replacement.
        self._before_sublayers: tuple[tuple[str, Sdf.LayerOffset], ...] | None = None
        #: Ordered paths and offsets before the first successful edit.
        self._after_sublayers: tuple[tuple[str, Sdf.LayerOffset], ...] | None = None
        #: Expected sublayer list used to reject unrelated edits during undo.
        self._had_variable: bool = False
        #: Whether the root originally authored ROS.
        self._previous: bool | None = None
        #: Previous ROS value restored by undo.
        self._had_field: bool = False
        #: Whether an expression-variable dictionary originally existed.
        self._applied: bool = False
        #: Whether this command has an applied root-layer edit awaiting undo.

    def _validate(self) -> tuple[Sdf.Layer, tuple[Sdf.Path, ...]]:
        """Validate the current asset and selected graph layer before an edit.

        Returns:
            Resolved layer and the graph paths that it defines.

        Raises:
            ValueError: The setup is invalid or cannot be edited now.
        """
        reason = get_authoring_block_reason(self._stage)
        if reason:
            raise ValueError(reason)
        if self._stage.GetRootLayer() != self._root:
            raise ValueError("The root layer changed. Reopen ROS Layer Setup.")
        with Ar.ResolverContextBinder(self._stage.GetPathResolverContext()):
            layer = _resolve_layer(self._root, self._layer_path)
            if layer == self._stage.GetSessionLayer():
                raise ValueError("The session layer cannot be used as a ROS graph layer.")
            graphs = _validate_graph_layer(self._stage, layer)
        return layer, graphs

    def _apply(
        self,
        values: dict[str, Any] | None,
        sublayers: tuple[tuple[str, Sdf.LayerOffset], ...],
        *,
        applied: bool,
    ) -> None:
        """Apply both metadata fields under the existing USD and graph guards.

        Args:
            values: Root expression variables, or None to clear the field.
            sublayers: Complete ordered sublayer paths and offsets.
            applied: Whether the successful write leaves this command applied or undone.
        """
        root = self._root
        old_values = dict(root.expressionVariables) if root.HasExpressionVariables() else None
        old_sublayers = _read_sublayers(root)
        was_applied = self._applied
        with guard_graph_edit(self._stage, values, proposed_sublayers=sublayers):
            with guard_expression_variable_edit(
                self._stage, "ROS", has_override=values is not None and "ROS" in values
            ):
                try:
                    self._write(values, sublayers)
                    # Track the write before guard cleanup, which can itself fail.
                    self._applied = applied
                except Exception:
                    self._write(old_values, old_sublayers)
                    self._applied = was_applied
                    raise

    def _write(self, values: dict[str, Any] | None, sublayers: tuple[tuple[str, Sdf.LayerOffset], ...]) -> None:
        """Write one atomic root metadata update.

        Args:
            values: Root expression variables, or None to clear the field.
            sublayers: Ordered sublayer paths and offsets.
        """
        with Sdf.ChangeBlock():
            if values is None:
                self._root.ClearExpressionVariables()
            else:
                self._root.expressionVariables = values
            self._root.subLayerPaths = [path for path, _ in sublayers]
            for index, (_, offset) in enumerate(sublayers):
                self._root.subLayerOffsets[index] = offset

    def _prepare(self) -> tuple[tuple[tuple[str, Sdf.LayerOffset], ...], Sdf.Layer]:
        """Validate both ROS states and prepare the conditional sublayer list.

        Returns:
            Proposed sublayers and the selected graph layer, retained through the edit.

        Raises:
            ValueError: The setup would change robot content or fail to switch its graphs.
        """
        layer, graphs = self._validate()
        current = _read_sublayers(self._root)
        if self._before_sublayers is not None and current != self._before_sublayers:
            raise ValueError("The sublayer list changed after undo. Reopen ROS Layer Setup.")
        with Ar.ResolverContextBinder(self._stage.GetPathResolverContext()):
            index = _find_layer_entry(self._root, layer, current)
        if index is None and layer in self._stage.GetUsedLayers():
            raise ValueError(
                "The ROS layer is already used through another composition arc. Configure its owning asset."
            )
        relative = omni.client.make_relative_url(self._root.identifier, layer.identifier)
        if not relative:
            raise ValueError("Could not make a path from the robot asset to the ROS layer.")
        expression = f'`if(defined("ROS"), if(${{ROS}}, {json.dumps(relative, ensure_ascii=False)}))`'
        entries = list(current)
        if index is None:
            entries.insert(0, (expression, Sdf.LayerOffset()))
        else:
            entries[index] = (expression, entries[index][1])
        proposed = tuple(entries)
        values = dict(self._root.expressionVariables)
        expected_graphs = {str(path) for path in graphs}
        # Check both states, even when ROS defaults off and would otherwise hide bad composition.
        for enabled in (False, True):
            shadow = _compose_preview(self._stage, {**values, "ROS": enabled}, proposed)
            present = _graph_paths(shadow)
            _validate_graph_layer(shadow, layer, metadata_root=self._root)
            if enabled and not expected_graphs.issubset(present):
                raise ValueError("The ROS layer does not compose its graphs at the expected robot paths.")
            if not enabled and expected_graphs & present:
                raise ValueError(
                    "The ROS graphs would remain defined with ROS disabled. Remove duplicate opinions first."
                )
        if layer.dirty:
            raise ValueError(
                "Use Save Layer beside the ROS graph layer in Window > Layer before applying setup. "
                "Turning ROS off unloads that layer and could discard its unsaved edits."
            )
        return proposed, layer

    def do(self) -> None:
        """Validate and configure the graph layer, preserving unrelated root metadata."""
        proposed, layer = self._prepare()
        current = _read_sublayers(self._root)
        values = dict(self._root.expressionVariables)
        if self._before_sublayers is None:
            self._before_sublayers = current
            self._had_variable = "ROS" in values
            self._previous = values.get("ROS")
            self._had_field = self._root.HasExpressionVariables()
        self._after_sublayers = proposed
        self._apply({**values, "ROS": self._enabled}, proposed, applied=True)

    def undo(self) -> None:
        """Restore the prior ROS setup without overwriting unrelated variable values."""
        # Kit also calls `undo()` when `do()` fails before any edit was applied.
        if not self._applied:
            return
        reason = get_authoring_block_reason(self._stage)
        if reason:
            raise ValueError(reason)
        if self._after_sublayers is None or _read_sublayers(self._root) != self._after_sublayers:
            raise ValueError("The sublayer list changed after ROS setup. Undo those changes before undoing this setup.")
        values = dict(self._root.expressionVariables)
        if self._had_variable:
            values["ROS"] = self._previous
        else:
            values.pop("ROS", None)
        self._apply(values if values or self._had_field else None, self._before_sublayers, applied=False)
