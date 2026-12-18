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

"""Release affected graph resources before stopped stage-variable recomposition."""

from __future__ import annotations

import sys
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from typing import Any

from pxr import Ar, Sdf, Usd, UsdUtils


@dataclass(frozen=True)
class GraphEditPlan:
    """Describe graph-presence changes caused by proposed root variables.

    Args:
        removed: Graph paths absent after the proposed edit.
        added: Graph paths introduced by the proposed edit.

    Example:

    .. code-block:: python

        from isaacsim.gui.stage_variables.graph_lifecycle import GraphEditPlan

        plan = GraphEditPlan(removed=frozenset({"/Robot/ROSGraph"}), added=frozenset())
        print(sorted(plan.removed))
    """

    removed: frozenset[str]
    #: Paths of defined, active graphs removed by the edit.
    added: frozenset[str]
    #: Paths of defined, active graphs added by the edit.


class GraphReleaseError(RuntimeError):
    """Report which graphs may need recovery after a release failure.

    Args:
        message: Description of the release failure.
        changed_graphs: Graph paths whose native state may have changed before the failure.

    Example:

    .. code-block:: python

        from isaacsim.gui.stage_variables.graph_lifecycle import GraphReleaseError

        error = GraphReleaseError("Node deletion failed.", frozenset({"/Robot/ROSGraph"}))
        print(sorted(error.changed_graphs))
    """

    changed_graphs: frozenset[str]
    #: Paths of affected graphs that may require native-state recovery.

    def __init__(self, message: str, changed_graphs: frozenset[str] = frozenset()) -> None:
        super().__init__(message)
        self.changed_graphs = changed_graphs


def _graph_paths(stage: Usd.Stage) -> frozenset[str]:
    """Collect the defined, active OmniGraph paths in a stage.

    Args:
        stage: Stage whose composed graphs are inspected.

    Returns:
        Paths of the currently defined, active graphs.
    """
    return frozenset(
        str(prim.GetPath())
        for prim in Usd.PrimRange.Stage(stage, Usd.PrimAllPrimsPredicate)
        if prim.IsDefined() and prim.IsActive() and prim.GetTypeName() == "OmniGraph"
    )


def _clone_layer(
    original: Sdf.Layer,
    variables: dict[str, Any],
    proposed_sublayers: tuple[tuple[str, Sdf.LayerOffset], ...] | None = None,
) -> Sdf.Layer:
    """Copy a layer into memory with asset paths anchored to its original location.

    Args:
        original: Source layer to copy without modifying it.
        variables: Effective expression variables used to resolve conditional asset paths.
        proposed_sublayers: Replacement sublayer paths and offsets, or None to preserve the source entries.

    Returns:
        Anonymous layer with anchored asset paths.

    Raises:
        RuntimeError: An asset-path expression cannot be evaluated to a string.
    """
    clone = Sdf.Layer.CreateAnonymous("stage_variable_preflight.usda")
    clone.TransferContent(original)
    if proposed_sublayers is not None:
        clone.subLayerPaths = [path for path, _ in proposed_sublayers]
        for index, (_, offset) in enumerate(proposed_sublayers):
            clone.subLayerOffsets[index] = offset

    def anchor(path: str) -> str:
        """Resolve an asset path against the original layer.

        Args:
            path: Authored asset path or expression to evaluate.

        Returns:
            Anchored asset path, or an empty string for an omitted asset.

        Raises:
            RuntimeError: The expression cannot be evaluated to a string.
        """
        if not path:
            return path
        if Sdf.VariableExpression.IsExpression(path):
            evaluated = Sdf.VariableExpression(path).Evaluate(variables)
            if evaluated.errors:
                raise RuntimeError("Cannot predict graph changes: " + "; ".join(evaluated.errors))
            path = evaluated.value or ""
            if not isinstance(path, str):
                raise RuntimeError("Cannot predict a non-string expression used as an asset path.")
            if not path:
                return ""
        return Sdf.ComputeAssetPathRelativeToLayer(original, path)

    UsdUtils.ModifyAssetPaths(clone, anchor)
    return clone


def _compose_preview(
    stage: Usd.Stage,
    proposed_variables: dict[str, Any] | None,
    proposed_sublayers: tuple[tuple[str, Sdf.LayerOffset], ...] | None = None,
) -> Usd.Stage:
    """Compose proposed root metadata without modifying the source stage.

    Args:
        stage: Stage whose resolver context, session, population mask, and load rules are preserved.
        proposed_variables: Entire proposed root dictionary, or None to clear its metadata field.
        proposed_sublayers: Replacement sublayer paths and offsets, or None to preserve the root entries.

    Returns:
        Anonymous preview stage with anchored asset paths.

    Raises:
        RuntimeError: The hypothetical composition cannot be evaluated safely.
    """
    effective = {**(proposed_variables or {}), **dict(stage.GetSessionLayer().expressionVariables)}
    context = stage.GetPathResolverContext()
    with Ar.ResolverContextBinder(context):
        root = _clone_layer(stage.GetRootLayer(), effective, proposed_sublayers)
        if proposed_variables is None:
            root.ClearExpressionVariables()
        else:
            root.expressionVariables = proposed_variables
        session = _clone_layer(stage.GetSessionLayer(), effective)
        shadow = Usd.Stage.Open(root, session, context, load=Usd.Stage.LoadNone)
        shadow.SetPopulationMask(stage.GetPopulationMask())
        shadow.SetLoadRules(stage.GetLoadRules())
        shadow.MuteAndUnmuteLayers(stage.GetMutedLayers(), [])
        errors = shadow.GetCompositionErrors()
        if errors:
            raise RuntimeError("Cannot predict graph changes: " + str(errors[0]))
    return shadow


def plan_graph_edit(
    stage: Usd.Stage,
    proposed_variables: dict[str, Any] | None,
    proposed_sublayers: tuple[tuple[str, Sdf.LayerOffset], ...] | None = None,
) -> GraphEditPlan:
    """Predict graph removal/addition using anonymous, anchored layer clones.

    Args:
        stage: Stage to inspect without writing any of its layers.
        proposed_variables: Entire proposed root dictionary, or None to clear its metadata field.
        proposed_sublayers: Replacement sublayer paths and offsets, or None to preserve the root entries.

    Returns:
        Defined active OmniGraph paths removed or added by the proposed edit.

    Raises:
        RuntimeError: The hypothetical composition cannot be evaluated safely or would unload an unsaved layer.

    Example:

    .. code-block:: python

        import omni.usd
        from isaacsim.gui.stage_variables.graph_lifecycle import plan_graph_edit

        stage = omni.usd.get_context().get_stage()
        values = {**dict(stage.GetRootLayer().expressionVariables), "ROS": False}
        plan = plan_graph_edit(stage, values)
        print(sorted(plan.removed))
    """
    original = stage.GetRootLayer()
    if (
        proposed_variables == dict(original.expressionVariables)
        and (proposed_variables is not None or not original.HasExpressionVariables())
        and (
            proposed_sublayers is None
            or proposed_sublayers == tuple(zip(original.subLayerPaths, original.subLayerOffsets))
        )
    ):
        return GraphEditPlan(frozenset(), frozenset())
    # Keep the original layers alive while checking which ones the proposed stage would retain.
    layers = set(stage.GetUsedLayers())
    shadow = _compose_preview(stage, proposed_variables, proposed_sublayers)
    removed_layers = layers - set(shadow.GetUsedLayers()) - {original, stage.GetSessionLayer()}
    dirty_layers = sorted(layer.identifier for layer in removed_layers if layer.dirty)
    if dirty_layers:
        raise RuntimeError(
            "Use Save Layer before changing stage variables; the change would unload unsaved edits in: "
            + ", ".join(dirty_layers)
        )
    before, after = _graph_paths(stage), _graph_paths(shadow)
    return GraphEditPlan(before - after, after - before)


def _is_default_stage(stage: Usd.Stage) -> bool:
    """Check whether a stage belongs to Kit's default USD context.

    Args:
        stage: Stage whose context ownership is checked.

    Returns:
        Whether the default context owns the stage and its USD module is loaded.
    """
    usd = sys.modules.get("omni.usd")
    return usd is not None and usd.get_context().get_stage() == stage


def _is_stopped() -> bool:
    """Check the stopped simulation state through the shared app utilities.

    Returns:
        Whether the simulation is stopped rather than playing or paused.
    """
    from isaacsim.core.experimental.utils import app

    return app.is_stopped()


def get_edit_block_reason(stage: Usd.Stage) -> str:
    """Explain whether the timeline prevents a stage-variable edit.

    Args:
        stage: Stage whose editing availability is checked.

    Returns:
        A blocking message during playback or pause on the default stage, otherwise an empty string.

    Example:

    .. code-block:: python

        import omni.usd
        from isaacsim.gui.stage_variables.graph_lifecycle import get_edit_block_reason

        stage = omni.usd.get_context().get_stage()
        print(get_edit_block_reason(stage))
    """
    if _is_default_stage(stage) and not _is_stopped():
        return "Stop simulation before changing stage variables."
    return ""


def _native_graphs(module: Any) -> dict[str, Any]:
    """Collect valid native graphs by their USD paths.

    Args:
        module: Loaded OmniGraph core module that owns the graph registry.

    Returns:
        Mapping of graph paths to valid native graph handles.
    """
    return {str(graph.get_path_to_graph()): graph for graph in module.get_all_graphs() if graph.is_valid()}


def _get_release_operation() -> Callable[[Usd.Stage, dict[str, Any]], None]:
    """Load the native cleanup operation when the graph runtime needs it.

    Returns:
        Callable that releases the supplied native graphs without authoring USD.
    """
    from isaacsim.gui.stage_variables.native_graph_release import release_with_controller

    return release_with_controller


def _reload_defined(stage: Usd.Stage, graphs: dict[str, Any]) -> None:
    """Reload valid native graphs whose definitions remain in the stage.

    Args:
        stage: Stage that supplies the current graph definitions.
        graphs: Mapping of graph paths to native handles eligible for reload.
    """
    for path, graph in graphs.items():
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsDefined() and prim.IsActive() and prim.GetTypeName() == "OmniGraph" and graph.is_valid():
            graph.reload_from_stage()


@contextmanager
def guard_graph_edit(
    stage: Usd.Stage,
    proposed_variables: dict[str, Any] | None,
    *,
    proposed_sublayers: tuple[tuple[str, Sdf.LayerOffset], ...] | None = None,
    release: Callable[[Usd.Stage, dict[str, Any]], None] | None = None,
) -> Iterator[None]:
    """Release removed graph resources before the caller recomposes live USD.

    The caller must place its existing USD expression-source guard inside this guard.
    The optional callback supports isolated cleanup-failure tests.
    Edits that would unload layers with unsaved changes are rejected for every stage.
    Non-default stages never operate on Kit's global graph registry or timeline.

    Args:
        stage: Stage receiving the root-layer variable edit.
        proposed_variables: Entire proposed root dictionary, or None to clear its metadata field.
        proposed_sublayers: Replacement sublayer paths and offsets, or None to preserve the root entries.
        release: Optional native cleanup callback; None selects the standard Controller-based cleanup.

    Yields:
        Control to the caller while the root-layer variable edit is permitted.

    Raises:
        RuntimeError: The edit is unsafe, composition fails, or the stage changes during the operation.
        GraphReleaseError: Native cleanup fails and affected graphs require recovery.

    Example:

    .. code-block:: python

        import omni.usd
        from isaacsim.gui.stage_variables.graph_lifecycle import guard_graph_edit
        from isaacsim.gui.stage_variables.usd_workaround import guard_expression_variable_edit

        stage = omni.usd.get_context().get_stage()
        root = stage.GetRootLayer()
        values = {**dict(root.expressionVariables), "ROS": False}
        with guard_graph_edit(stage, values):
            with guard_expression_variable_edit(stage, "ROS", has_override=True):
                root.expressionVariables = values
        print(root.expressionVariables)
    """
    is_default_stage = _is_default_stage(stage)
    if not is_default_stage:
        retained = {stage.GetRootLayer(), stage.GetSessionLayer()}
        if not any(layer.dirty and layer not in retained for layer in stage.GetUsedLayers()):
            yield
            return
    if is_default_stage:
        reason = get_edit_block_reason(stage)
        if reason:
            raise RuntimeError(reason)
        if not stage.GetRootLayer().permissionToEdit:
            raise RuntimeError("The root layer is read-only.")
    plan = plan_graph_edit(stage, proposed_variables, proposed_sublayers)
    if not is_default_stage:
        yield
        return
    if not plan.removed and not plan.added:
        yield
        return
    if not _is_default_stage(stage) or not _is_stopped():
        raise RuntimeError("The stage or timeline changed during graph preflight. Stop the simulation and try again.")
    module = sys.modules.get("omni.graph.core")
    if module is None:
        yield
        return
    native = _native_graphs(module)
    removed = {path: native[path] for path in plan.removed if path in native}
    # Existing empty handles may need reconstruction when their USD definition returns.
    added = {path: native[path] for path in plan.added if path in native}
    root, session = stage.GetRootLayer(), stage.GetSessionLayer()
    before = (root.ExportToString(), session.ExportToString())
    cleanup = release or (_get_release_operation() if removed else None)
    if not _is_default_stage(stage) or not _is_stopped():
        raise RuntimeError("The stage or timeline changed during graph preflight. Stop the simulation and try again.")
    try:
        if cleanup is not None:
            cleanup(stage, removed)
        if before != (root.ExportToString(), session.ExportToString()):
            raise RuntimeError("Native graph shutdown unexpectedly modified USD; refusing the stage-variable edit.")
        if any(node.is_valid() for graph in removed.values() if graph.is_valid() for node in graph.get_nodes()):
            raise RuntimeError("Native graph shutdown left executable nodes; the stage variable was not changed.")
    except GraphReleaseError as error:
        # A rejected dependency plan has changed no graph and needs no reconstruction.
        changed = {path: graph for path, graph in removed.items() if path in error.changed_graphs}
        _reload_defined(stage, changed)
        raise
    except Exception:
        # Only affected graphs whose original USD definitions still exist can be rebuilt.
        _reload_defined(stage, removed)
        raise
    try:
        yield
    except Exception:
        _reload_defined(stage, removed)
        raise
    if not _is_default_stage(stage):
        raise RuntimeError("The default stage changed during the stage-variable edit.")
    empty_added = {
        path: graph
        for path, graph in added.items()
        if graph.is_valid() and not any(node.is_valid() for node in graph.get_nodes())
    }
    _reload_defined(stage, empty_added)
