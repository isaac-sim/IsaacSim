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

"""Release nodes in removed graphs while their USD definitions still exist."""

from __future__ import annotations

import sys
from dataclasses import dataclass
from typing import Any

from isaacsim.gui.stage_variables.graph_lifecycle import GraphReleaseError
from pxr import Usd


@dataclass(frozen=True)
class NodeReleasePlan:
    """Snapshot node identities and dependencies for graph removal.

    Args:
        order: Node paths in deletion order, with ROS context nodes last.
        owners: Graph path for each node path in the deletion order.
        handles: Native identity handle for each node path in the deletion order.
        context_input_dependencies: Connections from ordinary nodes to ROS context
            nodes, expressed as source and destination node paths.

    Example:

    .. code-block:: python

        >>> from isaacsim.gui.stage_variables.native_graph_release import NodeReleasePlan

        >>> plan = NodeReleasePlan(order=(), owners={}, handles={}, context_input_dependencies=())
        >>> print(plan.order)
        ()
    """

    order: tuple[str, ...]
    #: Node paths in deletion order, with `ROS2Context` nodes last.
    owners: dict[str, str]
    #: Native graph path owning each node in `order`.
    handles: dict[str, int]
    #: Native node identities used to detect changes before deletion.
    context_input_dependencies: tuple[tuple[str, str], ...]
    #: Source and destination paths for ordinary nodes connected to `ROS2Context` inputs.


def _consumer_first(nodes: set[str], edges: set[tuple[str, str]]) -> list[str]:
    """Order node paths so consumers precede their sources.

    Ignore connections with endpoints outside the supplied nodes. Within a
    dependency cycle, order node paths lexically.

    Args:
        nodes: Node paths to order.
        edges: Connections expressed as source and destination node paths.

    Returns:
        Node paths in deterministic deletion order.

    Raises:
        GraphReleaseError: If the dependency groups cannot be ordered.
    """
    outgoing = {path: set() for path in nodes}
    incoming = {path: set() for path in nodes}
    for source, destination in edges:
        if source in nodes and destination in nodes:
            outgoing[source].add(destination)
            incoming[destination].add(source)
    visited: set[str] = set()
    finished: list[str] = []
    for start in sorted(nodes):
        stack = [(start, False)]
        while stack:
            path, exiting = stack.pop()
            if exiting:
                finished.append(path)
            elif path not in visited:
                visited.add(path)
                stack.append((path, True))
                stack.extend((child, False) for child in sorted(outgoing[path], reverse=True) if child not in visited)
    components: list[set[str]] = []
    assigned: dict[str, int] = {}
    for start in reversed(finished):
        if start in assigned:
            continue
        component: set[str] = set()
        stack = [start]
        while stack:
            path = stack.pop()
            if path not in assigned:
                assigned[path] = len(components)
                component.add(path)
                stack.extend(sorted(incoming[path], reverse=True))
        components.append(component)
    dependencies = {index: set() for index in range(len(components))}
    for source, destinations in outgoing.items():
        for destination in destinations:
            if assigned[source] != assigned[destination]:
                dependencies[assigned[source]].add(assigned[destination])
    pending = set(dependencies)
    result: list[str] = []
    while pending:
        ready = [index for index in pending if not dependencies[index] & pending]
        if not ready:
            raise GraphReleaseError("Cannot order native graph dependencies.")
        for index in sorted(ready, key=lambda item: min(components[item])):
            result.extend(sorted(components[index]))
            pending.remove(index)
    return result


def plan_node_release(graphs: dict[str, Any]) -> NodeReleasePlan:
    """Inspect native connections without deleting nodes or changing USD.

    Skip invalid graph and node handles. Reject connections outside the selected
    graphs. Place ROS context nodes last, including after nodes feeding their inputs.

    Args:
        graphs: Native graphs keyed by their USD prim paths, selected for removal.

    Returns:
        Deletion order, node ownership and identity handles, and connections
        feeding ROS context nodes.

    Raises:
        GraphReleaseError: If node ownership is ambiguous, a dependency is invalid
            or outside the selected graphs, or dependencies cannot be ordered.

    Example:

    .. code-block:: python

        >>> from isaacsim.gui.stage_variables.native_graph_release import plan_node_release

        >>> plan = plan_node_release({})
        >>> print(plan.order)
        ()
    """
    nodes: dict[str, Any] = {}
    owners: dict[str, str] = {}
    handles: dict[str, int] = {}
    contexts: set[str] = set()
    for graph_path, graph in sorted(graphs.items()):
        if not graph.is_valid():
            continue
        for node in graph.get_nodes():
            if not node.is_valid():
                continue
            path = str(node.get_prim_path())
            owner = str(node.get_graph().get_path_to_graph())
            if owner != graph_path or path in nodes:
                raise GraphReleaseError(f"Native node ownership is ambiguous: {path}.")
            nodes[path], owners[path], handles[path] = node, owner, int(node.get_handle())
            if node.get_type_name().rsplit(".", 1)[-1] == "ROS2Context":
                contexts.add(path)
    edges: set[tuple[str, str]] = set()
    for path, node in nodes.items():
        for attribute in node.get_attributes():
            for downstream in attribute.get_downstream_connections():
                peer = downstream.get_node()
                if not peer or not peer.is_valid():
                    raise GraphReleaseError(f"Native downstream dependency is invalid: {path}.")
                edges.add((path, str(peer.get_prim_path())))
            for upstream in attribute.get_upstream_connections():
                peer = upstream.get_node()
                if not peer or not peer.is_valid():
                    raise GraphReleaseError(f"Native upstream dependency is invalid: {path}.")
                edges.add((str(peer.get_prim_path()), path))
    external = sorted(edge for edge in edges if edge[0] not in nodes or edge[1] not in nodes)
    if external:
        source, destination = external[0]
        raise GraphReleaseError(f"Cannot remove a graph with an external native connection: {source} -> {destination}.")
    ordinary = set(nodes) - contexts
    order = _consumer_first(ordinary, edges) + _consumer_first(contexts, edges)
    context_inputs = tuple(sorted(edge for edge in edges if edge[0] in ordinary and edge[1] in contexts))
    return NodeReleasePlan(tuple(order), owners, handles, context_inputs)


def release_with_controller(stage: Usd.Stage, graphs: dict[str, Any]) -> None:
    """Release selected native graph nodes while their USD definitions remain valid.

    Use this callback through ``guard_graph_edit`` on a stopped active stage so
    USD preservation checks and recovery of affected graphs are enforced.
    ROS context nodes release last. Connections outside the selected graphs
    cause rejection before any node is deleted. Native deletion does not author USD.

    Args:
        stage: Active USD stage containing the graph definitions during deletion.
        graphs: Native graphs keyed by their USD prim paths, selected for removal
            by the stage-variable preflight.

    Raises:
        GraphReleaseError: If the native graph module is unavailable, the release
            plan is invalid, node identity or USD ownership changes, or deletion
            fails. Its ``changed_graphs`` identifies graphs that may need recovery.

    Example:

    .. code-block:: python

        >>> import omni.usd
        >>> from isaacsim.gui.stage_variables.graph_lifecycle import guard_graph_edit
        >>> from isaacsim.gui.stage_variables.native_graph_release import release_with_controller
        >>> from isaacsim.gui.stage_variables.usd_workaround import guard_expression_variable_edit

        >>> stage = omni.usd.get_context().get_stage()
        >>> variables = dict(stage.GetRootLayer().expressionVariables)
        >>> variables["ROS"] = False
        >>> with guard_graph_edit(stage, variables, release=release_with_controller):
        ...     with guard_expression_variable_edit(stage, "ROS", has_override=True):
        ...         stage.GetRootLayer().expressionVariables = variables
        >>> print(stage.GetRootLayer().expressionVariables["ROS"])
        False
    """
    module = sys.modules.get("omni.graph.core")
    if module is None:
        raise GraphReleaseError("The native graph module is unavailable.")
    plan = plan_node_release(graphs)
    changed: set[str] = set()
    deleted_any = False
    try:
        for path in plan.order:
            # Earlier node releases can invalidate dependent handles. Never reuse snapshots.
            node = module.get_node_by_path(path)
            if not node or not node.is_valid():
                if not deleted_any:
                    raise RuntimeError(f"Native node disappeared before teardown began: {path}.")
                continue
            owner = plan.owners[path]
            if str(node.get_graph().get_path_to_graph()) != owner or int(node.get_handle()) != plan.handles[path]:
                raise RuntimeError(f"Native node changed identity during teardown: {path}.")
            prim = stage.GetPrimAtPath(owner)
            if not prim or not prim.IsDefined() or prim.GetTypeName() != "OmniGraph":
                raise RuntimeError(f"USD graph disappeared before native teardown: {owner}.")
            # A failed native call may already have changed its graph; recover conservatively.
            changed.add(owner)
            if not module.Controller.delete_node(node, update_usd=False, undoable=False):
                raise RuntimeError(f"Native node deletion failed: {path}.")
            deleted_any = True
    except Exception as error:
        # A release can also invalidate connected nodes in another removed graph.
        # Recovery still stays inside the preflight's exact removal scope.
        for path, owner in plan.owners.items():
            try:
                node = module.get_node_by_path(path)
                if not node or not node.is_valid() or int(node.get_handle()) != plan.handles[path]:
                    changed.add(owner)
            except Exception:
                changed.add(owner)
        raise GraphReleaseError(str(error), frozenset(changed)) from error
