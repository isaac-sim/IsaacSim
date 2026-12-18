# SPDX-FileCopyrightText: Copyright (c) 2020-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Share per-instance handle lifetime and error handling across graph adapters."""

from __future__ import annotations

from importlib import import_module
from typing import Any

import omni.graph.core as og
from isaacsim.core.nodes import BaseResetNode
from isaacsim.robot_motion.nodes.impl.objects import ObjectSlot
from isaacsim.robot_motion.nodes.impl.runtime import ControllerRunner


class NodeState(BaseResetNode):
    """Keep transient resources isolated to one node and graph instance."""

    def __init__(self) -> None:
        self.scope: tuple[str, int] | None = None
        self.slots: dict[str, ObjectSlot] = {}
        self.runner = ControllerRunner()
        self.signature: tuple | None = None
        self.resource: Any = None
        super().__init__(initialize=False)

    def slot(self, name: str) -> ObjectSlot:
        """Get a producer-owned output slot.

        Args:
            name: Output pin name.

        Returns:
            The output's managed slot.
        """
        if self.scope is None:
            raise RuntimeError("Node instance scope has not been initialized.")
        if name not in self.slots:
            self.slots[name] = ObjectSlot(self.scope)
        return self.slots[name]

    def custom_reset(self) -> None:
        """Invalidate published objects and discard controller and simulation resources."""
        self.runner.close()
        for slot in self.slots.values():
            slot.close()
        self.signature = None
        self.resource = None

    def dispose(self) -> None:
        """Release handles, controller claims, and the timeline observer."""
        self.custom_reset()
        self.reset()


class GraphNode:
    """Provide OGN instance hooks and fail-closed execution for Python adapter nodes."""

    @classmethod
    def _database(cls) -> Any:
        name = cls.__name__ + "Database"
        return getattr(import_module("isaacsim.robot_motion.nodes.ogn." + name), name)

    @classmethod
    def init_instance(cls, node: Any, graph_instance_id: int) -> None:
        """Bind an instance to its graph-scoped object namespace.

        Args:
            node: OmniGraph node.
            graph_instance_id: Graph instance identifier supplied by OGN.
        """
        state = cls._database().get_internal_state(node, graph_instance_id)
        state.scope = (node.get_graph().get_path_to_graph(), graph_instance_id)

    @classmethod
    def release_instance(cls, node: Any, graph_instance_id: int) -> None:
        """Dispose of all state when a graph instance is removed.

        Args:
            node: OmniGraph node being removed.
            graph_instance_id: Graph instance identifier.
        """
        state = cls._database().get_internal_state(node, graph_instance_id)
        if state is not None:
            state.dispose()

    @staticmethod
    def internal_state() -> NodeState:
        """Create isolated per-instance state.

        Returns:
            Newly allocated node state.
        """
        return NodeState()

    @staticmethod
    def compute_adapter(db: Any, node_type: type) -> bool:
        """Execute an adapter, invalidating its old output before any fallible work.

        Args:
            db: Generated OGN database.
            node_type: Concrete adapter class.

        Returns:
            Whether a valid current result was produced.
        """
        db.outputs.execOut = og.ExecutionAttributeState.DISABLED
        state = db.per_instance_state
        # Constructors preserve their cached resources, but every output must be
        # republished successfully before another consumer can use it.
        for slot in state.slots.values():
            slot.invalidate()
        node_type.clear_outputs(db)
        try:
            if not node_type.evaluate(db):
                return False
        except Exception as error:
            for slot in state.slots.values():
                slot.invalidate()
            node_type.clear_outputs(db)
            db.log_error(f"{node_type.__name__} failed: {error}")
            return False
        db.outputs.execOut = og.ExecutionAttributeState.ENABLED
        return True

    @staticmethod
    def clear_outputs(db: Any) -> None:
        """Clear all adapter-specific output pins.

        Args:
            db: Generated OGN database.
        """
        raise NotImplementedError

    @staticmethod
    def evaluate(db: Any) -> bool:
        """Compute and publish the current adapter result.

        Args:
            db: Generated OGN database.

        Returns:
            Whether a valid output is available.
        """
        raise NotImplementedError
