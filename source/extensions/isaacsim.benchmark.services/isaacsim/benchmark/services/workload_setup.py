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

"""Shared setup operations for benchmark workloads."""

from __future__ import annotations

import time
import uuid
from collections.abc import Callable, Iterator, Sequence
from contextlib import contextmanager
from typing import Any


def viewport_products(enabled: bool = True) -> list[str]:
    """Return the required viewport product, or explicitly disable rendering coverage.

    Args:
        enabled: Whether viewport render products belong to the workload.

    Returns:
        Active viewport render-product paths, or an empty list when disabled.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.workload_setup import viewport_products

        benchmark.finish_loading(viewport_products(not headless))
    """
    if not enabled:
        return []
    from omni.kit.viewport.utility import get_active_viewport

    viewport = get_active_viewport()
    if viewport is None or not viewport.render_product_path:
        raise RuntimeError("Enabled viewport requires a render product")
    return [viewport.render_product_path]


def set_articulation_defaults(robots: Any, positions: Any) -> None:
    """Save explicit root and joint defaults before loading readiness.

    Args:
        robots: Articulation view containing the benchmark robot population.
        positions: Ordered robot or environment positions to set or validate.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.workload_setup import set_articulation_defaults

        set_articulation_defaults(robots, robot_positions)
        robots.reset_to_default_state()
    """
    _, orientations = robots.get_world_poses()
    robots.set_default_state(
        positions=positions,
        orientations=orientations.numpy().copy(),
        linear_velocities=[0.0, 0.0, 0.0],
        angular_velocities=[0.0, 0.0, 0.0],
        dof_positions=robots.get_dof_positions().numpy().copy(),
        dof_velocities=0.0,
        dof_efforts=0.0,
    )


def read_graph_render_products(node_paths: Sequence[str], timeout_seconds: float = 120.0) -> list[str]:
    """Return the render products that OmniGraph nodes created, updating the paused app until all exist.

    Graphs create their render products on playback ticks; run those ticks first with
    ``fixed_step_start.play_fixed_updates``. Updates here never play the timeline.

    Args:
        node_paths: Render-product node paths whose ``outputs:renderProductPath`` must resolve.
        timeout_seconds: Positive wall-clock budget in seconds.

    Returns:
        Render-product paths in node order.

    Raises:
        ValueError: If a node is missing or two nodes share a render product.
        TimeoutError: If a render product does not appear within the budget.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.fixed_step_start import play_fixed_updates
        from isaacsim.benchmark.services.workload_setup import read_graph_render_products

        play_fixed_updates(2)
        lidar_node = "/Robots/Robot_0/chassis_link/sensors/XT_32/ROS_LidarRTX/RenderProduct"
        products = read_graph_render_products([lidar_node])
    """
    import omni.graph.core as og
    import omni.kit.app
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    for node in node_paths:
        if not stage.GetPrimAtPath(node):
            raise ValueError(f"Missing render-product graph node: {node}")
    deadline = time.monotonic() + timeout_seconds
    while True:
        paths = [og.Controller.attribute(node + ".outputs:renderProductPath").get() for node in node_paths]
        if all(path and stage.GetPrimAtPath(path) for path in paths):
            if len(set(paths)) != len(paths):
                raise ValueError("Render-product graph nodes share a render product")
            return paths
        if time.monotonic() >= deadline:
            missing = [node for node, path in zip(node_paths, paths) if not path or not stage.GetPrimAtPath(path)]
            raise TimeoutError(f"Graph render products did not appear: {missing}")
        omni.kit.app.get_app().update()


def sequence_drive_graph(graph: str, nodes: Sequence[str]) -> None:
    """Execute a drive graph's action nodes in a fixed order on each playback tick.

    Robot drive graphs often connect a subscriber, a controller, and an articulation writer to one
    playback tick. Their data connections do not order action-node execution, so a queued command
    could be applied one tick late on some runs. Configure this before playback and loading readiness.

    Args:
        graph: OmniGraph path whose ``on_playback_tick`` node drives the action nodes.
        nodes: Action-node names, relative to ``graph``, in execution order.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.workload_setup import sequence_drive_graph

        sequence_drive_graph(
            "/Robots/Robot_0/differential_drive",
            ("ros2_subscribe_twist", "differential_controller_01", "articulation_controller_01"),
        )
    """
    import omni.graph.core as og

    sequence = graph + "/benchmark_drive_sequence"
    og.Controller.edit(
        graph, {og.Controller.Keys.CREATE_NODES: [("benchmark_drive_sequence", "omni.graph.action.Multisequence")]}
    )
    for index in range(1, len(nodes)):
        og.Controller.create_attribute(
            og.Controller.node(sequence),
            f"outputs:output{index}",
            og.Type(og.BaseDataType.UINT, 1, 0, og.AttributeRole.EXECUTION),
            og.AttributePortType.ATTRIBUTE_PORT_TYPE_OUTPUT,
        )
    og.Controller.edit(
        graph,
        {
            og.Controller.Keys.DISCONNECT: [
                (graph + "/on_playback_tick.outputs:tick", graph + "/" + name + ".inputs:execIn") for name in nodes
            ],
            og.Controller.Keys.CONNECT: [(graph + "/on_playback_tick.outputs:tick", sequence + ".inputs:execIn")]
            + [
                (f"{sequence}.outputs:output{index}", graph + "/" + name + ".inputs:execIn")
                for index, name in enumerate(nodes)
            ],
        },
    )


@contextmanager
def _subscriber_impulses(paths: Sequence[str]) -> Iterator[Callable[[], None]]:
    """Temporarily drive subscriber execution inputs without playback ticks.

    Existing execution inputs are disconnected and restored, and the temporary nodes are removed, on exit.

    Args:
        paths: Subscriber node paths to evaluate.

    Yields:
        Callable that evaluates every subscriber once.
    """
    import omni.graph.core as og
    import omni.usd

    impulses = []
    connections = {}
    graphs = sorted({path.rsplit("/", 1)[0] for path in paths})
    try:
        for path in paths:
            destination = path + ".inputs:execIn"
            connections[destination] = list(
                omni.usd.get_context().get_stage().GetPrimAtPath(path).GetAttribute("inputs:execIn").GetConnections()
            )
            for source in connections[destination]:
                og.Controller.disconnect(str(source), destination)
            graph = path.rsplit("/", 1)[0]
            name = "benchmark_readiness_" + uuid.uuid4().hex
            impulse = graph + "/" + name
            impulses.append(impulse)
            og.Controller.edit(
                graph,
                {
                    og.Controller.Keys.CREATE_NODES: [(name, "omni.graph.action.OnImpulseEvent")],
                    og.Controller.Keys.SET_VALUES: [(name + ".inputs:onlyPlayback", False)],
                    og.Controller.Keys.CONNECT: [(name + ".outputs:execOut", path + ".inputs:execIn")],
                },
            )

        def evaluate() -> None:
            for impulse in impulses:
                og.Controller.attribute(impulse + ".state:enableImpulse").set(True)
            for graph in graphs:
                og.Controller.evaluate_sync(graph)

        yield evaluate
    finally:
        for impulse in reversed(impulses):
            if og.get_node_by_path(impulse) is not None and not og.Controller.delete_node(impulse):
                raise RuntimeError(f"Cannot remove Twist readiness trigger: {impulse}")
        for destination, sources in connections.items():
            for source in sources:
                og.Controller.connect(str(source), destination)


def prime_twist_command(
    node: Any, subscriber_paths: Sequence[str], message: Any, *, topic: str, timeout_seconds: float = 30.0
) -> tuple[Any, dict]:
    """Queue a reliable ROS command for the first measured tick without advancing the simulation.

    Call this from ``finish_loading(before_benchmark=...)``. Configure ``topic`` on every subscriber
    before loading, with no publisher until this call. The subscribers are evaluated without a playback
    tick until each has discovered the publisher; then the command is published once and every
    subscriber acknowledges it. The graphs are not evaluated after publication, so the first
    measured tick consumes the command. No app update or physics step occurs.

    Args:
        node: ``rclpy`` node that owns the publisher.
        subscriber_paths: OmniGraph paths of the ROS subscriber nodes.
        message: ROS message to publish; its type selects the publisher type.
        topic: Relative topic name configured on every subscriber.
        timeout_seconds: Positive wall-clock budget in seconds.

    Returns:
        The publisher, which the caller keeps alive during measurement, and the priming evidence.

    Raises:
        ValueError: If the subscribers or topic are not configured for priming.
        TimeoutError: If discovery or acknowledgement does not finish in time.
        RuntimeError: If priming advances the application or simulation, or a command is consumed early.

    Example:

    .. code-block:: python

        from isaacsim.benchmark.services.workload_setup import prime_twist_command


        def start_commands() -> None:
            global publisher
            publisher, _ = prime_twist_command(node, subscriber_paths, twist, topic=command_topic)


        benchmark.finish_loading(products, before_benchmark=start_commands)
    """
    import math

    import omni.graph.core as og
    import omni.kit.app
    from isaacsim.benchmark.services.loading import physics_state
    from rclpy.duration import Duration
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    if not subscriber_paths or len(set(subscriber_paths)) != len(subscriber_paths):
        raise ValueError("Twist priming requires unique nonempty subscriber paths")
    if not math.isfinite(timeout_seconds) or timeout_seconds <= 0:
        raise ValueError("Twist priming timeout must be finite and positive")
    if not topic or topic.strip("/") != topic:
        raise ValueError("Twist priming requires a nonempty relative topic name")
    if any(og.Controller.attribute(path + ".inputs:topicName").get() != topic for path in subscriber_paths):
        raise ValueError("Twist priming topic must be configured on every subscriber before loading")
    app = omni.kit.app.get_app()
    before = dict(physics_state(), app_update=app.get_update_number())

    def require_unchanged_state() -> None:
        if dict(physics_state(), app_update=app.get_update_number()) != before:
            raise RuntimeError("Twist priming advanced the application or simulation at the loading boundary")
        for path in subscriber_paths:
            for output in ("linearVelocity", "angularVelocity"):
                values = list(og.Controller.attribute(f"{path}.outputs:{output}").get())
                if len(values) != 3 or any(value != 0 for value in values):
                    raise RuntimeError(f"Twist subscriber consumed a command before timing: {path}")

    require_unchanged_state()
    publisher = node.create_publisher(
        type(message), "/" + topic, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    )
    deadline = time.monotonic() + timeout_seconds
    try:
        with _subscriber_impulses(subscriber_paths) as evaluate:
            while True:
                # Only the subscriber execution inputs receive the impulse: no playback tick,
                # controller command, or physics step.
                evaluate()
                require_unchanged_state()
                matched = publisher.get_subscription_count()
                if matched == len(subscriber_paths):
                    break
                if matched > len(subscriber_paths):
                    raise RuntimeError("Twist priming matched unexpected subscribers")
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"Twist priming matched {matched} of {len(subscriber_paths)} subscribers")
                time.sleep(0.01)
        require_unchanged_state()
        publisher.publish(message)
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not publisher.wait_for_all_acked(Duration(seconds=remaining)):
            raise TimeoutError("Twist priming did not receive all transport acknowledgements")
        if publisher.get_subscription_count() != len(subscriber_paths):
            raise RuntimeError("Twist priming lost a subscriber before timing")
        require_unchanged_state()
        return publisher, {
            "topic": "/" + topic,
            "subscriber_count": len(subscriber_paths),
            "transport_acknowledged": True,
            "state": before,
        }
    except Exception:
        node.destroy_publisher(publisher)
        raise
