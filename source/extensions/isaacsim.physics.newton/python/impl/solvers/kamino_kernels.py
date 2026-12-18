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

"""Synchronize Kamino actuation and export Newton tensor state outputs."""

from __future__ import annotations

import newton
import warp as wp


@wp.kernel
def compute_body_accelerations(
    velocity_in: wp.array(dtype=wp.spatial_vector),
    velocity_out: wp.array(dtype=wp.spatial_vector),
    inv_dt: float,
    acceleration: wp.array(dtype=wp.spatial_vector),
) -> None:
    """Report the discrete world-space center-of-mass acceleration, including gravity.

    Args:
        velocity_in: World-space body velocities before the simulated interval.
        velocity_out: World-space body velocities after the simulated interval.
        inv_dt: Reciprocal duration of the simulated interval in seconds.
        acceleration: Output array of discrete body accelerations.
    """
    body = wp.tid()
    acceleration[body] = (velocity_out[body] - velocity_in[body]) * inv_dt


@wp.kernel
def compute_incoming_joint_wrenches(
    subtree_offsets: wp.array(dtype=wp.int32),
    subtree_bodies: wp.array(dtype=wp.int32),
    poses_in: wp.array(dtype=wp.transform),
    poses_out: wp.array(dtype=wp.transform),
    body_com: wp.array(dtype=wp.vec3),
    actuation: wp.array(dtype=wp.spatial_vector),
    bilateral: wp.array(dtype=wp.spatial_vector),
    friction: wp.array(dtype=wp.spatial_vector),
    limits: wp.array(dtype=wp.spatial_vector),
    incoming: wp.array(dtype=wp.spatial_vector),
) -> None:
    """Cancel internal tree-joint reactions by summing each body's subtree wrenches.

    Kamino exposes net joint wrenches per body in world space about the CoM.
    Internal action/reaction pairs cancel after transporting all moments to
    the queried body's CoM, leaving only its incoming parent-joint wrench.
    Contact and external wrenches are deliberately excluded.

    Args:
        subtree_offsets: CSR offsets for each body's descendant-body range.
        subtree_bodies: Flattened descendant-body indices for each subtree.
        poses_in: World-space body poses before the simulated interval.
        poses_out: World-space body poses after the simulated interval.
        body_com: Body-local center-of-mass positions.
        actuation: World-space actuation wrenches about body centers of mass.
        bilateral: World-space bilateral-constraint wrenches about body centers of mass.
        friction: World-space joint-friction wrenches about body centers of mass.
        limits: World-space joint-limit wrenches about body centers of mass.
        incoming: Output array of tree incoming-joint wrenches.
    """
    body = wp.tid()
    center = wp.transform_point(poses_out[body], body_com[body])
    force = wp.vec3(0.0)
    torque = wp.vec3(0.0)
    for slot in range(subtree_offsets[body], subtree_offsets[body + 1]):
        descendant = subtree_bodies[slot]
        wrench = actuation[descendant] + bilateral[descendant] + friction[descendant] + limits[descendant]
        descendant_force = wp.spatial_top(wrench)
        descendant_center = wp.transform_point(poses_in[descendant], body_com[descendant])
        force += descendant_force
        torque += wp.spatial_bottom(wrench) + wp.cross(descendant_center - center, descendant_force)
    incoming[body] = wp.spatial_vector(force, torque)


def build_body_subtrees(model: newton.Model, excluded_bodies: set[int]) -> tuple[wp.array, wp.array]:
    """Build a compact descendant list for every body of a tree model.

    Args:
        model: Newton model.
        excluded_bodies: Bodies in loop-connected mechanisms, omitted from tree traversal.

    Returns:
        Device arrays containing CSR offsets and descendant body indices.
    """
    children: list[list[int]] = [[] for _ in range(model.body_count)]
    for parent, child in zip(model.joint_parent.numpy(), model.joint_child.numpy()):
        if parent >= 0 and int(child) not in excluded_bodies:
            children[int(parent)].append(int(child))
    offsets = [0]
    descendants: list[int] = []
    for body in range(model.body_count):
        pending = [] if body in excluded_bodies else [body]
        while pending:
            descendant = pending.pop()
            descendants.append(descendant)
            pending.extend(children[descendant])
        offsets.append(len(descendants))
    return (
        wp.array(offsets, dtype=wp.int32, device=model.device),
        wp.array(descendants, dtype=wp.int32, device=model.device),
    )


@wp.kernel
def update_actuation_modes(
    dofs: wp.array(dtype=wp.int32),
    stiffness: wp.array(dtype=wp.float32),
    damping: wp.array(dtype=wp.float32),
    modes: wp.array(dtype=wp.int32),
) -> None:
    """Translate SDK gain-based control modes for the DOFs updated through tensors.

    Args:
        dofs: DOF indices whose actuation modes must be refreshed.
        stiffness: Per-DOF target stiffness values.
        damping: Per-DOF target damping values.
        modes: Output array of Newton joint target modes.
    """
    dof = dofs[wp.tid()]
    mode = int(newton.JointTargetMode.EFFORT)
    if stiffness[dof] > 0.0:
        mode = int(newton.JointTargetMode.POSITION_VELOCITY)
    elif damping[dof] > 0.0:
        mode = int(newton.JointTargetMode.VELOCITY)
    modes[dof] = mode


@wp.kernel
def restore_unselected_bodies(
    selected: wp.array(dtype=wp.bool),
    saved_q: wp.array(dtype=wp.transform),
    saved_qd: wp.array(dtype=wp.spatial_vector),
    q: wp.array(dtype=wp.transform),
    qd: wp.array(dtype=wp.spatial_vector),
) -> None:
    """Restore saved poses and velocities for bodies outside the selected mechanism.

    Args:
        selected: Mask of bodies whose current values must be retained.
        saved_q: Saved body poses.
        saved_qd: Saved body velocities.
        q: Body pose array updated in place.
        qd: Body velocity array updated in place.
    """
    body = wp.tid()
    if not selected[body]:
        q[body] = saved_q[body]
        qd[body] = saved_qd[body]


@wp.kernel
def restore_tree_joint_state(
    tree_mask: wp.array(dtype=wp.bool),
    joint_articulation: wp.array(dtype=wp.int32),
    q_start: wp.array(dtype=wp.int32),
    qd_start: wp.array(dtype=wp.int32),
    saved_q: wp.array(dtype=wp.float32),
    saved_qd: wp.array(dtype=wp.float32),
    q: wp.array(dtype=wp.float32),
    qd: wp.array(dtype=wp.float32),
) -> None:
    """Restore saved joint coordinates and velocities for tree-only articulations.

    Args:
        tree_mask: Mask identifying tree-only articulations.
        joint_articulation: Articulation index for each joint; negative values denote excluded joints.
        q_start: Coordinate offsets for each joint and the trailing sentinel.
        qd_start: Velocity offsets for each joint and the trailing sentinel.
        saved_q: Saved joint coordinates.
        saved_qd: Saved joint velocities.
        q: Joint coordinate array updated in place.
        qd: Joint velocity array updated in place.
    """
    joint = wp.tid()
    articulation = joint_articulation[joint]
    if articulation >= 0 and tree_mask[articulation]:
        for i in range(q_start[joint], q_start[joint + 1]):
            q[i] = saved_q[i]
        for i in range(qd_start[joint], qd_start[joint + 1]):
            qd[i] = saved_qd[i]


def loop_connected_articulations(model: newton.Model) -> dict[int, set[int]]:
    """Map each loop-connected articulation to its complete mechanism's bodies.

    World anchors do not connect independent mechanisms. A loop joint can connect
    different USD articulation roots, so follow body connectivity before classifying.

    Args:
        model: Finalized Newton model used by this adapter.

    Returns:
        Mapping from articulation indices to body indices in their loop-connected mechanism.
    """
    components = list(range(model.body_count))

    def root(body: int) -> int:
        while components[body] != body:
            components[body] = components[components[body]]
            body = components[body]
        return body

    parents = model.joint_parent.numpy()
    children = model.joint_child.numpy()
    articulations = model.joint_articulation.numpy()
    for parent, child in zip(parents, children):
        if parent >= 0:
            components[root(int(child))] = root(int(parent))
    loop_roots = {root(int(child)) for child, articulation in zip(children, articulations) if articulation < 0}
    bodies: dict[int, set[int]] = {component: set() for component in loop_roots}
    for body in range(model.body_count):
        component = root(body)
        if component in bodies:
            bodies[component].add(body)
    return {
        int(articulation): bodies[root(int(child))]
        for child, articulation in zip(children, articulations)
        if articulation >= 0 and root(int(child)) in loop_roots
    }
