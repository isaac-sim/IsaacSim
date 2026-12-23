# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Prepare ovstage body ordering for Newton's Featherstone solver."""

from __future__ import annotations

from typing import Any


def order_bodies_by_joint(builder: Any) -> None:
    """Place each joint's child at the corresponding body index before finalization.

    Newton's Featherstone mass assembly indexes spatial body inertia by
    joint index rather than ``joint_child``. Ovstage discovery order does not
    satisfy that requirement. Reorder the builder while retaining every body,
    joint, shape, and their labels so tensor views and writeback keep matching.

    Args:
        builder: Newton ModelBuilder populated by ``ovnewton.add_ovstage``.

    Raises:
        ValueError: The joints do not form a tree supported by Featherstone.
    """
    import newton

    order = list(builder.joint_child)
    if len(set(order)) != len(order) or any(index < 0 for index in order):
        raise ValueError("Featherstone requires a distinct child body for each joint")
    children = set(order)
    order.extend(index for index in range(builder.body_count) if index not in children)
    if order == list(range(builder.body_count)):
        return
    remap = {old: new for new, old in enumerate(order)}
    remap[-1] = -1

    for name in (
        "body_mass",
        "body_inertia",
        "body_inv_mass",
        "body_inv_inertia",
        "body_com",
        "body_q",
        "body_qd",
        "body_label",
        "body_lock_inertia",
        "body_flags",
        "body_world",
    ):
        values = getattr(builder, name)
        values[:] = [values[index] for index in order]
    builder.body_shapes = {remap[index]: shapes for index, shapes in builder.body_shapes.items()}
    if builder.body_color_groups:
        import numpy as np

        builder.body_color_groups = [
            np.array([remap[int(index)] for index in group]) for group in builder.body_color_groups
        ]
    for name in ("joint_parent", "joint_child", "shape_body"):
        values = getattr(builder, name)
        values[:] = [remap[index] for index in values]
    builder.joint_parents = {
        remap[child]: [(remap[parent], joint) for parent, joint in joints]
        for child, joints in builder.joint_parents.items()
    }
    builder.joint_children = {
        remap[parent]: [(remap[child], joint) for child, joint in joints]
        for parent, joints in builder.joint_children.items()
    }
    for attribute in builder.custom_attributes.values():
        if attribute.values is None:
            continue
        if attribute.frequency == newton.Model.AttributeFrequency.BODY:
            attribute.values = {remap[index]: value for index, value in attribute.values.items()}
        if attribute.references == "body":
            if isinstance(attribute.values, dict):
                attribute.values = {
                    index: remap[value] if value is not None else None for index, value in attribute.values.items()
                }
            else:
                attribute.values = [remap[value] if value is not None else None for value in attribute.values]
