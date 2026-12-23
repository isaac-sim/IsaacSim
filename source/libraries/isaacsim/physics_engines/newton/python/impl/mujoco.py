# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Prepare an ovstage model for Newton's MuJoCo solver."""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from newton import ModelBuilder


def use_near_rigid_friction_impedance(model_builder: ModelBuilder) -> None:
    """Replace MuJoCo's default friction impedance with a near-rigid value.

    The value is the builder default for ``mujoco:solimpfriction``. It holds a displaced
    joint the way PhysX static friction does. ovstage does not deliver authored
    ``mjc:solimpfriction``, so the default applies to every degree of freedom.

    Args:
        model_builder: Newton model builder after MuJoCo custom attributes are registered.
    """
    solimpfriction = model_builder.custom_attributes.get("mujoco:solimpfriction")
    if solimpfriction is None:
        return

    # Near-rigid friction impedance ``(dmin, dmax, width, midpoint, power)``. Newton's default
    # dmin of 0.9 leaves the friction constraint soft enough for gravity to leak into velocity.
    solimpfriction.default = solimpfriction.dtype(0.9999, 0.9999, 0.001, 0.5, 2.0)
