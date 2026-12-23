# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Policy arithmetic on the deployment device; the binding prepares static topology."""

import warp as wp

BASE_LIN_VEL = wp.constant(0)
BASE_ANG_VEL = wp.constant(1)
PROJECTED_GRAVITY = wp.constant(2)
GENERATED_COMMANDS = wp.constant(3)
JOINT_POS = wp.constant(4)
JOINT_POS_REL = wp.constant(5)
JOINT_VEL = wp.constant(6)
JOINT_VEL_REL = wp.constant(7)
LAST_ACTION = wp.constant(8)


@wp.kernel
def _observe(
    joints: wp.array2d(dtype=wp.float32),
    orientation: wp.array(dtype=wp.float32),
    linear: wp.array(dtype=wp.float32),
    angular: wp.array(dtype=wp.float32),
    command_linear: wp.array(dtype=wp.float32),
    command_angular: wp.array(dtype=wp.float32),
    previous: wp.array2d(dtype=wp.float32),
    codes: wp.array(dtype=wp.int32),
    indices: wp.array(dtype=wp.int32),
    offsets: wp.array(dtype=wp.float32),
    scales: wp.array(dtype=wp.float32),
    low: wp.array(dtype=wp.float32),
    high: wp.array(dtype=wp.float32),
    sample: wp.array2d(dtype=wp.float32),
    fault: wp.array(dtype=wp.int32),
) -> None:
    i = wp.tid()
    code = codes[i]
    index = indices[i]
    value = 0.0
    if code == BASE_LIN_VEL or code == BASE_ANG_VEL or code == PROJECTED_GRAVITY:
        # Only root-frame terms read the orientation, so only they fault on an invalid one.
        q = wp.quat(orientation[0], orientation[1], orientation[2], orientation[3])
        norm = wp.length(q)
        if not wp.isfinite(norm) or norm < 1.0e-6:
            wp.atomic_max(fault, 0, 1)
            q = wp.quat_identity()
        else:
            q = wp.normalize(q)
        vector = wp.vec3(0.0, 0.0, -1.0)
        if code == BASE_LIN_VEL:
            vector = wp.vec3(linear[0], linear[1], linear[2])
        elif code == BASE_ANG_VEL:
            vector = wp.vec3(angular[0], angular[1], angular[2])
        value = wp.quat_rotate_inv(q, vector)[index]
    elif code == GENERATED_COMMANDS:
        if index == 2:
            value = command_angular[2]
        else:
            value = command_linear[index]
    elif code == JOINT_POS or code == JOINT_POS_REL:
        value = joints[0, index] - offsets[i]
    elif code == JOINT_VEL or code == JOINT_VEL_REL:
        value = joints[1, index] - offsets[i]
    elif code == LAST_ACTION:
        value = previous[0, index]
    if not wp.isfinite(value):
        wp.atomic_max(fault, 0, 1)
        value = 0.0
    value = wp.clamp(value, low[i], high[i]) * scales[i]
    if not wp.isfinite(value):
        wp.atomic_max(fault, 0, 1)
        value = 0.0
    sample[0, i] = value


@wp.kernel
def _append_history(
    sample: wp.array2d(dtype=wp.float32),
    history: wp.array2d(dtype=wp.float32),
    sample_offset: int,
    history_offset: int,
    width: int,
    length: int,
    fresh: int,
) -> None:
    i = wp.tid()
    value = sample[0, sample_offset + i]
    for frame in range(length - 1):
        old = value
        if fresh == 0:
            old = history[0, history_offset + (frame + 1) * width + i]
        history[0, history_offset + frame * width + i] = old
    history[0, history_offset + (length - 1) * width + i] = value


@wp.kernel
def _check_action(
    action: wp.array2d(dtype=wp.float32),
    offsets: wp.array(dtype=wp.float32),
    scales: wp.array(dtype=wp.float32),
    fault: wp.array(dtype=wp.int32),
) -> None:
    # Action channel i decodes command entry i: terms are laid out in model order.
    i = wp.tid()
    # Check before clipping: finite bounds must not hide invalid inference or overflow.
    if not wp.isfinite(action[0, i]) or not wp.isfinite(action[0, i] * scales[i] + offsets[i]):
        wp.atomic_max(fault, 0, 1)


@wp.kernel
def _decode(
    action: wp.array2d(dtype=wp.float32),
    rows: wp.array(dtype=wp.int32),
    indices: wp.array(dtype=wp.int32),
    offsets: wp.array(dtype=wp.float32),
    scales: wp.array(dtype=wp.float32),
    low: wp.array(dtype=wp.float32),
    high: wp.array(dtype=wp.float32),
    fault: wp.array(dtype=wp.int32),
    output: wp.array2d(dtype=wp.float32),
) -> None:
    i = wp.tid()
    raw = 0.0
    if fault[0] == 0:
        raw = action[0, i]
    value = raw * scales[i] + offsets[i]
    output[rows[i], indices[i]] = wp.clamp(value, low[i], high[i])


@wp.kernel
def _remember_action(
    action: wp.array2d(dtype=wp.float32), fault: wp.array(dtype=wp.int32), previous: wp.array2d(dtype=wp.float32)
) -> None:
    i = wp.tid()
    value = 0.0
    if fault[0] == 0:
        value = action[0, i]
    previous[0, i] = value


@wp.kernel
def _initialize_command(
    rows: wp.array(dtype=wp.int32),
    indices: wp.array(dtype=wp.int32),
    offsets: wp.array(dtype=wp.float32),
    low: wp.array(dtype=wp.float32),
    high: wp.array(dtype=wp.float32),
    output: wp.array2d(dtype=wp.float32),
) -> None:
    i = wp.tid()
    output[rows[i], indices[i]] = wp.clamp(offsets[i], low[i], high[i])
