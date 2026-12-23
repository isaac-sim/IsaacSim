# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Get exact frame intervals without wall-clock waits."""

# [start-frame-clock]
from isaacsim.simulation import FrameClock, RationalRate

clock = FrameClock(RationalRate(60))
intervals_ns = [clock.next_interval_ns() for _ in range(4)]
print(intervals_ns)
# [end-frame-clock]

assert intervals_ns == [1, 16_666_667, 16_666_666, 16_666_667], intervals_ns
