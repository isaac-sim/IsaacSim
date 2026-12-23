# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Calculate exact deadlines with a period and track activations with a cadence."""

# [start-rates]
from isaacsim.simulation import Cadence, Period, RationalRate

rate = RationalRate.from_hz(29.97)  # Exactly 2997/100 Hz.
period = Period(rate)
deadline_ns = period.time_at(10)
index = period.index_at_or_after(deadline_ns)
cadence = Cadence(rate)
time_ns = cadence.next_time()
cadence.accept(time_ns)
next_time_ns = cadence.next_time()
# [end-rates]

assert rate == RationalRate(2997, 100)
assert index == 10
# Activation times round the exact multiple of the period to the nearest nanosecond, half ties later.
assert deadline_ns == (2 * 10 * 100 * 1_000_000_000 + 2997) // (2 * 2997), deadline_ns
assert time_ns == 0
assert next_time_ns == period.time_at(1)
