# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Describe fixed-rate and reactive components with simulation view contexts."""

# [start-context]
from isaacsim.simulation import RationalRate, SimulationViewContext

producer = SimulationViewContext("producer", rate=RationalRate(60))
camera = SimulationViewContext("camera", rate=RationalRate(30000, 1001))
controller = SimulationViewContext("controller")
# [end-context]

assert producer.identity == "producer" and producer.rate == RationalRate(60)
assert camera.rate == RationalRate(30000, 1001)
assert controller.identity == "controller" and controller.rate is None
assert RationalRate.from_hz(12.34) == RationalRate(617, 50)
