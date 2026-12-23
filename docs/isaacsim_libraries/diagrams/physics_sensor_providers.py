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

"""Diagram: A physics provider serves sensors from the simulation's data."""

from tools.isaacsim_libraries.docs.diagrams.sysdiag import Diagram

OUTPUT = "source/libraries/isaacsim/sensors/physics/providers/docs/images/provider_design.svg"


def build() -> Diagram:
    """Build the diagram.

    Returns:
        The diagram.
    """
    d = Diagram(
        "A physics provider serves sensors from the simulation's data",
        key="The provider library does not link to concrete sensors or models.",
        sid="psp",
    )
    core = d.box("core", 24, 72, 160, name="ovsensors core", lines=["routes each sensor"])
    prov = d.box(
        "provider",
        24,
        200,
        160,
        name="Provider skeleton",
        code="PhysicsProvider",
        lines=["clock, schedule,", "results"],
        kind="hi",
    )
    model = d.box("model", 216, 200, 160, name="Sensor type", code="SensorModel")
    sensor = d.box("sensor", 408, 200, 144, name="Sensor", lines=["one instance"])
    meas = d.box("measure", 584, 200, 152, name="Measurement", code="ImuModel")
    body = d.box("body", 216, 344, 160, name="Client prim", code="RigidBody")
    data = d.box("data", 408, 344, 144, name="Data context", lines=["of the simulation"])
    eng = d.box("engine", 584, 344, 152, name="Selected engine", lines=["physics backend"])

    d.edge("vtable", [(core["cx"], core["bot"]), (core["cx"], prov["top"])], label="provider vtable")
    d.edge("types", [(prov["r"], 232), (model["l"], 232)])
    d.edge("instances", [(model["r"], 232), (sensor["l"], 232)])
    d.edge("measures", [(sensor["r"], 232), (meas["l"], 232)])
    d.edge(
        "reads",
        [(sensor["cx"], sensor["bot"]), (sensor["cx"], 312), (body["cx"], 312), (body["cx"], body["top"])],
        label="reads",
        at=(sensor["cx"] + 8, 296),
    )
    d.edge("ctx", [(body["r"], body["cy"]), (data["l"], data["cy"])])
    d.edge("to-engine", [(data["r"], data["cy"]), (eng["l"], eng["cy"])])
    return d
