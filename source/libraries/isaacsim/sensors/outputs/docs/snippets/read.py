# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Publish one IMU frame on two simple RenderVars, as the sensor participant does, and read both together."""

import isaacsim.usd.ovstage  # noqa: F401 - register the USD backend
import numpy as np
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.sensors.outputs import SIMPLE_FIELD

# This setup writes the frames that a sensor participant writes.
from isaacsim.sensors.outputs.bindings._bindings import (
    FRAME_END_TIME_ATTRIBUTE,
    FRAME_ID_ATTRIBUTE,
    FRAME_SCHEMA_VERSION_ATTRIBUTE,
    FRAME_START_TIME_ATTRIBUTE,
    FRAME_VALID_ATTRIBUTE,
    OUTPUT_SCHEMA_VERSION,
    SHAPE_SUFFIX,
    VALUE_SUFFIX,
    output_attribute,
)
from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation

product = "/World/Imu/RenderProduct"
samples = {"SpecificForce": [0.0, 0.0, 9.81], "AngularVelocity": [0.1, 0.0, 0.0]}

stage = make_usd_context(Backend.OVSTAGE)
stage.create()
for path in ("/World", "/World/Imu", product):
    stage.define_prim(path, "Xform")
for source in samples:
    stage.define_prim(f"{product}/{source}", "RenderVar")
    stage.write([f"{product}/{source}"], "sourceName", [source])
simulation = make_simulation(stage.stage_id)
try:
    simulation.create()
    simulation.attach_participant("sensors", position=1)
    simulation.play()
    view = simulation.bind_view(SimulationViewContext("sensors", rate=RationalRate(60)))
    assert view.step()
    for source, sample in samples.items():
        render_var = [f"{product}/{source}"]
        view.write(render_var, FRAME_VALID_ATTRIBUTE, np.array([True]))
        view.write(render_var, FRAME_ID_ATTRIBUTE, np.array([1], dtype=np.uint64))
        view.write(render_var, FRAME_START_TIME_ATTRIBUTE, np.array([0], dtype=np.int64))
        view.write(render_var, FRAME_END_TIME_ATTRIBUTE, np.array([16_666_667], dtype=np.int64))
        view.write(render_var, FRAME_SCHEMA_VERSION_ATTRIBUTE, np.array([OUTPUT_SCHEMA_VERSION], dtype=np.uint32))
        view.write(render_var, output_attribute(source, SIMPLE_FIELD, VALUE_SUFFIX), np.array([sample], np.float32))
        view.write(render_var, output_attribute(source, SIMPLE_FIELD, SHAPE_SUFFIX), np.array([[3]], dtype=np.int64))
    assert view.step()

    # [start-read]
    from isaacsim.sensors.outputs import read_output_frames

    # Each RenderVar's sourceName selects its AOV. The participant reads through its view, so both frames come from
    # its activation's input.
    force, rate = read_output_frames(view, [f"{product}/SpecificForce", f"{product}/AngularVelocity"]).frames
    if force.valid and rate.valid:
        print(force.end_time, force.field().numpy(), rate.field().numpy())
    # [end-read]

    assert force.valid and rate.valid
    assert force.field().numpy().tolist() == [np.float32(value) for value in samples["SpecificForce"]]
    assert rate.field().numpy().tolist() == [np.float32(value) for value in samples["AngularVelocity"]]
finally:
    simulation.close()
    stage.close()
