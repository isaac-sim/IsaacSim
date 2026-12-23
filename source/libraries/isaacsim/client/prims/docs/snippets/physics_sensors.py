# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Author contact, IMU, joint state, and raycast sensors with their render products and outputs."""

# [start-define]
import numpy as np
from isaacsim.client.prims.sensors.physics import ContactSensor, ImuSensor, JointStateSensor, RaycastSensor
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.usd import make_usd_context

stage = make_usd_context()
stage.create()
contact = ContactSensor.define(stage, ["/Robot/LeftContact", "/Robot/RightContact"], frame_rate=RationalRate(120))
contact.set_thresholds(np.array([0.1, 1000.0]))
contact.set_radii(np.array([0.02]))
contact.set_frame_rates(RationalRate(240))
products = contact.get_render_products()
assert products.get_camera_paths() == ["/Robot/LeftContact", "/Robot/RightContact"]
imu = ImuSensor.define(stage, "/Robot/Imu")
imu.set_filter_widths(np.array([4, 4, 2]))
# A joint state sensor is a child of the articulation that it reads. Its outputs are Positions, Velocities, and
# Efforts, one value per DOF, and it has no attributes to configure.
joint_state = JointStateSensor.define(stage, "/Robot/JointState")
assert joint_state.get_render_vars().get_source_names() == ["Positions", "Velocities", "Efforts"]
rays = RaycastSensor.define(
    stage,
    "/Robot/Rays",
    outputs=["PointCloud"],
    output_channels={"PointCloud": ["Coordinates", "Distance", "Flags", "ObjectId"]},
)
assert rays.get_render_vars("PointCloud").get_source_names() == ["PointCloud"]
rays.set_rays(np.array([[0, 0, 0], [0, 0.1, 0]]), np.array([[1, 0, 0], [1, 0, 0]]))
rays.set_ranges(np.array([0.1, 20.0]))
rays.set_output_frames("WORLD")
# [end-define]

assert contact.get_frame_rates() == [RationalRate(240), RationalRate(240)]
assert np.allclose(contact.get_thresholds().numpy(), [[0.1, 1000.0], [0.1, 1000.0]])
assert np.allclose(contact.get_radii().numpy(), [[0.02], [0.02]])
assert np.allclose(rays.get_ranges().numpy(), [[0.1, 20.0]])

# [start-contacts-output]
contact = ContactSensor.define(
    stage,
    "/Robot/ContactDetails",
    outputs=[ContactSensor.FORCE_MAGNITUDE, ContactSensor.CONTACTS],
    output_channels={ContactSensor.CONTACTS: [ContactSensor.IMPULSE_CHANNEL, ContactSensor.POSITION_CHANNEL]},
)
assert contact.get_render_vars().get_source_names() == [ContactSensor.FORCE_MAGNITUDE, ContactSensor.CONTACTS]
# [end-contacts-output]

assert contact.get_render_vars(ContactSensor.CONTACTS).paths == ["/Robot/ContactDetails/RenderProduct/Contacts"]
stage.close()
