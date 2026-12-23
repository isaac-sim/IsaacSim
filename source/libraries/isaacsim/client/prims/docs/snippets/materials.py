# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Define physics, visual, and non-visual materials and configure them."""

import numpy as np

# [start-physics]
from isaacsim.client.prims.materials.physics_materials import RigidBodyMaterial
from isaacsim.context.usd import make_usd_context

stage = make_usd_context()
stage.create()

materials = RigidBodyMaterial.define(stage, ["/World/Rubber", "/World/Ice"], static_frictions=[[0.9], [0.05]])
materials.set_combine_modes(frictions="max")
# [end-physics]

static_frictions, _ = materials.get_friction_coefficients()
assert np.allclose(static_frictions.numpy(), [[0.9], [0.05]])
assert materials.get_combine_modes()[0] == ["max", "max"]

# [start-visual]
from isaacsim.client.prims.materials.visual_materials import OmniPbrMaterial

materials = OmniPbrMaterial.define(stage, "/World/Looks/Red")
materials.set_input_values("diffuse_color_constant", [1.0, 0.0, 0.0])
materials.set_input_values("diffuse_texture", "textures/albedo.png")
# [end-visual]

assert materials.get_input_values("diffuse_color_constant").numpy().tolist() == [[1.0, 0.0, 0.0]]
assert materials.get_input_values("diffuse_texture") == ["textures/albedo.png"]

# [start-non-visual]
from isaacsim.client.prims.materials.non_visual_materials import NonVisualMaterial

materials = NonVisualMaterial.define(stage, "/World/Looks/Sign", bases="aluminum", coatings="paint")
ids = NonVisualMaterial.encode_material_ids(stage, "/World/Looks/Sign")
NonVisualMaterial.decode_material_ids(ids)  # [('aluminum', 'paint', ['none'])]
# [end-non-visual]

assert NonVisualMaterial.decode_material_ids(ids) == [("aluminum", "paint", ["none"])]
stage.close()
