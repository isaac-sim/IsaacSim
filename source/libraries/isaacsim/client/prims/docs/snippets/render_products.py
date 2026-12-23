# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Author render products and their render variables, explicitly and from source names."""

# [start-define]
import numpy as np
from isaacsim.client.prims.render import RenderProduct, RenderVar
from isaacsim.context.usd import make_usd_context

stage = make_usd_context()
stage.create()
color = RenderVar.define(stage, "/Render/Vars/Color", source_names="LdrColor")
color.set_data_types("color4f")

product = RenderProduct.define(stage, "/Render/Products/Main")
product.set_camera_paths("/World/Camera")
product.set_resolutions(np.array([1280, 720], dtype=np.int32))
product.set_ordered_var_paths([color.paths])
wrapped = RenderProduct(stage, "/Render/Products/.*")
assert wrapped.get_ordered_var_paths() == [color.paths]
# [end-define]

assert wrapped.get_camera_paths() == ["/World/Camera"]
assert wrapped.get_resolutions().numpy().tolist() == [[1280, 720]]

# [start-source-names]
products = RenderProduct.define(
    stage,
    ["/Render/A", "/Render/B"],
    source_names=["LdrColor", "DepthSD", "NormalSD"],
)
different = RenderProduct.define(
    stage,
    ["/Render/C", "/Render/D"],
    source_names=[["LdrColor", "DepthSD"], ["NormalSD"]],
)
# [end-source-names]

assert products.get_ordered_var_paths() == [
    ["/Render/A/LdrColor", "/Render/A/DepthSD", "/Render/A/NormalSD"],
    ["/Render/B/LdrColor", "/Render/B/DepthSD", "/Render/B/NormalSD"],
]
assert different.get_ordered_var_paths() == [["/Render/C/LdrColor", "/Render/C/DepthSD"], ["/Render/D/NormalSD"]]
stage.close()
