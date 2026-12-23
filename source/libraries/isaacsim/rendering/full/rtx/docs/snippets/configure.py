# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Configure a renderer participant to render with OVRTX."""

# isort: off
# [start-configure]
import isaacsim.rendering.manager as manager
import isaacsim.rendering.full.rtx as rtx

config = manager.RendererConfig()
config.render_products = ["/Render/Product"]
config.provider_config = rtx.RtxConfig()
renderer = manager.make_renderer(config)
# [end-configure]
# isort: on

assert isinstance(renderer.provider_config, rtx.RtxConfig)
assert list(renderer.render_products) == ["/Render/Product"]
