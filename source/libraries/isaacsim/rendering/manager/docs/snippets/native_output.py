# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Configure a renderer that publishes exported images without host pixels."""

import isaacsim.rendering.lite.gl as gl
from isaacsim.common.exceptions import StatusCode, StatusError

# [start-native-output]
from isaacsim.rendering import manager

config = manager.RendererConfig()
config.gpu_presentation = True
config.cpu_readback = False
# [end-native-output]

config.provider_config = gl.GlConfig()
config.render_products = ["/Render/Product"]
manager.make_renderer(config).close()

# Without native images, the renderer would publish nothing, so it is rejected.
config.gpu_presentation = False
try:
    manager.make_renderer(config)
except StatusError as error:
    assert error.code == StatusCode.INVALID_ARGUMENT and "gpuPresentation" in str(error), error
else:
    raise AssertionError("make_renderer accepted cpu_readback False without gpu_presentation")
