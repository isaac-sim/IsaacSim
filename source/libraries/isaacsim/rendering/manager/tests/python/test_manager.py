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

"""Test Renderer configuration, validation and lifecycle without loading a renderer library."""

import sys
import tempfile
from pathlib import Path

import isaacsim.rendering.manager as manager
import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import IParticipant, RationalRate
from isaacsim.rendering.registration import ProviderConfig
from isaacsim_test import SIMULATION_STAGE_HEADER

PRODUCT = "/Render/Product"
# Creating a participant does not load its library, so these tests name one that does not exist.
# Absolute on every platform; a path without a drive is not absolute on Windows.
MISSING = Path(tempfile.gettempdir()) / "isaacsim-missing-renderers"
LIBRARY = str(MISSING / "libovrtx-provider.so")


def test_configuration_defaults_and_validation() -> None:
    """Defaults render at 60 Hz into CPU memory, a library is required, and invalid configurations raise."""
    config = manager.RendererConfig()
    assert config.device == manager.FrameDevice.CPU
    assert config.gpu_presentation is False
    assert config.provider_config is None
    assert config.render_products == []
    with pytest.raises(StatusError) as missing:
        manager.make_renderer(config)
    assert missing.value.code == StatusCode.INVALID_ARGUMENT
    config.provider_config = ProviderConfig("")
    with pytest.raises(StatusError) as unnamed:
        manager.make_renderer(config)
    assert unnamed.value.code == StatusCode.INVALID_ARGUMENT
    config.provider_config = ProviderConfig(LIBRARY)
    assert isinstance(manager.make_renderer(config), IParticipant)
    config.render_products = [PRODUCT, PRODUCT]
    with pytest.raises(StatusError) as repeated:
        manager.make_renderer(config)
    assert repeated.value.code == StatusCode.INVALID_ARGUMENT
    config.render_products = [PRODUCT]
    config.rate = RationalRate(120, 1)
    participant = manager.make_renderer(config)
    assert isinstance(participant, IParticipant)
    assert participant.render_products == [PRODUCT]
    assert participant.get_rate().numerator == 120
    assert participant.provider_config.library == LIBRARY
    with pytest.raises(ValueError, match="CUDA"):
        participant.set_product_gpu_presentation(PRODUCT, True)
    config.device = manager.FrameDevice.CUDA
    participant = manager.make_renderer(config)
    participant.set_product_gpu_presentation(PRODUCT, True)
    participant.set_product_gpu_presentation(PRODUCT, False)
    with pytest.raises(ValueError, match="Unknown"):
        participant.set_product_gpu_presentation("/Missing", True)


def test_cpu_readback_needs_gpu_presentation() -> None:
    """Native images can replace host pixels only with GPU presentation, which needs no library until initialization."""
    config = manager.RendererConfig()
    assert config.cpu_readback is True
    config.provider_config = ProviderConfig(LIBRARY)
    config.render_products = [PRODUCT]
    config.cpu_readback = False
    with pytest.raises(StatusError) as rejected:
        manager.make_renderer(config)
    assert rejected.value.code == StatusCode.INVALID_ARGUMENT
    config.gpu_presentation = True
    participant = manager.make_renderer(config)
    # Frame storage is chosen once the library is loaded, so products present natively without loading it now.
    participant.set_product_gpu_presentation(PRODUCT, False)
    participant.set_product_gpu_presentation(PRODUCT, True)


def test_assigned_provider_config_is_a_copy() -> None:
    """A configuration keeps its own copy of the provider config it is given."""
    config = manager.RendererConfig()
    provider = ProviderConfig(LIBRARY)
    config.provider_config = provider
    assert config.provider_config is not provider
    assert config.provider_config.library == LIBRARY
    config.provider_config = None
    assert config.provider_config is None


def test_settings_for_another_library_are_rejected() -> None:
    """A participant's settings can be replaced only with settings for the same library."""
    config = manager.RendererConfig()
    config.provider_config = ProviderConfig(LIBRARY)
    participant = manager.make_renderer(config)
    with pytest.raises(StatusError) as other:
        participant.set_provider_config(ProviderConfig(str(MISSING / "libother-provider.so")))
    assert other.value.code == StatusCode.INVALID_ARGUMENT
    respelled = str(MISSING / ".." / MISSING.name / "libovrtx-provider.so")
    participant.set_provider_config(ProviderConfig(respelled))
    assert participant.provider_config.library == respelled


def test_registering_schemas_needs_a_loadable_library() -> None:
    """Schema registration rejects a configuration without a library name, and one whose library does not load."""
    with pytest.raises(StatusError) as unnamed:
        manager.register_renderer_schemas(ProviderConfig(""))
    assert unnamed.value.code == StatusCode.INVALID_ARGUMENT
    with pytest.raises(StatusError) as missing:
        manager.register_renderer_schemas(ProviderConfig(LIBRARY))
    assert missing.value.code == StatusCode.NOT_FOUND


def test_read_provider_configs_are_copies() -> None:
    """Reading a provider config returns a copy, so Python cannot change the settings a renderer uses."""
    config = manager.RendererConfig()
    config.provider_config = ProviderConfig(LIBRARY)
    assert config.provider_config is not config.provider_config
    participant = manager.make_renderer(config)
    assert participant.provider_config is not participant.provider_config
    assert participant.provider_config.library == LIBRARY


@pytest.mark.skipif(sys.platform != "linux", reason="names a Linux system library")
def test_registering_schemas_rejects_a_library_without_the_renderer_entry_points() -> None:
    """A library that loads but lacks the OVRTX C ABI is not found as a renderer library."""
    with pytest.raises(StatusError, match="lacks ovrtx_") as missing:
        manager.register_renderer_schemas(ProviderConfig("libm.so.6"))
    assert missing.value.code == StatusCode.NOT_FOUND


def test_a_stage_renderer_needs_an_open_stage_and_a_loadable_library() -> None:
    """Creating a stage renderer attaches its renderer, so a closed stage or a missing library fails at once."""
    from isaacsim.context.usd import Backend, make_usd_context

    config = manager.RendererConfig()
    config.render_products = [PRODUCT]
    with pytest.raises(StatusError) as unnamed:
        manager.StageRenderer(0, config)
    assert unnamed.value.code == StatusCode.INVALID_ARGUMENT
    config.provider_config = ProviderConfig(LIBRARY)
    with pytest.raises(StatusError) as closed:
        manager.StageRenderer(-1, config)
    assert closed.value.code == StatusCode.INVALID_ARGUMENT
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER)
    try:
        with pytest.raises(StatusError) as missing:
            manager.StageRenderer(stage.stage_id, config)
        assert missing.value.code == StatusCode.NOT_FOUND
    finally:
        stage.close()


def test_inputs_add_to_what_a_joined_renderer_keeps_in_sync() -> None:
    """A renderer's configuration adds inputs, beyond the physics bodies' transforms, to keep in sync when joined."""
    config = manager.RendererConfig()
    assert config.inputs == []
    config.inputs = [(["/World/Light"], "inputs:intensity")]
    assert config.inputs == [(["/World/Light"], "inputs:intensity")]
    config.provider_config = ProviderConfig(LIBRARY)
    assert isinstance(manager.make_renderer(config), IParticipant)
    config.inputs = [(["/World/Light"], "visibility*")]
    with pytest.raises(StatusError) as rejected:
        manager.make_renderer(config)
    assert rejected.value.code == StatusCode.INVALID_ARGUMENT
