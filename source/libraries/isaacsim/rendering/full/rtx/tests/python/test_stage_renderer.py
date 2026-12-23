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

"""Test rendering an application-stepped stage with the RTX renderer through StageRenderer; the tests need a GPU."""

from __future__ import annotations

import threading
from collections.abc import Iterator
from contextlib import closing

import isaacsim.simulation as orchestration
import pytest
from isaacsim.common import frames
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import ISimulationView, RationalRate
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.simulation import PythonParticipant

rtx = pytest.importorskip("isaacsim.rendering.full.rtx")
import isaacsim.rendering.manager as manager  # noqa: E402
from isaacsim_test import SIMULATION_STAGE_HEADER

PRODUCT = "/Render/Product"
COLOR = "/Render/Product/LdrColor"
SCENE = SIMULATION_STAGE_HEADER + """def Xform "World"
{
    def Cube "Cube"
    {
        double size = 2
    }
    def DomeLight "Dome"
    {
        float inputs:intensity = 1000
    }
    def Camera "Camera"
    {
        float focalLength = 24
        double3 xformOp:translate = (0, 0, 10)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
def Scope "Render"
{
    def RenderProduct "Product"
    {
        rel camera = </World/Camera>
        rel orderedVars = [</Render/Product/LdrColor>]
        uniform int2 resolution = (32, 24)

        def RenderVar "LdrColor"
        {
            uniform string sourceName = "LdrColor"
            uniform token dataType = "color4f"
        }
    }
}
"""


def idle(view: ISimulationView) -> Iterator[None]:
    """Do nothing at each activation, so that a simulation can step.

    Args:
        view: Simulation view of the activation.

    Yields:
        Control back to the simulation after each activation.
    """
    while True:
        yield


def make_config() -> manager.RendererConfig:
    """Create a configuration that renders the test product with the RTX renderer.

    Returns:
        Renderer configuration.
    """
    config = manager.RendererConfig()
    config.render_products = [PRODUCT]
    config.provider_config = rtx.RtxConfig()
    return config


def test_stage_renderer_publishes_frames_when_asked() -> None:
    """Each render publishes the product's frame at a new ordinal that readers see as the latest frame."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        with manager.StageRenderer(stage.stage_id, make_config()) as renderer:
            assert renderer.capture_id == 0
            assert renderer.renderer.render_products == [PRODUCT]
            renderer.render()
            first = renderer.capture_id
            assert first > 0
            renderer.render()
            assert renderer.capture_id > first
            with (
                orchestration.make_simulation(stage.stage_id) as simulation,
                closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
            ):
                simulation.create()
                values = context.read(COLOR, frames.frame_attribute(PRODUCT))
                assert frames.decode_frame_metadata(values[0]).output_ordinal == renderer.capture_id
                assert values[1].numpy()[0].shape[-1] == 4
                # A simulation that has stepped owns the stage, so the application cannot render it directly.
                simulation.attach_participant("idle", PythonParticipant(idle, rate=RationalRate(60)), position=1)
                simulation.step(16_666_667)
                with pytest.raises(StatusError, match="exclusive use"):
                    renderer.render()
            # Once the simulation closes, the application renders the stage again.
            stepped = renderer.capture_id
            renderer.render()
            assert renderer.capture_id > stepped
    finally:
        stage.close()


def read_frame_metadata(stage_id: int) -> frames.FrameMetadata:
    """Read the metadata of the latest published frame of the test product.

    Args:
        stage_id: Stage that the frames were published on.

    Returns:
        Metadata of the frame.
    """
    with closing(make_local_context(stage_id, Backend.OVSTAGE)) as context:
        return frames.decode_frame_metadata(context.read(COLOR, frames.frame_attribute(PRODUCT))[0])


def test_stage_renderer_frame_times_increase() -> None:
    """Explicit frame times start at zero and increase; a time that does not increase is rejected."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        with manager.StageRenderer(stage.stage_id, make_config()) as renderer:
            with pytest.raises(StatusError) as nonzero:
                renderer.render(time=5)
            assert nonzero.value.code == StatusCode.INVALID_ARGUMENT
            renderer.render(time=0)
            with pytest.raises(StatusError) as repeated:
                renderer.render(time=0)
            assert repeated.value.code == StatusCode.INVALID_ARGUMENT
            renderer.render(time=1_000_000)
            assert read_frame_metadata(stage.stage_id).time == 1_000_000
            # The default time follows the previous frame.
            renderer.render()
            assert read_frame_metadata(stage.stage_id).time > 1_000_000
            # A default time past the largest time cannot be represented.
            renderer.render(time=2**63 - 10)
            with pytest.raises(StatusError) as overflow:
                renderer.render()
            assert overflow.value.code == StatusCode.OUT_OF_RANGE
    finally:
        stage.close()


def test_stage_renderer_answers_picks_and_takes_changes_between_renders() -> None:
    """Picks requested on the stage renderer are answered by its next render; products and settings change in place."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        with manager.StageRenderer(stage.stage_id, make_config()) as renderer:
            with pytest.raises(StatusError) as invalid:
                renderer.request_pick(PRODUCT, manager.PickRequest(0, 0.0, 0.0, 1.0, 1.0))
            assert invalid.value.code == StatusCode.INVALID_ARGUMENT
            renderer.render()
            renderer.request_pick(PRODUCT, manager.PickRequest(9, 0.4, 0.4, 0.6, 0.6))
            renderer.render()
            answer = renderer.read_pick(PRODUCT)
            assert answer.id == 9
            assert answer.paths == ["/World/Cube"]
            # Settings and product demand change through the participant it drives.
            renderer.renderer.set_provider_config(rtx.RtxConfig())
            renderer.renderer.set_product_enabled(PRODUCT, False)
            suspended = renderer.capture_id
            renderer.render()
            # A render of a disabled product publishes nothing.
            assert renderer.capture_id == suspended
            assert read_frame_metadata(stage.stage_id).output_ordinal == suspended
            renderer.renderer.set_product_enabled(PRODUCT, True)
            renderer.render()
            assert read_frame_metadata(stage.stage_id).output_ordinal == renderer.capture_id
    finally:
        stage.close()


def test_stage_renderer_serializes_renders_from_several_threads() -> None:
    """Renders from several threads each publish at their own ordinal."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        with manager.StageRenderer(stage.stage_id, make_config()) as renderer:
            errors: list[BaseException] = []

            def render() -> None:
                try:
                    for _ in range(5):
                        renderer.render()
                except BaseException as error:  # noqa: BLE001 - reported by the main thread
                    errors.append(error)

            threads = [threading.Thread(target=render) for _ in range(3)]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
            assert not errors
            assert read_frame_metadata(stage.stage_id).output_ordinal == renderer.capture_id
    finally:
        stage.close()


def test_closed_stage_renderer_refuses_to_render_and_releases_the_stage() -> None:
    """Closing is idempotent, rendering afterwards fails, and the stage can then close."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    renderer = None
    try:
        renderer = manager.StageRenderer(stage.stage_id, make_config())
        renderer.render()
        renderer.close()
        renderer.close()
        with pytest.raises(StatusError) as closed:
            renderer.render()
        assert closed.value.code == StatusCode.PRECONDITION_FAILED
    finally:
        # The renderer holds the stage open, so close it first even when an assertion failed.
        if renderer is not None:
            renderer.close()
        stage.close()
