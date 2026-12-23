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

"""Test the renderer participant with the RTX renderer library; the rendering tests need a GPU."""

from __future__ import annotations

import gc
import importlib
import subprocess
import sys
import textwrap
import threading
from collections.abc import Iterator
from contextlib import closing

import isaacsim.simulation as orchestration
import numpy as np
import pytest
from isaacsim.common import frames
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import ISimulationView, RationalRate
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context

rtx = pytest.importorskip("isaacsim.rendering.full.rtx")
import isaacsim.rendering.manager as manager  # noqa: E402
from isaacsim.rendering.registration import ProviderConfig  # noqa: E402
from isaacsim_test import SIMULATION_STAGE_HEADER

PRODUCT = "/Render/Product"
COLOR = "/Render/Product/LdrColor"
FRAME = 16_666_667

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

_STAGES: list[UsdContext] = []


@pytest.fixture(autouse=True)
def _close_stages() -> Iterator[None]:
    """Close the stages created by a test after its simulations are released."""
    yield
    gc.collect()
    while _STAGES:
        _STAGES.pop().close()


def new_stage() -> int:
    """Create an OVStage stage holding the test scene and return its identifier.

    Returns:
        A new test stage.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    _STAGES.append(stage)
    return stage.stage_id


def published_ordinal(context: LocalContext) -> int:
    """Return the output ordinal of the test product's latest published frame.

    Args:
        context: Context over the stage the test product publishes to.

    Returns:
        Output ordinal of the latest publication.
    """
    return frames.decode_frame_metadata(context.read(COLOR, frames.frame_attribute(PRODUCT))[0]).output_ordinal


def make_config(rate_hz: int = 60) -> manager.RendererConfig:
    """Create a configuration that renders the test product with the RTX renderer.

    Args:
        rate_hz: Requested renderer cadence in hertz.

    Returns:
        Renderer configuration with the requested cadence.
    """
    config = manager.RendererConfig()
    config.render_products = [PRODUCT]
    config.rate = RationalRate(rate_hz, 1)
    config.provider_config = rtx.RtxConfig()
    return config


def test_the_renderer_id_is_the_native_one() -> None:
    """Export the native renderer ID once the runtime loads, the same one the package names without it."""
    bindings = importlib.import_module("isaacsim.rendering.full.rtx.bindings._bindings")
    assert rtx.RENDERER_ID == bindings.RENDERER_ID == "full.rtx"


def test_a_missing_renderer_library_fails_attach() -> None:
    """A renderer that names a missing OVRTX library reports it when it attaches."""
    config = make_config()
    config.provider_config = ProviderConfig("/missing/libovrtx-dynamic.so")
    renderer = manager.make_renderer(config)
    with orchestration.make_simulation(new_stage(), startup_timeout_ns=420_000_000_000) as simulation:
        simulation.create()
        simulation.attach_participant("full_rtx", renderer, position=1)
        with pytest.raises(StatusError, match="was not found"):
            simulation.step(FRAME)


def test_naming_the_rtx_library_by_path_shares_its_renderer_system() -> None:
    """A path to the loaded RTX library selects that library rather than loading it as a second provider."""
    from isaacsim.common.system import find_package_directory, get_shared_library_file_name

    config = make_config()
    config.provider_config = ProviderConfig(
        str(find_package_directory("ovrtx") / "bin" / get_shared_library_file_name("ovrtx-dynamic"))
    )
    stage_id = new_stage()
    with (
        orchestration.make_simulation(stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("full_rtx", manager.make_renderer(config), position=1)
        simulation.step(FRAME)
        assert published_ordinal(context) > 0
    # One library serves one renderer per stage, so beside the RTX library the named path cannot attach.
    with orchestration.make_simulation(new_stage(), startup_timeout_ns=420_000_000_000) as simulation:
        simulation.create()
        simulation.attach_participant("full_rtx", manager.make_renderer(make_config()), position=1)
        simulation.attach_participant("named", manager.make_renderer(config), position=2)
        with pytest.raises(StatusError, match="already attached"):
            simulation.step(FRAME)


def test_library_settings_are_replaced_for_the_same_library_only() -> None:
    """Replacement settings must name the renderer's library, however its path is spelled, and are reported."""
    from isaacsim.common.system import find_package_directory, get_shared_library_file_name

    rtx_library = find_package_directory("ovrtx") / "bin" / get_shared_library_file_name("ovrtx-dynamic")
    created = ProviderConfig(str(rtx_library))
    config = make_config()
    config.provider_config = created
    renderer = manager.make_renderer(config)
    assert renderer.provider_config.library == str(rtx_library)
    stage_id = new_stage()
    with (
        orchestration.make_simulation(stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("full_rtx", renderer, position=1)
        simulation.step(FRAME)
        respelled = ProviderConfig(str(rtx_library.parent / "." / rtx_library.name))
        renderer.set_provider_config(respelled)
        assert renderer.provider_config.library == respelled.library
        with pytest.raises(StatusError) as other:
            renderer.set_provider_config(ProviderConfig("/other/libovrtx-dynamic.so"))
        assert other.value.code == StatusCode.INVALID_ARGUMENT
        assert renderer.provider_config.library == respelled.library
        simulation.step(FRAME)
        assert published_ordinal(context) > 0


def test_a_renderer_accepts_any_name_of_its_loaded_library() -> None:
    """Settings that name the loaded file by another name match, attached or not; settings of another type do not."""
    from isaacsim.common.system import find_package_directory, get_shared_library_file_name

    file_name = get_shared_library_file_name("ovrtx-dynamic")
    rtx_library = find_package_directory("ovrtx") / "bin" / file_name
    config = make_config()
    config.provider_config = ProviderConfig(str(rtx_library))
    renderer = manager.make_renderer(config)
    # Importing the module loaded the library, so its names match before the renderer attaches too.
    renderer.set_provider_config(ProviderConfig(file_name))
    stage_id = new_stage()
    with (
        orchestration.make_simulation(stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("full_rtx", renderer, position=1)
        simulation.step(FRAME)
        renderer.set_provider_config(ProviderConfig(str(rtx_library)))
        assert renderer.provider_config.library == str(rtx_library)
        # Settings of another type would leave the current settings in place.
        with pytest.raises(StatusError) as other_type:
            renderer.set_provider_config(rtx.RtxConfig())
        assert other_type.value.code == StatusCode.INVALID_ARGUMENT
        simulation.step(FRAME)
        assert published_ordinal(context) > 0


@pytest.mark.parametrize("invalid", ["camera", "resolution", "output"])
def test_rejected_product_does_not_stop_valid_products(invalid: str) -> None:
    """Keep valid product frames available when another product is malformed.

    Args:
        invalid: Product property to invalidate.
    """
    camera = "/MissingCamera" if invalid == "camera" else "/OtherCamera"
    resolution = "(0, 0)" if invalid == "resolution" else "(32, 24)"
    output = "/MissingOutput" if invalid == "output" else "/BadOutput"
    extra = f"""
def Camera "OtherCamera" {{
    double3 xformOp:translate = (0, 0, 10)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}}
def RenderVar "BadOutput" {{
    string sourceName = "LdrColor"
}}
def RenderProduct "BadProduct" {{
    rel camera = <{camera}>
    rel orderedVars = [<{output}>]
    int2 resolution = {resolution}
}}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE + extra)
    _STAGES.append(stage)
    config = make_config()
    config.render_products = ["/BadProduct", PRODUCT]
    renderer = manager.make_renderer(config)
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("full_rtx", renderer, position=1)
        for _ in range(4):
            simulation.step(FRAME)
        first = context.read(COLOR, frames.frame_attribute(PRODUCT))
        assert first[1].shape[1:3] == (24, 32)
        if invalid == "resolution":
            # OVRTX rejects the product, so its existing RenderVar carries an error row instead of a missing frame.
            rejected = context.read("/BadOutput", frames.frame_attribute("/BadProduct"))
            assert rejected[1].numpy().size == 0
            assert rejected[2].numpy().size > 0
        for _ in range(4):
            simulation.step(FRAME)
        assert published_ordinal(context) > frames.decode_frame_metadata(first[0]).output_ordinal
        context.write(["/BadProduct"], "camera", [["/OtherCamera"]])
        context.write(["/BadProduct"], "resolution", np.asarray([[32, 24]], dtype=np.int32))
        context.write(["/BadProduct"], "orderedVars", [["/BadOutput"]])
        for _ in range(4):
            simulation.step(FRAME)
        recovered = context.read("/BadOutput", frames.frame_attribute("/BadProduct"))
        assert recovered[1].shape[1:3] == (24, 32)
        assert published_ordinal(context) > frames.decode_frame_metadata(first[0]).output_ordinal


def test_failed_only_product_publishes_an_error_row() -> None:
    """Keep stepping when the only product fails, reporting the failure as that output's error row."""
    extra = """
def Camera "OtherCamera" {
}
def RenderVar "BadOutput" {
    string sourceName = "LdrColor"
}
def RenderProduct "BadProduct" {
    rel camera = </OtherCamera>
    rel orderedVars = [</BadOutput>]
    int2 resolution = (0, 0)
}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE + extra)
    _STAGES.append(stage)
    config = make_config()
    config.render_products = ["/BadProduct"]
    renderer = manager.make_renderer(config)
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("full_rtx", renderer, position=1)
        for _ in range(2):
            simulation.step(FRAME)
        rejected = context.read("/BadOutput", frames.frame_attribute("/BadProduct"))
        assert rejected[1].numpy().size == 0
        assert rejected[2].numpy().size > 0


def test_selection_is_validated_before_rendering() -> None:
    """Selection is a thread-safe renderer capability with absolute prim paths."""
    renderer = manager.make_renderer(make_config())
    assert renderer.supports_selection_outline
    for paths in ([""], ["relative"], ["/World/\0Cube"]):
        with pytest.raises(StatusError) as caught:
            renderer.set_selection_outline(paths)
        assert caught.value.code == StatusCode.INVALID_ARGUMENT
    renderer.set_selection_outline(["/World/Cube", "/World/Cube"])
    renderer.set_selection_outline([])


def test_selection_changes_rendered_pixels_and_clears() -> None:
    """Render native orange outlines, then remove them without authoring scene attributes."""
    renderer = manager.make_renderer(make_config())
    stage_id = new_stage()
    with (
        orchestration.make_simulation(stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("full_rtx", renderer, position=1)

        def orange_pixels() -> int:
            simulation.step(FRAME)
            pixels = np.asarray(context.read(COLOR, frames.frame_attribute(PRODUCT))[1].numpy()[0])[..., :3].astype(
                np.float32
            )
            if pixels.max() <= 1:
                pixels *= 255
            return int(
                np.count_nonzero(
                    (pixels[..., 0] > 160) & (pixels[..., 1] > 70) & (pixels[..., 1] < 210) & (pixels[..., 2] < 80)
                )
            )

        baseline = orange_pixels()
        renderer.set_selection_outline(["/World/Cube"])
        assert orange_pixels() > baseline + 4
        renderer.set_selection_outline([])
        assert orange_pixels() <= baseline


def test_pick_requests_are_validated() -> None:
    """Pick regions must lie within the product and identifiers must be positive."""

    def idle(view: ISimulationView) -> Iterator[None]:
        while True:
            yield

    stage_id = new_stage()
    with (
        orchestration.make_simulation(stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        # Once the run started, a request is input to it; before, it would go to the stage, whose product has no
        # pick request attribute.
        simulation.attach_participant("idle", orchestration.PythonParticipant(idle), position=1)
        simulation.step(FRAME)
        with pytest.raises(StatusError) as invalid:
            manager.request_pick(context, PRODUCT, manager.PickRequest(0, 0.0, 0.0, 1.0, 1.0))
        assert invalid.value.code == StatusCode.INVALID_ARGUMENT
        with pytest.raises(StatusError):
            manager.request_pick(context, PRODUCT, manager.PickRequest(1, 0.5, 0.0, 0.5, 1.0))
        manager.request_pick(context, PRODUCT, manager.PickRequest(4, 0.25, 0.25, 0.75, 0.75))


def test_worker_picks_through_its_view() -> None:
    """A pick requested by an application participant is answered at the next frame."""
    with orchestration.make_simulation(new_stage(), startup_timeout_ns=420_000_000_000) as simulation:
        simulation.create()
        simulation.attach_participant("viewport", manager.make_renderer(make_config()), position=2)
        simulation.attach_participant("ui", position=1)
        view = simulation.bind_view(orchestration.SimulationViewContext("ui", rate=RationalRate(60)))
        answers: list[manager.PickResult] = []
        failures: list[BaseException] = []

        def worker() -> None:
            try:
                requested = False
                while view.step():
                    if not requested:
                        manager.request_pick(view, PRODUCT, manager.PickRequest(9, 0.4, 0.4, 0.6, 0.6))
                        requested = True
                        continue
                    answers.append(manager.read_pick(view, PRODUCT))
            except BaseException as error:  # noqa: BLE001 - reported by the test thread
                failures.append(error)

        thread = threading.Thread(target=worker)
        thread.start()
        try:
            simulation.step(4 * FRAME)
        finally:
            simulation.stop()
            thread.join(timeout=10)
        assert not thread.is_alive()
        assert not failures
        assert answers
        assert answers[-1].id == 9
        assert answers[-1].paths == ["/World/Cube"]


def test_worker_reads_frames_through_its_view() -> None:
    """An application participant reads the frames of the frame before its activation without a copy."""
    stage_id = new_stage()
    with (
        orchestration.make_simulation(stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("viewport", manager.make_renderer(make_config()), position=1)
        simulation.attach_participant("ui", position=2)
        view = simulation.bind_view(orchestration.SimulationViewContext("ui", rate=RationalRate(60)))
        seen: list[tuple[int, int, float]] = []
        failures: list[BaseException] = []

        def worker() -> None:
            try:
                while view.step():
                    frame = view.read(COLOR, frames.frame_attribute(PRODUCT))
                    pixels = np.asarray(frame[1].numpy()[0])
                    seen.append(
                        (
                            frames.decode_frame_metadata(frame[0]).output_ordinal,
                            frames.decode_frame_metadata(frame[0]).time,
                            float(pixels[..., :3].mean()),
                        )
                    )
            except BaseException as error:  # noqa: BLE001 - reported by the test thread
                failures.append(error)

        thread = threading.Thread(target=worker)
        thread.start()
        simulation.step(3 * FRAME)
        simulation.stop()
        thread.join()
        assert not failures
        assert len(seen) >= 3
        sequences = [sequence for sequence, _, _ in seen]
        assert sequences == sorted(sequences)
        assert all(brightness > 0 for _, _, brightness in seen)
        frame = context.read(COLOR, frames.frame_attribute(PRODUCT))
        assert frame[1].shape[1:] == (24, 32, 4)


def test_frame_metadata_matches_retained_image() -> None:
    """Public frame reads expose metadata for the same retained image allocation."""
    stage_id = new_stage()
    with (
        orchestration.make_simulation(stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("viewport", manager.make_renderer(make_config()), position=1)
        simulation.step(FRAME)
        frame = context.read(COLOR, frames.frame_attribute(PRODUCT))
        assert frame[1].numpy()[0].dtype == np.uint8
        assert frames.decode_frame_metadata(frame[0]).output_ordinal > 0
        assert frame[1].shape[1:] == (24, 32, 4)
        pixels = frame[1].numpy()[0].copy()
    np.testing.assert_array_equal(frame[1].numpy()[0], pixels)


def test_cuda_frame_can_be_dropped_after_default_stream_reads_are_queued() -> None:
    """Python's retained DLPack owner protects queued default-stream reads through final frame release."""
    import warp as wp

    config = make_config()
    config.device = manager.FrameDevice.CUDA
    stage_id = new_stage()
    with (
        orchestration.make_simulation(stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("viewport", manager.make_renderer(config), position=1)
        simulation.step(FRAME)
        frame = context.read(COLOR, frames.frame_attribute(PRODUCT))
        pixels = frame[1]
        assert pixels.device.is_cuda
        expected = pixels.numpy().copy()
    # Remove every stage/renderer publication owner before submitting the asynchronous consumer.
    _STAGES.pop().close()
    stream = wp.Stream(pixels.device, cuda_stream=None)
    copies = [wp.empty_like(pixels) for _ in range(8)]
    for copied in copies:
        wp.copy(copied, pixels, stream=stream)
    del pixels, frame
    gc.collect()
    # The consumer synchronizes only after dropping the exported source, as ordinary Python code can.
    wp.synchronize_stream(stream)
    for copied in copies:
        np.testing.assert_array_equal(copied.numpy(), expected)


def test_released_renderer_system_refuses_new_viewports() -> None:
    """After the renderer systems are released, a viewport fails to initialize instead of restarting one."""
    script = textwrap.dedent(f"""
        import isaacsim.rendering.manager as manager
        import isaacsim.rendering.full.rtx as rtx
        import isaacsim.simulation as orchestration
        from isaacsim.common.exceptions import StatusCode, StatusError
        from isaacsim.common.interfaces import RationalRate
        from isaacsim.context.usd import Backend, make_usd_context

        manager.release_renderer_system()
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string({SCENE!r})
        config = manager.RendererConfig()
        config.render_products = [{PRODUCT!r}]
        config.provider_config = rtx.RtxConfig()
        with orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation:
            simulation.create()
            simulation.attach_participant("viewport", manager.make_renderer(config), position=1)
            try:
                simulation.step({FRAME})
            except StatusError as error:
                assert error.code == StatusCode.PRECONDITION_FAILED, error
                print("REFUSED")
            simulation.close()
        stage.close()
        """)
    completed = subprocess.run(
        [sys.executable, "-c", script],
        capture_output=True,
        text=True,
        timeout=600,
        check=False,
    )
    assert completed.returncode == 0, completed.stderr[-2000:]
    assert "REFUSED" in completed.stdout


@pytest.mark.parametrize("device", [manager.FrameDevice.CPU, manager.FrameDevice.CUDA])
def test_retained_memory_and_product_demand(device: manager.FrameDevice) -> None:
    """Verify retained memory and product demand.

    Args:
        device: Frame memory domain to exercise.
    """
    config = make_config()
    config.device = device
    renderer = manager.make_renderer(config)
    stage_id = new_stage()
    with (
        orchestration.make_simulation(stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("viewport", renderer, position=2)
        simulation.step(FRAME)
        frame = context.read(COLOR, frames.frame_attribute(PRODUCT))
        assert frame[1].device.is_cuda == (device == manager.FrameDevice.CUDA)
        saved = frame[1].numpy()[0].copy()
        renderer.set_product_enabled(PRODUCT, False)
        simulation.step(FRAME)
        assert published_ordinal(context) == frames.decode_frame_metadata(frame[0]).output_ordinal
        renderer.set_product_enabled(PRODUCT, True)
        simulation.step(FRAME)
        assert published_ordinal(context) > frames.decode_frame_metadata(frame[0]).output_ordinal
        retained = [frame]
        for _ in range(12):
            simulation.step(FRAME)
            retained.append(context.read(COLOR, frames.frame_attribute(PRODUCT)))
        assert len({frames.decode_frame_metadata(value[0]).output_ordinal for value in retained}) == len(retained)
    for value in retained:
        assert value[1].numpy()[0].shape == saved.shape
    np.testing.assert_array_equal(frame[1].numpy()[0], saved)


def test_invalid_pick_is_answered_while_product_disabled() -> None:
    """Publish an empty answer for an invalid region even without enabled products."""
    renderer = manager.make_renderer(make_config())
    stage_id = new_stage()
    with (
        orchestration.make_simulation(stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("viewport", renderer, position=2)
        renderer.set_product_enabled(PRODUCT, False)
        # Bypass the client validator to exercise malformed requests from other writers, as input at time zero.
        context.write(
            [PRODUCT],
            "isaacsim:viewport:pickRequest",
            np.asarray([[31, 0.5, 0, 0.5, 1]]),
        )
        simulation.step(FRAME)
        answer = manager.read_pick(context, PRODUCT)
        assert answer.id == 31
        assert not answer.paths
        renderer.set_product_enabled(PRODUCT, True)
        simulation.step(FRAME)
        assert manager.read_pick(context, PRODUCT).id == 31


def published_shape(context: LocalContext, render_var: str = COLOR) -> tuple[int, int] | None:
    """Return the height and width of a RenderVar's newest test-product frame, or None when nothing is published.

    Args:
        context: Context over the stage the test product publishes to.
        render_var: RenderVar whose frame to read.

    Returns:
        Published image height and width, or None before publication or after retirement.
    """
    try:
        values = context.read(render_var, frames.frame_attribute(PRODUCT))
    except StatusError as error:
        if (error.code == StatusCode.INVALID_ARGUMENT and "absent" in error.details) or error.code in (
            StatusCode.NOT_FOUND,
            StatusCode.OUT_OF_RANGE,
        ):
            return None
        raise
    return tuple(values[1].shape[1:3])


def test_products_can_be_created_and_retired_after_startup() -> None:
    """An empty renderer accepts on-demand products and releases its last frame on removal."""
    config = make_config()
    config.render_products = []
    renderer = manager.make_renderer(config)
    stage_id = new_stage()
    with (
        orchestration.make_simulation(stage_id) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("full_rtx", renderer, position=1)
        simulation.step(FRAME)
        assert published_shape(context) is None
        renderer.add_product(PRODUCT)
        assert renderer.render_products == [PRODUCT]
        simulation.step(FRAME)
        assert published_shape(context) is None
        renderer.set_product_enabled(PRODUCT, True)
        simulation.step(FRAME)
        assert published_shape(context) == (24, 32)
        renderer.remove_product(PRODUCT)
        assert renderer.render_products == []
        simulation.step(FRAME)
        assert published_shape(context) is None
        renderer.add_product(PRODUCT)
        renderer.set_product_enabled(PRODUCT, True)
        simulation.step(FRAME)
        assert published_shape(context) == (24, 32)


@pytest.mark.parametrize("hdr_first", [False, True])
def test_hdr_output_publishes_half_pixels_alongside_color(hdr_first: bool) -> None:
    """Publish a half-float HDR output and LDR color from one product, in either order.

    Args:
        hdr_first: Whether the HDR output precedes LDR color in the product's ordered variables.
    """
    variables = ["</Hdr>", f"<{COLOR}>"] if hdr_first else [f"<{COLOR}>", "</Hdr>"]
    scene = SCENE.replace(f"rel orderedVars = [<{COLOR}>]", f"rel orderedVars = [{', '.join(variables)}]")
    scene += '\ndef RenderVar "Hdr" {\n string sourceName = "HdrColor"\n token dataType = "color4h"\n}\n'
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    renderer = manager.make_renderer(make_config())
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("renderer", renderer, position=1)
        previous_ordinal = 0
        for _ in range(2):
            simulation.step(FRAME)
            assert published_shape(context) == (24, 32)
            assert published_ordinal(context) > previous_ordinal
            previous_ordinal = published_ordinal(context)
            # The HDR output publishes its half-float pixels and no error.
            hdr = context.read("/Hdr", frames.frame_attribute(PRODUCT))
            pixels = hdr[1].numpy()
            assert pixels.dtype == np.float16
            assert pixels.shape[-3:] == (24, 32, 4)
            assert hdr[2].numpy().size == 0


@pytest.mark.parametrize("requests,disabled", [((), False), ((0,), False), ((2, 4), False), ((0, 2), True)])
def test_reactive_renderer_publishes_only_requested_frames(requests: tuple[int, ...], disabled: bool) -> None:
    """Render actual requests, including time zero, and leave idle periods without new publications.

    Args:
        requests: Producer activation indices that request a rendered frame.
        disabled: Whether the product has no rendering demand even when a request arrives.
    """
    from isaacsim.common.interfaces import RationalRate
    from isaacsim.simulation import PythonParticipant

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        config = make_config()
        renderer = manager.make_renderer(config)
        renderer.set_product_enabled(PRODUCT, not disabled)
        expected = [index * 10_000_000 for index in requests] if not disabled else []
        activations = []
        captured = []

        def produce(view: ISimulationView) -> Iterator[None]:
            index = 0
            while True:
                if index in requests:
                    view.write("/World/Cube", "captureRequest", [index])
                    view.write("/World/Cube", "captureSequence", [index + 1])
                index += 1
                yield

        def capture(view: ISimulationView) -> Iterator[None]:
            while True:
                time = consumer.activation.time
                activations.append(time)
                if time != 0 or 0 in expected:
                    metadata, pixels, error, _ = view.read(COLOR, frames.frame_attribute(PRODUCT))
                    frame = frames.decode_frame_metadata(metadata)
                    assert frame.time == time
                    assert pixels.numpy().shape == (1, 24, 32, 4)
                    assert pixels.numpy().dtype == np.uint8
                    assert error.numpy().size == 0
                    captured.append((time, frame.output_ordinal))
                yield

        consumer = PythonParticipant(capture)
        with (
            orchestration.make_simulation(
                stage.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
            ) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant("requests", PythonParticipant(produce, rate=RationalRate(100)), position=1)
            simulation.attach_participant(
                "renderer", renderer, position=2, reactive=True, trigger_producers=["requests"]
            )
            simulation.attach_participant(
                "capture", consumer, position=3, reactive=True, trigger_producers=["renderer"]
            )
            simulation.step(1)
            if 0 not in expected:
                with pytest.raises(StatusError) as missing:
                    context.read(COLOR, frames.frame_attribute(PRODUCT))
                assert missing.value.code == StatusCode.INVALID_ARGUMENT and "absent" in missing.value.details
            simulation.step(60_000_000)
            assert [time for time, _ in captured] == expected
            assert activations == [0] + [time for time in expected if time != 0]
            if expected:
                metadata = context.read(COLOR, frames.frame_attribute(PRODUCT))[0]
                assert frames.decode_frame_metadata(metadata).output_ordinal == captured[-1][1]
            simulation.step(50_000_000)
            assert [time for time, _ in captured] == expected
            assert activations == [0] + [time for time in expected if time != 0]
            if expected:
                metadata = context.read(COLOR, frames.frame_attribute(PRODUCT))[0]
                assert frames.decode_frame_metadata(metadata).output_ordinal == captured[-1][1]
    finally:
        stage.close()


@pytest.mark.parametrize("request_source", ["owner", "unselected", "selected"])
def test_reactive_picks_wait_for_selected_publications(request_source: str) -> None:
    """Service picks from any writer only after a selected producer requests a frame.

    Args:
        request_source: Writer submitting the pick before the delayed render request.
    """
    from isaacsim.common.interfaces import RationalRate
    from isaacsim.simulation import PythonParticipant

    def request(view: ISimulationView) -> Iterator[None]:
        if request_source != "owner":
            manager.request_pick(view, PRODUCT, manager.PickRequest(17, 0.4, 0.4, 0.6, 0.6))
        while True:
            yield

    def trigger(view: ISimulationView) -> Iterator[None]:
        index = 0
        while True:
            if index == 3:
                view.write("/World/Cube", "captureRequest", [index])
            index += 1
            yield

    renderer = manager.make_renderer(make_config())
    stage_id = new_stage()
    with (
        orchestration.make_simulation(
            stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        ) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("pick", PythonParticipant(request, rate=RationalRate(100)), position=1)
        simulation.attach_participant("requests", PythonParticipant(trigger, rate=RationalRate(100)), position=2)
        producers = ["requests", "pick"] if request_source == "selected" else ["requests"]
        simulation.attach_participant("renderer", renderer, position=3, reactive=True, trigger_producers=producers)
        if request_source == "owner":
            # Before the first start, a write of an attribute the product lacks is the run's input at time zero.
            context.write([PRODUCT], manager.PICK_REQUEST_ATTRIBUTE, np.asarray([[17, 0.4, 0.4, 0.6, 0.6]]))
        simulation.step(20_000_000)
        if request_source == "selected":
            assert manager.read_pick(context, PRODUCT).id == 17
        else:
            with pytest.raises(StatusError) as missing:
                manager.read_pick(context, PRODUCT)
            assert missing.value.code == StatusCode.INVALID_ARGUMENT and "absent" in missing.value.details
        simulation.step(20_000_000)
        answer = manager.read_pick(context, PRODUCT)
        assert answer.id == 17
        assert answer.paths == ["/World/Cube"]
        assert frames.decode_frame_metadata(context.read(COLOR, frames.frame_attribute(PRODUCT))[0]).time == 30_000_000


def test_fixed_rate_renderer_only_wakes_consumers_when_it_publishes() -> None:
    """Disabled fixed-rate ticks stay silent, and enabling demand resumes downstream captures."""
    from isaacsim.simulation import PythonParticipant

    activations = []

    def capture(view: ISimulationView) -> Iterator[None]:
        while True:
            time = consumer.activation.time
            activations.append(time)
            if time:
                metadata = frames.decode_frame_metadata(view.read(COLOR, frames.frame_attribute(PRODUCT))[0])
                assert metadata.time == time
            yield

    renderer = manager.make_renderer(make_config(rate_hz=100))
    renderer.set_product_enabled(PRODUCT, False)
    consumer = PythonParticipant(capture)
    stage_id = new_stage()
    with (
        orchestration.make_simulation(
            stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
        ) as simulation,
        closing(make_local_context(stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("renderer", renderer, position=1)
        simulation.attach_participant(
            "capture",
            consumer,
            position=2,
            reactive=True,
            trigger_producers=["renderer"],
        )
        simulation.step(25_000_000)
        assert activations == [0]
        renderer.set_product_enabled(PRODUCT, True)
        simulation.step(10_000_000)
        assert activations == [0, 30_000_000]
        ordinal = published_ordinal(context)
        renderer.set_product_enabled(PRODUCT, False)
        simulation.step(30_000_000)
        assert activations == [0, 30_000_000]
        assert published_ordinal(context) == ordinal
        renderer.set_product_enabled(PRODUCT, True)
        simulation.step(10_000_000)
        assert activations == [0, 30_000_000, 70_000_000]


@pytest.mark.parametrize("retire_on", ["trigger", "close"])
def test_reactive_removal_retires_output_on_next_request_or_close(
    retire_on: str,
) -> None:
    """Retain idle output until safe retirement while preserving arrays already held by readers.

    Args:
        retire_on: Whether a later request or shutdown retires the removed product.
    """
    from isaacsim.common.interfaces import RationalRate
    from isaacsim.simulation import PythonParticipant

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    try:
        config = make_config()
        renderer = manager.make_renderer(config)

        def produce(view: ISimulationView) -> Iterator[None]:
            index = 0
            while True:
                if index in (0, 3):
                    view.write("/World/Cube", "captureRequest", [index])
                index += 1
                yield

        with (
            orchestration.make_simulation(
                stage.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
            ) as simulation,
            closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
        ):
            simulation.create()
            simulation.attach_participant(
                "requests",
                PythonParticipant(produce, rate=RationalRate(100)),
                position=1,
            )
            simulation.attach_participant(
                "renderer",
                renderer,
                position=2,
                reactive=True,
                trigger_producers=["requests"],
            )
            simulation.step(1)
            frame = context.read("/Render/Product/LdrColor", frames.frame_attribute("/Render/Product"))
            saved = frame[1].numpy().copy()
            ordinal = frames.decode_frame_metadata(frame[0]).output_ordinal
            renderer.remove_product("/Render/Product")
            assert renderer.render_products == []
            simulation.step(20_000_000)
            idle = context.read("/Render/Product/LdrColor", frames.frame_attribute("/Render/Product"))
            assert frames.decode_frame_metadata(idle[0]).output_ordinal == ordinal
            if retire_on == "trigger":
                simulation.step(20_000_000)
                with pytest.raises(StatusError) as retired:
                    context.read(
                        "/Render/Product/LdrColor",
                        frames.frame_attribute("/Render/Product"),
                    )
                assert retired.value.code == StatusCode.INVALID_ARGUMENT and "absent" in retired.value.details
        with pytest.raises(StatusError) as retired:
            stage.read("/Render/Product/LdrColor", frames.frame_attribute("/Render/Product"))
        assert retired.value.code == StatusCode.INVALID_ARGUMENT and "absent" in retired.value.details
        np.testing.assert_array_equal(frame[1].numpy(), saved)
    finally:
        stage.close()
