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

"""Tests that the sensor participant renders camera sensors through the ovsensors ovrtx provider."""

# Isaac Sim's native libraries first: they need Isaac Sim's OpenUSD build loaded before any other.
import isaacsim.usd.ovstage  # noqa: F401  # isort: skip
import ctypes
import os
import re
import sys
from collections.abc import Iterator
from contextlib import ExitStack, closing
from pathlib import Path

import numpy as np
import pytest
from isaacsim import simulation as orchestration
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import RationalRate
from isaacsim.common.system import get_shared_library_file_name
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.remote import make_remote_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.sensors.outputs import (
    SIMPLE_FIELD,
    OutputFieldStatus,
    OutputFrameStatus,
    OutputSelection,
    read_output_frames,
)
from isaacsim.sensors.participant import make_participant
from isaacsim.sensors.rendered import make_render_provider, renderer_library
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig
from isaacsim_test import SIMULATION_STAGE_HEADER

STEP_NS = 100_000_000
# Startup and activation limit of every simulation that renders. A renderer compiles the shaders of a sensor it has not
# rendered before, cold on CI, which takes minutes (the rendering suites allow as long).
RENDER_TIMEOUT_NS = 420_000_000_000
# An absolute path on every platform, for checks that never load the library.
FAKE_LIBRARY = str(Path(__file__).resolve().with_name("renderer.so"))
# The outputs that every renderer produces, and the ones that only OVRTX produces, with their element types.
COMMON_AOVS = {"LdrColor": np.uint8, "DistanceToImagePlaneSD": np.float32}
OVRTX_AOVS = {
    "HdrColor": np.float16,
    "DistanceToCameraSD": np.float32,
    "NormalSD": np.float32,
    "SemanticSegmentationSD": np.uint32,
}


def _scene(aovs: list[str], source_type: str | None = None) -> str:
    """Author a cube in front of a camera whose product selects ``aovs``, one RenderVar each.

    Args:
        aovs: Source names of the RenderVars, in order.
        source_type: ``sourceType`` of every RenderVar, or None to leave it unauthored.

    Returns:
        The USDA text of the scene.
    """
    authored_type = f' token sourceType = "{source_type}"\n' if source_type else ""
    variables = "".join(f'def RenderVar "{aov}" {{\n string sourceName = "{aov}"\n{authored_type}}}\n' for aov in aovs)
    ordered = ", ".join(f"</{aov}>" for aov in aovs)
    return SIMULATION_STAGE_HEADER + f"""def Cube "Cube" {{
 double size = 1
}}
def DistantLight "Light" {{
 float inputs:intensity = 3000
}}
def Camera "Camera" (
 prepend apiSchemas = ["OmniSensorGenericCameraCoreAPI"]
) {{
 double3 xformOp:translate = (0, 0, 5)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}}
{variables}def RenderProduct "Product" {{
 rel camera = </Camera>
 rel orderedVars = [{ordered}]
 int2 resolution = (64, 48)
}}
"""


def _library(backend: str) -> str:
    """Get the absolute path of a renderer library, or skip the test when the renderer is not installed.

    Args:
        backend: Renderer ID of the renderer: ``lite.gl``, ``lite.vk`` or ``full.rtx``.

    Returns:
        The path of the library.
    """
    if backend == "lite.gl":
        return pytest.importorskip("isaacsim.rendering.lite.gl").GlConfig().library
    if backend == "lite.vk":
        return pytest.importorskip("isaacsim.rendering.lite.vk").VkConfig().library
    rtx = pytest.importorskip("isaacsim.rendering.full.rtx")
    try:
        return renderer_library(rtx.RtxConfig())
    except RuntimeError:
        pytest.skip("the ovrtx package has no runtime library")


def _participant(
    context: UsdContext, products: list[str], backend: str, rate: RationalRate | None = None, name: str = "test"
) -> object:
    """Make a sensor participant whose one rendered provider renders ``products`` with ``backend``'s renderer.

    The participant discovers the products on the stage; this routes them to its provider.

    Args:
        context: Context that holds the products.
        products: RenderProduct paths, each publishing its RenderVars' own outputs.
        backend: Renderer ID of the renderer.
        rate: Activation rate; 30 Hz by default.
        name: Name of the participant.

    Returns:
        The participant.
    """
    from isaacsim.client.prims.render import RenderProduct

    # Route every product to the provider by its renderer's ID: the provider claims only the OmniSensor schemas, and a
    # depth sensor's schema is not one of them, so election would ignore it.
    RenderProduct(context, list(products)).set_publication(provider=backend)
    return make_participant(
        context=context,
        rate=rate or RationalRate(30, 1),
        name=name,
        providers={backend: make_render_provider(_library(backend))},
    )


def _simulation(stage_id: int) -> orchestration.Simulation:
    """Make a simulation of a stage whose participants render, with time for the renderers to compile their shaders.

    Args:
        stage_id: Stage to simulate.

    Returns:
        The simulation, not yet created.
    """
    return orchestration.make_simulation(
        stage_id, startup_timeout_ns=RENDER_TIMEOUT_NS, activation_timeout_ns=RENDER_TIMEOUT_NS
    )


def _run(
    stage: UsdContext, backend: str, steps: int = 1, products: list[str] | None = None
) -> orchestration.Simulation:
    """Step a simulation of ``stage`` whose sensor participant renders ``products`` with one provider.

    Args:
        stage: Stage to simulate.
        backend: Renderer ID of the renderer.
        steps: Number of steps.
        products: RenderProduct paths; ``/Product`` by default.

    Returns:
        The simulation, still open. It is closed if a step fails.
    """
    participant = _participant(stage, products or ["/Product"], backend, RationalRate(30, 1), "test.cameras")
    simulation = _simulation(stage.stage_id)
    try:
        simulation.create()
        simulation.attach_participant("cameras", participant, position=1)
        for _ in range(steps):
            simulation.step(STEP_NS)
    except BaseException:
        simulation.close()
        raise
    return simulation


def _reader(stage: UsdContext) -> closing[LocalContext]:
    """Make a context over ``stage`` that reads what a simulation of it publishes.

    Args:
        stage: Stage of the simulation.

    Returns:
        The context, closed when the block that enters it ends.
    """
    return closing(make_local_context(stage.stage_id, Backend.OVSTAGE))


@pytest.mark.parametrize("backend", ["lite.gl", "lite.vk", "full.rtx"])
def test_rendered_cameras_publish_their_images_as_simple_outputs(backend: str) -> None:
    """Publish each image a renderer produces under its source name, in its rows, columns and components."""
    aovs = {**COMMON_AOVS, **(OVRTX_AOVS if backend == "full.rtx" else {})}
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_scene(list(aovs)))
    try:
        with _run(stage, backend) as simulation, _reader(stage) as reader:
            selections = [f"/{aov}" for aov in aovs]
            frames = read_output_frames(reader, selections, time=simulation.current_time).frames
            for (aov, dtype), frame in zip(aovs.items(), frames, strict=True):
                assert frame.status == OutputFrameStatus.VALID, (aov, frame.status)
                field = frame.fields[0]
                assert field.status == OutputFieldStatus.PRESENT, aov
                values = field.values.numpy()
                assert values.dtype == dtype, (aov, values.dtype)
                assert values.shape[:2] == (48, 64), (aov, values.shape)
            color = frames[0].fields[0].values.numpy()
            assert color.shape == (48, 64, 4)
            # The cube at the center differs from the background at the corner.
            assert np.abs(color[24, 32, :3].astype(int) - color[0, 0, :3].astype(int)).sum() > 30, color[24, 32]
            first = frames[0].frame_id

            # Each sample is the next frame.
            simulation.step(STEP_NS)
            again = read_output_frames(reader, selections[:1], time=simulation.current_time).frames[0]
            assert again.valid and again.frame_id > first
    finally:
        stage.close()


# A lit cube at the origin, for a camera that a test defines.
CUBE_SCENE = (
    SIMULATION_STAGE_HEADER
    + 'def Cube "Cube" {\n double size = 1\n}\ndef DistantLight "Light" {\n float inputs:intensity = 3000\n}\n'
)


def _define_camera(stage: UsdContext | LocalContext, outputs: list[str], **define: object) -> tuple[str, list[str]]:
    """Define a camera that looks at the cube of the scene, with its outputs and those of ``define``.

    Args:
        stage: Stage or context, with a cube at the origin, such as :data:`CUBE_SCENE`.
        outputs: The source names of the RenderVars that ``CameraSensor.define`` authors.
        **define: More arguments of ``CameraSensor.define``, such as ``provider`` or ``model_schema``.

    Returns:
        The camera's RenderProduct and RenderVar paths.
    """
    from isaacsim.client.prims.sensors.rendered import CameraSensor

    camera = CameraSensor.define(stage, "/Camera", product_paths=["/Product"], outputs=outputs, **define)
    camera.set_local_poses(translations=[[0.0, 0.0, 5.0]])
    camera.get_render_products().set_resolutions([64, 48])
    return "/Product", camera.get_render_vars().paths


@pytest.mark.parametrize("backend", ["lite.gl", "lite.vk", "full.rtx"])
def test_a_camera_defined_without_a_camera_model_is_rendered(backend: str) -> None:
    """Render a camera defined with define()'s defaults, served by its provider token rather than by a camera model.

    Its model, OmniSensorAPI, is one no provider claims. RTX is define()'s default; the other renderers are selected by
    their renderer ID.
    """
    library = _library(backend)
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(CUBE_SCENE)
    try:
        provider = {} if backend == "full.rtx" else {"provider": backend}
        _, (color,) = _define_camera(stage, ["LdrColor"], **provider)
        with _attach(stage, {backend: library}) as simulation, _reader(stage) as reader:
            frame = read_output_frames(reader, [color], time=simulation.current_time).frames[0]
            assert frame.valid, frame.status
            image = frame.field().numpy()
            assert image.shape == (48, 64, 4)
            assert np.abs(image[24, 32, :3].astype(int) - image[0, 0, :3].astype(int)).sum() > 30, image[24, 32]
    finally:
        stage.close()


def test_a_camera_core_camera_routed_by_its_token_publishes_its_stage_outputs() -> None:
    """Publish the camera-core model's stage outputs of a camera that its token routes.

    Explicit routing hands the provider no schema, so this pins that RTX still runs the camera's model. The camera is
    authored through OpenUSD and populated to OVStage, which supplies the model's defaults, as applications do.
    """
    from isaacsim.client.prims.lights import DistantLight
    from isaacsim.client.prims.render import RenderProduct, RenderVar
    from isaacsim.client.prims.shapes import Cube

    stages = ["OmniCameraSensorPreIsp", "OmniCameraSensorPostIsp"]
    stage = make_local_context()
    stage.create()
    try:
        Cube.define(stage, "/Cube", sizes=1.0)
        DistantLight.define(stage, "/Light").set_intensities([3000.0])
        product, variables = _define_camera(
            stage, ["LdrColor", "HdrColor"], model_schema="OmniSensorGenericCameraCoreAPI"
        )
        # The model's stage outputs are not outputs that define() selects; author their RenderVars after its own.
        extra = [f"{product}/{name}" for name in stages]
        RenderVar.define(stage, extra, source_names=stages)
        RenderProduct(stage, product).set_ordered_var_paths([[*variables, *extra]])
        stage.finalize()
        with _run(stage, "full.rtx", steps=3, products=[product]) as simulation, _reader(stage) as reader:
            frames = read_output_frames(reader, extra, time=simulation.current_time).frames
            for name, frame in zip(stages, frames, strict=True):
                assert frame.valid, (name, frame.status)
                image = frame.field().numpy()
                assert image.shape[:2] == (48, 64), (name, image.shape)
                assert np.ptp(image) > 0, name
    finally:
        stage.close()


def test_rendered_frames_leave_the_stage_pose_and_structure_breaks_where_they_were() -> None:
    """Record a rendered sensor's frames as writes through WorldState only, which are no scene input of the stage."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_scene(["LdrColor"]))
    try:
        with _run(stage, "lite.gl") as simulation, _reader(stage) as reader:

            def record() -> list[int]:
                values = reader.read("/_IsaacSimStageInputs", "_isaacsim:stageInputWatermarks")
                return values.numpy().reshape(-1).tolist()

            selection = ["/LdrColor"]
            before = record()
            first = read_output_frames(reader, selection, time=simulation.current_time).frames[0].frame_id
            simulation.step(STEP_NS)
            simulation.step(STEP_NS)
            after = record()
            assert read_output_frames(reader, selection, time=simulation.current_time).frames[0].frame_id > first
    finally:
        stage.close()
    # Frames were published and sealed in between, but neither they nor what the provider rendered changed the scene.
    assert after[1] > before[1], (before, after)
    assert after[3:] == before[3:], (before, after)


def test_a_joined_camera_renders_as_in_the_hosts_process_and_its_stage_records_no_scene_change() -> None:
    """Render a camera in a process that joined the simulation, whose stage records its inputs at each seal.

    The image matches a render in the host's process. The camera's frames are written through the joined stage's
    WorldState and are no scene input, so after the first seal of the run no write breaks a renderer's reads of the
    joined stage.
    """
    library = _library("lite.gl")
    selection = ["/LdrColor"]
    local = make_usd_context(Backend.OVSTAGE)
    local.create_from_string(_scene(["LdrColor"]))
    try:
        with _run(local, "lite.gl", steps=2) as simulation, _reader(local) as reader:
            expected = read_output_frames(reader, selection, time=simulation.current_time).frames[0].field().numpy()
    finally:
        local.close()

    scene = _scene(["LdrColor"]).replace(" rel camera", ' uniform token isaac:sensor:provider = "lite.gl"\n rel camera')
    host_stage = make_usd_context(Backend.OVSTAGE)
    host_stage.create_from_string(scene)
    with ExitStack() as cleanup:
        cleanup.callback(host_stage.close)
        # The server serves the host's run through the host's context over its stage, closed after the host.
        hosted = make_local_context(host_stage.stage_id, Backend.OVSTAGE)
        cleanup.callback(hosted.close)
        host = cleanup.enter_context(_simulation(host_stage.stage_id))
        host.create()
        # The host serves the camera's slot; the joined process renders it on its own stage.
        host.attach_participant("cameras", position=1, initialization=True)
        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        server = SimulationServer.start(
            host,
            hosted,
            SimulationServerConfig("sim", [listener], bind_participant=host.endpoint_binder(RationalRate(30, 1))),
        )
        cleanup.callback(server.shutdown)
        context = make_remote_context(
            GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}")),
            "sim",
            poll_interval_ns=50_000_000,
        )
        cleanup.callback(context.close)
        context.create_from_string(scene)
        context.finalize()
        joined = context.simulation
        joined.create()
        # A joined process does not learn the host's activation limit, so the camera's first frame gets its own.
        camera = make_participant(
            context=context,
            rate=RationalRate(30, 1),
            name="test.joined_cameras",
            providers={"lite.gl": make_render_provider(library)},
            first_step_deadline=RENDER_TIMEOUT_NS * 0.75e-9,
        )
        joined.attach_participant("cameras", camera, position=1)
        host.step(STEP_NS)
        host.step(STEP_NS)
        reader = cleanup.enter_context(_reader(host_stage))
        frame = read_output_frames(reader, selection, time=host.current_time).frames[0]
        assert frame.valid
        image = frame.field().numpy()
        host.stop()
        joined.wait()
        # The joined stage's latest record, read from that stage itself.
        stage = make_usd_context(Backend.OVSTAGE)
        stage.attach(context.stage_id)
        cleanup.callback(stage.close)
        record = stage.read("/_IsaacSimStageInputs", "_isaacsim:stageInputWatermarks").numpy().reshape(-1).tolist()
        joined.close()
    # The cube in front of the camera: an image that is not blank, and the same as the host's process renders.
    assert np.ptp(expected[..., :3]) > 0
    assert np.array_equal(image, expected)
    version, sealed, range_break, pose_break, structure_break = record
    assert version == 1, record
    # Sealed well after the participant's initialization, and nothing after the run's first seal broke anything.
    assert range_break == pose_break == structure_break < sealed, record


# The rasterizers' rows of the renderer support table in the isaacsim.sensors.outputs docs: whether each renderer
# publishes valid frames of a RenderVar. NormalSD samples "every other camera image"; OVRTX produces every row.
RASTERIZER_SUPPORT = {
    "lite.gl": {"LdrColor": True, "DistanceToImagePlaneSD": True, "LdrColorSD": True, "NormalSD": False},
    "lite.vk": {"LdrColor": True, "DistanceToImagePlaneSD": True, "LdrColorSD": True, "NormalSD": False},
}


@pytest.mark.parametrize("backend", sorted(RASTERIZER_SUPPORT))
def test_each_rasterizer_publishes_what_the_support_table_lists(backend: str) -> None:
    """Publish the RenderVars the support table lists for a rasterizer as valid, and the others as invalid.

    The renderer decides which RenderVars it produces; the participant does not refuse the others, so a RenderVar the
    renderer does not produce publishes invalid frames beside the ones it does produce.

    Args:
        backend: Renderer library to render with.
    """
    support = RASTERIZER_SUPPORT[backend]
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_scene(list(support)))
    try:
        with _run(stage, backend) as simulation, _reader(stage) as reader:
            frames = read_output_frames(reader, [f"/{aov}" for aov in support], time=simulation.current_time).frames
            published = {aov: frame.valid for aov, frame in zip(support, frames, strict=True)}
            assert published == support, {aov: frame.status for aov, frame in zip(support, frames, strict=True)}
    finally:
        stage.close()


@pytest.mark.parametrize("source_type", ["raw", "intrinsic"])
@pytest.mark.parametrize("backend", sorted(RASTERIZER_SUPPORT))
def test_rasterizers_publish_the_same_outputs_for_every_source_type(backend: str, source_type: str) -> None:
    """Publish a rasterizer's supported RenderVars whatever ``sourceType`` they author.

    Args:
        backend: Renderer library to render with.
        source_type: ``sourceType`` that every RenderVar authors.
    """
    support = RASTERIZER_SUPPORT[backend]
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_scene(list(support), source_type))
    try:
        with _run(stage, backend) as simulation, _reader(stage) as reader:
            frames = read_output_frames(reader, [f"/{aov}" for aov in support], time=simulation.current_time).frames
            published = {aov: frame.valid for aov, frame in zip(support, frames, strict=True)}
            assert published == support, {aov: frame.status for aov, frame in zip(support, frames, strict=True)}
    finally:
        stage.close()


def test_vulkan_publishes_ldr_color_sd() -> None:
    """Accept the Vulkan renderer's LdrColorSD, the Replicator spelling of LdrColor, and publish it valid."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_scene(["LdrColorSD"]))
    try:
        with _run(stage, "lite.vk") as simulation, _reader(stage) as reader:
            frame = read_output_frames(reader, ["/LdrColorSD"], time=simulation.current_time).frames[0]
            assert frame.status == OutputFrameStatus.VALID
            assert frame.field().numpy().shape == (48, 64, 4)
    finally:
        stage.close()


def test_renderer_library_gives_absolute_paths() -> None:
    """Give a configuration's absolute library as is, and refuse a file that the ovrtx package does not ship."""

    class Named:
        def __init__(self, library: str) -> None:
            self.library = library

    assert renderer_library(Named(FAKE_LIBRARY)) == FAKE_LIBRARY
    with pytest.raises(RuntimeError):
        renderer_library(Named("libno-such-renderer.so"))


def test_renderer_library_takes_only_rtx_configs_for_the_loaded_copy(monkeypatch: pytest.MonkeyPatch) -> None:
    """Give a loaded OVRTX copy only for an ``RtxConfig``, not for another configuration class of that name."""
    import isaacsim.sensors.rendered.impl as rendered

    class RtxConfig:
        library = FAKE_LIBRARY

    monkeypatch.setattr(rendered, "_loaded_library_path", lambda *_: "/loaded/libovrtx-dynamic.so")
    assert renderer_library(RtxConfig()) == FAKE_LIBRARY


def test_renderer_library_gives_the_ovrtx_copy_the_process_loaded(monkeypatch: pytest.MonkeyPatch) -> None:
    """Give the OVRTX library a renderer participant of ``RtxConfig()`` uses: the copy already loaded, if any."""
    from isaacsim.sensors.rendered.bindings._bindings import _loaded_library_path

    rtx = pytest.importorskip("isaacsim.rendering.full.rtx")
    pytest.importorskip("ovrtx")
    loaded = _loaded_library_path(get_shared_library_file_name("ovrtx-dynamic"), "ovrtx_create_renderer")
    if loaded is None:
        pytest.skip("this process has not loaded the OVRTX library")
    assert renderer_library(rtx.RtxConfig()) == loaded
    # An override names another copy, but the configuration's renderer uses the one already loaded, and so does this.
    monkeypatch.setenv("ISAACSIM_FULL_RTX_LIBRARY", FAKE_LIBRARY)
    assert renderer_library(rtx.RtxConfig()) == loaded


def test_rendered_providers_need_an_absolute_library() -> None:
    """Refuse a renderer library that is not an absolute path, or cannot be loaded, when the provider is created."""
    with pytest.raises(StatusError) as refused:
        make_render_provider("libovrtx-dynamic.so")
    assert refused.value.code == StatusCode.INVALID_ARGUMENT
    # A library that does not exist cannot be loaded.
    with pytest.raises(StatusError, match="could not load"):
        make_render_provider(FAKE_LIBRARY)


# Linux releases a library that the provider refuses for its OVRTX version; other platforms keep every library loaded.
RELEASES_LIBRARIES_OF_ANOTHER_VERSION = sys.platform.startswith("linux")


class _OvrtxResult(ctypes.Structure):
    """The ``ovrtx_result_t`` that an OVRTX entry point returns."""

    _fields_ = [("status", ctypes.c_int)]


def _stand_in_renderer(name: str) -> str:
    """Get the stand-in renderer library that CTest names in ``ISAACSIM_TEST_STAND_IN_<name>``, or skip without one."""
    variable = f"ISAACSIM_TEST_STAND_IN_{name}"
    library = os.environ.get(variable)
    if not library:
        pytest.skip(f"{variable} does not name the build tree's stand-in renderer library")
    return library


def _is_loaded(library: str) -> bool:
    """Tell whether this process has loaded a stand-in renderer library, without loading it."""
    from isaacsim.sensors.rendered.bindings._bindings import _loaded_library_path

    # Every stand-in exports ovrtx_create_renderer; one does not export ovrtx_get_version.
    return _loaded_library_path(library, "ovrtx_create_renderer") is not None


def _fail_an_earlier_call(library: str) -> None:
    """Make an OVRTX call of a stand-in fail on this thread, so its last error is set before the provider is created."""
    destroy = ctypes.CDLL(library).ovrtx_destroy_renderer
    destroy.restype = _OvrtxResult
    destroy.argtypes = [ctypes.c_void_p]
    assert destroy(None).status != 0


def test_rendered_providers_refuse_a_library_path_with_a_nul_character(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Refuse a library path with a NUL character, which the loader would cut short, without loading anything.

    The stand-in creates the file that ``ISAACSIM_TEST_STAND_IN_LOAD_MARKER`` names when it loads, so a load that is
    released again still shows.

    Args:
        tmp_path: Directory of the marker file.
        monkeypatch: Sets the marker's path for the stand-in.
    """
    library = _stand_in_renderer("NUL_PATH")
    marker = tmp_path / "loaded"
    monkeypatch.setenv("ISAACSIM_TEST_STAND_IN_LOAD_MARKER", str(marker))
    assert not _is_loaded(library)
    with pytest.raises(StatusError) as refused:
        make_render_provider(library + "\0x")
    assert refused.value.code == StatusCode.INVALID_ARGUMENT, refused.value
    assert "the renderer library path has a NUL character" in str(refused.value), refused.value
    assert not marker.exists(), "the stand-in was loaded"
    assert not _is_loaded(library)


def test_a_library_that_is_not_a_renderer_names_the_status_and_what_it_lacks() -> None:
    """Name the ovsensors status of a refused library, and that it does not implement the OVRTX C ABI."""
    # The binding module loads, so ovsensors reaches its entry-point check, and exports none of the OVRTX C ABI.
    from isaacsim.sensors.rendered.bindings import _bindings

    with pytest.raises(StatusError) as refused:
        make_render_provider(str(Path(_bindings.__file__).resolve()))
    message = str(refused.value)
    assert refused.value.code == StatusCode.INTERNAL_ERROR, message
    assert re.search(
        r"\(INTERNAL\): the library does not export ovrtx_get_version, so it does not implement the OVRTX C ABI$",
        message,
    ), message


def test_a_library_without_ovrtx_get_version_is_named_and_stays_loaded() -> None:
    """Say that a library without ``ovrtx_get_version`` does not implement the OVRTX C ABI, and keep it loaded.

    It may be no renderer at all, so nothing shows that its initializers left nothing that needs its code.
    """
    library = _stand_in_renderer("NO_VERSION")
    with pytest.raises(StatusError) as refused:
        make_render_provider(library)
    message = str(refused.value)
    assert refused.value.code == StatusCode.INTERNAL_ERROR, message
    assert re.search(
        r"\(INTERNAL\): the library does not export ovrtx_get_version, so it does not implement the OVRTX C ABI$",
        message,
    ), message
    assert _is_loaded(library)


@pytest.mark.parametrize(("stand_in", "major_offset", "minor_offset"), [("OTHER_MINOR", 0, 1), ("OTHER_MAJOR", 1, 0)])
def test_a_renderer_of_another_ovrtx_version_is_named_and_unloaded_on_linux(
    stand_in: str, major_offset: int, minor_offset: int
) -> None:
    """Name the OVRTX versions of a refused library and of the provider, and unload the library on Linux.

    ovsensors refuses the library at its ABI check, before it creates a renderer, so nothing that needs the library's
    code at process exit has started. Other platforms keep it loaded, since unloading there is unverified.

    Args:
        stand_in: Name of the stand-in library.
        major_offset: How far the stand-in's major version is from the provider's.
        minor_offset: How far the stand-in's minor version is from the provider's.
    """
    library = _stand_in_renderer(stand_in)
    assert not _is_loaded(library)
    with pytest.raises(StatusError) as refused:
        make_render_provider(library)
    message = str(refused.value)
    assert refused.value.code == StatusCode.INTERNAL_ERROR, message
    match = re.search(
        r"\(INTERNAL\): the library implements OVRTX (\d+)\.(\d+)\.0, and the provider requires OVRTX (\d+)\.(\d+)$",
        message,
    )
    assert match, message
    implemented = (int(match[1]), int(match[2]))
    required = (int(match[3]), int(match[4]))
    assert implemented == (required[0] + major_offset, required[1] + minor_offset), message
    assert _is_loaded(library) != RELEASES_LIBRARIES_OF_ANOTHER_VERSION


def test_a_renderer_without_an_entry_point_reports_no_error_and_stays_loaded() -> None:
    """Say that a library of the right version may lack an entry point when it reports no error, and keep it loaded.

    ovsensors refuses it before it creates a renderer, but that refusal looks the same as a renderer that failed to
    start, which may have started the OVRTX runtime.
    """
    library = _stand_in_renderer("NO_WAIT_OP")
    with pytest.raises(StatusError) as refused:
        make_render_provider(library)
    message = str(refused.value)
    assert refused.value.code == StatusCode.INTERNAL_ERROR, message
    assert re.search(
        r"\(INTERNAL\): the library implements OVRTX \d+\.\d+\.0 and reports no error, so it may lack an OVRTX entry "
        r"point that the provider requires$",
        message,
    ), message
    assert _is_loaded(library)


def test_a_renderer_that_fails_to_start_reports_its_error_and_stays_loaded() -> None:
    """Report the last error of a renderer that fails to start, and keep its library loaded for its exit handlers."""
    library = _stand_in_renderer("FAILS_TO_START")
    with pytest.raises(StatusError) as refused:
        make_render_provider(library)
    message = str(refused.value)
    assert refused.value.code == StatusCode.INTERNAL_ERROR, message
    assert re.search(
        r"\(INTERNAL\): the library implements OVRTX \d+\.\d+\.0; its renderer reports: "
        r"the stand-in renderer refuses to start$",
        message,
    ), message
    assert _is_loaded(library)


def test_an_earlier_renderer_error_is_not_reported_as_the_cause() -> None:
    """Report an error that the creation left unchanged as possibly an earlier call's, not as the creation's cause.

    The stand-in leaves the last error in place when it reports its version, as OVRTX 0.7 does, and lacks an entry
    point, so the provider refuses it without calling it again.
    """
    library = _stand_in_renderer("KEEPS_ERRORS_NO_WAIT_OP")
    _fail_an_earlier_call(library)
    with pytest.raises(StatusError) as refused:
        make_render_provider(library)
    message = str(refused.value)
    assert refused.value.code == StatusCode.INTERNAL_ERROR, message
    assert "its renderer reports" not in message, message
    assert re.search(
        r"\(INTERNAL\): the library implements OVRTX \d+\.\d+\.0 and reports no new error, so it may lack an OVRTX "
        r"entry point that the provider requires, or its renderer failed again as an earlier OVRTX call on this thread "
        r"did: the stand-in renderer implements nothing else$",
        message,
    ), message


def test_a_renderer_that_fails_after_an_earlier_error_reports_its_own() -> None:
    """Report the error of a renderer that fails to start, not the earlier error its library still held."""
    library = _stand_in_renderer("KEEPS_ERRORS_FAILS_TO_START")
    _fail_an_earlier_call(library)
    with pytest.raises(StatusError) as refused:
        make_render_provider(library)
    message = str(refused.value)
    assert refused.value.code == StatusCode.INTERNAL_ERROR, message
    assert re.search(
        r"\(INTERNAL\): the library implements OVRTX \d+\.\d+\.0; its renderer reports: "
        r"the stand-in renderer refuses to start$",
        message,
    ), message


def test_the_deadline_is_positive() -> None:
    """Refuse a deadline that is not positive, before any provider is needed, and take a longer one."""
    stage = make_usd_context(Backend.OVSTAGE)

    def make(deadline: float, providers: dict[str, object]) -> object:
        return make_participant(
            context=stage, rate=RationalRate(30, 1), name="test.cameras", providers=providers, deadline=deadline
        )

    for deadline in (0.0, -1.0):
        with pytest.raises(StatusError) as refused:
            make(deadline, {})
        assert refused.value.code == StatusCode.INVALID_ARGUMENT
    # A longer deadline, for a rarely rendering participant, is taken.
    assert make(60.0, {"lite.gl": make_render_provider(_library("lite.gl"))})


def test_rendered_and_physics_sensors_share_a_participant() -> None:
    """Serve rendered and physics sensors with one participant, each with its own provider, and publish both."""
    physics_sensor = pytest.importorskip("isaacsim.sensors.physics.sensor")
    pytest.importorskip("isaacsim.physics_engines.physx")
    from isaacsim.client.prims.physics import ColliderBody, RigidBody
    from isaacsim.client.prims.physics_scenes import PhysicsScene
    from isaacsim.client.prims.sensors.physics import ImuSensor
    from isaacsim.client.prims.sensors.rendered import CameraSensor
    from isaacsim.client.prims.shapes import Cube
    from isaacsim.client.stage import Stage
    from isaacsim.context.local import make_local_context
    from isaacsim.physics.manager import PhysicsManager, make_physics

    manager = PhysicsManager.get_instance()
    previous = [name for name, active in manager.get_registered_physics_engines() if active]
    assert manager.switch_physics_engine("physx")
    physics = make_physics()
    context = make_local_context()
    try:
        context.create()
        Stage(context).define_prim("/World")
        Cube.define(context, ["/World/Cube"], sizes=1.0).set_local_poses(translations=[[0.0, 0.0, 10.0]])
        PhysicsScene.define(context, "/World/PhysicsScene").set_gravities([0.0, 0.0, -9.81])
        ColliderBody.apply(context, ["/World/Cube"])
        RigidBody.apply(context, ["/World/Cube"], masses=[[1.0]])
        imu = ImuSensor.define(context, ["/World/Cube/Imu"])
        imu.set_frame_rates(RationalRate(10))
        imu_product = imu.get_render_products().paths[0]
        camera = CameraSensor.define(
            context, "/World/Camera", product_paths=["/Render/Camera"], outputs=["LdrColor"], provider="lite.gl"
        )
        camera.set_frame_rates(RationalRate(10))
        camera.get_render_products().set_resolutions([64, 48])
        context.finalize()
        participant = make_participant(
            context=context,
            rate=RationalRate(10, 1),
            name="test.mixed",
            providers={
                physics_sensor.PROVIDER_TOKEN: physics_sensor.make_physics_provider(context, "test.mixed"),
                "lite.gl": make_render_provider(_library("lite.gl")),
            },
        )
        with _simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", physics, position=1)
            simulation.attach_participant("sensors", participant, position=2)
            for _ in range(2):
                simulation.step(STEP_NS)
            force, color = read_output_frames(
                context,
                [f"{imu_product}/SpecificForce", "/Render/Camera/LdrColor"],
                time=simulation.current_time,
            ).frames
            assert force.valid and color.valid, (force.status, color.status)
            assert force.end_time == color.end_time == 2 * STEP_NS
            # The falling cube carries the IMU, so it measures no specific force; the camera's image is its resolution.
            assert np.all(np.abs(force.field().numpy().reshape(-1)) < 0.1), force.field().numpy()
            assert color.field().numpy().shape == (48, 64, 4)
            simulation.stop()
    finally:
        physics.close()
        if context.stage_id != -1:
            context.close()
        # Leave the engine selection as the test found it, for the tests after it in this process.
        if len(previous) == 1 and previous != ["physx"]:
            manager.switch_physics_engine(previous[0])


def test_a_sensor_participant_and_a_viewport_renderer_share_a_product() -> None:
    """Publish one product from an OpenGL sensor participant and a Vulkan viewport renderer side by side.

    The two write different attributes: the sensor participant its sensor frame and output, the renderer participant
    its own frame attribute. The renderer adds and enables the product while it runs. A library attaches one renderer
    to a stage at a time, as OVRTX does, so the viewport renderer is of another library.
    """
    manager = pytest.importorskip("isaacsim.rendering.manager")
    frames = pytest.importorskip("isaacsim.common.frames")
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_scene(["LdrColor"]))
    try:
        sensors = _participant(stage, ["/Product"], "lite.gl", RationalRate(30, 1), "test.cameras")
        config = manager.RendererConfig()
        config.render_products = []
        config.rate = RationalRate(30, 1)
        config.provider_config = pytest.importorskip("isaacsim.rendering.lite.vk").VkConfig()
        renderer = manager.make_renderer(config)
        with _simulation(stage.stage_id) as simulation, _reader(stage) as reader:
            simulation.create()
            simulation.attach_participant("cameras", sensors, position=1)
            simulation.attach_participant("viewport", renderer, position=2)
            simulation.step(STEP_NS)
            # A product added at run time starts disabled; it renders from the next step once enabled.
            renderer.add_product("/Product")
            renderer.set_product_enabled("/Product", True)
            for _ in range(2):
                simulation.step(STEP_NS)
            frame = read_output_frames(reader, ["/LdrColor"], time=simulation.current_time).frames[0]
            assert frame.valid, frame.status
            published = reader.read("/LdrColor", frames.frame_attribute("/Product"), time=simulation.current_time)
            assert frames.decode_frame_metadata(published[0]).output_ordinal > 0
    finally:
        stage.close()


# A red cube that a participant moves, under a light, seen by a plain camera that renderer participants render and by a
# sensor camera.
MIXED_SCENE = SIMULATION_STAGE_HEADER + """def Cube "Cube" {
 double size = 1
 color3f[] primvars:displayColor = [(1, 0, 0)]
}
def DistantLight "Light" {
 float inputs:intensity = 3000
}
def Camera "Camera" {
 double3 xformOp:translate = (0, 0, 8)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Camera "SensorCamera" (
 prepend apiSchemas = ["OmniSensorGenericCameraCoreAPI"]
) {
 double3 xformOp:translate = (0, 0, 8)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderVar "OpenGLColor" {
 string sourceName = "LdrColor"
}
def RenderVar "VulkanColor" {
 string sourceName = "LdrColor"
}
def RenderVar "SensorColor" {
 string sourceName = "LdrColor"
}
def RenderProduct "OpenGLProduct" {
 rel camera = </Camera>
 rel orderedVars = [</OpenGLColor>]
 int2 resolution = (64, 48)
}
def RenderProduct "VulkanProduct" {
 rel camera = </Camera>
 rel orderedVars = [</VulkanColor>]
 int2 resolution = (64, 48)
}
def RenderProduct "SensorProduct" {
 rel camera = </SensorCamera>
 rel orderedVars = [</SensorColor>]
 int2 resolution = (64, 48)
}
"""


def _color_pixels(image: np.ndarray, channel: int) -> np.ndarray:
    """Mask the lit pixels of an image whose color is mostly one channel.

    Args:
        image: Color image, with its color channels in the last axis.
        channel: Index of the dominant channel: 0 for red, 2 for blue.

    Returns:
        Whether each pixel is of that color.
    """
    pixels = image[..., :3].astype(int)
    others = np.delete(pixels, channel, axis=-1).max(axis=-1)
    return (pixels[..., channel] > 50) & (pixels[..., channel] > 2 * others)


@pytest.mark.parametrize("backend", ["lite.gl", "lite.vk"])
def test_a_rasterizer_attaches_one_renderer_to_a_stage(backend: str) -> None:
    """Reject a rendered sensor of a library whose renderer participant already renders the stage.

    Args:
        backend: Renderer library of both.
    """
    manager = pytest.importorskip("isaacsim.rendering.manager")
    registration = pytest.importorskip("isaacsim.rendering.registration")
    library = _library(backend)
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(MIXED_SCENE)
    try:
        sensors = _participant(stage, ["/SensorProduct"], backend, RationalRate(20, 1), "test.cameras")
        config = manager.RendererConfig()
        config.render_products = ["/OpenGLProduct"]
        config.provider_config = registration.ProviderConfig(library)
        config.cpu_readback = True
        config.gpu_presentation = False
        with _simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("renderer", manager.make_renderer(config), position=1)
            simulation.attach_participant("cameras", sensors, position=2)
            with pytest.raises(StatusError, match="already attached to another"):
                simulation.step(STEP_NS)
    finally:
        stage.close()


def test_renderer_participants_and_a_sensor_render_one_stage_at_their_own_rates() -> None:
    """Render a stage that a participant edits with OpenGL at 60 Hz, Vulkan at 30 Hz and an OVRTX sensor at 20 Hz.

    Each renderer participant's last frame matches a new renderer of its library, and the sensor's last frame shows the
    edits. A library attaches one renderer to a stage at a time, so the sensor is of a third library.
    """
    manager = pytest.importorskip("isaacsim.rendering.manager")
    registration = pytest.importorskip("isaacsim.rendering.registration")
    frames = pytest.importorskip("isaacsim.common.frames")
    settings = {
        "OpenGL": (pytest.importorskip("isaacsim.rendering.lite.gl").GlConfig(), 60),
        "Vulkan": (pytest.importorskip("isaacsim.rendering.lite.vk").VkConfig(), 30),
    }
    from isaacsim.common.interfaces import ISimulationView
    from isaacsim.simulation import PythonParticipant

    edits = 0

    def edit(view: ISimulationView) -> Iterator[None]:
        """Move the cube a little at each activation, recolor it once, and clone it, then stop editing.

        Args:
            view: Current simulation activation.
        """
        nonlocal edits
        while True:
            if edits < 12:
                edits += 1
                moved = np.eye(4)
                moved[3, :2] = (0.1 * edits, -0.05 * edits)
                view.write("/Cube", "omni:xform", moved.reshape(1, 4, 4))
                if edits == 4:
                    view.write("/Cube", "primvars:displayColor", np.array([[0.0, 0.0, 1.0]], dtype=np.float32))
                elif edits == 7:
                    view.clone_prim("/Cube", ["/Clone"])
                elif edits == 10:
                    clone = np.eye(4)
                    clone[3, :2] = (-1.5, 1.0)
                    view.write("/Clone", "omni:xform", clone.reshape(1, 4, 4))
            yield

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(MIXED_SCENE)
    try:
        sensors = _participant(stage, ["/SensorProduct"], "full.rtx", RationalRate(20, 1), "test.cameras")
        with _simulation(stage.stage_id) as simulation, _reader(stage) as reader:
            simulation.create()
            simulation.attach_participant("edits", PythonParticipant(edit), position=1)
            for position, (name, (provider_config, hertz)) in enumerate(settings.items(), start=2):
                config = manager.RendererConfig()
                config.render_products = [f"/{name}Product"]
                config.rate = RationalRate(hertz, 1)
                config.provider_config = provider_config
                config.cpu_readback = True
                config.gpu_presentation = False
                simulation.attach_participant(name, manager.make_renderer(config), position=position)
            simulation.attach_participant("cameras", sensors, position=len(settings) + 2)
            published: dict[str, set[int]] = {name: set() for name in settings}
            # One second: the edits end after a fifth of it, so every renderer renders their result several times.
            for _ in range(60):
                simulation.step(1_000_000_000 // 60)
                for name in settings:
                    try:
                        metadata = stage.read(f"/{name}Color", frames.frame_attribute(f"/{name}Product"))[0]
                    except StatusError as error:
                        # No publication yet.
                        if error.code == StatusCode.INVALID_ARGUMENT and "absent" in error.details:
                            continue
                        raise
                    published[name].add(frames.decode_frame_metadata(metadata).output_ordinal)
            last = {
                name: stage.read(f"/{name}Color", frames.frame_attribute(f"/{name}Product"))[1].numpy()[0].copy()
                for name in settings
            }
            sensor = read_output_frames(reader, ["/SensorColor"], time=simulation.current_time).frames[0]
            assert sensor.valid, sensor.status
            sensor_image = sensor.field().numpy()
            simulation.stop()
        assert edits == 12
        # Each renderer rendered at its own rate: Vulkan about half as many frames as OpenGL.
        assert 40 <= len(published["OpenGL"]) <= 61 and 20 <= len(published["Vulkan"]) <= 31, published
        # The participants rendered with their libraries' own settings types, so the generic configuration gives each
        # reference a new renderer rather than the participant's closed one.
        for name, (provider_config, _) in settings.items():
            config = manager.RendererConfig()
            config.render_products = [f"/{name}Product"]
            config.provider_config = registration.ProviderConfig(provider_config.library)
            with manager.StageRenderer(stage.stage_id, config) as reference:
                reference.render()
                expected = stage.read(f"/{name}Color", frames.frame_attribute(f"/{name}Product"))[1].numpy()[0]
                np.testing.assert_allclose(
                    last[name].astype(np.float64), expected.astype(np.float64), atol=1.0, err_msg=name
                )
        # The sensor's last frame shows the edits: no red cube is left, and the blue cube right of the camera and its
        # clone left of it both show.
        assert sensor_image.shape == (48, 64, 4)
        blue = _color_pixels(sensor_image, 2)
        assert not _color_pixels(sensor_image, 0).any()
        assert blue[:, :32].any() and blue[:, 32:].any(), blue.sum(axis=0)
    finally:
        stage.close()


# A body that falls onto a ground slab beside a red cube, under a light, seen from above by a sensor camera.
FALLING_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "PhysicsScene" {}
def Cube "Ground" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
 double size = 1
 double3 xformOp:translate = (0, 0, -0.1)
 double3 xformOp:scale = (30, 30, 0.2)
 uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
}
def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]) {
 double size = 0.5
 float physics:mass = 1
 double3 xformOp:translate = (-1, 0, 4)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Cube "Cube" {
 double size = 1
 double3 xformOp:translate = (1, 0, 0.5)
 uniform token[] xformOpOrder = ["xformOp:translate"]
 color3f[] primvars:displayColor = [(1, 0, 0)]
}
def DistantLight "Light" {
 float inputs:intensity = 3000
}
def Camera "SensorCamera" (
 prepend apiSchemas = ["OmniSensorGenericCameraCoreAPI"]
) {
 double3 xformOp:translate = (0, 0, 12)
 uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderVar "SensorColor" {
 string sourceName = "LdrColor"
}
def RenderProduct "SensorProduct" {
 rel camera = </SensorCamera>
 rel orderedVars = [</SensorColor>]
 int2 resolution = (64, 48)
}
"""


@pytest.mark.parametrize("mover", ["physics", "python"])
@pytest.mark.parametrize("backend", ["lite.gl", "lite.vk"])
def test_rasterizer_sensors_read_the_complete_stage_only_for_frames_that_hold_an_edit(
    backend: str, mover: str, monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str]
) -> None:
    """Render a stage that one participant moves with a sensor that reads only the changes of frames without an edit.

    The sensor renders every step, after the mover. Once the run started, frames whose only changes are the moves,
    the falling body's poses that physics publishes or the cube's transforms that a Python participant writes, read
    only their changes. A recolor written through a context between steps and a clone that the Python participant
    makes may make the frames that hold them read the complete stage; the moves after them again read only their
    changes. The last frame shows the edits and matches a new renderer's. With one mover each window stays within the
    change history OVStage retains; behind more sealing participants a frame may read the complete stage.

    Args:
        backend: Renderer library of the sensor.
        mover: ``"physics"`` for PhysX, ``"python"`` for a Python participant.
        monkeypatch: Enables the provider core's scene-update diagnostics.
        capfd: Captures the diagnostics.
    """
    manager = pytest.importorskip("isaacsim.rendering.manager")
    registration = pytest.importorskip("isaacsim.rendering.registration")
    frames = pytest.importorskip("isaacsim.common.frames")
    from isaacsim.common.interfaces import ISimulationView
    from isaacsim.simulation import PythonParticipant

    library = _library(backend)
    rate = RationalRate(30, 1)
    clones: list[str] = []

    def move(view: ISimulationView) -> Iterator[None]:
        """Move the cube a little further at each activation, and clone it when the test asks.

        Args:
            view: Current simulation activation.
        """
        activations = 0
        while True:
            activations += 1
            moved = np.eye(4)
            moved[3, :3] = (1.0 + 0.02 * activations, 0.0, 0.5)
            view.write("/Cube", "omni:xform", moved.reshape(1, 4, 4))
            if clones:
                view.clone_prim("/Cube", [clones.pop()])
            yield

    if mover == "physics":
        pytest.importorskip("isaacsim.physics_engines.physx")
        from isaacsim.physics.manager import PhysicsConfig, make_physics

        physics_config = PhysicsConfig()
        physics_config.engine = "physx"
        physics_config.rate = rate
        moving = make_physics(physics_config)
    else:
        moving = PythonParticipant(move, rate=rate)
    monkeypatch.setenv("OVR_PROFILE_NATIVE_PHASES", "1")
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(FALLING_SCENE)
    try:
        sensors = _participant(stage, ["/SensorProduct"], backend, rate, "test.cameras")
        selection = ["/SensorColor"]
        frame_ids: list[int] = []

        def run(steps: int) -> int:
            """Step the simulation, record the sensor's frames, and count the complete reads of the steps.

            Args:
                steps: Number of steps.

            Returns:
                The complete reads that the provider core reported during the steps.
            """
            for _ in range(steps):
                simulation.step(1_000_000_000 // 30)
                frame = read_output_frames(reader, selection, time=simulation.current_time).frames[0]
                assert frame.valid, frame.status
                frame_ids.append(frame.frame_id)
            # Every complete read, also one whose snapshot diff renders as a delta.
            return len(re.findall(r"^OVRSCENEACQUIRE ordinal=\d+$", capfd.readouterr().err, re.MULTILINE))

        capfd.readouterr()
        with _simulation(stage.stage_id) as simulation, _reader(stage) as reader:
            simulation.create()
            simulation.attach_participant("mover", moving, position=1)
            simulation.attach_participant("cameras", sensors, position=2)
            # The first frames read the stage, and so may the first after the mover gives its prim a value.
            assert run(4) >= 1
            assert run(10) == 0
            reader.write(["/Cube"], "primvars:displayColor", np.array([[0.0, 0.0, 1.0]], dtype=np.float32))
            run(1)
            assert run(10) == 0, "after the recolor"
            if mover == "python":
                clones.append("/Clone")
                run(1)
                assert run(10) == 0, "after the clone"
            frame = read_output_frames(reader, selection, time=simulation.current_time).frames[0]
            image = frame.field().numpy()[..., :3].copy()
            simulation.stop()
        # The sensor published a new frame at every step after the first.
        assert frame_ids[1:] == list(range(frame_ids[1], frame_ids[1] + len(frame_ids) - 1)), frame_ids
        # The sensor renders with its library directly rather than through the manager, so the reference is a new
        # renderer.
        config = manager.RendererConfig()
        config.render_products = ["/SensorProduct"]
        config.provider_config = registration.ProviderConfig(library)
        with manager.StageRenderer(stage.stage_id, config) as reference:
            reference.render()
            expected = stage.read("/SensorColor", frames.frame_attribute("/SensorProduct"))[1].numpy()[0][..., :3]
        assert _color_pixels(image, 2).any() and not _color_pixels(image, 0).any()
        np.testing.assert_allclose(image.astype(np.float64), expected.astype(np.float64), atol=1.0)
    finally:
        if mover == "physics":
            moving.close()
        stage.close()


def _cameras_scene(products: dict[str, str], shared_var: bool = False, tokens: dict[str, str] | None = None) -> str:
    """Author a cube and one RenderProduct per entry, each over a camera prim, with its own color RenderVar.

    Args:
        products: Camera prim name of each product name; two products may name one camera.
        shared_var: Whether every product selects one shared color RenderVar instead of its own.
        tokens: The ``isaac:sensor:provider`` token of each product that names one, to route it to that provider.

    Returns:
        The USDA text of the scene.
    """
    cameras = "".join(
        f'def Camera "{camera}" (\n prepend apiSchemas = ["OmniSensorGenericCameraCoreAPI"]\n) {{\n'
        f' double3 xformOp:translate = (0, 0, 5)\n uniform token[] xformOpOrder = ["xformOp:translate"]\n}}\n'
        for camera in sorted(set(products.values()))
    )
    variables = (
        'def RenderVar "Shared" {\n string sourceName = "LdrColor"\n}\n'
        if shared_var
        else "".join(
            f'def RenderVar "{product}Color" {{\n string sourceName = "LdrColor"\n}}\n' for product in products
        )
    )
    tokens = tokens or {}
    renders = "".join(
        f'def RenderProduct "{product}" {{\n rel camera = </{camera}>\n'
        + (f' uniform token isaac:sensor:provider = "{tokens[product]}"\n' if product in tokens else "")
        + f" rel orderedVars = [</{'Shared' if shared_var else product + 'Color'}>]\n int2 resolution = (64, 48)\n}}\n"
        for product, camera in products.items()
    )
    light = 'def DistantLight "Light" {\n float inputs:intensity = 3000\n}\n'
    return SIMULATION_STAGE_HEADER + f'def Cube "Cube" {{\n double size = 1\n}}\n{light}{cameras}{variables}{renders}'


def test_three_renderers_render_their_cameras_in_one_participant() -> None:
    """Render one camera each with OVRTX, OpenGL and Vulkan, through three providers of one participant."""
    libraries = {backend: _library(backend) for backend in ("full.rtx", "lite.gl", "lite.vk")}
    products = {"RtxProduct": "RtxCamera", "OpenGLProduct": "OpenGLCamera", "VulkanProduct": "VulkanCamera"}
    tokens = {"RtxProduct": "full.rtx", "OpenGLProduct": "lite.gl", "VulkanProduct": "lite.vk"}
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_cameras_scene(products, tokens=tokens))
    try:
        participant = make_participant(
            context=stage,
            rate=RationalRate(30, 1),
            name="test.cameras",
            providers={backend: make_render_provider(library) for backend, library in libraries.items()},
        )
        with _simulation(stage.stage_id) as simulation, _reader(stage) as reader:
            simulation.create()
            simulation.attach_participant("cameras", participant, position=1)
            for _ in range(3):
                simulation.step(STEP_NS)
                frames = read_output_frames(
                    reader,
                    [f"/{product}Color" for product in products],
                    time=simulation.current_time,
                ).frames
                images = []
                for product, frame in zip(products, frames, strict=True):
                    assert frame.valid, (product, frame.status)
                    images.append(frame.field().numpy())
                # One cube in front of three identical cameras: each renderer draws it at the center.
                for product, image in zip(products, images, strict=True):
                    assert image.shape == (48, 64, 4), product
                    center, corner = image[24, 32, :3].astype(int), image[0, 0, :3].astype(int)
                    assert np.abs(center - corner).sum() > 30, (product, center, corner)
    finally:
        stage.close()


def test_two_products_over_one_camera_render_with_two_renderers() -> None:
    """Render one camera prim with OpenGL and Vulkan through two products, each with its own RenderVar."""
    products = {"OpenGLProduct": "Camera", "VulkanProduct": "Camera"}
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_cameras_scene(products, tokens={"OpenGLProduct": "lite.gl", "VulkanProduct": "lite.vk"}))
    try:
        renderers = {"lite.gl": _library("lite.gl"), "lite.vk": _library("lite.vk")}
        with _attach(stage, renderers) as simulation, _reader(stage) as reader:
            opengl, lite = read_output_frames(
                reader,
                [
                    "/OpenGLProductColor",
                    "/VulkanProductColor",
                ],
                time=simulation.current_time,
            ).frames
            assert opengl.valid and lite.valid
    finally:
        stage.close()


def test_products_that_cannot_be_routed_or_are_not_enabled_are_ignored() -> None:
    """Ignore a product without a token, and a disabled one, and render the routed one."""
    products = {"Ambiguous": "Camera", "Disabled": "Camera", "Routed": "Camera"}
    scene = _cameras_scene(products, tokens={"Routed": "lite.gl", "Disabled": "lite.gl"}).replace(
        'def RenderProduct "Disabled" {\n', 'def RenderProduct "Disabled" {\n bool isaac:sensor:enabled = false\n'
    )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        renderers = {"lite.gl": _library("lite.gl"), "lite.vk": _library("lite.vk")}
        with _attach(stage, renderers) as simulation, _reader(stage) as reader:
            simulation.step(STEP_NS)
            ambiguous, disabled, routed = read_output_frames(
                reader,
                [f"/{product}Color" for product in products],
                time=simulation.current_time,
            ).frames
            assert routed.valid, routed.status
            assert not ambiguous.valid and not disabled.valid
    finally:
        stage.close()


def test_a_product_that_selects_a_served_render_var_is_not_served() -> None:
    """Serve one of two products that select one RenderVar, whose attributes would hold the frames of both."""
    products = {"FirstProduct": "Camera", "SecondProduct": "Camera"}
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(
        _cameras_scene(products, shared_var=True, tokens={"FirstProduct": "lite.gl", "SecondProduct": "lite.gl"})
    )
    try:
        # The participant serves the first product it finds, and logs the second once instead of failing the run.
        with _attach(stage, {"lite.gl": _library("lite.gl")}) as simulation, _reader(stage) as reader:
            simulation.step(STEP_NS)
            shared = read_output_frames(reader, ["/Shared"], time=simulation.current_time).frames[0]
            assert shared.valid, shared.status
    finally:
        stage.close()


def _attach(stage: UsdContext, renderers: dict[str, str]) -> orchestration.Simulation:
    """Step a simulation of ``stage`` once with a sensor participant that renders the products of the stage.

    Args:
        stage: Stage to simulate.
        renderers: Renderer library of each provider token.

    Returns:
        The simulation, still open.
    """
    participant = make_participant(
        context=stage,
        rate=RationalRate(30, 1),
        name="test.cameras",
        providers={token: make_render_provider(library) for token, library in renderers.items()},
    )
    simulation = _simulation(stage.stage_id)
    simulation.create()
    simulation.attach_participant("cameras", participant, position=1)
    try:
        simulation.step(STEP_NS)
    except BaseException:
        simulation.close()
        raise
    return simulation


@pytest.mark.parametrize("backend", ["lite.gl", "full.rtx"])
def test_a_long_step_publishes_the_newest_frame_the_renderer_returns(backend: str) -> None:
    """Publish the newest frame the renderer returns when a step spans several camera periods.

    The camera's rate is 30 Hz and the participant steps every quarter second over the whole interval. Each library
    renders the camera at its rate, the seven or eight frames due in each step, as OVRTX does, and the participant
    publishes the last thirtieth of a second at or before the step's end.

    Args:
        backend: Renderer library to render with.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_scene(["LdrColor"]))
    try:
        participant = _participant(stage, ["/Product"], backend, RationalRate(4, 1), "test.cameras")
        with _simulation(stage.stage_id) as simulation, _reader(stage) as reader:
            simulation.create()
            simulation.attach_participant("cameras", participant, position=1)
            for step, (end, newest) in enumerate([(0.25, 7 / 30), (0.5, 15 / 30), (0.75, 22 / 30)]):
                simulation.step(250_000_000)
                frame = read_output_frames(reader, ["/LdrColor"], time=simulation.current_time).frames[0]
                assert frame.valid, (step, frame.status)
                assert frame.frame_id == step
                assert frame.end_time == pytest.approx(newest * 1e9, abs=1), (step, end, frame.end_time)
                # Camera frames have no duration.
                assert frame.start_time == frame.end_time, (step, frame.start_time)
    finally:
        stage.close()


# Lidar and radar, 1 m above the origin and facing +X (rotateXYZ (90, 0, -90)), with a unit cube whose near face is
# 2.5 m ahead and spans their height, on a 20 m ground plane.
FACING_X = [0.5, 0.5, -0.5, -0.5]
LIDAR_CHANNELS = ["Coordinates", "Counts", "Intensity", "Flags", "TimeOffsetNs"]
RADAR_CHANNELS = ["Coordinates", "Counts", "Flags", "RCS", "RadialVelocityMs"]


def _point_cloud_frames(backend: str, rate: int = 10) -> tuple:
    """Render the 10 Hz lidar and radar for three steps of the participant, and read their point clouds.

    Args:
        backend: Renderer library to render with.
        rate: Activation rate of the participant, in hertz. Below 10 Hz, each step spans several frames of the sensors.

    Returns:
        The lidar's and the radar's frames.
    """
    from isaacsim.client.prims.composites import GroundPlane
    from isaacsim.client.prims.sensors.rendered import LidarSensor, RadarSensor
    from isaacsim.client.prims.shapes import Cube
    from isaacsim.client.stage import Stage
    from isaacsim.context.local import make_local_context

    context = make_local_context()
    context.create()
    try:
        Stage(context).define_prim("/World")
        GroundPlane.define(context, "/World/Ground", sizes=20.0)
        Cube.define(context, "/World/Cube", sizes=1.0).set_local_poses(translations=[3.0, 0.0, 1.0])
        # OVRTX maps the point cloud of the Core lidar model; see the design notes for the Wpm model.
        lidar = LidarSensor.define(
            context,
            "/World/Lidar",
            model_schema="OmniSensorGenericLidarCoreAPI",
            outputs=["PointCloud"],
            output_channels={"PointCloud": LIDAR_CHANNELS},
        )
        lidar.set_local_poses(translations=np.array([[0.0, 0.0, 1.0]]), orientations=np.array([FACING_X]))
        lidar.set_frame_rates(RationalRate(10))
        lidar.set_configuration("omni:sensor:Core:elementsCoordsType", "CARTESIAN")
        lidar.set_configuration("omni:sensor:Core:includeInvalidPoints", False)
        radar = RadarSensor.define(
            context, "/World/Radar", outputs=["PointCloud"], output_channels={"PointCloud": RADAR_CHANNELS}
        )
        radar.set_local_poses(translations=np.array([[0.0, 0.0, 1.0]]), orientations=np.array([FACING_X]))
        radar.set_frame_rates(RationalRate(10))
        products = [lidar.get_render_products().paths[0], radar.get_render_products().paths[0]]
        variables = [lidar.get_render_vars("PointCloud").paths[0], radar.get_render_vars("PointCloud").paths[0]]
        context.finalize()
        participant = _participant(context, products, backend, RationalRate(rate, 1), "test.point_clouds")
        with _simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("sensors", participant, position=1)
            for _ in range(3):
                simulation.step(1_000_000_000 // rate)
            lidar_frame = read_output_frames(
                context, [variables[0]], LIDAR_CHANNELS, time=simulation.current_time
            ).frames[0]
            radar_frame = read_output_frames(
                context, [variables[1]], RADAR_CHANNELS, time=simulation.current_time
            ).frames[0]
            return lidar_frame, radar_frame
    finally:
        context.close()


def _point_cloud_summary(backend: str, rate: int = 10) -> dict:
    """Measure the lidar's and the radar's point clouds.

    Args:
        backend: Renderer library to render with.
        rate: Activation rate of the participant, in hertz.

    Returns:
        What the tests check.
    """
    lidar, radar = _point_cloud_frames(backend, rate)
    summary: dict = {"lidar_status": lidar.status.name, "radar_status": radar.status.name}
    if lidar.valid:
        # Every channel is published at the output's capacity; the first Counts[0] points are the delivered ones.
        count = int(lidar.field("Counts").numpy().reshape(-1)[0])
        capacity_coordinates = lidar.field("Coordinates").numpy()
        coordinates = capacity_coordinates[:, :count]
        distance = np.linalg.norm(coordinates, axis=0)
        on_face = (distance > 2.45) & (distance < 2.75)
        intensity = lidar.field("Intensity").numpy()[:count]
        offsets = lidar.field("TimeOffsetNs").numpy()[:count]
        summary.update(
            lidar_fields_present=all(field.status == OutputFieldStatus.PRESENT for field in lidar.fields),
            coordinates_shape=list(capacity_coordinates.shape),
            coordinates_dtype=str(capacity_coordinates.dtype),
            channel_shapes={
                name: list(lidar.field(name).numpy().shape) for name in ("Intensity", "Flags", "TimeOffsetNs")
            },
            count=count,
            nearest=float(distance.min()),
            farthest=float(distance.max()),
            on_face=int(on_face.sum()),
            on_face_ahead=bool(np.allclose(coordinates[0, on_face], 2.5, atol=0.1)),
            intensity_ok=bool(np.all(np.isfinite(intensity)) and np.all(intensity >= 0) and intensity.max() > 0),
            offset_min=int(offsets.min()),
            offset_max=int(offsets.max()),
        )
    if radar.valid:
        radar_count = int(radar.field("Counts").numpy().reshape(-1)[0])
        detections = radar.field("Coordinates").numpy()
        summary.update(
            radar_count=radar_count,
            radar_shape=list(detections.shape),
            radar_ranges=detections[2, :radar_count].tolist(),
            radar_channels_match=radar.field("RCS").numpy().shape == radar.field("Flags").numpy().shape,
        )
    return summary


def test_ovrtx_lidar_and_radar_publish_their_point_clouds_after_other_renderers_close() -> None:
    """Publish OVRTX lidar and radar point clouds, which see the cube and the ground, after OpenGL and Vulkan rendered.

    The OpenGL and Vulkan participants render and close their renderers first, in this process that has already
    started and closed OVRTX participants. Every participant closes its renderer. A radar authored against a schema that
    the OVRTX runtime does not match disables OVRTX's whole sensor pass, so the lidar and the radar both stay valid only
    with matching schemas, whichever renderer registered its schemas first.

    One OVRTX render proves both the point clouds and that OVRTX renders them again after the other renderers closed:
    each OVRTX renderer start compiles its shaders, which takes minutes on a cold machine, so the test starts one.
    """
    for backend in ("lite.gl", "lite.vk"):
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string(_scene(["LdrColor"]))
        try:
            with _run(stage, backend) as simulation, _reader(stage) as reader:
                frame = read_output_frames(reader, ["/LdrColor"], time=simulation.current_time).frames[0]
                assert frame.valid, backend
        finally:
            stage.close()
    summary = _point_cloud_summary("full.rtx")

    assert summary["lidar_status"] == "VALID", summary
    assert summary["lidar_fields_present"]
    count = summary["count"]
    # Every channel holds the output's capacity, component-first; its first Counts[0] points are delivered.
    rows, capacity = summary["coordinates_shape"]
    assert rows == 3 and count <= capacity and summary["coordinates_dtype"] == "float32", summary["coordinates_shape"]
    assert all(shape == [capacity] for shape in summary["channel_shapes"].values()), summary["channel_shapes"]
    assert count > 50_000, count
    # Nothing is nearer than the cube's face, and nothing farther than the ground plane's corners.
    assert summary["nearest"] == pytest.approx(2.5, abs=0.05)
    assert summary["farthest"] < 15.0
    # The cube's face fills a solid angle ahead: many returns 2.5 m away, straight ahead in Cartesian coordinates.
    assert summary["on_face"] > 5_000 and summary["on_face_ahead"], summary
    assert summary["intensity_ok"]
    # Returns spread over the 100 ms scan.
    assert summary["offset_min"] >= 0 and 90_000_000 < summary["offset_max"] <= 100_000_000

    assert summary["radar_status"] == "VALID", summary
    # Radar coordinates are (azimuth, elevation, range): the cube's face is the detection 2.5 m ahead.
    assert summary["radar_count"] >= 1 and summary["radar_shape"][0] == 3, summary
    assert summary["radar_count"] <= summary["radar_shape"][1], summary
    assert any(abs(value - 2.5) < 0.1 for value in summary["radar_ranges"]), summary["radar_ranges"]
    assert summary["radar_channels_match"]


def test_a_step_of_several_scans_publishes_the_newest_full_scan() -> None:
    """Publish a full lidar scan when the participant's step spans five scans.

    The participant steps every half second over 10 Hz sensors, so OVRTX renders five scans in each step and the
    participant publishes the newest. That scan covers its whole 100 ms: its time offsets span the period, as at a step
    of one scan.
    """
    summary = _point_cloud_summary("full.rtx", rate=2)
    assert summary["lidar_status"] == "VALID", summary
    assert summary["count"] > 50_000, summary["count"]
    assert summary["offset_min"] >= 0 and 90_000_000 < summary["offset_max"] <= 100_000_000, summary
    assert summary["nearest"] == pytest.approx(2.5, abs=0.05)
    assert summary["radar_status"] == "VALID", summary


# The fields of the OVRTX annotator outputs that the annotator test reads.
ANNOTATOR_FIELDS = {
    "SemanticBoundingBox2DTight": ["id", "semantic_id", "extent", "valid_count"],
    "SemanticBoundingBox3D": ["id", "semantic_id", "extent", "object_to_world", "valid_count"],
    "SemanticIdMap": ["id", "label_offsets", "label_data"],
    "CameraParams": ["view_matrix", "projection_matrix", "render_product_resolution", "near_far"],
}


def _labelled_scene(aovs: list[str], render_mode: str | None = None) -> str:
    """Author :func:`_scene` with the cube labelled, and two more labelled cubes, one in view and one behind the camera.

    Args:
        aovs: Source names of the RenderVars, in order.
        render_mode: OVRTX render mode of the product (``omni:rtx:rendermode``); the default when none.

    Returns:
        The USDA text of the scene.
    """
    labelled = '(\n prepend apiSchemas = ["SemanticsLabelsAPI:class"]\n) {{\n token[] semantics:labels:class = ["{}"]\n'
    cubes = "".join(
        f'def Cube "{name}" {labelled.format(name.lower())} double size = 0.5\n'
        f' double3 xformOp:translate = {translate}\n uniform token[] xformOpOrder = ["xformOp:translate"]\n}}\n'
        for name, translate in (("Small", "(0.8, 0, 0)"), ("Behind", "(0, 0, 20)"))
    )
    scene = _scene(aovs).replace('def Cube "Cube" {\n', 'def Cube "Cube" ' + labelled.format("cube"), 1)
    if render_mode:
        scene = scene.replace(
            " int2 resolution = (64, 48)\n",
            f' int2 resolution = (64, 48)\n token omni:rtx:rendermode = "{render_mode}"\n',
        )
    return scene + cubes


def _annotator_summary() -> dict:
    """Render OVRTX annotator outputs of two labelled cubes in view and one out of view.

    Returns:
        What the test checks.
    """
    aovs = ["LdrColor", "SemanticSegmentation", *ANNOTATOR_FIELDS]
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_labelled_scene(aovs))
    summary: dict = {}
    try:
        with _run(stage, "full.rtx") as simulation, _reader(stage) as reader:
            selections = [OutputSelection(f"/{aov}", fields) for aov, fields in ANNOTATOR_FIELDS.items()]
            published = read_output_frames(reader, selections, time=simulation.current_time).frames
            frames = dict(zip(ANNOTATOR_FIELDS, published, strict=True))
            summary["status"] = {aov: frame.status.name for aov, frame in frames.items()}
            boxes = frames["SemanticBoundingBox2DTight"]
            summary["boxes"] = {
                name: list(boxes.field(name).numpy().shape) for name in ANNOTATOR_FIELDS["SemanticBoundingBox2DTight"]
            }
            # The table holds its capacity of rows; the first valid_count are the filled ones.
            box_count = int(boxes.field("valid_count").numpy()[0])
            summary["box_count"] = box_count
            summary["box_extents"] = boxes.field("extent").numpy()[:box_count].tolist()
            summary["box_semantic_ids"] = boxes.field("semantic_id").numpy()[:box_count, 0].tolist()
            summary["boxes_3d"] = list(frames["SemanticBoundingBox3D"].field("object_to_world").numpy().shape)
            ids = frames["SemanticIdMap"]
            offsets = ids.field("label_offsets").numpy().astype(int)
            data = ids.field("label_data").numpy().tobytes()
            summary["labels"] = {
                int(row[0]): data[offsets[index] : offsets[index + 1]].decode()
                for index, row in enumerate(ids.field("id").numpy())
            }
            camera = frames["CameraParams"]
            summary["resolution"] = camera.field("render_product_resolution").numpy().reshape(-1).tolist()
            summary["view_matrix"] = list(camera.field("view_matrix").numpy().shape)
            segmentation = read_output_frames(reader, ["/SemanticSegmentation"], time=simulation.current_time)
            image = segmentation.frames[0].field().numpy()
            summary["segmentation"] = [list(image.shape), str(image.dtype), sorted(int(v) for v in np.unique(image))]
    finally:
        stage.close()
    return summary


def test_ovrtx_annotators_publish_boxes_id_maps_and_camera_parameters() -> None:
    """Publish OVRTX bounding boxes of the boxes in view, with the ID map that labels them and the camera."""
    summary = _annotator_summary()

    assert set(summary["status"].values()) == {"VALID"}, summary["status"]
    # Two of the three labelled cubes are in view: the table is published at its capacity of three rows, of which
    # valid_count says the first two are filled.
    assert summary["box_count"] == 2, summary
    assert summary["boxes"] == {"id": [3, 4], "semantic_id": [3, 4], "extent": [3, 2, 2], "valid_count": [1]}
    assert summary["boxes_3d"][1:] == [4, 4]
    for (low_x, low_y), (high_x, high_y) in summary["box_extents"]:
        assert 0 <= low_x < high_x <= 64 and 0 <= low_y < high_y <= 48, summary["box_extents"]
    # The ID map names each box's semantic ID.
    labels = {int(key): value for key, value in summary["labels"].items()}
    # Each label lists its taxonomies, as "class: cube; ".
    names = sorted(labels[semantic].split(";")[0] for semantic in summary["box_semantic_ids"])
    assert names == ["class: cube", "class: small"], summary["labels"]
    assert summary["resolution"] == [64, 48] and summary["view_matrix"] == [4, 4]
    shape, dtype, values = summary["segmentation"]
    assert shape[:2] == [48, 64] and dtype == "uint32" and len(values) >= 3, summary["segmentation"]


@pytest.mark.parametrize("backend", ["lite.gl", "lite.vk"])
def test_rasterizers_render_no_point_clouds(backend: str) -> None:
    """Publish no valid point cloud from OpenGL or Vulkan, which render none.

    The renderer accepts the lidar and radar but leaves their outputs out of every frame, so the participant publishes
    their frames as invalid. Any error is a failure.

    Args:
        backend: Renderer library to render with.
    """
    summary = _point_cloud_summary(backend)
    assert summary["lidar_status"] == "INVALID" and summary["radar_status"] == "INVALID", summary


# Every camera output OVRTX lists, by render mode, with its stored element type and components per pixel. SelectionState
# is uint16, which the participant widens to uint32.
IMAGE_AOVS = {
    "LdrColor": (np.uint8, 4),
    "HdrColor": (np.float16, 4),
    "SelectionState": (np.uint32, 4),
    "NormalSD": (np.float32, 4),
    "DepthSD": (np.float32, 1),
    "DistanceToCameraSD": (np.float32, 1),
    "DistanceToImagePlaneSD": (np.float32, 1),
    "DiffuseAlbedoSD": (np.uint8, 4),
    "Camera3dPositionSD": (np.float32, 4),
    "TargetMotionSD": (np.float32, 4),
    "SemanticSegmentation": (np.uint32, 1),
    "SemanticInstanceSegmentation": (np.uint32, 4),
    "StableIdSegmentation": (np.uint32, 4),
    "NonStableInstanceSegmentation": (np.uint32, 1),
    "SemanticSegmentationSD": (np.uint32, 1),
    "InstanceSegmentationSD": (np.uint32, 1),
    "Depth": (np.float32, 1),
    "XRDepth": (np.float32, 1),
}
PATH_TRACED_AOVS = {
    **dict.fromkeys(
        (
            "PtDirectIllumation",
            "PtGlobalIllumination",
            "PtReflections",
            "PtRefractions",
            "PtSubsurfaceScattering",
            "PtSelfIllumination",
            "PtVolumes",
            "PtBackground",
            "PtViewNormal",
            "PtZDepth",
            "PtDiffuseFilter",
            "PtReflectionFilter",
            "PtRefractionFilter",
            "PtSubsurfaceFilter",
            "PtMultiMatte0",
            "BumpNormalResearch",
            "EmissionAndForegroundMask",
        ),
        (np.float16, 4),
    ),
    **dict.fromkeys(
        (
            "PtWorldNormal",
            "PtWorldPos",
            "PtLuminance",
            "PtIlluminance",
            "PtMotion",
            "BumpNormal",
            "Motion2dXYZ",
            "Motion2dXYZDilated",
            "MotionWorld",
            "ViewspacePosition",
        ),
        (np.float32, 4),
    ),
    # OVRTX lists float16; through the ovsensors provider it maps as RGBA8.
    "PtPreDenoisedResult": (np.uint8, 4),
    "DiffuseAlbedo": (np.uint8, 4),
    "SpecularAlbedo": (np.uint8, 4),
    "Roughness": (np.uint8, 4),
    "DepthLinearized": (np.float32, 1),
    "Motion2dDilated": (np.float32, 2),
    "DisocclusionMask": (np.float16, 1),
}
# The Camera generic core model's stages, which need HdrColor on the product; sensor codes are widened to uint32. Without
# an ISP program, the post-ISP stages are requested separately.
CAMERA_CORE_AOVS = {
    "HdrColor": (np.float16, 4),
    "OmniCameraSensorInputSource": (np.float16, 4),
    "OmniCameraSensorPostColorCorrection": (np.float16, 4),
    "OmniCameraSensorPostCfa": (np.uint32, 1),
    "OmniCameraSensorPostNoise": (np.uint32, 1),
    "OmniCameraSensorPreIsp": (np.uint32, 1),
    "OmniCameraSensorPostYuvIsp": (np.uint32, 4),
    "OmniCameraSensorPostIsp": (np.uint8, 4),
}
# The composite camera outputs: each field's element type and number of dimensions.
_ID_MAP = {"id": (np.uint32, 2), "label_offsets": (np.uint64, 1), "label_data": (np.uint8, 1)}
_RAW_BOXES = {"instance_id": (np.uint32, 1), "render_tile_id": (np.uint32, 1), "extent": (np.int32, 3)}
COMPOSITE_AOVS = {
    "SemanticBoundingBox2DTight": {
        "id": (np.uint32, 2),
        "semantic_id": (np.uint32, 2),
        "extent": (np.int32, 3),
        "valid_count": (np.uint32, 1),
    },
    "SemanticBoundingBox2DLoose": {
        "id": (np.uint32, 2),
        "semantic_id": (np.uint32, 2),
        "extent": (np.int32, 3),
        "valid_count": (np.uint32, 1),
    },
    "SemanticBoundingBox3D": {
        "id": (np.uint32, 2),
        "semantic_id": (np.uint32, 2),
        "extent": (np.float32, 3),
        "object_to_world": (np.float32, 3),
        "valid_count": (np.uint32, 1),
    },
    "BoundingBox2DTightSD": _RAW_BOXES,
    "BoundingBox2DLooseSD": _RAW_BOXES,
    "BoundingBox3DSD": {**_RAW_BOXES, "extent": (np.float32, 3), "object_to_world": (np.float32, 3)},
    "OcclusionSD": {
        "instance_id": (np.uint32, 1),
        "render_tile_id": (np.uint32, 1),
        "occlusion_ratio": (np.float32, 1),
    },
    "InstanceIdTokenMapSD": {
        "instance_id": (np.uint32, 1),
        "prim_token": (np.uint64, 1),
        "prototype_index": (np.uint32, 1),
        "instance_index": (np.uint32, 1),
    },
    "InstanceMap": {"semantic_instance_index": (np.uint32, 1)},
    "SemanticIdMap": _ID_MAP,
    "StableIdMap": _ID_MAP,
    "SemanticIdMapDeltas": _ID_MAP,
    "StableIdMapDeltas": _ID_MAP,
    "StableIdSemanticIdMap": {"stable_id": (np.uint32, 2), "semantic_id": (np.uint32, 2)},
    "CameraParams": {
        "view_matrix": (np.float32, 2),
        "projection_matrix": (np.float32, 2),
        "render_product_resolution": (np.uint32, 1),
        "near_far": (np.float32, 1),
        "camera_model": (np.uint8, 1),
        "fov_x_radians": (np.float32, 1),
        "lens_s": (np.float32, 1),
    },
}


def _render_product(name: str, aovs: list[str], render_mode: str | None = None) -> str:
    """Author another RenderProduct ``/<name>`` of the scene's camera, with its RenderVars at ``/<name><source name>``.

    Args:
        name: Name of the product at the stage root, and prefix of its RenderVars.
        aovs: Source names of the RenderVars, in order.
        render_mode: OVRTX render mode of the product (``omni:rtx:rendermode``); the default when none.

    Returns:
        The USDA text of the product and its RenderVars, to append to a scene.
    """
    variables = "".join(f'def RenderVar "{name}{aov}" {{\n string sourceName = "{aov}"\n}}\n' for aov in aovs)
    ordered = ", ".join(f"</{name}{aov}>" for aov in aovs)
    mode = f' token omni:rtx:rendermode = "{render_mode}"\n' if render_mode else ""
    return (
        f'{variables}def RenderProduct "{name}" {{\n rel camera = </Camera>\n rel orderedVars = [{ordered}]\n'
        f" int2 resolution = (64, 48)\n{mode}}}\n"
    )


def _render_outputs(products: dict[str, tuple[dict, str | None]]) -> dict[str, dict]:
    """Render the labelled scene's camera on OVRTX through several products of one provider, and read their outputs.

    The product named ``Product`` is the scene's own, with its RenderVars at ``/<source name>``; every other product is
    authored by :func:`_render_product`. One participant renders them all, so OVRTX starts once.

    Args:
        products: Each product's name, with its outputs (source names, each with the fields to read, or None for a simple
            output) and its OVRTX render mode, the default when none.

    Returns:
        Each product's outputs: each output's frame status and the values of its fields, by field name; a simple
        output's under its own name.
    """
    scene = _labelled_scene(list(products["Product"][0]), products["Product"][1])
    scene += "".join(
        _render_product(name, list(outputs), mode) for name, (outputs, mode) in products.items() if name != "Product"
    )
    prefixes = {name: "" if name == "Product" else name for name in products}
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    try:
        with (
            _run(stage, "full.rtx", steps=3, products=[f"/{name}" for name in products]) as simulation,
            _reader(stage) as reader,
        ):
            selections = [
                OutputSelection(f"/{prefixes[name]}{aov}", list(fields or [SIMPLE_FIELD]))
                for name, (aovs, _) in products.items()
                for aov, fields in aovs.items()
            ]
            frames = iter(read_output_frames(reader, selections, time=simulation.current_time).frames)
            outputs: dict[str, dict] = {}
            for name, (aovs, _) in products.items():
                outputs[name] = {}
                for aov, fields in aovs.items():
                    frame = next(frames)
                    names = list(fields) if fields else [None]
                    values = {}
                    if frame.valid:
                        values = {
                            field or aov: frame.field(field).numpy() if field else frame.field().numpy()
                            for field in names
                        }
                    outputs[name][aov] = (frame.status, values)
            return outputs
    finally:
        stage.close()


def test_ovrtx_publishes_every_camera_output() -> None:
    """Publish every camera output OVRTX lists, in its element type and shape, with plausible values.

    Three products of one camera render in one simulation, through one OVRTX renderer: the real-time path-tracing
    outputs and the composite ones in the default mode, the path-traced ones with the product's ``omni:rtx:rendermode``
    set to ``PathTracing``, and the camera model's stages in the default mode, each product with its own HdrColor. Two of
    the three labelled cubes are in view.
    """
    rendered = _render_outputs(
        {
            "Product": ({**dict.fromkeys(IMAGE_AOVS), **{aov: tuple(f) for aov, f in COMPOSITE_AOVS.items()}}, None),
            "PathTraced": (dict.fromkeys(PATH_TRACED_AOVS), "PathTracing"),
            "CameraCore": (dict.fromkeys(CAMERA_CORE_AOVS), None),
        }
    )
    invalid = [
        (name, aov)
        for name, outputs in rendered.items()
        for aov, (status, _) in outputs.items()
        if status != OutputFrameStatus.VALID
    ]
    assert not invalid, invalid
    outputs = {**rendered["Product"], **rendered["PathTraced"], **rendered["CameraCore"]}
    for aov, (dtype, components) in {**IMAGE_AOVS, **PATH_TRACED_AOVS, **CAMERA_CORE_AOVS}.items():
        image = outputs[aov][1][aov]
        assert image.dtype == dtype and image.shape == (48, 64, components), (aov, image.dtype, image.shape)
        if image.dtype.kind == "f":
            assert np.isfinite(image).any(), aov
    for aov, fields in COMPOSITE_AOVS.items():
        for name, (dtype, ndim) in fields.items():
            values = outputs[aov][1][name]
            assert values.dtype == dtype and values.ndim == ndim, (aov, name, values.dtype, values.shape)

    # Images show the scene: color varies, distances are positive where the cube is, and normals are unit vectors.
    color = outputs["LdrColor"][1]["LdrColor"]
    assert np.ptp(color[..., :3]) > 30
    # The cube's near face is 4.5 m from the camera, as the scene is in meters.
    distance = outputs["DistanceToCameraSD"][1]["DistanceToCameraSD"]
    assert distance[24, 32, 0] == pytest.approx(4.5, abs=0.2), distance[24, 32, 0]
    normal = outputs["NormalSD"][1]["NormalSD"][24, 32, :3]
    assert abs(np.linalg.norm(normal) - 1.0) < 1e-3, normal
    # The cube and the small cube are labelled and in view: two semantic classes besides the background, and two rows
    # in every box table; the semantic ones are published at their capacity, and their first valid_count rows are filled.
    assert len(np.unique(outputs["SemanticSegmentation"][1]["SemanticSegmentation"])) >= 3
    for aov in ("SemanticBoundingBox2DTight", "SemanticBoundingBox2DLoose", "SemanticBoundingBox3D"):
        boxes = outputs[aov][1]
        valid = int(boxes["valid_count"][0])
        assert valid == 2 and boxes["id"].shape[0] >= valid and boxes["id"][:valid].shape == (2, 4), aov
    for aov in ("BoundingBox2DTightSD", "BoundingBox2DLooseSD", "OcclusionSD"):
        assert outputs[aov][1]["instance_id"].shape[0] >= 2, aov
    occlusion = outputs["OcclusionSD"][1]["occlusion_ratio"]
    # A ratio is a fraction, or -1 where OVRTX has none for the instance.
    assert np.all(((occlusion >= 0.0) & (occlusion <= 1.0)) | (occlusion == -1.0)), occlusion
    labels = outputs["SemanticIdMap"][1]
    assert labels["label_offsets"].shape == (labels["id"].shape[0] + 1,)
    assert int(labels["label_offsets"][-1]) == labels["label_data"].shape[0]
    # The camera model's sensor codes vary over the image.
    assert np.ptp(outputs["OmniCameraSensorPreIsp"][1]["OmniCameraSensorPreIsp"]) > 0
    camera = outputs["CameraParams"][1]
    assert camera["render_product_resolution"].tolist() == [64, 48]
    assert camera["view_matrix"].shape == camera["projection_matrix"].shape == (4, 4)


# Every per-point channel of the Core lidar model, with its element type and shape for a capacity of `capacity` points.
CORE_LIDAR_CHANNELS = {
    "Coordinates": (np.float32, lambda capacity: (3, capacity)),
    "Intensity": (np.float32, lambda capacity: (capacity,)),
    "Flags": (np.uint8, lambda capacity: (capacity,)),
    "TimeOffsetNs": (np.int32, lambda capacity: (capacity,)),
    "EmitterId": (np.uint32, lambda capacity: (capacity,)),
    "ChannelId": (np.uint32, lambda capacity: (capacity,)),
    "TickId": (np.uint32, lambda capacity: (capacity,)),
    "EchoId": (np.uint8, lambda capacity: (capacity,)),
    "TickState": (np.uint8, lambda capacity: (capacity,)),
    "MaterialId": (np.uint32, lambda capacity: (capacity,)),
    "ObjectId": (np.uint32, lambda capacity: (capacity, 4)),
    "HitNormal": (np.float32, lambda capacity: (capacity, 3)),
    "Velocity": (np.float32, lambda capacity: (capacity, 3)),
}


def test_ovrtx_core_lidar_publishes_every_channel_at_its_capacity() -> None:
    """Publish every Core lidar channel at the output's capacity, in its native layout, with the delivered count."""
    from isaacsim.client.prims.composites import GroundPlane
    from isaacsim.client.prims.sensors.rendered import LidarSensor
    from isaacsim.client.prims.shapes import Cube
    from isaacsim.client.stage import Stage
    from isaacsim.context.local import make_local_context

    channels = [*CORE_LIDAR_CHANNELS, "Counts"]
    context = make_local_context()
    context.create()
    try:
        Stage(context).define_prim("/World")
        GroundPlane.define(context, "/World/Ground", sizes=20.0)
        Cube.define(context, "/World/Cube", sizes=1.0).set_local_poses(translations=[3.0, 0.0, 1.0])
        lidar = LidarSensor.define(
            context,
            "/World/Lidar",
            model_schema="OmniSensorGenericLidarCoreAPI",
            outputs=["PointCloud"],
            output_channels={"PointCloud": channels},
        )
        lidar.set_local_poses(translations=np.array([[0.0, 0.0, 1.0]]), orientations=np.array([FACING_X]))
        lidar.set_frame_rates(RationalRate(10))
        lidar.set_configuration("omni:sensor:Core:elementsCoordsType", "CARTESIAN")
        product = lidar.get_render_products().paths[0]
        variable = lidar.get_render_vars("PointCloud").paths[0]
        context.finalize()
        participant = _participant(context, [product], "full.rtx", RationalRate(10, 1), "test.lidar")
        with _simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("sensors", participant, position=1)
            for _ in range(3):
                simulation.step(100_000_000)
            frame = read_output_frames(context, [variable], channels, time=simulation.current_time).frames[0]
            assert frame.valid, frame.status
            count = int(frame.field("Counts").numpy().reshape(-1)[0])
            assert count > 50_000
            # Component-first Coordinates hold the capacity along their last dimension.
            capacity = frame.field("Coordinates").numpy().shape[1]
            assert count <= capacity, (count, capacity)
            for name, (dtype, shape) in CORE_LIDAR_CHANNELS.items():
                values = frame.field(name).numpy()
                assert values.dtype == dtype and values.shape == shape(capacity), (name, values.dtype, values.shape)
            # Every delivered point, the first Counts[0], is a valid return; hit normals are unit vectors.
            assert np.all(frame.field("Flags").numpy()[:count] & 0x40)
            normals = frame.field("HitNormal").numpy()[:count]
            assert np.allclose(np.linalg.norm(normals, axis=1), 1.0, atol=1e-3)
    finally:
        context.close()


def test_ovrtx_depth_camera_publishes_its_outputs() -> None:
    """Publish the single-view depth sensor's distance, points, colors and luminance."""
    from isaacsim.client.prims.lights import DomeLight
    from isaacsim.client.prims.sensors.rendered import DepthCameraSensor
    from isaacsim.client.prims.shapes import Cube
    from isaacsim.client.stage import Stage
    from isaacsim.context.local import make_local_context
    from pxr import Gf

    # The model reads LdrColor, DistanceToImagePlaneSD and Camera3dPositionSD of its product.
    inputs = ["LdrColor", "DistanceToImagePlaneSD", "Camera3dPositionSD"]
    depth_outputs = {
        "DepthSensorDistance": (np.float32, 1),
        "DepthSensorPointCloudPosition": (np.float32, 4),
        "DepthSensorPointCloudColor": (np.uint8, 4),
        "DepthSensorImager": (np.float32, 1),
    }
    context = make_local_context()
    context.create()
    try:
        Stage(context).define_prim("/World")
        DomeLight.define(context, "/World/Light").set_intensities([800.0])
        Cube.define(context, "/World/Cube", sizes=0.8)
        camera = DepthCameraSensor.define(context, "/World/Depth", outputs=[*inputs, *depth_outputs])
        # Three units from the cube along each axis, looking at it.
        eye = Gf.Vec3d(3.0, 3.0, 3.0)
        view = Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(0.0), Gf.Vec3d(0.0, 0.0, 1.0))
        orientation = view.GetInverse().ExtractRotationQuat()
        camera.set_local_poses(
            translations=[list(eye)], orientations=[[*orientation.GetImaginary(), orientation.GetReal()]]
        )
        product = camera.get_render_products().paths[0]
        variables = {name: camera.get_render_vars(name).paths[0] for name in depth_outputs}
        context.finalize()
        participant = _participant(context, [product], "full.rtx", RationalRate(30, 1), "test.depth")
        with _simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("sensors", participant, position=1)
            for _ in range(3):
                simulation.step(33_333_334)
            for name, (dtype, components) in depth_outputs.items():
                frame = read_output_frames(context, [variables[name]], time=simulation.current_time).frames[0]
                assert frame.valid, (name, frame.status)
                values = frame.field().numpy()
                assert values.dtype == dtype and values.ndim == 3 and values.shape[2] == components, (
                    name,
                    values.shape,
                )
                if name == "DepthSensorDistance":
                    # Zero where it measured nothing; the cube's nearest corner is about 4.5 units away, in meters here.
                    measured = values[values > 0]
                    assert measured.size and 3.5 < measured.min() < 5.5, measured.min()
    finally:
        context.close()


def test_ovrtx_acoustic_sensor_publishes_its_signal_ways() -> None:
    """Publish the acoustic sensor's six signal-way channels of one length each."""
    from isaacsim.client.prims.composites import GroundPlane
    from isaacsim.client.prims.sensors.rendered import AcousticSensor
    from isaacsim.client.prims.shapes import Cube
    from isaacsim.client.stage import Stage
    from isaacsim.context.local import make_local_context

    channels = {
        "TransmitterIds": np.float32,
        "ReceiverIds": np.float32,
        "ChannelIds": np.float32,
        "Amplitudes": np.float32,
        "TimeOffsetNs": np.int32,
        "Flags": np.uint8,
    }
    context = make_local_context()
    context.create()
    try:
        Stage(context).define_prim("/World")
        GroundPlane.define(context, "/World/Ground", sizes=20.0)
        Cube.define(context, "/World/Cube", sizes=1.0).set_local_poses(translations=[2.0, 0.0, 0.5])
        sensor = AcousticSensor.define(context, "/World/Acoustic", outputs=["SignalWays"])
        sensor.set_local_poses(translations=np.array([[0.0, 0.0, 0.5]]), orientations=np.array([[0.0, 0.0, 0.0, 1.0]]))
        product = sensor.get_render_products().paths[0]
        variable = sensor.get_render_vars("SignalWays").paths[0]
        context.finalize()
        participant = _participant(context, [product], "full.rtx", RationalRate(30, 1), "test.acoustic")
        with _simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("sensors", participant, position=1)
            for _ in range(3):
                simulation.step(33_333_334)
            frame = read_output_frames(context, [variable], list(channels), time=simulation.current_time).frames[0]
            assert frame.valid, frame.status
            lengths = set()
            for name, dtype in channels.items():
                values = frame.field(name).numpy()
                assert values.dtype == dtype and values.ndim == 1, (name, values.dtype, values.shape)
                lengths.add(values.shape[0])
            assert len(lengths) == 1 and lengths.pop() > 0
            # The cube in front of the sensor echoes.
            assert frame.field("Amplitudes").numpy().max() > 0
    finally:
        context.close()


# Every per-point channel of the Wpm lidar model, with its element type and shape for a capacity of `capacity` points.
WPM_LIDAR_CHANNELS = {
    "Coordinates": (np.float32, lambda capacity: (capacity, 3)),
    "Intensity": (np.float32, lambda capacity: (capacity,)),
    "TimeOffsetNs": (np.int32, lambda capacity: (capacity,)),
    "Flags": (np.uint8, lambda capacity: (capacity,)),
    "ChannelId": (np.uint32, lambda capacity: (capacity,)),
    "MaterialId": (np.uint32, lambda capacity: (capacity,)),
    "EchoId": (np.uint8, lambda capacity: (capacity,)),
    "FiringPatternIndex": (np.uint8, lambda capacity: (capacity,)),
}


def test_ovrtx_wpm_lidar_publishes_completed_scans_point_first() -> None:
    """Publish a default Wpm lidar's completed scans, Coordinates point-first, and invalidate the steps between.

    The 10 Hz lidar defers its output to the end of each scan, and the participant steps at 20 Hz, so only every other
    step completes a scan. OVRTX lists the output on the other steps too but has no data for it; the frame is invalid,
    and the run continues. The lidar keeps OVRTX's default deferred output (no instant or partial output).
    """
    from isaacsim.client.prims.composites import GroundPlane
    from isaacsim.client.prims.sensors.rendered import LidarSensor
    from isaacsim.client.prims.shapes import Cube
    from isaacsim.client.stage import Stage
    from isaacsim.context.local import make_local_context

    channels = [*WPM_LIDAR_CHANNELS, "Counts"]
    context = make_local_context()
    context.create()
    try:
        Stage(context).define_prim("/World")
        GroundPlane.define(context, "/World/Ground", sizes=20.0)
        Cube.define(context, "/World/Cube", sizes=1.0).set_local_poses(translations=[3.0, 0.0, 1.0])
        lidar = LidarSensor.define(
            context,
            "/World/Lidar",
            model_schema="OmniSensorGenericLidarWpmAPI",
            outputs=["PointCloud"],
            output_channels={"PointCloud": channels},
        )
        lidar.set_local_poses(translations=np.array([[0.0, 0.0, 1.0]]), orientations=np.array([FACING_X]))
        lidar.set_frame_rates(RationalRate(10))
        lidar.set_configuration("omni:sensor:LidarWpm:elementsCoordsType", "CARTESIAN")
        product = lidar.get_render_products().paths[0]
        variable = lidar.get_render_vars("PointCloud").paths[0]
        context.finalize()
        participant = _participant(context, [product], "full.rtx", RationalRate(20, 1), "test.wpm")
        statuses = []
        with _simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("sensors", participant, position=1)
            for _ in range(8):
                simulation.step(50_000_000)
                frame = read_output_frames(context, [variable], channels, time=simulation.current_time).frames[0]
                statuses.append(frame.status.name)
                if not frame.valid:
                    continue
                count = int(frame.field("Counts").numpy().reshape(-1)[0])
                assert count > 50_000, count
                # Point-first Coordinates, as OVRTX delivers them, hold the capacity along their first dimension.
                capacity = frame.field("Coordinates").numpy().shape[0]
                assert count <= capacity, (count, capacity)
                for name, (dtype, shape) in WPM_LIDAR_CHANNELS.items():
                    values = frame.field(name).numpy()
                    assert values.dtype == dtype and values.shape == shape(capacity), (name, values.dtype, values.shape)
                # One row per point; the first Counts[0] are delivered. Nothing is nearer than the cube's face, 2.5 m
                # ahead.
                distance = np.linalg.norm(frame.field("Coordinates").numpy()[:count], axis=1)
                assert distance.min() == pytest.approx(2.5, abs=0.05), distance.min()
                assert distance.max() < 15.0
        # Each completed scan is valid, and only those; the run never stopped.
        assert statuses.count("VALID") >= 3, statuses
        assert set(statuses) <= {"VALID", "INVALID", "UNPUBLISHED"}, statuses
        assert any(status != "VALID" for status in statuses[1:]), statuses
    finally:
        context.close()
