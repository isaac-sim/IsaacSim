# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test Vulkan settings and rendering through the renderer participant; rendering needs a Vulkan GPU."""

from __future__ import annotations

import gc
import mmap
import os
import struct
import sys
from collections.abc import Iterator
from contextlib import closing
from pathlib import Path

import isaacsim.rendering.lite.vk as vk
import isaacsim.simulation as orchestration
import numpy as np
import pytest
from isaacsim.common import frames
from isaacsim.common.interfaces import RationalRate
from isaacsim.common.system import get_shared_library_file_name
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.rendering import manager, registration
from isaacsim_test import SIMULATION_STAGE_HEADER

PRODUCT = "/Render/Product"
COLOR = "/Render/Product/LdrColor"
FRAME = 16_666_667
# Libraries of the required isaacsim-common package that the provider may link; profiling loads the collector itself.
COMMON_LIBRARIES = ("libisaacsim-common-profiling", "libisaacsim-common-system")

SCENE = SIMULATION_STAGE_HEADER + """def Xform "World"
{
    def Cube "Cube"
    {
        double size = 2
        color3f[] primvars:displayColor = [(1, 0, 0)]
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
        uniform int2 resolution = (64, 48)

        def RenderVar "LdrColor"
        {
            uniform string sourceName = "LdrColor"
            uniform token dataType = "color4f"
        }
    }
}
"""

_STAGES: list[UsdContext] = []


def _unpublished(error: Exception) -> bool:
    """Report whether a frame read failed only because no publication exists yet or anymore.

    Args:
        error: The read failure.

    Returns:
        True for an absent value, a released publication, or one newer than the read.
    """
    from isaacsim.common.exceptions import StatusCode

    absent = error.code == StatusCode.INVALID_ARGUMENT and "absent" in error.details
    return absent or error.code in (StatusCode.NOT_FOUND, StatusCode.OUT_OF_RANGE)


@pytest.fixture(autouse=True)
def _close_stages() -> Iterator[None]:
    """Close the stages created by a test after its simulations are released."""
    yield
    gc.collect()
    while _STAGES:
        _STAGES.pop().close()


def _vulkan_config(settings: registration.ProviderConfig | None = None) -> manager.RendererConfig:
    """Return a 60 Hz renderer configuration of PRODUCT, rendering with Vulkan unless ``settings`` name another library.

    Args:
        settings: Provider settings, such as Vulkan's or a ``GlConfig`` to render with OpenGL; None selects
            Vulkan's defaults.

    Returns:
        The renderer configuration.
    """
    config = manager.RendererConfig()
    config.render_products = [PRODUCT]
    config.rate = RationalRate(60, 1)
    config.provider_config = settings if settings is not None else vk.VkConfig()
    return config


def test_the_renderer_id_names_the_tier_and_the_renderer() -> None:
    """Export the ID that selects Vulkan, which a sensor participant also uses as its render provider's token."""
    assert vk.RENDERER_ID == "lite.vk"


@pytest.mark.parametrize(
    "control",
    [
        "focalLength",
        "horizontalAperture",
        "horizontalApertureOffset",
        "verticalApertureOffset",
        "clippingRange",
        "farClippingRange",
        "longClippingRange",
        "resolution",
        "geometry",
    ],
)
def test_view_controls_reuse_resident_geometry(
    control: str, monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str]
) -> None:
    """Render changed lens/output controls without recollecting geometry; mixed geometry edits still rebuild.

    Args:
        control: Lens/output parameter or a parameter combined with a geometry change.
        monkeypatch: Test-local profiling configuration.
        capfd: Captured native geometry-collection diagnostics.
    """
    from isaacsim.common.exceptions import StatusError

    monkeypatch.setenv("OVR_PROFILE_NATIVE_PHASES", "1")
    scene = (
        SCENE.replace(
            "float focalLength = 24",
            "float focalLength = 24\n        float horizontalAperture = 20.955",
        )
        .replace(
            "rel orderedVars = [</Render/Product/LdrColor>]",
            "rel orderedVars = [</Render/Product/LdrColor>, </Render/Product/Depth>]",
        )
        .replace(
            'def RenderVar "LdrColor"',
            'def RenderVar "Depth" {\n            uniform string sourceName = "DistanceToImagePlaneSD"\n        }\n'
            '        def RenderVar "LdrColor"',
        )
    )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    settings = vk.VkConfig(shading=vk.ShadingSettings(mode=vk.ShadingMode.UNLIT))
    with (
        orchestration.make_simulation(stage.stage_id) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("renderer", manager.make_renderer(_vulkan_config(settings)), position=1)

        def capture(previous: int, size: tuple[int, int]) -> tuple[int, np.ndarray, np.ndarray]:
            for _ in range(12):
                simulation.step(FRAME)
                try:
                    color = context.read(COLOR, frames.frame_attribute(PRODUCT))
                    depth = context.read("/Render/Product/Depth", frames.frame_attribute(PRODUCT))
                except StatusError as error:
                    if _unpublished(error):
                        continue
                    raise
                ordinal = frames.decode_frame_metadata(color[0]).output_ordinal
                pixels, distances = color[1].numpy()[0], depth[1].numpy()[0]
                if ordinal > previous and pixels.shape == (*size, 4) and distances.shape == (*size, 1):
                    assert frames.decode_frame_metadata(depth[0]).output_ordinal == ordinal
                    return ordinal, pixels.copy(), distances.copy()
            pytest.fail("Camera did not publish the expected color and depth capture")

        ordinal, initial, _ = capture(0, (48, 64))
        capfd.readouterr()
        size = (48, 64)
        if control == "resolution":
            context.write([PRODUCT], "resolution", np.array([[128, 96]], dtype=np.int32))
            size = (96, 128)
        elif control == "horizontalAperture":
            context.write(["/World/Camera"], control, np.array([10.4775], dtype=np.float32))
        elif control in ("horizontalApertureOffset", "verticalApertureOffset"):
            context.write(["/World/Camera"], control, np.array([1.5], dtype=np.float32))
        elif control in ("clippingRange", "farClippingRange", "longClippingRange"):
            clipping = {
                "clippingRange": [12.0, 100.0],
                "farClippingRange": [0.1, 5.0],
                "longClippingRange": [12.0, 1e10],
            }[control]
            context.write(
                ["/World/Camera"],
                "clippingRange",
                np.array([clipping], dtype=np.float32),
            )
        else:
            context.write(["/World/Camera"], "focalLength", np.array([48.0], dtype=np.float32))
            if control == "geometry":
                context.write(["/World/Cube"], "size", [4.0])
        _, current, distances = capture(ordinal, size)
        initial_red = (initial[..., 0] >= 250) & (initial[..., 1] <= 5)
        current_red = (current[..., 0] >= 250) & (current[..., 1] <= 5)
        assert initial_red.any()
        # A far plane as large as 1e10 is still a float, so the long range applies and its near plane clips the cube.
        if control in ("clippingRange", "farClippingRange", "longClippingRange"):
            assert not current_red.any()
            np.testing.assert_array_equal(current[0, 0], initial[0, 0])
            assert np.isinf(distances[size[0] // 2, size[1] // 2, 0])
        else:
            assert float(distances[size[0] // 2, size[1] // 2, 0]) == pytest.approx(
                8.0 if control == "geometry" else 9.0, rel=1e-3
            )
            if control in ("horizontalApertureOffset", "verticalApertureOffset"):
                initial_center = np.argwhere(initial_red).mean(axis=0)
                current_center = np.argwhere(current_red).mean(axis=0)
                shift = current_center - initial_center
                if control == "horizontalApertureOffset":
                    assert shift[1] < -3.0
                    assert abs(shift[0]) < 1.0
                else:
                    assert abs(shift[0]) > 3.0
                    assert abs(shift[1]) < 1.0
            else:
                assert np.count_nonzero(current_red) > 1.5 * np.count_nonzero(initial_red)
        diagnostics = capfd.readouterr().err
        rebuilt = "scope=scene-build " in diagnostics
        assert rebuilt == (control == "geometry"), diagnostics


def test_product_changes_preserve_cadence_and_refresh_selected_products() -> None:
    """Keep sensor cadence while camera poses, selected products, resolutions, and frame rates change."""
    from isaacsim.common.exceptions import StatusError

    scene = (
        SCENE.replace(
            "float focalLength = 24",
            "float focalLength = 24\n        custom double2 omni:sensor:frameRate = (10, 1)",
        )
        + """
def RenderProduct "Other" {
 rel camera = </World/Camera>
 rel orderedVars = </Render/Product/LdrColor>
 int2 resolution = (32, 24)
}
"""
    )
    # Swap one selected product for another without changing the set length.
    other = "/Other"
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    settings = vk.VkConfig(shading=vk.ShadingSettings(mode=vk.ShadingMode.UNLIT))
    renderer = manager.make_renderer(_vulkan_config(settings))
    with (
        orchestration.make_simulation(stage.stage_id) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("renderer", renderer, position=1)

        def read_capture(product: str, size: tuple[int, int]) -> tuple[object, np.ndarray] | None:
            """Read a real capture of the expected size, excluding retirement publications.

            Args:
                product: Requested product path.
                size: Expected pixel height and width.

            Returns:
                Capture metadata and owned pixels, or None before a matching capture exists.
            """
            try:
                values = context.read(COLOR, frames.frame_attribute(product))
            except StatusError as error:
                if _unpublished(error):
                    return None
                raise
            pixels = values[1].numpy()[0]
            if pixels.shape != (*size, 4):
                return None
            return frames.decode_frame_metadata(values[0]), pixels.copy()

        def next_capture(product: str, size: tuple[int, int], previous: int) -> tuple[object, np.ndarray]:
            """Advance until the next real capture arrives.

            Args:
                product: Requested product path.
                size: Expected pixel height and width.
                previous: Last accepted output ordinal.

            Returns:
                New capture metadata and pixels.
            """
            for _ in range(12):
                simulation.step(FRAME)
                value = read_capture(product, size)
                if value is not None and value[0].output_ordinal > previous:
                    return value
            pytest.fail("Expected sensor capture did not arrive")

        initial, pixels = next_capture(PRODUCT, (48, 64), 0)
        camera = np.eye(4)
        camera[3, 2] = 8
        context.write(["/World/Camera"], "omni:xform", camera.reshape(1, 4, 4))
        simulation.step(FRAME)
        deferred = read_capture(PRODUCT, (48, 64))
        assert deferred is None or deferred[0].output_ordinal == initial.output_ordinal
        _, closer = next_capture(PRODUCT, (48, 64), initial.output_ordinal)
        initial_red = np.count_nonzero((pixels[..., 0] >= 250) & (pixels[..., 1] <= 5))
        moved_red = np.count_nonzero((closer[..., 0] >= 250) & (closer[..., 1] <= 5))
        assert initial_red > 0 and moved_red > 1.2 * initial_red

        renderer.add_product(other)
        renderer.set_product_enabled(PRODUCT, False)
        renderer.set_product_enabled(other, True)
        selected, _ = next_capture(other, (24, 32), 0)
        context.write([other], "resolution", np.array([[96, 72]], dtype=np.int32))
        resized, _ = next_capture(other, (72, 96), selected.output_ordinal)

        context.write(["/World/Camera"], "omni:sensor:frameRate", np.array([[30.0, 1.0]], dtype=np.float64))
        faster, _ = next_capture(other, (72, 96), resized.output_ordinal)
        output_ordinals = set()
        for _ in range(6):
            simulation.step(FRAME)
            value = read_capture(other, (72, 96))
            if value is not None and value[0].output_ordinal > faster.output_ordinal:
                output_ordinals.add(value[0].output_ordinal)
        assert len(output_ordinals) >= 2


@pytest.mark.parametrize("edit", ["size", "material"])
def test_slow_camera_applies_scene_edits_on_its_next_due_frame(edit: str) -> None:
    """Retain geometry and material invalidation across renderer steps without a sensor frame.

    Args:
        edit: Scene input changed between two camera captures.
    """
    import numpy as np

    scene = SCENE.replace(
        "float focalLength = 24",
        "float focalLength = 24\n        custom double2 omni:sensor:frameRate = (10, 1)",
    ).replace(
        "rel orderedVars = [</Render/Product/LdrColor>]",
        "rel orderedVars = [</Render/Product/LdrColor>, </Render/Product/Depth>]",
    )
    scene = scene.replace(
        'def RenderVar "LdrColor"',
        '''def RenderVar "Depth" {
            uniform string sourceName = "DistanceToImagePlaneSD"
            uniform token dataType = "float"
        }
        def RenderVar "LdrColor"''',
    )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    settings = vk.VkConfig(shading=vk.ShadingSettings(mode=vk.ShadingMode.UNLIT))
    with (
        orchestration.make_simulation(stage.stage_id) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("renderer", manager.make_renderer(_vulkan_config(settings)), position=1)

        def published() -> tuple[object, np.ndarray, np.ndarray] | None:
            from isaacsim.common.exceptions import StatusError

            try:
                color = context.read(COLOR, frames.frame_attribute(PRODUCT))
                depth = context.read("/Render/Product/Depth", frames.frame_attribute(PRODUCT))
            except StatusError as error:
                if _unpublished(error):
                    return None
                raise
            color_pixels, depth_pixels = color[1].numpy()[0], depth[1].numpy()[0]
            if color_pixels.shape != (48, 64, 4) or depth_pixels.shape != (48, 64, 1):
                return None
            capture = frames.decode_frame_metadata(color[0])
            assert frames.decode_frame_metadata(depth[0]).output_ordinal == capture.output_ordinal
            return capture, color_pixels, depth_pixels

        # A retirement publication has no pixels; wait for a real scheduled capture.
        for _ in range(12):
            simulation.step(FRAME)
            initial = published()
            if initial is not None:
                break
        else:
            pytest.fail("10 Hz camera did not publish its first frame")
        capture, initial_color, initial_depth = initial
        if edit == "size":
            assert float(initial_depth[24, 32, 0]) == pytest.approx(9.0, rel=1e-3)
            context.write(["/World/Cube"], "size", [4.0])
        else:
            center = initial_color[24, 32, :3].astype(int)
            assert center[0] >= 250 and max(center[1], center[2]) <= 5, center
            context.write(["/World/Cube"], "primvars:displayColor", np.array([[[0.0, 1.0, 0.0]]], dtype=np.float32))
        simulation.step(FRAME)
        deferred = published()
        assert deferred is None or deferred[0].output_ordinal == capture.output_ordinal
        for _ in range(12):
            simulation.step(FRAME)
            current = published()
            if current is not None and current[0].output_ordinal != capture.output_ordinal:
                break
        else:
            pytest.fail("10 Hz camera did not publish its next due frame")
        if edit == "size":
            assert float(current[2][24, 32, 0]) == pytest.approx(8.0, rel=1e-3)
        else:
            center = current[1][24, 32, :3].astype(int)
            assert center[1] >= 250 and max(center[0], center[2]) <= 5, center


def _frame_limit_frames(provider: str, limit: int, raised: int | None = None) -> list[bool]:
    """Step a camera with an authored frameLimit six times at 60 Hz and tell after which steps a new frame was read.

    Args:
        provider: Renderer library: ``full.rtx``, ``lite.vk`` or ``lite.gl``.
        limit: Authored ``omni:sensor:frameLimit`` of the camera.
        raised: Limit written to the camera after three steps, or None to keep ``limit``.

    Returns:
        For each step, whether the product's frame read after it is a new one.
    """
    from isaacsim.common.exceptions import StatusError

    scene = SCENE.replace(
        "float focalLength = 24", f"float focalLength = 24\n        int omni:sensor:frameLimit = {limit}"
    )
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    if provider == "full.rtx":
        config = _vulkan_config(pytest.importorskip("isaacsim.rendering.full.rtx").RtxConfig())
    elif provider == "lite.gl":
        config = _vulkan_config(pytest.importorskip("isaacsim.rendering.lite.gl").GlConfig())
    else:
        config = _vulkan_config()
    with (
        # RTX compiles its shaders while it starts.
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("renderer", manager.make_renderer(config), position=1)
        latest = None
        new_frames = []
        for step in range(6):
            if step == 3 and raised is not None:
                context.write(["/World/Camera"], "omni:sensor:frameLimit", np.array([raised], dtype=np.int32))
            simulation.step(FRAME)
            try:
                values = context.read(COLOR, frames.frame_attribute(PRODUCT))
            except StatusError as error:
                if not _unpublished(error):
                    raise
                new_frames.append(False)
                continue
            assert values[1].numpy()[0].shape == (48, 64, 4)
            ordinal = frames.decode_frame_metadata(values[0]).output_ordinal
            new_frames.append(ordinal != latest)
            latest = ordinal
        return new_frames


@pytest.mark.parametrize("provider", ["full.rtx", "lite.vk", "lite.gl"])
# A simulation's activation at time zero counts against the limit, and its frame is replaced within the first step, so
# a positive limit N shows max(1, N - 2) frames here. RTX, the reference, shows the same.
@pytest.mark.parametrize(("limit", "frames_read"), [(-1, 6), (0, 0), (1, 1), (2, 1), (5, 3)])
def test_frame_limit_counts_frames_as_rtx_does(provider: str, limit: int, frames_read: int) -> None:
    """A negative frameLimit, the schema's default, renders every frame, zero renders none, and N only the first N.

    Args:
        provider: Renderer library to exercise.
        limit: Authored ``omni:sensor:frameLimit`` of the camera.
        frames_read: Distinct frames read after each of six 60 Hz steps.
    """
    assert sum(_frame_limit_frames(provider, limit)) == frames_read


@pytest.mark.parametrize("provider", ["full.rtx", "lite.vk", "lite.gl"])
@pytest.mark.parametrize(("raised", "frames_after_raise"), [(4, [False] * 3), (8, [True] * 3)], ids=["4", "8"])
def test_frames_a_frame_limit_blocks_count_against_it_as_rtx_does(
    provider: str, raised: int, frames_after_raise: list[bool]
) -> None:
    """A limit raised from zero after three steps admits only the frames it allows beyond those already blocked.

    Args:
        provider: Renderer library to exercise.
        raised: Limit written after three steps of a limit of zero.
        frames_after_raise: For each of the three later steps, whether a new frame is read after it.
    """
    assert _frame_limit_frames(provider, 0, raised) == [False] * 3 + frames_after_raise


def test_provider_bundles_its_runtime() -> None:
    """The provider ships in a directory beside the native module, with the libraries it links and its MDL runtime."""
    library = vk.provider_library()
    assert library.is_file()
    assert library.name == get_shared_library_file_name("isaacsim-rendering-lite-vk-provider")
    assert library.parent.name == "lite_vk_provider"
    # Linux stages the module under its versioned name.
    module = get_shared_library_file_name("isaacsim-rendering-lite-vk")
    assert any(path.name == module or path.name.startswith(f"{module}.") for path in library.parent.parent.iterdir())
    bundled = {path.name for path in library.parent.iterdir()}
    # The provider embeds its fallback environment and BRDF lookup table.
    assert not bundled & {"brdf_lut.bin", "fallback_environment.bin"}
    suffix = ".dll" if sys.platform == "win32" else ".so"
    for name in ("libmdl_sdk", "mdl_distiller", "nv_openimageio"):
        assert (library.parent / "mdl" / f"{name}{suffix}").is_file()
    # Private copies of the libraries the provider links ship beside it.
    if sys.platform == "win32":
        assert {"meshoptimizer.dll", "SPIRV-Tools.dll", "SPIRV-Tools-opt.dll"} <= bundled
        assert bundled & {"libpng16.dll", "png16.dll"}
        assert "zlib.dll" in bundled
        assert not bundled & {"zlib1.dll", "z.dll"}
    else:
        assert {
            "libpng16.so.16",
            "libz.so.1",
            "libmeshoptimizer.so",
            "libglslang.so.16",
            "libglslang-default-resource-limits.so.16",
            "libSPIRV-Tools.so",
            "libSPIRV-Tools-opt.so",
        } <= bundled


@pytest.mark.skipif(sys.platform == "win32", reason="reads the ELF dynamic section")
def test_provider_ships_every_library_it_links() -> None:
    """Renderer runtime libraries ship beside the provider; required packages supply their own runtimes."""
    library = vk.provider_library()
    # The renderer participant links OVStage, so it is loaded before any provider, and the Vulkan loader comes with the
    # driver.
    provided = {"libovstage-dynamic.so", "libvulkan.so.1", "libstdc++.so.6", "libgcc_s.so.1", "libm.so.6", "libc.so.6"}
    provided |= {"librt.so.1", "libdl.so.2", "libpthread.so.0"}
    pending, bundled = [library.name], set()
    while pending:
        for name in _elf_needed(library.parent / pending.pop()):
            assert "ovperf_collector" not in name, "Profiling must not be a required provider dependency"
            if any(name == f"{common}.so" or name.startswith(f"{common}.so.") for common in COMMON_LIBRARIES):
                # The required common package installs them in the parent directory the provider's runpath names.
                assert (library.parent.parent / name).is_file(), f"{name} is not beside the provider's parent"
                continue
            if name in provided or name.startswith("ld-linux") or name in bundled:
                continue
            assert (library.parent / name).is_file(), f"{name} does not ship beside the provider"
            bundled.add(name)
            pending.append(name)
    # The provider links glslang, which links SPIRV-Tools-opt, which links SPIRV-Tools.
    assert {"libglslang.so.16", "libSPIRV-Tools-opt.so", "libSPIRV-Tools.so"} <= bundled


def _elf_needed(path: Path) -> list[str]:
    """Return the DT_NEEDED entries of a 64-bit little-endian ELF shared library.

    Args:
        path: The shared library.

    Returns:
        The names of the libraries it links.
    """
    with path.open("rb") as file, mmap.mmap(file.fileno(), 0, access=mmap.ACCESS_READ) as data:
        return _read_elf_needed(data)


def _read_elf_needed(data: mmap.mmap) -> list[str]:
    """Return the DT_NEEDED entries of a mapped 64-bit little-endian ELF shared library.

    Args:
        data: The mapped library.

    Returns:
        The names of the libraries it links.
    """
    assert data[:4] == b"\x7fELF" and data[4] == 2 and data[5] == 1, "not a 64-bit little-endian ELF file"
    (section_offset,) = struct.unpack_from("<Q", data, 0x28)
    section_size, section_count = struct.unpack_from("<HH", data, 0x3A)
    sections = [
        struct.unpack_from("<IIQQQQIIQQ", data, section_offset + i * section_size) for i in range(section_count)
    ]
    # SHT_DYNAMIC is 6; its sh_link names the string table that holds the library names.
    dynamic = next(section for section in sections if section[1] == 6)
    strings = sections[dynamic[6]][4]
    names = []
    for entry in range(dynamic[4], dynamic[4] + dynamic[5], 16):
        tag, value = struct.unpack_from("<qQ", data, entry)
        if tag == 0:
            break
        if tag == 1:  # DT_NEEDED
            end = data.find(b"\0", strings + value)
            assert end >= 0, "unterminated library name"
            names.append(data[strings + value : end].decode())
    return names


def test_windows_names_the_bundled_mdl_runtime_unless_the_environment_does(monkeypatch: pytest.MonkeyPatch) -> None:
    """On Windows the provider finds its MDL runtime through environment variables, which the package sets."""
    from isaacsim.rendering.lite.vk import impl

    # The variables would otherwise outlive the test and point later renderers at DLLs on Linux.
    environment = {key: value for key, value in os.environ.items() if not key.startswith("OVR_MDL_")}
    environment["OVR_MDL_DISTILLER"] = "/custom/mdl_distiller.dll"
    # An empty value counts as unset, as it does for the provider.
    environment["OVR_MDL_IMAGE_PLUGIN"] = ""
    monkeypatch.setattr(os, "environ", environment)
    on_windows = sys.platform == "win32"
    monkeypatch.setattr(sys, "platform", "linux")
    impl._name_the_mdl_runtime()  # noqa: SLF001 - the import-time setup under test
    assert "OVR_MDL_LIBRARY" not in os.environ
    monkeypatch.setattr(sys, "platform", "win32")
    impl._name_the_mdl_runtime()  # noqa: SLF001
    runtime = vk.provider_library().parent / "mdl"
    assert os.environ["OVR_MDL_LIBRARY"] == str(runtime / "libmdl_sdk.dll")
    assert os.environ["OVR_MDL_IMAGE_PLUGIN"] == str(runtime / "nv_openimageio.dll")
    if on_windows:
        # The variables name DLLs that the package ships.
        assert Path(os.environ["OVR_MDL_LIBRARY"]).is_file()
        assert Path(os.environ["OVR_MDL_IMAGE_PLUGIN"]).is_file()
    # A runtime the environment already names is kept.
    assert os.environ["OVR_MDL_DISTILLER"] == "/custom/mdl_distiller.dll"


def test_configurations_keep_copies_of_vulkan_settings() -> None:
    """Configurations and renderers keep their own copies, which outlive the Python object they were set from."""
    settings = vk.VkConfig(shading=vk.ShadingSettings(mode=vk.ShadingMode.UNLIT))
    config = _vulkan_config(settings)
    renderer = manager.make_renderer(config)
    assert isinstance(renderer, manager.Renderer)
    assert renderer.provider_config is not settings and renderer.provider_config == settings
    assert config.provider_config is not settings and config.provider_config == settings
    del settings
    gc.collect()
    copy = renderer.provider_config
    assert isinstance(copy, vk.VkConfig) and copy.shading.mode == vk.ShadingMode.UNLIT


def test_package_exports_only_its_own_api() -> None:
    """The package exports Vulkan's renderer ID and settings; the renderer API stays in isaacsim.rendering.manager."""
    assert set(vk.__all__) == {
        "RENDERER_ID",
        "AmbientOcclusionSettings",
        "VkConfig",
        "ShadingMode",
        "ShadingSettings",
        "provider_library",
    }
    imported: dict[str, object] = {}
    exec("from isaacsim.rendering.lite.vk import *", imported)  # noqa: S102 - the star import under test
    assert set(imported) - {"__builtins__"} == set(vk.__all__)


def test_settings_default_to_lit_without_ambient_occlusion_and_compare_by_value() -> None:
    """Check Lit defaults without ambient occlusion and value semantics of immutable configurations."""
    config = vk.VkConfig()
    assert config.shading == vk.ShadingSettings(
        mode=vk.ShadingMode.LIT, global_illumination=True, shadows=True, reflections=True
    )
    assert config.ambient_occlusion == vk.AmbientOcclusionSettings(
        enabled=False, radius=0.6, bias=0.02, intensity=1.0, strength=1.0
    )
    assert config.ambient_occlusion == vk.AmbientOcclusionSettings()
    # Properties return copies, so a configuration cannot change after it is applied.
    config.shading.mode = vk.ShadingMode.UNLIT
    config.ambient_occlusion.enabled = True
    assert config == vk.VkConfig()
    assert hash(config) == hash(vk.VkConfig())
    diffuse = vk.VkConfig(shading=vk.ShadingSettings(mode=vk.ShadingMode.DIFFUSE))
    assert diffuse != config
    assert config != vk.VkConfig(ambient_occlusion=vk.AmbientOcclusionSettings(radius=0.5))
    assert config != vk.VkConfig(library="/elsewhere/libovrtx-dynamic.so")
    assert config != object()
    assert len({config, vk.VkConfig(), diffuse}) == 2
    # The settings structs are mutable, so they compare by value but cannot be hashed.
    with pytest.raises(TypeError):
        hash(vk.ShadingSettings())
    with pytest.raises(TypeError):
        hash(vk.AmbientOcclusionSettings())
    assert "mode=ShadingMode.DIFFUSE" in repr(diffuse) and "radius=0.6," in repr(diffuse)
    assert isinstance(config, registration.ProviderConfig)


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("radius", 0.0),
        ("radius", 2e4),
        ("bias", -0.1),
        ("bias", 1.5),
        ("intensity", -1.0),
        ("intensity", 9.0),
        ("strength", 1.1),
        ("strength", float("nan")),
        ("radius", float("inf")),
    ],
)
def test_out_of_range_ambient_occlusion_is_rejected(field: str, value: float) -> None:
    """Values the provider would clamp, or read as "keep the current value", are rejected.

    Args:
        field: Ambient occlusion setting.
        value: Out-of-range value.
    """
    with pytest.raises(ValueError, match=f"ambient occlusion {field} must be in"):
        vk.VkConfig(ambient_occlusion=vk.AmbientOcclusionSettings(**{field: value}))


SETTINGS_SCENE = SIMULATION_STAGE_HEADER + """def Xform "World"
{
    def Cube "Cube"
    {
        double size = 2
        color3f[] primvars:displayColor = [(1, 0, 0)]
        double3 xformOp:translate = (0, 0, 1)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Cube "Ground"
    {
        double size = 1
        color3f[] primvars:displayColor = [(0.8, 0.8, 0.8)]
        double3 xformOp:scale = (20, 20, 0.1)
        uniform token[] xformOpOrder = ["xformOp:scale"]
    }
    def DistantLight "Sun"
    {
        float inputs:intensity = 1000
        float inputs:angle = 1
        double3 xformOp:rotateXYZ = (30, 20, 0)
        uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
    }
    def DomeLight "Dome"
    {
        float inputs:intensity = 1000
    }
    def Camera "Camera"
    {
        float focalLength = 24
        double3 xformOp:translate = (0, -8, 6)
        double3 xformOp:rotateXYZ = (55, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
    }
}
def Scope "Render"
{
    def RenderProduct "Product"
    {
        rel camera = </World/Camera>
        rel orderedVars = [</Render/Product/LdrColor>]
        uniform int2 resolution = (128, 96)

        def RenderVar "LdrColor"
        {
            uniform string sourceName = "LdrColor"
            uniform token dataType = "color4f"
        }
    }
}
"""


def _settle(simulation: orchestration.Simulation, context: LocalContext, steps: int = 3) -> np.ndarray:
    """Render a few frames, so temporal effects settle, and return the last frame's RGB pixels.

    Args:
        simulation: Simulation with a Vulkan renderer of ``PRODUCT``.
        context: Context over the simulation's stage.
        steps: Frames to render.

    Returns:
        The last frame's RGB channels as integers.
    """
    for _ in range(steps):
        simulation.step(FRAME)
    frame = context.read(COLOR, frames.frame_attribute(PRODUCT))
    return np.asarray(frame[1].numpy()[0])[..., :3].astype(int).copy()


def _difference(first: np.ndarray, second: np.ndarray) -> float:
    """Return the mean absolute difference of two frames, in 8-bit levels.

    Args:
        first: Frame pixels.
        second: Frame pixels.

    Returns:
        Mean absolute difference.
    """
    return float(np.abs(first - second).mean())


def _peak_difference(first: np.ndarray, second: np.ndarray) -> float:
    """Return the mean difference of the 1% of pixels that differ most, in 8-bit levels.

    Shadow and ambient occlusion changes cover a small part of the frame, which a whole-frame mean dilutes.

    Args:
        first: Frame pixels.
        second: Frame pixels.

    Returns:
        Mean of the largest 1% of per-pixel differences, each the largest over its channels.
    """
    differences = np.sort(np.abs(first - second).max(axis=-1), axis=None)
    return float(differences[-max(1, differences.size // 100) :].mean())


def test_settings_apply_when_created_and_when_replaced() -> None:
    """Settings apply to the renderer when it is created and to the next frame after each replacement."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SETTINGS_SCENE)
    _STAGES.append(stage)
    diffuse = vk.VkConfig(shading=vk.ShadingSettings(mode=vk.ShadingMode.DIFFUSE))
    config = _vulkan_config(diffuse)
    renderer = manager.make_renderer(config)
    lit = vk.VkConfig()
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("viewport", renderer, position=1)
        created = _settle(simulation, context, steps=5)
        renderer.set_provider_config(lit)
        # The renderer keeps a copy, not the Python object it was given.
        assert renderer.provider_config == lit and renderer.provider_config is not lit
        assert config.provider_config == diffuse
        reference = _settle(simulation, context)
        assert _difference(created, reference) > 10, "the settings it was created with did not apply"
        variants = {
            "unlit": vk.ShadingSettings(mode=vk.ShadingMode.UNLIT),
            "global illumination": vk.ShadingSettings(global_illumination=False),
            "shadows": vk.ShadingSettings(shadows=False),
            "reflections": vk.ShadingSettings(reflections=False),
        }
        changed = {name: vk.VkConfig(shading=shading) for name, shading in variants.items()}
        changed["ambient occlusion"] = vk.VkConfig(ambient_occlusion=vk.AmbientOcclusionSettings(enabled=True))
        changed["ambient occlusion intensity"] = vk.VkConfig(
            ambient_occlusion=vk.AmbientOcclusionSettings(enabled=True, radius=2.0, intensity=8.0)
        )
        for name, settings in changed.items():
            renderer.set_provider_config(settings)
            assert _peak_difference(_settle(simulation, context), reference) > 5, f"{name} did not change the frame"
            # Every replacement sets all settings, so returning to the defaults restores the frame.
            renderer.set_provider_config(lit)
            assert _difference(_settle(simulation, context), reference) < 1.5, f"{name} outlived its replacement"
        renderer.set_provider_config(diffuse)
        assert _difference(_settle(simulation, context), created) < 1.5


def _sun_only_frame(angle: float, normalize: bool | None) -> np.ndarray:
    """Render ``SETTINGS_SCENE`` lit only by its sun, with the sun's angle and normalize authored.

    Args:
        angle: Angular diameter of the sun, in degrees.
        normalize: Value of the sun's ``inputs:normalize``, or None to leave it unauthored.

    Returns:
        The settled frame's RGB pixels.
    """
    dome = '    def DomeLight "Dome"\n    {\n        float inputs:intensity = 1000\n    }\n'
    sun = "        float inputs:angle = 1\n"
    assert dome in SETTINGS_SCENE and sun in SETTINGS_SCENE
    authored = "" if normalize is None else f"        bool inputs:normalize = {int(normalize)}\n"
    scene = SETTINGS_SCENE.replace(dome, "").replace(sun, f"        float inputs:angle = {angle}\n{authored}")
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("viewport", manager.make_renderer(_vulkan_config()), position=1)
        return _settle(simulation, context)


def test_a_distant_light_intensity_is_illuminance_whatever_its_angle() -> None:
    """A sun lights the ground as brightly at any angle, normalized or not, so a small sun is not lost."""
    reference = _sun_only_frame(0.53, normalize=True)
    # The rows nearest the camera show the sunlit grey ground.
    assert reference[-24:].mean() > 60, f"the sun barely lights the ground: {reference[-24:].mean():.1f}"
    for angle, normalize in ((0.53, None), (0.53, False), (4.0, False), (4.0, True)):
        frame = _sun_only_frame(angle, normalize)
        assert _difference(frame, reference) < 3, f"angle {angle}, normalize {normalize} changed the sun's brightness"


def test_replacements_must_name_the_provider_and_keep_settings_when_rejected() -> None:
    """A replacement for another library is rejected without changing the settings that render."""
    from isaacsim.common.exceptions import StatusCode, StatusError

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    _STAGES.append(stage)
    renderer = manager.make_renderer(_vulkan_config())
    with orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation:
        simulation.create()
        simulation.attach_participant("viewport", renderer, position=1)
        simulation.step(FRAME)
        for other in (
            vk.VkConfig(library="/providers/libovrtx-dynamic.so"),
            registration.ProviderConfig(str(vk.provider_library())),
        ):
            with pytest.raises(StatusError) as rejected:
                renderer.set_provider_config(other)
            assert rejected.value.code == StatusCode.INVALID_ARGUMENT
        assert renderer.provider_config == vk.VkConfig()
        simulation.step(FRAME)


def test_the_default_library_rejects_vulkan_settings() -> None:
    """Settings need the Vulkan extensions, so naming another library with them fails initialization."""
    import isaacsim.rendering.full.rtx  # noqa: F401 - loads the RTX runtime that the default library needs
    from isaacsim.common.exceptions import StatusError
    from isaacsim.common.system import find_package_directory

    default_library = find_package_directory("ovrtx") / "bin" / get_shared_library_file_name("ovrtx-dynamic")
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    _STAGES.append(stage)
    config = _vulkan_config(vk.VkConfig(library=str(default_library)))
    with orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation:
        simulation.create()
        simulation.attach_participant("viewport", manager.make_renderer(config), position=1)
        with pytest.raises(StatusError, match="lacks the Vulkan settings extensions"):
            simulation.step(FRAME)


def test_renders_beside_the_default_ovrtx_library() -> None:
    """An ovrtx renderer and a Vulkan renderer each render their own product of the same stage in one process."""
    import isaacsim.rendering.full.rtx as rtx

    second_product = "/Extra/Second"
    scene = SCENE + f"""
def Scope "Extra"
{{
    def RenderProduct "Second"
    {{
        rel camera = </World/Camera>
        rel orderedVars = [<{second_product}/LdrColor>]
        uniform int2 resolution = (64, 48)

        def RenderVar "LdrColor"
        {{
            uniform string sourceName = "LdrColor"
            uniform token dataType = "color4f"
        }}
    }}
}}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    rate = RationalRate(60, 1)
    default_config = manager.RendererConfig()
    default_config.render_products = [PRODUCT]
    default_config.rate = rate
    default_config.provider_config = rtx.RtxConfig()
    vulkan_config = _vulkan_config()
    vulkan_config.render_products = [second_product]
    vulkan_renderer = manager.make_renderer(vulkan_config)

    def read_products() -> list[np.ndarray]:
        """Return the RGB channels of each product's last frame, the RTX product first."""
        images = []
        for product in (PRODUCT, second_product):
            frame = context.read(f"{product}/LdrColor", frames.frame_attribute(product))
            assert frames.decode_frame_metadata(frame[0]).output_ordinal > 0
            pixels = np.asarray(frame[1].numpy()[0])
            assert pixels.shape == (48, 64, 4)
            images.append(pixels[..., :3].astype(int).copy())
        return images

    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("viewport", manager.make_renderer(default_config), position=1)
        simulation.attach_participant("viewport_1", vulkan_renderer, position=2)
        for _ in range(4):
            simulation.step(FRAME)
        before = read_products()
        # Only the Vulkan renderer has these settings, so only its product changes.
        vulkan_renderer.set_provider_config(vk.VkConfig(shading=vk.ShadingSettings(mode=vk.ShadingMode.UNLIT)))
        for _ in range(4):
            simulation.step(FRAME)
        after = read_products()
    for image in before:
        center = image[24, 32]
        assert center[0] > center[1] and center[0] > center[2], f"cube center is not red: {center}"
    # Unlit shows the cube's display color exactly, so only the product that Vulkan renders turns pure red; the RTX
    # product stays lit. RTX frames vary slightly from frame to frame, so the pairing is checked by content.
    vulkan_center, rtx_center = after[1][24, 32], after[0][24, 32]
    assert vulkan_center[0] >= 250 and max(vulkan_center[1:]) <= 5, f"Vulkan product is not unlit: {vulkan_center}"
    assert min(rtx_center[1:]) >= 20, f"Unlit shading reached the RTX product: {rtx_center}"
    # Both renderer libraries are loaded: the ovrtx package's and the bundled provider.
    loaded = _loaded_renderer_libraries()
    assert len(loaded) == 2, loaded
    assert any(os.path.samefile(path, vk.provider_library()) for path in loaded)


def _loaded_renderer_libraries() -> set[str]:
    """Return the paths of the OVRTX C ABI libraries loaded in this process.

    Returns:
        Paths of the default library and of loaded providers.
    """
    if sys.platform == "win32":
        import ctypes
        from ctypes import wintypes

        # Private handles with explicit types, so 64-bit handles pass intact and shared ctypes objects stay untouched.
        kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        psapi = ctypes.WinDLL("psapi", use_last_error=True)
        kernel32.GetCurrentProcess.restype = wintypes.HANDLE
        kernel32.GetCurrentProcess.argtypes = ()
        kernel32.GetModuleFileNameW.restype = wintypes.DWORD
        kernel32.GetModuleFileNameW.argtypes = (wintypes.HMODULE, wintypes.LPWSTR, wintypes.DWORD)
        psapi.EnumProcessModules.restype = wintypes.BOOL
        psapi.EnumProcessModules.argtypes = (
            wintypes.HANDLE,
            ctypes.POINTER(wintypes.HMODULE),
            wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD),
        )
        modules = (wintypes.HMODULE * 4096)()
        needed = wintypes.DWORD()
        listed = psapi.EnumProcessModules(
            kernel32.GetCurrentProcess(), modules, ctypes.sizeof(modules), ctypes.byref(needed)
        )
        assert listed, f"EnumProcessModules failed: {ctypes.get_last_error()}"
        name = ctypes.create_unicode_buffer(32768)
        paths = set()
        for module in modules[: needed.value // ctypes.sizeof(wintypes.HMODULE)]:
            if kernel32.GetModuleFileNameW(module, name, len(name)):
                paths.add(name.value)
        return {path for path in paths if Path(path).name.lower() in _RENDERER_LIBRARY_NAMES}
    with open("/proc/self/maps", encoding="utf-8") as maps:
        return {line.split()[-1] for line in maps if Path(line.rstrip().split()[-1]).name in _RENDERER_LIBRARY_NAMES}


#: File names of the default OVRTX library and the Vulkan provider.
_RENDERER_LIBRARY_NAMES = {
    get_shared_library_file_name(name).lower() for name in ("ovrtx-dynamic", "isaacsim-rendering-lite-vk-provider")
}


#: Defines ``native(name)``, which reads the process environment natively: os.environ does not reread variables that
#: native code sets, and ``result(name, value)``, which prints a value for ``_run_isolated`` to collect.
_ISOLATED_HELPERS = """
import ctypes
import sys


def native(name):
    if sys.platform == "win32":
        buffer = ctypes.create_unicode_buffer(32768)
        if not ctypes.windll.kernel32.GetEnvironmentVariableW(name, buffer, len(buffer)):
            return None
        return buffer.value
    libc = ctypes.CDLL(None)
    libc.getenv.restype = ctypes.c_char_p
    value = libc.getenv(name.encode())
    return None if value is None else value.decode()


def result(name, value):
    print(f"RESULT {name}={value!r}", flush=True)
"""


def _run_isolated(code: str, environment: dict[str, str]) -> dict[str, str]:
    """Run code in a fresh interpreter and collect the values it reports with ``result()``.

    Args:
        code: Python source that may call ``native()`` and ``result()``.
        environment: Environment of the interpreter.

    Returns:
        Reported names and the ``repr`` of their values.
    """
    import subprocess

    result = subprocess.run(
        [sys.executable, "-c", _ISOLATED_HELPERS + code],
        capture_output=True,
        text=True,
        timeout=600,
        check=False,
        env=environment,
    )
    assert result.returncode == 0, result.stdout + result.stderr[-2000:]
    reported = (line.removeprefix("RESULT ") for line in result.stdout.splitlines() if line.startswith("RESULT "))
    return dict(line.split("=", 1) for line in reported)


def _clean_environment(root: Path | None = None) -> dict[str, str]:
    """Return this process's environment without the variables the provider prepares or reads.

    Args:
        root: Provider root to resolve resources from instead of the provider's directory.

    Returns:
        Environment for an isolated interpreter.
    """
    prepared = (
        "USDSHADE_OLD_MDL_SCHEMA_SUPPORT",
        "PXR_MTLX_STDLIB_SEARCH_PATHS",
        "OMNI_USD_RESOLVER_MDL_BUILTIN_PATHS",
        "OMNI_USD_PLUGINS_BASE_PATH",
    )
    environment = {key: value for key, value in os.environ.items() if key not in prepared}
    if root is not None:
        # The provider resolves its MaterialX and MDL resources from this override of its root.
        environment["OMNI_USD_PLUGINS_BASE_PATH"] = str(root)
    return environment


#: Registers Vulkan's schemas, which prepares USD's environment, and reports the variables it prepares.
_REGISTER = """
import isaacsim.rendering.lite.vk as vk
from isaacsim.rendering import manager

manager.register_renderer_schemas(vk.VkConfig())
for name in ("USDSHADE_OLD_MDL_SCHEMA_SUPPORT", "PXR_MTLX_STDLIB_SEARCH_PATHS", "OMNI_USD_RESOLVER_MDL_BUILTIN_PATHS"):
    result(name, native(name))
"""


def test_import_leaves_the_provider_unloaded_and_the_environment_unchanged() -> None:
    """Importing the package neither loads the provider nor changes USD's environment."""
    values = _run_isolated(
        """
import os

import isaacsim.rendering.lite.vk as vk

if sys.platform == "win32":
    kernel32 = ctypes.WinDLL("kernel32")
    kernel32.GetModuleHandleW.restype = ctypes.c_void_p
    kernel32.GetModuleHandleW.argtypes = (ctypes.c_wchar_p,)
    loaded = kernel32.GetModuleHandleW(vk.provider_library().name) is not None
else:
    with open("/proc/self/maps", encoding="utf-8") as maps:
        loaded = os.path.realpath(vk.provider_library()) in maps.read()
result("LOADED", loaded)
result("PREPARED", native("USDSHADE_OLD_MDL_SCHEMA_SUPPORT"))
""",
        _clean_environment(),
    )
    assert values == {"LOADED": "False", "PREPARED": "None"}


@pytest.mark.parametrize(
    ("preset", "existing", "expected"),
    [
        ("/other/library/materialx", (0, 1), "/other/library/materialx"),
        (None, (0, 1), (0, 1)),
        (None, (1,), (1,)),
        (None, (0,), (0,)),
        (None, (), None),
    ],
    ids=["keeps-another-librarys-paths", "names-both", "names-the-package-one", "names-the-shared-one", "names-none"],
)
def test_registration_names_existing_materialx_libraries_unless_another_library_did(
    tmp_path: Path, preset: str | None, existing: tuple[int, ...], expected: str | tuple[int, ...] | None
) -> None:
    """Registering Vulkan names the MaterialX libraries that exist, unless another library already named some."""
    root = tmp_path / "a" / "b"
    root.mkdir(parents=True)
    # Searched in this order: the libraries two levels above the root, then those inside it.
    libraries = [tmp_path / "library" / "materialx", root / "library" / "materialx"]
    for index in existing:
        libraries[index].mkdir(parents=True)
    environment = _clean_environment(root)
    if preset is not None:
        environment["PXR_MTLX_STDLIB_SEARCH_PATHS"] = preset
    values = _run_isolated(_REGISTER, environment)
    if isinstance(expected, tuple):
        expected = os.pathsep.join(str(libraries[index]) for index in expected)
    assert values["USDSHADE_OLD_MDL_SCHEMA_SUPPORT"] == repr("1")
    assert values["PXR_MTLX_STDLIB_SEARCH_PATHS"] == repr(expected)


@pytest.mark.parametrize(
    ("preset", "expected"),
    [
        (None, "a.mdl,b.mdl,c.mdl"),
        ("other.mdl", "other.mdl,a.mdl,b.mdl,c.mdl"),
        ("b.mdl,other.mdl", "b.mdl,other.mdl,a.mdl,c.mdl"),
        ("other.mdl,", "other.mdl,a.mdl,b.mdl,c.mdl"),
    ],
    ids=["names-the-package-ones", "adds-after-another-librarys", "skips-listed-ones", "keeps-one-separator"],
)
def test_registration_adds_packaged_mdl_modules_after_those_another_library_named(
    tmp_path: Path, preset: str | None, expected: str
) -> None:
    """Registering Vulkan names the MDL modules under its root after those another library named, without repeats."""
    # Nested, so the shared MDL directory two levels above the root is inside tmp_path and empty.
    root = tmp_path / "a" / "b"
    (root / "mdl").mkdir(parents=True)
    for name in ("a.mdl", "b.mdl", "c.mdl"):
        (root / "mdl" / name).write_text("mdl 1.3;\n")
    environment = _clean_environment(root)
    if preset is not None:
        environment["OMNI_USD_RESOLVER_MDL_BUILTIN_PATHS"] = preset
    values = _run_isolated(_REGISTER, environment)
    assert values["OMNI_USD_RESOLVER_MDL_BUILTIN_PATHS"] == repr(expected)


#: Isaac Sim's value of each provider variable whose renderer default differs from Isaac Sim's.
ISAAC_SIM_DEFAULTS = {
    "OVR_INDIRECT_LIGHTING": "environment",
    "OVR_EDGE_AA": "0",
    "OVR_DIFFUSE_SKY_VISIBILITY": "0",
    "OVR_IES_NORMALIZE": "0",
    "OVR_MDL_STATIC_STATE": "0",
    "OVR_MDL_URL_MIRROR": "0",
}


def _render_settings_scene(environment: dict[str, str], pixels: Path) -> dict[str, str]:
    """Render ``SETTINGS_SCENE`` with Vulkan in a fresh interpreter and report the provider variables afterwards.

    Args:
        environment: Environment of the interpreter.
        pixels: File that receives the settled frame's RGB pixels.

    Returns:
        The ``repr`` of each variable of ``ISAAC_SIM_DEFAULTS`` after rendering, or of None when it is unset.
    """
    return _run_isolated(
        f"""
from contextlib import closing

import isaacsim.rendering.lite.vk as vk
import isaacsim.simulation as orchestration
import numpy as np
from isaacsim.common import frames
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.rendering import manager

stage = make_usd_context(Backend.OVSTAGE)
stage.create_from_string({SETTINGS_SCENE!r})
config = manager.RendererConfig()
config.render_products = [{PRODUCT!r}]
config.rate = RationalRate(60, 1)
config.provider_config = vk.VkConfig()
with (
    orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
    closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
):
    simulation.create()
    simulation.attach_participant("viewport", manager.make_renderer(config), position=1)
    for _ in range(5):
        simulation.step({FRAME})
    frame = context.read({COLOR!r}, frames.frame_attribute({PRODUCT!r}))
    np.save({str(pixels)!r}, np.asarray(frame[1].numpy()[0])[..., :3].astype(int))
del simulation, context
stage.close()
for name in {list(ISAAC_SIM_DEFAULTS)!r}:
    result(name, native(name))
""",
        environment,
    )


#: The renderer's own default of each variable in ``ISAAC_SIM_DEFAULTS``, where an explicit value can express it.
RENDERER_DEFAULTS = {
    "OVR_INDIRECT_LIGHTING": "scene_probes",
    "OVR_EDGE_AA": "1",
    "OVR_DIFFUSE_SKY_VISIBILITY": "1",
    "OVR_IES_NORMALIZE": "1",
    "OVR_MDL_STATIC_STATE": "1",
    "OVR_MDL_URL_MIRROR": "1",
}
#: The variables whose renderer default changes the pixels of ``SETTINGS_SCENE``.
VISIBLE_DEFAULTS = ("OVR_INDIRECT_LIGHTING", "OVR_EDGE_AA", "OVR_DIFFUSE_SKY_VISIBILITY")


def _environment_without_defaults() -> dict[str, str]:
    """Return ``_clean_environment()`` without renderer settings, so only Isaac Sim's defaults and a test's choices apply.

    Other settings change the frame or the prerequisites of an effect, as ``OVR_ENVIRONMENT_PROBES=0`` does for sky
    visibility; the Vulkan device choice is kept.

    Returns:
        Environment for an isolated interpreter.
    """
    return {
        key: value
        for key, value in _clean_environment().items()
        if not key.startswith("OVR_") or key == "OVR_VULKAN_DEVICE_UUID"
    }


@pytest.fixture(scope="module")
def isaac_sim_frame(tmp_path_factory: pytest.TempPathFactory) -> np.ndarray:
    """Render ``SETTINGS_SCENE`` in an environment that sets none of the variables, which take Isaac Sim's values.

    Args:
        tmp_path_factory: Factory of the directory that receives the frame.

    Returns:
        The settled frame's RGB pixels.
    """
    pixels = tmp_path_factory.mktemp("isaac_sim_defaults") / "unset.npy"
    reported = _render_settings_scene(_environment_without_defaults(), pixels)
    assert reported == {name: repr(value) for name, value in ISAAC_SIM_DEFAULTS.items()}
    return np.load(pixels)


def test_renderers_take_isaac_sim_defaults_for_unset_and_empty_variables(
    isaac_sim_frame: np.ndarray, tmp_path: Path
) -> None:
    """The provider sets Isaac Sim's value of each variable the environment leaves unset or empty."""
    environment = _environment_without_defaults() | dict.fromkeys(ISAAC_SIM_DEFAULTS, "")
    reported = _render_settings_scene(environment, tmp_path / "empty.npy")
    assert reported == {name: repr(value) for name, value in ISAAC_SIM_DEFAULTS.items()}
    assert _difference(np.load(tmp_path / "empty.npy"), isaac_sim_frame) == 0


@pytest.mark.parametrize("name", list(ISAAC_SIM_DEFAULTS))
def test_renderers_keep_a_value_the_environment_sets(name: str, isaac_sim_frame: np.ndarray, tmp_path: Path) -> None:
    """A value the environment sets wins over Isaac Sim's, and changes the frame where the scene shows its effect."""
    value = RENDERER_DEFAULTS[name]
    reported = _render_settings_scene(_environment_without_defaults() | {name: value}, tmp_path / "chosen.npy")
    assert reported == {key: repr(value if key == name else default) for key, default in ISAAC_SIM_DEFAULTS.items()}
    if name in VISIBLE_DEFAULTS:
        assert _peak_difference(np.load(tmp_path / "chosen.npy"), isaac_sim_frame) > 2, f"{name}={value} did not apply"


def test_deprecated_read_results_name_the_ovstage_group_release() -> None:
    """The deprecated read-result calls point callers at the OVStage call that releases fetched groups."""
    import subprocess
    import textwrap

    code = textwrap.dedent(f"""
        import ctypes
        import os
        import sys

        # Importing the package loads the libraries the provider links.
        import isaacsim.rendering.lite.vk

        if sys.platform == "win32":
            os.add_dll_directory({str(vk.provider_library().parent)!r})
        provider = ctypes.CDLL({str(vk.provider_library())!r})

        class Handle(ctypes.Structure):
            _fields_ = [("raw_id", ctypes.c_uint64)]

        class Sync(ctypes.Structure):
            _fields_ = [("stream", ctypes.c_size_t), ("wait_event", ctypes.c_size_t)]

        provider.ovrtx_fetch_read_result.argtypes = [ctypes.c_void_p, Handle, Handle, ctypes.c_void_p]
        provider.ovrtx_release_read_result.argtypes = [ctypes.c_void_p, Handle, Sync]
        # Both reject the null renderer after warning once.
        provider.ovrtx_fetch_read_result(None, Handle(1), Handle(0), None)
        provider.ovrtx_release_read_result(None, Handle(1), Sync(0, 0))
    """)
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=600, check=False)
    assert result.returncode == 0, result.stdout + result.stderr[-2000:]
    warnings = [line for line in result.stderr.splitlines() if "deprecated: ovrtx_" in line]
    assert len(warnings) == 2, result.stderr
    for warning in warnings:
        assert "ovstage_release_groups" in warning, warning


def test_a_provider_loaded_after_release_cannot_start_a_renderer_system() -> None:
    """Releasing the renderer system is final, also for a renderer library that loads afterwards."""
    import subprocess
    import sys
    import textwrap

    code = textwrap.dedent(f"""
        import isaacsim.simulation as orchestration
        import isaacsim.rendering.lite.vk as vk
        from isaacsim.common.exceptions import StatusError
        from isaacsim.context.usd import Backend, make_usd_context
        from isaacsim.rendering import manager

        manager.release_renderer_system()
        stage = make_usd_context(Backend.OVSTAGE)
        stage.create_from_string({SCENE!r})
        config = manager.RendererConfig()
        config.render_products = [{PRODUCT!r}]
        config.rate = orchestration.RationalRate(60, 1)
        config.provider_config = vk.VkConfig()
        try:
            with orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation:
                simulation.create()
                simulation.attach_participant("viewport", manager.make_renderer(config), position=1)
                simulation.step({FRAME})
        except StatusError as error:
            print("REFUSED", error, flush=True)
    """)
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=600, check=False)
    assert "REFUSED" in result.stdout and "released" in result.stdout, result.stdout + result.stderr[-2000:]


@pytest.mark.parametrize(("width", "height"), [(64, 48), (647, 491)])
def test_renders_lit_cube_against_background(width: int, height: int) -> None:
    """Render the cube into a published color frame, including a large CPU readback.

    Args:
        width: Output width in pixels.
        height: Output height in pixels.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    scene = SCENE.replace("(64, 48)", f"({width}, {height})")
    if width == 64:
        # An unauthored clipping range must keep this nearby cube visible.
        scene = scene.replace("double size = 2", "double size = 0.1").replace("(0, 0, 10)", "(0, 0, 0.5)")
    stage.create_from_string(scene)
    _STAGES.append(stage)
    config = _vulkan_config()
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("viewport", manager.make_renderer(config), position=1)
        simulation.step(FRAME)
        frame = context.read(COLOR, frames.frame_attribute(PRODUCT))
        assert frames.decode_frame_metadata(frame[0]).output_ordinal > 0
        pixels = np.asarray(frame[1].numpy()[0])
    assert pixels.shape == (height, width, 4)
    center = pixels[height // 2, width // 2, :3].astype(int)
    corner = pixels[0, 0, :3].astype(int)
    assert center[0] > center[1] and center[0] > center[2], f"cube center is not red: {center}"
    assert np.abs(center - corner).sum() > 30, f"cube is indistinguishable from the background: {center} {corner}"
    # The background spans the full byte range, including the remainder of the final copy range.
    np.testing.assert_array_equal(pixels[[height // 3, 2 * height // 3, height - 1], 0], np.tile(pixels[0, 0], (3, 1)))
    np.testing.assert_array_equal(pixels[-1, -1], pixels[0, 0])


@pytest.mark.parametrize("provider", ["lite.vk", "lite.gl"])
def test_new_render_attribute_after_physics_leaves_the_transform_path(
    provider: str, monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str]
) -> None:
    """Read a render field a runtime edit introduces after a run of transform-only physics frames.

    A participant writes between physics and the renderer, so the frames read physics poses as transform changes
    rather than through the physics journal. The frame that carries the new field must read it from the stage.

    Args:
        provider: Renderer consuming the scene updates; both report the provider core's scene-update diagnostics.
        monkeypatch: Test-local diagnostic configuration.
        capfd: Captured native update diagnostics.
    """
    import re

    from isaacsim.common.exceptions import StatusCode, StatusError
    from isaacsim.common.interfaces import ISimulationView
    from isaacsim.simulation import PythonParticipant

    pytest.importorskip("isaacsim.physics_engines.physx")
    from isaacsim.physics.manager import PhysicsConfig, make_physics

    monkeypatch.setenv("OVR_PROFILE_NATIVE_PHASES", "1")
    monkeypatch.delenv("OVR_VERIFY_JOURNAL", raising=False)
    scene = SCENE.replace("        color3f[] primvars:displayColor = [(1, 0, 0)]\n", "")
    scene += """
def PhysicsScene "PhysicsScene" {}
def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]) {
    double size = 1
    double3 xformOp:translate = (20, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    # No source prim supplies the field that the renderer will need after the edit.
    assert "primvars:displayColor" not in scene
    with pytest.raises(StatusError) as missing:
        stage.read("/World/Cube", "primvars:displayColor")
    assert missing.value.code == StatusCode.INVALID_ARGUMENT and "absent" in missing.value.details
    author_color = False

    def edit_after_physics(view: ISimulationView) -> Iterator[None]:
        nonlocal author_color
        while True:
            if author_color:
                view.write("/World/Cube", "primvars:displayColor", np.array([[0.0, 1.0, 0.0]], dtype=np.float32))
                author_color = False
            yield

    physics = PhysicsConfig()
    physics.engine = "physx"
    config = _vulkan_config(vk.VkConfig(shading=vk.ShadingSettings(mode=vk.ShadingMode.UNLIT)))
    if provider == "lite.gl":
        from isaacsim.rendering.lite.gl import GlConfig

        config.provider_config = GlConfig()
    config.cpu_readback = True
    config.gpu_presentation = False
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("physics", make_physics(physics), position=1)
        simulation.attach_participant("edit", PythonParticipant(edit_after_physics), position=2)
        simulation.attach_participant("renderer", manager.make_renderer(config), position=3)

        def capture(previous: int) -> tuple[object, np.ndarray]:
            for _ in range(8):
                simulation.step(FRAME)
                try:
                    frame = context.read(COLOR, frames.frame_attribute(PRODUCT))
                except StatusError as error:
                    if _unpublished(error):
                        continue
                    raise
                pixels = frame[1].numpy()[0]
                metadata = frames.decode_frame_metadata(frame[0])
                if pixels.shape == (48, 64, 4) and metadata.output_ordinal > previous:
                    return metadata, pixels.copy()
            pytest.fail("Renderer did not publish the next actual color capture")

        ordinal = 0
        for _ in range(24):
            initial_capture, initial = capture(ordinal)
            ordinal = initial_capture.output_ordinal
        warm = capfd.readouterr().err
        # Physics frames read only their transforms.
        warm_modes = re.findall(r"^OVRSCENECHANGE ordinal=\d+ mode=(\S+)", warm, re.MULTILINE)
        assert "transform" in warm_modes and "full" not in warm_modes[1:], warm_modes
        assert "OVRJOURNALVERIFY" not in warm
        with pytest.raises(StatusError) as missing:
            stage.read("/World/Cube", "primvars:displayColor")
        assert missing.value.code == StatusCode.INVALID_ARGUMENT and "absent" in missing.value.details
        author_color = True
        edited_capture, edited = capture(ordinal)
        center = edited[24, 32, :3].astype(int)
        assert center[1] > max(center[0], center[2]) + 40, center
        assert not np.array_equal(edited, initial)
        diagnostics = capfd.readouterr().err
        committed = re.findall(
            rf"^OVRSCENECHANGE ordinal={edited_capture.input_ordinal} mode=(\S+)", diagnostics, re.MULTILINE
        )
        # The new field is not a transform, so the frame reads changed values or the whole scene.
        assert committed and committed[-1] in ("delta", "full"), committed
        assert "OVRJOURNALVERIFY" not in diagnostics


@pytest.mark.parametrize("provider", ["lite.vk", "lite.gl"])
@pytest.mark.parametrize(
    "pipeline",
    [
        "adjacent",
        "adjacent_pattern",
        "adjacent_large_scene",
        "read_only_tail",
        "read_only_long_tail",
        "read_only_long_tail_scaled",
        "late_edits",
        "late_long_tail",
        "late_world",
    ],
)
def test_simulation_frames_apply_runtime_edits_after_physics_journals(
    pipeline: str, provider: str, monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str]
) -> None:
    """Runtime edits survive physics journals and participants between physics and rendering.

    Args:
        pipeline: Whether rendering follows physics directly (also on a large stage), follows a reader, or follows
            runtime edits, which ``late_world`` ends with a deprecated ``omni:fabric:worldMatrix`` write.
        provider: Renderer consuming the scene updates; both report the provider core's scene-update diagnostics.
        monkeypatch: Test-local environment changes.
        capfd: Captured native renderer diagnostics.
    """
    import re
    from collections.abc import Callable

    from isaacsim.common.interfaces import ISimulationView
    from isaacsim.simulation import PythonParticipant

    pytest.importorskip("isaacsim.physics_engines.physx")
    from isaacsim.physics.manager import PhysicsConfig, make_physics

    monkeypatch.setenv("OVR_PROFILE_NATIVE_PHASES", "1")
    # Keep several publications pending before a complete reread checks their accumulated fold.
    monkeypatch.setenv("OVR_VERIFY_JOURNAL", "7")
    if pipeline == "adjacent_pattern":
        monkeypatch.setenv("OVR_JOURNAL_PATTERN_PROOF", "1")
    if pipeline == "adjacent_large_scene":
        # A large stage trusts stage notifications by default. The renderer receives a standard update every frame, which
        # the stage input record lets it skip unless the frame's writes may change structure, as clones and removals do.
        monkeypatch.setenv("OVR_LARGE_SCENE", "1")

    scene = SCENE.replace(
        "rel orderedVars = [</Render/Product/LdrColor>]",
        "rel orderedVars = [</Render/Product/LdrColor>, </Render/Product/Depth>]",
    ).replace(
        '        def RenderVar "LdrColor"',
        '        def RenderVar "Depth" {\n string sourceName = "DistanceToImagePlaneSD"\n }\n'
        '        def RenderVar "LdrColor"',
    )
    scene += """
def Xform "Offset" {
    double3 xformOp:translate = (20, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def PhysicsScene "PhysicsScene" {}
def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]) {
    double size = 1
    double3 xformOp:translate = (20, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""
    if pipeline.endswith("_scaled"):
        scene = scene.replace(
            "    double size = 1\n    double3 xformOp:translate = (20, 0, 0)\n"
            '    uniform token[] xformOpOrder = ["xformOp:translate"]',
            "    double size = 1\n    double3 xformOp:translate = (20, 0, 0)\n"
            "    double3 xformOp:scale = (0.4, 0.4, 0.4)\n"
            '    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]\n'
            '    def Camera "MountedCamera" {\n'
            "        double3 xformOp:translate = (0, 0, 2)\n"
            '        uniform token[] xformOpOrder = ["xformOp:translate"]\n'
            "    }",
        )
        scene += """
def RenderProduct "MountedProduct" {
    rel camera = </Body/MountedCamera>
    rel orderedVars = [</Render/Product/LdrColor>]
    uniform int2 resolution = (64, 48)
}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    actions: list[Callable[[ISimulationView], None]] = []

    def edit(view: ISimulationView) -> Iterator[None]:
        while True:
            if actions:
                actions.pop(0)(view)
            yield

    def observe(view: ISimulationView) -> Iterator[None]:
        """Read camera state after physics without changing the rendered scene.

        Args:
            view: Current simulation activation.
        """
        while True:
            view.read("/World/Camera", "focalLength")
            yield

    def clone(view: ISimulationView) -> None:
        view.clone_prim("/World/Cube", ["/World/Clone"])

    def replace(view: ISimulationView) -> None:
        view.remove_prim("/World/Clone")
        view.clone_prim("/World/Cube", ["/World/Replacement"])

    def move_replacement(view: ISimulationView) -> None:
        view.write("/World/Replacement", "omni:xform", np.eye(4).reshape(1, 4, 4))
        view.write("/World/Replacement", "size", [6.0])

    def reparent_out(view: ISimulationView) -> None:
        view.clone_prim("/World/Clone", ["/Offset/Clone"])
        view.remove_prim("/World/Clone")

    def reparent_back(view: ISimulationView) -> None:
        view.clone_prim("/Offset/Clone", ["/World/Clone"])
        view.remove_prim("/Offset/Clone")

    physics_config = PhysicsConfig()
    physics_config.engine = "physx"
    renderer_config = _vulkan_config()
    if provider == "lite.gl":
        from isaacsim.rendering.lite.gl import GlConfig

        renderer_config.provider_config = GlConfig()
        renderer_config.cpu_readback = True
        renderer_config.gpu_presentation = False
        monkeypatch.setenv("ISAACSIM_LITE_GL_PROFILE", "1")
    if pipeline.endswith("_scaled"):
        renderer_config.render_products = [PRODUCT, "/MountedProduct"]
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant(
            "edits", PythonParticipant(edit), position=2 if pipeline.startswith("late_") else 1
        )
        simulation.attach_participant(
            "physics", make_physics(physics_config), position=1 if pipeline.startswith("late_") else 2
        )
        tail_count = 0 if pipeline.startswith("adjacent") else 6 if "long_tail" in pipeline else 1
        for index in range(tail_count):
            simulation.attach_participant(f"observe_{index}", PythonParticipant(observe), position=3 + index)
        simulation.attach_participant("renderer", manager.make_renderer(renderer_config), position=3 + tail_count)

        def depth() -> float:
            simulation.step(FRAME)
            frame = context.read("/Render/Product/Depth", frames.frame_attribute(PRODUCT))
            pixels = frame[1].numpy()[0]
            assert pixels.ndim == 3, capfd.readouterr().err
            return float(pixels[24, 32, 0])

        for _ in range(16):
            assert depth() == pytest.approx(9.0, rel=1e-3)
        diagnostics = capfd.readouterr().err
        if pipeline.startswith("adjacent"):
            # Rendering follows physics directly, so its frames take the physics journal. The stage input record
            # certifies that only the journal's producer wrote them, so they need no residual proof, except on the
            # steps OVR_VERIFY_JOURNAL verifies, which prove their window (by pattern for adjacent_pattern). Only a
            # proof reports a history frontier.
            journal_steps = "\n".join(re.findall(r"^OVR(?:JOURNAL|SCENECHANGE)[^\n]*", diagnostics, re.MULTILINE)[-16:])
            assert re.search(
                r"^OVRJOURNAL ordinal=\d+ entries=.* frontier=0 .* proof_ms=0\.000 ", diagnostics, re.MULTILINE
            ), journal_steps
            verified = re.findall(r"^OVRJOURNALVERIFY ordinal=(\d+) ", diagnostics, re.MULTILINE)
            proven = re.findall(r"^OVRJOURNAL ordinal=(\d+) entries=.* frontier=[1-9]\d* ", diagnostics, re.MULTILINE)
            assert verified and set(verified) <= set(proven), (verified, proven, journal_steps)
            assert "OVRJOURNALVERIFY" in diagnostics, "\n".join(
                re.findall(r"^OVR(?:JOURNAL|SCENECHANGE)[^\n]*", diagnostics, re.MULTILINE)[-32:]
            )
        else:
            # A participant between physics and rendering keeps the journal out of the window; the frames still read
            # only the transforms that changed.
            modes = re.findall(r"^OVRSCENECHANGE ordinal=\d+ mode=(\S+)", diagnostics, re.MULTILINE)
            assert "transform" in modes and "full" not in modes[1:], modes
        assert "acquired=0" not in diagnostics
        assert not re.search(r"\bmaterial=[1-9]", diagnostics)
        moved = np.eye(4).reshape(1, 4, 4)
        moved[0, 3, 0] = 20.0
        actions.append(lambda view: view.write("/World/Cube", "omni:xform", moved))
        assert depth() == np.inf
        if "long_tail" in pipeline:
            diagnostics = capfd.readouterr().err
            assert re.search(r"^OVRSCENECHANGE ordinal=\d+ mode=", diagnostics, re.MULTILINE), diagnostics
            assert not re.search(r"^OVRJOURNAL ordinal=\d+ entries=", diagnostics, re.MULTILINE)
        actions.append(clone)
        assert depth() == np.inf
        actions.append(lambda view: view.write("/World/Clone", "omni:xform", np.eye(4).reshape(1, 4, 4)))
        assert depth() == pytest.approx(9.0, rel=1e-3)
        actions.append(lambda view: view.write("/World/Clone", "size", [4.0]))
        assert depth() == pytest.approx(8.0, rel=1e-3)
        actions.append(lambda view: view.write("/World/Clone", "visibility", ["invisible"]))
        assert depth() == np.inf
        actions.append(lambda view: view.write("/World/Clone", "visibility", ["inherited"]))
        assert depth() == pytest.approx(8.0, rel=1e-3)
        actions.append(reparent_out)
        assert depth() == np.inf
        actions.append(reparent_back)
        assert depth() == pytest.approx(8.0, rel=1e-3)
        actions.append(replace)
        assert depth() == np.inf
        actions.append(move_replacement)
        assert depth() == pytest.approx(7.0, rel=1e-3)
        actions.append(lambda view: view.remove_prim("/World/Replacement"))
        assert depth() == np.inf
        if pipeline.startswith("late_"):
            # A renderer must honor a late world write over the physics journal. Writing the derived
            # omni:fabric:worldMatrix is deprecated; it stays accepted for compatibility.
            driver_attribute = "omni:fabric:worldMatrix" if pipeline == "late_world" else "omni:xform"
            capfd.readouterr()
            actions.append(lambda view: view.write("/Body", driver_attribute, np.eye(4).reshape(1, 4, 4)))
            driver_depth = depth()
            assert driver_depth == pytest.approx(9.5, rel=1e-3)
            diagnostics = capfd.readouterr().err
            assert not re.search(r"^OVRJOURNAL ordinal=\d+ entries=", diagnostics, re.MULTILINE)
            assert "acquired=0" not in diagnostics
            assert not re.search(r"\bmaterial=[1-9]", diagnostics)
        diagnostics = capfd.readouterr().err
        assert "acquired=0" not in diagnostics
        assert not re.search(r"\bmaterial=[1-9]", diagnostics)


@pytest.mark.parametrize("provider", ["full.rtx", "lite.vk", "lite.gl"])
@pytest.mark.parametrize("read_only_tail", [0, 8])
def test_a_same_value_child_world_keeps_its_written_world_as_ovrtx_does(provider: str, read_only_tail: int) -> None:
    """Keep a child's written world when its parent's world moves at the same ordinal, as OVRTX renders it.

    The child's write restates the world OVStage derived from its ancestors' locals before the parent moved. Every
    renderer library takes the written world. Writing ``omni:fabric:worldMatrix`` is deprecated in favor of
    ``omni:xform``; renderers keep accepting it for compatibility with clients that still write it.

    Args:
        provider: Renderer library to exercise.
        read_only_tail: Participants that advance history after the writes.
    """
    from isaacsim.common.exceptions import StatusError
    from isaacsim.simulation import PythonParticipant

    def observe(view):
        while True:
            view.read("/World/Camera", "focalLength")
            yield

    scene = (
        SCENE.replace(
            """    def Cube "Cube"
    {
        double size = 2
        color3f[] primvars:displayColor = [(1, 0, 0)]
    }""",
            """    def Xform "Rig"
    {
        def Cube "Cube"
        {
            double size = 2
        }
    }""",
        )
        .replace("rel orderedVars = [</Render/Product/LdrColor>]", "rel orderedVars = [</Render/Product/Depth>]")
        .replace(
            """        def RenderVar "LdrColor"
        {
            uniform string sourceName = "LdrColor"
            uniform token dataType = "color4f"
        }""",
            """        def RenderVar "Depth"
        {
            uniform string sourceName = "DistanceToImagePlaneSD"
        }""",
        )
    )
    assert 'def RenderVar "Depth"' in scene and "LdrColor" not in scene
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    if provider == "full.rtx":
        rtx = pytest.importorskip("isaacsim.rendering.full.rtx")
        config = manager.RendererConfig()
        config.render_products = [PRODUCT]
        config.rate = RationalRate(60, 1)
        config.provider_config = rtx.RtxConfig()
    elif provider == "lite.gl":
        config = _vulkan_config(pytest.importorskip("isaacsim.rendering.lite.gl").GlConfig())
    else:
        config = _vulkan_config()
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        for index in range(read_only_tail):
            simulation.attach_participant(f"observer_{index}", PythonParticipant(observe), position=index + 1)
        simulation.attach_participant("renderer", manager.make_renderer(config), position=read_only_tail + 1)

        def center_depth() -> float:
            """Step until the renderer publishes the stepped scene, then read the depth at the center pixel."""
            value = None
            for _ in range(4):
                simulation.step(FRAME)
                try:
                    frame = context.read("/Render/Product/Depth", frames.frame_attribute(PRODUCT))
                except StatusError as error:
                    if _unpublished(error):
                        continue
                    raise
                pixels = frame[1].numpy()[0]
                value = float(pixels[pixels.shape[0] // 2, pixels.shape[1] // 2, 0])
            assert value is not None, "The renderer published no depth image"
            return value

        assert center_depth() == pytest.approx(9.0, rel=1e-3)
        moved = np.eye(4)
        moved[3, 0] = 4.0
        context.write(["/World/Rig"], "omni:fabric:worldMatrix", moved.reshape(1, 4, 4))
        context.write(["/World/Rig/Cube"], "omni:fabric:worldMatrix", np.eye(4).reshape(1, 4, 4))
        assert center_depth() == pytest.approx(9.0, rel=1e-3)
        # The renderer does apply world writes: moving the child itself takes it off the center ray.
        context.write(["/World/Rig/Cube"], "omni:fabric:worldMatrix", moved.reshape(1, 4, 4))
        assert center_depth() == np.inf


def _growing_cube_scene() -> str:
    """Author :data:`SCENE` with a cube whose time samples grow it from size 1 to size 4 over one second.

    Returns:
        USDA text of the scene.
    """
    scene = SCENE.replace('upAxis = "Z"', 'upAxis = "Z"\n    timeCodesPerSecond = 24').replace(
        "        double size = 2\n", "        double size.timeSamples = {0: 1, 24: 4}\n"
    )
    assert "size.timeSamples" in scene and "timeCodesPerSecond" in scene
    return scene


def _reference_pixels(stage: UsdContext, library: str) -> np.ndarray:
    """Render PRODUCT of ``stage`` with a new renderer of ``library`` and return its color channels.

    The run's renderers were configured with their library's own settings type, so naming the library through the
    generic configuration gives the reference a renderer of its own rather than a closed one of the run.

    Args:
        stage: Stage to render.
        library: Renderer library.

    Returns:
        The color channels of the frame, as integers.
    """
    config = manager.RendererConfig()
    config.render_products = [PRODUCT]
    config.provider_config = registration.ProviderConfig(library)
    with manager.StageRenderer(stage.stage_id, config) as reference:
        reference.render()
        return np.asarray(stage.read(COLOR, frames.frame_attribute(PRODUCT))[1].numpy()[0])[..., :3].astype(int)


@pytest.mark.parametrize("provider", ["lite.vk", "lite.gl"])
@pytest.mark.parametrize("scenario", ["animated", "animated_at_half_rate", "owner_edit", "static"])
def test_frames_reread_the_stage_only_after_population_updates(
    provider: str, scenario: str, monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str]
) -> None:
    """Reread the complete stage for a frame only when a population update may have written it.

    A USD animation participant samples time-sampled values through OVStage population, so the stage input record does
    not certify the renderer windows that hold its samples as complete in range history, and each of those frames
    rereads the stage. Without such a participant, the windows are certified and the frames read only their range
    history, which holds the values owner input writes. Either way the last frame matches a new renderer's.

    Args:
        provider: Renderer library to exercise.
        scenario: "animated" grows the cube from size 1 to size 4 over one second with a USD animation participant at
            the renderer's rate, and "animated_at_half_rate" with one at half of it, so every other window holds no
            sample. "owner_edit" writes the cube's color as owner input halfway through, and "static" changes nothing.
        monkeypatch: Test-local diagnostic configuration.
        capfd: Captured native step diagnostics.
    """
    import re

    from isaacsim.common.exceptions import StatusError
    from isaacsim.usd.ovstage import UsdAnimationConfig, make_usd_animation

    monkeypatch.setenv("OVR_PROFILE_NATIVE_PHASES", "1")
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_growing_cube_scene())
    _STAGES.append(stage)
    config = _vulkan_config(
        pytest.importorskip("isaacsim.rendering.lite.gl").GlConfig() if provider == "lite.gl" else None
    )
    config.cpu_readback = True
    config.gpu_presentation = False
    red_pixels: list[int] = []
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        if scenario.startswith("animated"):
            animation_config = UsdAnimationConfig()
            animation_config.rate = RationalRate(60 if scenario == "animated" else 30, 1)
            simulation.attach_participant("animation", make_usd_animation(animation_config), position=1)
        simulation.attach_participant("renderer", manager.make_renderer(config), position=2)
        # One second of frames, after a few that anchor the run.
        for step in range(61):
            simulation.step(FRAME)
            if step == 5:
                capfd.readouterr()
            if step == 30 and scenario == "owner_edit":
                green = np.array([[[0.0, 1.0, 0.0]]], dtype=np.float32)
                context.write(["/World/Cube"], "primvars:displayColor", green)
            try:
                frame = context.read(COLOR, frames.frame_attribute(PRODUCT))
            except StatusError as error:
                if _unpublished(error):
                    continue
                raise
            pixels = np.asarray(frame[1].numpy()[0])[..., :3].astype(int)
            red_pixels.append(int(((pixels[..., 0] > 100) & (pixels[..., 0] > 2 * pixels[..., 1:].max(axis=-1))).sum()))
        diagnostics = capfd.readouterr().err
    # The last frame shows what a new renderer renders of the stage the run left.
    expected = _reference_pixels(stage, config.provider_config.library)
    np.testing.assert_allclose(pixels, expected, atol=1)
    steps = re.findall(r"^OVRSCENECHANGE ordinal=\d+ mode=(\S+)", diagnostics, re.MULTILINE)
    # Every complete read, also one whose snapshot diff renders as a delta.
    rereads = re.findall(r"^OVRSCENEACQUIRE ordinal=\d+$", diagnostics, re.MULTILINE)
    # The record read of each frame's update and step reports its own wall time.
    record_reads = re.findall(r"^OVRWALL scope=stage-inputs id=\d+ total_ms=", diagnostics, re.MULTILINE)
    assert len(red_pixels) > 30 and red_pixels[0] > 0, red_pixels
    assert len(steps) > 30, diagnostics[-2000:]
    assert len(record_reads) >= len(steps), (len(record_reads), len(steps))
    if scenario == "animated":
        assert red_pixels[-1] > 4 * red_pixels[0], red_pixels
        assert len(rereads) == len(steps), (len(rereads), len(steps))
    elif scenario == "animated_at_half_rate":
        assert red_pixels[-1] > 4 * red_pixels[0], red_pixels
        assert abs(2 * len(rereads) - len(steps)) <= 2, (len(rereads), len(steps))
    elif scenario == "owner_edit":
        # The cube turns green. The run's first owner write of the color may give the pair its first value as far as
        # the record can tell, which costs that one frame a complete read; no other frame rereads the stage.
        assert red_pixels[-1] == 0, red_pixels
        assert len(rereads) <= 1, len(rereads)
    else:
        assert red_pixels[-1] == red_pixels[0], red_pixels
        assert not rereads, len(rereads)


@pytest.mark.parametrize("provider", ["lite.vk", "lite.gl"])
def test_new_runs_refresh_values_written_between_runs(provider: str) -> None:
    """A new run renders what population updates and writes changed while no renderer ran, as a new renderer does.

    The manager hands a closed renderer to the next renderer of its library, which keeps the scene it read. Between two
    runs with a renderer, a run with only a USD animation participant grows the cube through population updates, and
    a write recolors it.

    Args:
        provider: Renderer library.
    """
    from isaacsim.usd.ovstage import UsdAnimationConfig, make_usd_animation

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_growing_cube_scene())
    _STAGES.append(stage)
    settings = pytest.importorskip("isaacsim.rendering.lite.gl").GlConfig() if provider == "lite.gl" else None
    config = _vulkan_config(settings)
    config.cpu_readback = True
    config.gpu_presentation = False
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("renderer", manager.make_renderer(config), position=1)
        before = _settle(simulation, context, steps=5)
    with orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation:
        simulation.create()
        animation = UsdAnimationConfig()
        animation.rate = RationalRate(60, 1)
        simulation.attach_participant("animation", make_usd_animation(animation), position=1)
        # Half a second: the cube grows from size 1 to size 2.5.
        for _ in range(30):
            simulation.step(FRAME)
    stage.write("/World/Cube", "primvars:displayColor", np.array([[0.0, 1.0, 0.0]], dtype=np.float32))
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("renderer", manager.make_renderer(config), position=1)
        after = _settle(simulation, context, steps=5)
    expected = _reference_pixels(stage, config.provider_config.library)
    assert _difference(before, after) > 1.0
    np.testing.assert_allclose(after, expected, atol=1)


def _write_png(path: Path, rgb: tuple[int, int, int], size: int = 8) -> None:
    """Write a solid RGB PNG without an imaging library.

    Args:
        path: Destination file.
        rgb: Pixel color.
        size: Width and height in pixels.
    """
    import struct
    import zlib

    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    rows = b"".join(b"\x00" + bytes(rgb) * size for _ in range(size))
    header = struct.pack(">IIBBBBB", size, size, 8, 2, 0, 0, 0)
    path.write_bytes(
        b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b"")
    )


def test_renders_a_textured_mdl_material(tmp_path: Path) -> None:
    """Compile an MDL material and decode its PNG texture through the bundled MDL SDK and image plugin."""
    module = tmp_path / "textured.mdl"
    module.write_text(
        "mdl 1.3;\n"
        "import ::df::*; import ::tex::*; import ::state::*;\n"
        "export material textured(uniform texture_2d diffuse_texture = texture_2d()) = material(surface:\n"
        "    material_surface(scattering: df::diffuse_reflection_bsdf(tex::lookup_color(diffuse_texture,\n"
        "        float2(state::texture_coordinate(0).x, state::texture_coordinate(0).y)))));\n"
    )
    texture = tmp_path / "green.png"
    _write_png(texture, (0, 255, 0))
    # The cube's display color is red, so a green cube shows that the MDL material and its texture applied.
    scene = SCENE.replace(
        """        color3f[] primvars:displayColor = [(1, 0, 0)]
    }""",
        f"""        color3f[] primvars:displayColor = [(1, 0, 0)]
        rel material:binding = </World/Looks/Textured>
    }}
    def Scope "Looks"
    {{
        def Material "Textured"
        {{
            token outputs:mdl:surface.connect = </World/Looks/Textured/Surface.outputs:out>
            def Shader "Surface"
            {{
                uniform token info:implementationSource = "sourceAsset"
                uniform asset info:mdl:sourceAsset = @{module}@
                uniform token info:mdl:sourceAsset:subIdentifier = "textured"
                asset inputs:diffuse_texture = @{texture}@
                token outputs:out
            }}
        }}
    }}""",
    )
    assert "Textured" in scene
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    config = _vulkan_config()
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("viewport", manager.make_renderer(config), position=1)
        # Materials prepare progressively, so early frames may show the default material.
        for _ in range(240):
            simulation.step(FRAME)
            frame = context.read(COLOR, frames.frame_attribute(PRODUCT))
            center = np.asarray(frame[1].numpy()[0])[24, 32, :3].astype(int)
            if center[1] > 100 and center[1] > 2 * max(center[0], center[2]):
                break
    assert center[1] > 100 and center[1] > 2 * max(center[0], center[2]), f"cube center is not green: {center}"


def test_each_renderer_library_renders_its_own_viewport_of_one_stage() -> None:
    """Render one stage with Vulkan, OpenGL and OVRTX at once, each into its own product."""
    from isaacsim.common.exceptions import StatusError

    gl = pytest.importorskip("isaacsim.rendering.lite.gl")
    rtx = pytest.importorskip("isaacsim.rendering.full.rtx")
    settings = {"lite_vk": vk.VkConfig(), "lite_gl": gl.GlConfig(), "full_rtx": rtx.RtxConfig()}
    scene = SCENE
    for name in settings:
        scene += f"""def RenderProduct "{name}"
{{
    rel camera = </World/Camera>
    rel orderedVars = [</{name}/LdrColor>]
    uniform int2 resolution = (64, 48)

    def RenderVar "LdrColor"
    {{
        uniform string sourceName = "LdrColor"
        uniform token dataType = "color4f"
    }}
}}
"""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    centers: dict[str, np.ndarray] = {}
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        for position, (name, provider_config) in enumerate(settings.items(), start=1):
            config = _vulkan_config(provider_config)
            config.render_products = [f"/{name}"]
            config.cpu_readback = True
            config.gpu_presentation = False
            simulation.attach_participant(name, manager.make_renderer(config), position=position)
        # OVRTX accumulates its first frames, so its cube may take a few frames to show.
        for _ in range(120):
            simulation.step(FRAME)
            for name in settings:
                try:
                    frame = context.read(f"/{name}/LdrColor", frames.frame_attribute(f"/{name}"))
                except StatusError as error:
                    if _unpublished(error):
                        continue
                    raise
                pixels = frame[1].numpy()[0]
                centers[name] = np.asarray(pixels)[24, 32, :3].astype(int)
            red = [c[0] > 100 and c[0] > 2 * max(c[1], c[2]) for c in centers.values()]
            if len(red) == len(settings) and all(red):
                break
    assert centers.keys() == settings.keys(), f"renderers without a frame: {settings.keys() - centers.keys()}"
    for name, center in centers.items():
        assert center[0] > 100 and center[0] > 2 * max(center[1], center[2]), f"{name} cube center is not red: {center}"


@pytest.mark.parametrize("library", ["lite.vk", "lite.gl", "full.rtx"])
def test_one_renderer_renders_a_product_per_viewport(library: str) -> None:
    """Render two products of one stage, each from its own camera, with one renderer of a library.

    Args:
        library: Renderer library that renders both products.
    """
    from isaacsim.common.exceptions import StatusError

    if library == "lite.gl":
        provider_config = pytest.importorskip("isaacsim.rendering.lite.gl").GlConfig()
    elif library == "full.rtx":
        provider_config = pytest.importorskip("isaacsim.rendering.full.rtx").RtxConfig()
    else:
        provider_config = vk.VkConfig()
    # The far camera is twice as far from the cube, so the cube covers about a quarter of the pixels.
    scene = SCENE.replace(
        '\n}\ndef Scope "Render"',
        """
    def Camera "FarCamera"
    {
        float focalLength = 24
        double3 xformOp:translate = (0, 0, 20)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
def Scope "Render\"""",
    )
    scene += """def RenderProduct "Far"
{
    rel camera = </World/FarCamera>
    rel orderedVars = [</Far/LdrColor>]
    uniform int2 resolution = (64, 48)

    def RenderVar "LdrColor"
    {
        uniform string sourceName = "LdrColor"
        uniform token dataType = "color4f"
    }
}
"""
    assert "FarCamera" in scene
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    products = {PRODUCT: COLOR, "/Far": "/Far/LdrColor"}
    cube_pixels: dict[str, int] = {}
    config = _vulkan_config(provider_config)
    config.render_products = list(products)
    config.cpu_readback = True
    config.gpu_presentation = False
    with (
        orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation,
        closing(make_local_context(stage.stage_id, Backend.OVSTAGE)) as context,
    ):
        simulation.create()
        simulation.attach_participant("viewports", manager.make_renderer(config), position=1)
        for _ in range(60):
            simulation.step(FRAME)
            for product, var in products.items():
                try:
                    frame = context.read(var, frames.frame_attribute(product))
                except StatusError as error:
                    if _unpublished(error):
                        continue
                    raise
                pixels = np.asarray(frame[1].numpy()[0])[..., :3].astype(int)
                red = (pixels[..., 0] > 100) & (pixels[..., 0] > 2 * pixels[..., 1:].max(axis=-1))
                cube_pixels[product] = int(red.sum())
            if len(cube_pixels) == len(products) and all(cube_pixels.values()):
                break
    assert cube_pixels.keys() == products.keys(), f"products without a frame: {products.keys() - cube_pixels.keys()}"
    # Each product shows the cube from its own camera.
    assert 3 <= cube_pixels[PRODUCT] / cube_pixels["/Far"] <= 5, cube_pixels


@pytest.mark.parametrize("library", ["lite.vk", "lite.gl", "full.rtx"])
def test_a_stage_takes_one_renderer_of_a_library(library: str) -> None:
    """Refuse a second renderer of one library on a stage, as OVRTX documents for ``ovrtx_attach_ovstage``.

    Args:
        library: Renderer library of both renderers.
    """
    from isaacsim.common.exceptions import StatusError

    if library == "lite.gl":
        settings = pytest.importorskip("isaacsim.rendering.lite.gl").GlConfig
    elif library == "full.rtx":
        settings = pytest.importorskip("isaacsim.rendering.full.rtx").RtxConfig
    else:
        settings = vk.VkConfig
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SCENE)
    _STAGES.append(stage)
    with orchestration.make_simulation(stage.stage_id, startup_timeout_ns=420_000_000_000) as simulation:
        simulation.create()
        for position in (1, 2):
            simulation.attach_participant(
                f"renderer_{position}", manager.make_renderer(_vulkan_config(settings())), position=position
            )
        with pytest.raises(StatusError, match="already attached to another"):
            simulation.step(FRAME)
