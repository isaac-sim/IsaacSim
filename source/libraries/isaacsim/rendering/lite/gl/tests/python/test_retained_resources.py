# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Compare retained resources and optional culling with complete ordinary redraws after scene edits."""

import os
import re
import subprocess
import sys
from contextlib import closing
from pathlib import Path

import numpy as np
import pytest
from isaacsim.client.prims import Camera
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import DistantLight
from isaacsim.client.prims.render import RenderProduct, RenderVar
from isaacsim.client.prims.shapes import Cube
from isaacsim.common.frames import frame_attribute
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.rendering import manager
from isaacsim_test import SIMULATION_STAGE_HEADER

gl = pytest.importorskip("isaacsim.rendering.lite.gl")
PRODUCT = "/Render/Product"
VARIABLE = "/Render/Color"
# Each scene state is rendered after its edit, once to resume retained batches, and once more to reuse them.
FRAMES_PER_STATE = 3


def _render_edits(monkeypatch: pytest.MonkeyPatch, enabled: str, count: int = 80) -> list[np.ndarray]:
    """Render a static frame and scene edits with a selected optimization enabled.

    Args:
        monkeypatch: Environment fixture for independent renderer configurations.
        enabled: Optimization name, ``default`` for the combined defaults, or ``baseline`` for ordinary rendering.
        count: Number of meshes; counts of at least 2048 exercise hierarchy rebuilding and refitting.

    Returns:
        Captured RGBA images in groups of :data:`FRAMES_PER_STATE`: the first frame after each scene edit, an
        unchanged frame that resumes retained batches, and a steady frame that reuses them.
    """
    switches = {
        "resources": "ISAACSIM_LITE_GL_RETAINED_SCENE",
        "batches": "ISAACSIM_LITE_GL_RETAINED_BATCHES",
        "spatial": "ISAACSIM_LITE_GL_SPATIAL_CULLING",
    }
    for name, variable in switches.items():
        active = name == enabled or enabled == "default"
        monkeypatch.setenv(variable, "1" if active else "0")
    # Culling makes the mirrored cube's winding visible; a renderer that later takes this one over re-reads it.
    monkeypatch.setenv("ISAACSIM_LITE_GL_BACKFACE_CULL", "1")
    with closing(make_local_context()) as stage:
        stage.create()
        GroundPlane.define(stage, "/World/Ground", sizes=20.0)
        light = DistantLight.define(stage, "/World/Light")
        light.set_intensities([3200.0])
        paths = [f"/World/Cube_{index:04d}" for index in range(count)]
        cubes = Cube.define(stage, paths, sizes=0.5, colors=[[0.8, 0.2, 0.1]])
        # Identical visible cubes are separated in source order by off-camera copies. Compaction must keep
        # each surviving cube's own constants while allowing compatible accepted neighbours to share a draw.
        cubes.set_local_poses(
            translations=[
                [
                    ((index // 2) % 8 - 3.5) * 0.8 + (1000 if index % 2 else 0),
                    ((index // 2) // 8 - 2) * 0.8,
                    0.3,
                ]
                for index in range(count)
            ]
        )
        # A mirrored cube flips its winding, so it must leave the retained batch its identical neighbours share.
        Cube(stage, paths[4]).set_local_scales([-1.0, 1.0, 1.0])
        camera = Camera.define(stage, "/Camera")
        camera.set_local_poses(translations=[0.0, 0.0, 25.0])
        render_var = RenderVar.define(stage, VARIABLE, source_names="LdrColor")
        render_var.set_data_types("color4f")
        product = RenderProduct.define(stage, PRODUCT)
        product.set_camera_paths("/Camera")
        product.set_ordered_var_paths([[VARIABLE]])
        product.set_resolutions([240, 160])
        stage.finalize()
        config = manager.RendererConfig()
        config.render_products = [PRODUCT]
        config.provider_config = gl.GlConfig()
        images: list[np.ndarray] = []
        with manager.StageRenderer(stage.stage_id, config) as renderer:

            def capture() -> None:
                """Render the current scene :data:`FRAMES_PER_STATE` times and retain each frame's pixels."""
                for _ in range(FRAMES_PER_STATE):
                    renderer.render(time=len(images) * 20_000_000)
                    images.append(stage.read(VARIABLE, frame_attribute(PRODUCT))[1].numpy()[0].copy())

            capture()
            selected = Cube(stage, paths[0])
            selected.set_local_poses(translations=[0.0, 0.0, 1.5])
            capture()
            selected.set_display_colors([[0.1, 0.2, 0.9]])
            capture()
            light.set_intensities([600.0])
            capture()
            camera.set_local_poses(translations=[0.75, 0.0, 25.0])
            capture()
            selected.set_visibilities([False])
            capture()
            Cube(stage, paths[2]).set_attribute_values("size", np.asarray([[0.9]], dtype=np.float64))
            capture()
            if count >= 2048:
                conservative = Cube(stage, paths[-2])
                conservative.set_local_poses(translations=[2.0, 1.0, 1.0])
                conservative.set_local_scales([1.0e-40, 1.0, 1.0])
                capture()
                conservative.set_local_scales([1.0, 1.0, 1.0])
                capture()
                conservative.set_local_poses(translations=[1000.0, 1000.0, 1.0])
                capture()
        return images


def _report_retained_batches_after_takeover() -> None:
    """Render with every optimization off, then on, so the second renderer takes over the first."""
    with pytest.MonkeyPatch.context() as monkeypatch:
        _render_edits(monkeypatch, "baseline")
        print("TAKEOVER", file=sys.stderr, flush=True)
        _render_edits(monkeypatch, "default")


def test_a_taken_over_renderer_follows_the_current_switches() -> None:
    """Apply switches set after an idle renderer was created when a new renderer takes it over."""
    # Profiling is cached on first use, so read the batching state from a fresh process.
    command = (
        f"import runpy; runpy.run_path({str(Path(__file__).resolve())!r})['_report_retained_batches_after_takeover']()"
    )
    result = subprocess.run(
        [sys.executable, "-c", command],
        env={**os.environ, "ISAACSIM_LITE_GL_PROFILE": "1"},
        capture_output=True,
        text=True,
        timeout=120,
        check=False,
    )
    assert result.returncode == 0, result.stderr[-2000:]
    before, marker, after = result.stderr.partition("TAKEOVER")
    assert marker, result.stderr[-2000:]
    # GPU state is created once for both runs, so the second renderer took over the first.
    assert result.stderr.count("gpu_gles: GL_VERSION") == 1, result.stderr[-2000:]
    assert "gpu_gles: GL_VERSION" in before, result.stderr[-2000:]
    pattern = r"LITEGLPROF .* retainedBatches=(\d) retainedScene=(\d) spatialCulling=(\d) equivalentMaterials=(\d)"
    baseline = re.findall(pattern, before)
    optimized = re.findall(pattern, after)
    assert baseline and set(baseline) == {("0", "0", "0", "0")}, baseline
    assert optimized and {frame[1:] for frame in optimized} == {("1", "1", "1")}, optimized
    # Edits fall back to canonical draws; each settled frame after an edit resumes retained batches.
    assert any(frame[0] == "1" for frame in optimized), optimized


@pytest.mark.parametrize("enabled", ["resources", "batches", "spatial", "default"])
def test_retained_paths_match_ordinary_redraws_after_edits(enabled: str, monkeypatch: pytest.MonkeyPatch) -> None:
    """Preserve every captured pixel through transforms, materials, lighting, visibility and geometry edits.

    Args:
        enabled: Optimization under comparison.
        monkeypatch: Environment fixture for per-renderer feature selection.
    """
    baseline = _render_edits(monkeypatch, "baseline")
    optimized = _render_edits(monkeypatch, enabled)
    states = [baseline[index : index + FRAMES_PER_STATE] for index in range(0, len(baseline), FRAMES_PER_STATE)]
    for frames in states:
        for frame in frames[1:]:
            assert np.array_equal(frames[0], frame)
    for before, after in zip(states, states[1:], strict=False):
        assert not np.array_equal(before[0], after[0])
    for expected, actual in zip(baseline, optimized, strict=True):
        np.testing.assert_array_equal(actual, expected)


@pytest.mark.parametrize("enabled", ["spatial", "default"])
def test_large_spatial_scene_matches_linear_visibility_after_refits(
    enabled: str,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Keep pixels unchanged through hierarchy refits and conservative-mesh classification changes.

    Args:
        enabled: Spatial visibility alone or the combined default optimizations.
        monkeypatch: Environment fixture selecting independent linear and spatial renderers.
    """
    baseline = _render_edits(monkeypatch, "baseline", count=2304)
    optimized = _render_edits(monkeypatch, enabled, count=2304)
    last, middle, first = (baseline[-1 - FRAMES_PER_STATE * index] for index in range(3))
    assert not np.array_equal(first, middle)
    assert not np.array_equal(middle, last)
    for expected, actual in zip(baseline, optimized, strict=True):
        np.testing.assert_array_equal(actual, expected)


@pytest.mark.parametrize("mode", ["linear", "spatial"])
def test_float_model_cancellation_keeps_visible_geometry(mode: str, monkeypatch: pytest.MonkeyPatch) -> None:
    """Retain a quad whose GPU projection is visible despite cancellation in double world-space bounds.

    Args:
        mode: CPU linear or CPU spatial visibility path.
        monkeypatch: Environment fixture selecting the requested visibility path.
    """
    monkeypatch.setenv("ISAACSIM_LITE_GL_SPATIAL_CULLING", "0" if mode == "linear" else "1")
    extras = ""
    if mode == "spatial":
        extras = "\n".join(f"""def Cube "Outside_{index:04d}" {{
    double size = 0.1
    double3 xformOp:translate = (1000, {index}, -1000)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}}""" for index in range(2304))
    scene = SIMULATION_STAGE_HEADER + """def Material "Glow" {
    token outputs:surface.connect = </Glow/Surface.outputs:surface>
    def Shader "Surface" {
        uniform token info:id = "UsdPreviewSurface"
        color3f inputs:diffuseColor = (1, 0, 0)
        color3f inputs:emissiveColor = (1, 0, 0)
        token outputs:surface
    }
}
def Mesh "Cancellation" (prepend apiSchemas = ["MaterialBindingAPI"]) {
    rel material:binding = </Glow>
    point3f[] points = [(-1000000000, -10, -10), (-1000000000, 10, -10),
                       (-1000000000, 10, 10), (-1000000000, -10, 10)]
    int[] faceVertexCounts = [4]
    int[] faceVertexIndices = [0, 1, 2, 3]
    bool doubleSided = true
    double3 xformOp:translate = (1000000031, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Camera "Camera" {
    float focalLength = 10
    float horizontalAperture = 20
    float verticalAperture = 20
    double3 xformOp:translate = (-64, 0, 80)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def RenderVar "Color" {
    string sourceName = "LdrColor"
}
def RenderProduct "Product" {
    rel camera = </Camera>
    rel orderedVars = [</Color>]
    int2 resolution = (256, 256)
}
""" + extras
    with closing(make_usd_context(Backend.OVSTAGE)) as stage:
        stage.create_from_string(scene)
        config = manager.RendererConfig()
        config.render_products = ["/Product"]
        config.provider_config = gl.GlConfig()
        with manager.StageRenderer(stage.stage_id, config) as renderer:
            renderer.render(time=0)
            pixels = stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0].copy()
        colors = pixels[..., :3].astype(np.int16)
        red = (colors[..., 0] > 30) & (colors[..., 0] > colors[..., 1] + 10) & (colors[..., 0] > colors[..., 2] + 10)
        assert int(red.sum()) > 100
