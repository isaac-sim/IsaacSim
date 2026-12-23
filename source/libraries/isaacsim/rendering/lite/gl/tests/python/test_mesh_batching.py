# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Check that meshes drawn as instanced batches each keep their own transform, material and winding."""

import os
import re
import subprocess
import sys
from collections import deque
from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest
from isaacsim import simulation as orchestration
from isaacsim.client.prims import Camera, Prim
from isaacsim.client.prims.render import RenderProduct, RenderVar
from isaacsim.client.prims.shapes import Cube
from isaacsim.common.frames import frame_attribute
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.rendering import manager
from isaacsim_test import SIMULATION_STAGE_HEADER

gl = pytest.importorskip("isaacsim.rendering.lite.gl")

RED = (0.9, 0.1, 0.1)
BLUE = (0.1, 0.1, 0.9)
PRODUCT = "/Render/ViewportProduct"
VARIABLE = "/Render/Vars/LdrColor"


def _make_config(products: list[str]) -> manager.RendererConfig:
    """Configure an OpenGL renderer.

    Args:
        products: RenderProduct paths to render.

    Returns:
        The renderer configuration.
    """
    config = manager.RendererConfig()
    config.render_products = products
    config.provider_config = gl.GlConfig()
    return config


def _define_top_view(stage: LocalContext, height: float, resolution: tuple[int, int]) -> None:
    """Author a camera looking down -Z at the origin and its color output.

    Args:
        stage: Context to author.
        height: Camera height above the cubes.
        resolution: RenderProduct width and height.
    """
    camera = Camera.define(stage, "/ViewportCamera")
    camera.set_local_poses(translations=[0, 0, height])
    var = RenderVar.define(stage, VARIABLE, source_names="LdrColor")
    var.set_data_types("color4f")
    product = RenderProduct.define(stage, PRODUCT)
    product.set_camera_paths("/ViewportCamera")
    product.set_ordered_var_paths([[VARIABLE]])
    product.set_resolutions(list(resolution))


def _pixels(stage: LocalContext) -> np.ndarray:
    """Read the published color image.

    Args:
        stage: Context the renderer published to.

    Returns:
        RGBA pixels of shape ``(height, width, 4)``.
    """
    return stage.read(VARIABLE, frame_attribute(PRODUCT))[1].numpy()[0].copy()


def _object_runs(row: np.ndarray) -> list[tuple[int, int]]:
    """Find the horizontal spans of lit pixels in one image row.

    Args:
        row: RGBA pixels of shape ``(width, 4)``.

    Returns:
        ``(start, end)`` pixel spans, left to right.
    """
    lit = row[:, :3].max(axis=1) > 30
    edges = np.flatnonzero(np.diff(np.concatenate(([0], lit.astype(np.int8), [0]))))
    return list(zip(edges[::2].tolist(), edges[1::2].tolist(), strict=True))


def _count_blobs(pixels: np.ndarray) -> int:
    """Count 4-connected regions of lit pixels.

    Args:
        pixels: RGBA image.

    Returns:
        Number of separate lit regions.
    """
    lit = pixels[..., :3].max(axis=-1) > 30
    seen = np.zeros_like(lit)
    height, width = lit.shape
    blobs = 0
    for y, x in zip(*np.nonzero(lit), strict=True):
        if seen[y, x]:
            continue
        blobs += 1
        seen[y, x] = True
        queue = deque([(y, x)])
        while queue:
            cy, cx = queue.popleft()
            for ny, nx in ((cy + 1, cx), (cy - 1, cx), (cy, cx + 1), (cy, cx - 1)):
                if 0 <= ny < height and 0 <= nx < width and lit[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    queue.append((ny, nx))
    return blobs


@pytest.mark.parametrize("backface_cull", [False, True])
def test_identical_meshes_render_at_their_own_poses_with_their_own_materials(
    backface_cull: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Share geometry across a row of cubes whose material and winding change mid-row.

    Args:
        backface_cull: Whether the renderer culls back faces, which makes winding visible.
        monkeypatch: Sets the renderer's culling option.
    """
    monkeypatch.setenv("ISAACSIM_LITE_GL_BACKFACE_CULL", "1" if backface_cull else "0")
    colors = [RED, RED, RED, BLUE, BLUE, RED, RED, RED]
    stage = make_local_context()
    stage.create()
    paths = [f"/Row/Cube_{index}" for index in range(len(colors))]
    cubes = Cube.define(stage, paths, sizes=0.5, colors=[list(color) for color in colors])
    cubes.set_local_poses(translations=[[index - 3.5, 0.0, 0.0] for index in range(len(colors))])
    # A mirrored transform flips the winding, so it cannot share its neighbours' draw state.
    scales = [[1.0, 1.0, 1.0]] * len(colors)
    scales[6] = [-1.0, 1.0, 1.0]
    cubes.set_local_scales(scales)
    # Far enough back that all eight cubes, one unit apart, fit the 320-pixel-wide frame.
    _define_top_view(stage, 25.0, (320, 80))
    stage.finalize()
    try:
        with manager.StageRenderer(stage.stage_id, _make_config([PRODUCT])) as renderer:
            renderer.render()
            pixels = _pixels(stage)
    finally:
        stage.close()

    middle = pixels[pixels.shape[0] // 2]
    runs = _object_runs(middle)
    assert len(runs) == len(colors), runs
    centers = [middle[(start + end) // 2, :3].astype(int) for start, end in runs]
    for center, expected in zip(centers, colors, strict=True):
        assert int(np.argmax(center)) == int(np.argmax(expected)), (center, expected)
    # With culling, the wrong winding would discard the mirrored cube's camera-facing faces
    # and show its unlit interior instead of a face as bright as its red neighbour's.
    assert abs(int(centers[6].max()) - int(centers[5].max())) <= 0.1 * int(centers[5].max()), centers


def _render_top_view(populate: Callable[[LocalContext], None], height: float) -> np.ndarray:
    """Render a scene from a camera looking down -Z.

    Args:
        populate: Authors the scene's prims.
        height: Camera height above the origin.

    Returns:
        RGB pixels of the published image as floats.
    """
    stage = make_local_context()
    stage.create()
    populate(stage)
    _define_top_view(stage, height, (64, 64))
    stage.finalize()
    try:
        with manager.StageRenderer(stage.stage_id, _make_config([PRODUCT])) as renderer:
            renderer.render()
            return _pixels(stage)[..., :3].astype(float)
    finally:
        stage.close()


def _render_switch_after_takeovers(
    monkeypatch: pytest.MonkeyPatch,
    capfd: pytest.CaptureFixture[str],
    variable: str,
    populate: Callable[[LocalContext], None],
    height: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Render a scene with a switch off, on, and unset, each renderer taking over the previous one.

    Args:
        monkeypatch: Sets the switch.
        capfd: Captures the renderer log that shows whether GPU state was created.
        variable: Environment switch under test.
        populate: Authors the scene's prims.
        height: Camera height above the origin.

    Returns:
        The images rendered with the switch off, on, and unset.
    """
    capfd.readouterr()
    monkeypatch.setenv(variable, "0")
    off = _render_top_view(populate, height)
    monkeypatch.setenv(variable, "1")
    on = _render_top_view(populate, height)
    monkeypatch.delenv(variable)
    unset = _render_top_view(populate, height)
    # GPU state created at most once for three renderers shows that the later ones took over the first.
    assert capfd.readouterr().err.count("gpu_gles: GL_VERSION") <= 1
    return off, on, unset


def test_a_taken_over_renderer_follows_the_current_culling_setting(
    monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str]
) -> None:
    """Cull back faces in a renderer that takes over one created without culling, and stop culling once unset.

    Args:
        monkeypatch: Sets the renderer's culling option.
        capfd: Captures the renderer log.
    """
    # From inside a single-sided cube only its back faces are in view.
    off, on, unset = _render_switch_after_takeovers(
        monkeypatch,
        capfd,
        "ISAACSIM_LITE_GL_BACKFACE_CULL",
        lambda stage: Cube.define(stage, ["/Box"], sizes=10.0, colors=[list(RED)]),
        0.0,
    )
    assert off.mean(axis=(0, 1))[0] > 50, off.mean(axis=(0, 1))
    assert on.max() < 5, on.mean(axis=(0, 1))
    np.testing.assert_array_equal(unset, off)


def test_a_taken_over_renderer_follows_the_current_floor_checker_setting(
    monkeypatch: pytest.MonkeyPatch, capfd: pytest.CaptureFixture[str]
) -> None:
    """Draw the floor checker in a renderer that takes over one created without it, and stop once unset.

    Args:
        monkeypatch: Sets the renderer's floor checker option.
        capfd: Captures the renderer log.
    """
    off, on, unset = _render_switch_after_takeovers(
        monkeypatch,
        capfd,
        "ISAACSIM_LITE_GL_FLOOR_CHECKER",
        lambda stage: Cube.define(stage, ["/World/Floor"], sizes=20.0),
        15.0,
    )
    # The checker varies the floor's color; without it the floor is nearly uniform.
    assert on.std(axis=(0, 1)).min() > 5 * off.std(axis=(0, 1)).max(), (on.std(axis=(0, 1)), off.std(axis=(0, 1)))
    np.testing.assert_array_equal(unset, off)


def test_the_floor_checker_paints_only_the_floor_mesh_in_a_shared_batch(monkeypatch: pytest.MonkeyPatch) -> None:
    """Checker the floor but not an identical uncolored cube drawn in the same batch.

    Args:
        monkeypatch: Turns the floor checker on.
    """
    monkeypatch.setenv("ISAACSIM_LITE_GL_FLOOR_CHECKER", "1")

    def populate(stage: LocalContext) -> None:
        cubes = Cube.define(stage, ["/World/Floor", "/World/Box"], sizes=8.0)
        cubes.set_local_poses(translations=[[-5.0, 0.0, 0.0], [5.0, 0.0, 0.0]])

    pixels = _render_top_view(populate, 30.0)
    middle = pixels.shape[1] // 2

    def top_face(half: np.ndarray) -> np.ndarray:
        # The middle half of the cube's drawn extent, which perspective keeps on its top face.
        rows, columns = np.nonzero(half.sum(axis=2) > 30)
        assert len(rows) > 50, len(rows)
        top, bottom, left, right = rows.min(), rows.max(), columns.min(), columns.max()
        quarter_rows, quarter_columns = (bottom - top) // 4, (right - left) // 4
        return half[top + quarter_rows : bottom - quarter_rows, left + quarter_columns : right - quarter_columns]

    floor = top_face(pixels[:, :middle]).reshape(-1, 3)
    box = top_face(pixels[:, middle:]).reshape(-1, 3)
    # The checker alternates two grays across the floor's top face; the box's lit top face is uniform.
    assert floor.std(axis=0).max() > 5 * box.std(axis=0).max(), (floor.std(axis=0), box.std(axis=0))


def test_a_negative_display_color_does_not_draw_the_floor_checker(monkeypatch: pytest.MonkeyPatch) -> None:
    """Draw a cube whose authored display color is negative as a uniform face, not the floor checker.

    Args:
        monkeypatch: Leaves the floor checker off.
    """
    monkeypatch.delenv("ISAACSIM_LITE_GL_FLOOR_CHECKER", raising=False)
    pixels = _render_top_view(lambda stage: Cube.define(stage, ["/Box"], sizes=8.0, colors=[[-1.0, 0.5, 0.5]]), 30.0)
    rows, columns = np.nonzero(pixels.sum(axis=2) > 30)
    assert len(rows) > 50, len(rows)
    quarter_rows, quarter_columns = (rows.max() - rows.min()) // 4, (columns.max() - columns.min()) // 4
    face = pixels[
        rows.min() + quarter_rows : rows.max() - quarter_rows,
        columns.min() + quarter_columns : columns.max() - quarter_columns,
    ]
    # The checker alternates two grays; a cube drawn with its own color has a uniform top face.
    assert face.reshape(-1, 3).std(axis=0).max() < 3, face.reshape(-1, 3).std(axis=0)


def _render_grid_and_report_draws() -> None:
    """Render more identical cubes than one batch holds and print the draw count and blob count."""
    stage = make_local_context()
    stage.create()
    columns, rows = 20, 15
    paths = [f"/Grid/Cube_{index}" for index in range(columns * rows)]
    cubes = Cube.define(stage, paths, sizes=0.5, colors=[list(RED)] * len(paths))
    cubes.set_local_poses(
        translations=[
            [column - (columns - 1) / 2, row - (rows - 1) / 2, 0.0] for row in range(rows) for column in range(columns)
        ]
    )
    # High enough that the whole 20 x 15 grid fits the frame with a margin.
    _define_top_view(stage, 55.0, (480, 360))
    stage.finalize()
    try:
        with manager.StageRenderer(stage.stage_id, _make_config([PRODUCT])) as renderer:
            renderer.render()
            print(f"blobs={_count_blobs(_pixels(stage))}")
    finally:
        stage.close()


def test_runs_longer_than_one_batch_draw_every_mesh_with_few_calls() -> None:
    """Split 300 identical cubes into several batches without dropping or misplacing any."""
    # Profiling is cached on first use, so read the draw count from a fresh process.
    command = f"import runpy; runpy.run_path({str(Path(__file__).resolve())!r})['_render_grid_and_report_draws']()"
    result = subprocess.run(
        [sys.executable, "-c", command],
        env={**os.environ, "ISAACSIM_LITE_GL_PROFILE": "1"},
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert result.returncode == 0, result.stderr[-2000:]
    assert "blobs=300" in result.stdout, result.stdout
    draws = [int(value) for value in re.findall(r"LITEGLPROF res=\S+ .* draws=(\d+)", result.stderr)]
    assert draws, result.stderr
    # One draw per mesh would take at least 300 in a single pass. The batch capacity depends on the device's
    # uniform block size, so bound the count only by that.
    assert 0 < draws[-1] < 300, draws


def test_editing_one_of_two_identical_meshes_leaves_the_other_unchanged() -> None:
    """Give one prim new geometry while its former twin keeps the shared buffers."""
    stage = make_local_context()
    stage.create()
    cubes = Cube.define(stage, ["/Pair/Left", "/Pair/Right"], sizes=0.5, colors=[list(RED), list(RED)])
    cubes.set_local_poses(translations=[[-1.5, 0.0, 0.0], [1.5, 0.0, 0.0]])
    _define_top_view(stage, 12.0, (240, 80))
    stage.finalize()
    try:
        with manager.StageRenderer(stage.stage_id, _make_config([PRODUCT])) as renderer:
            renderer.render()
            before = _object_runs(_pixels(stage)[40])
            Prim(stage, "/Pair/Right").set_attribute_values("size", np.asarray([[1.0]], dtype=np.float64))
            renderer.render()
            after = _object_runs(_pixels(stage)[40])
    finally:
        stage.close()

    assert len(before) == len(after) == 2, (before, after)
    assert after[0] == before[0]
    assert after[1][1] - after[1][0] > before[1][1] - before[1][0]


_CUBE_POINTS = "(-0.5,-0.5,-0.5),(0.5,-0.5,-0.5),(0.5,0.5,-0.5),(-0.5,0.5,-0.5),(-0.5,-0.5,0.5),(0.5,-0.5,0.5),(0.5,0.5,0.5),(-0.5,0.5,0.5)"
_CUBE_FACES = [0, 3, 2, 1, 4, 5, 6, 7, 0, 1, 5, 4, 1, 2, 6, 5, 2, 3, 7, 6, 3, 0, 4, 7]


def _lit_scene(batched: bool, face_colors: bool) -> str:
    """Author rotated cubes lit by shadow-casting lights, next to a translucent cube.

    Args:
        batched: Whether the cubes share identical geometry. Otherwise each gets a distinct degenerate triangle,
            which renders nothing but keeps it out of every batch.
        face_colors: Whether each face has its own color rather than one color per cube.

    Returns:
        USDA text of the scene.
    """
    rng = np.random.default_rng(1)
    meshes = []
    for index in range(6):
        degenerate = [] if batched else [index % 8] * 3
        counts = [4] * 6 + ([] if batched else [3])
        if face_colors:
            colors = ", ".join("({:.3f}, {:.3f}, {:.3f})".format(*rng.random(3)) for _ in range(6))
            color = f'color3f[] primvars:displayColor = [{colors}] (interpolation = "uniform")'
        else:
            color = "color3f[] primvars:displayColor = [(0.8, 0.3, 0.2)]"
        meshes.append(f"""def Mesh "M{index}" {{
    int[] faceVertexCounts = {counts}
    int[] faceVertexIndices = {_CUBE_FACES + degenerate}
    point3f[] points = [{_CUBE_POINTS}]
    {color}
    double3 xformOp:translate = ({(index - 2.5) * 1.6}, 0, 0)
    double3 xformOp:rotateXYZ = (30, 20, {index * 10})
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
}}
""")
    return SIMULATION_STAGE_HEADER + f"""def DistantLight "Sun" {{
    float inputs:intensity = 3000
    double3 xformOp:rotateXYZ = (40, 10, 0)
    uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
}}
def SphereLight "Lamp" {{
    float inputs:intensity = 30000
    float inputs:radius = 0.1
    double3 xformOp:translate = (0, -2, 3)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}}
def Cube "Ground" {{
    double size = 1
    double3 xformOp:translate = (0, 0, -1.5)
    double3 xformOp:scale = (20, 20, 0.2)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
}}
def Material "GlassMaterial" {{
    token outputs:surface.connect = </GlassMaterial/Surface.outputs:surface>
    def Shader "Surface" {{
        uniform token info:id = "UsdPreviewSurface"
        color3f inputs:diffuseColor = (0.2, 0.5, 0.9)
        float inputs:opacity = 0.4
        token outputs:surface
    }}
}}
def Cube "Glass" (prepend apiSchemas = ["MaterialBindingAPI"]) {{
    double size = 1.5
    rel material:binding = </GlassMaterial>
    double3 xformOp:translate = (0, -1.5, 0.5)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}}
{"".join(meshes)}
def Camera "Camera" {{
    double3 xformOp:translate = (0, -9, 4)
    double3 xformOp:rotateXYZ = (65, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
}}
def RenderVar "Color" {{
    string sourceName = "LdrColor"
}}
def RenderProduct "Product" {{
    rel camera = </Camera>
    rel orderedVars = [</Color>]
    int2 resolution = (320, 180)
}}
"""


def _render_lit_scene(batched: bool, face_colors: bool) -> np.ndarray:
    """Render :func:`_lit_scene` once.

    Args:
        batched: Whether the cubes share identical geometry.
        face_colors: Whether each face has its own color.

    Returns:
        RGBA pixels of shape ``(height, width, 4)``.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_lit_scene(batched, face_colors))
    try:
        renderer = manager.make_renderer(_make_config(["/Product"]))
        with orchestration.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("lite_gl", renderer, position=1)
            simulation.step(20_000_000)
            pixels = stage.read("/Color", frame_attribute("/Product"))[1].numpy()[0].copy()
            simulation.stop()
        return pixels
    finally:
        stage.close()


def _lit_scene_draws(batched: bool, face_colors: bool) -> tuple[int, bool]:
    """Count the mesh draws of one :func:`_lit_scene` frame in a fresh process.

    Args:
        batched: Whether the cubes share identical geometry.
        face_colors: Whether each face has its own color.

    Returns:
        Mesh draws reported for the frame, and whether OpenGL rendered on a software rasterizer.
    """
    command = (
        f"import runpy; runpy.run_path({str(Path(__file__).resolve())!r})"
        f"['_render_lit_scene']({batched}, {face_colors})"
    )
    result = subprocess.run(
        [sys.executable, "-c", command],
        env={**os.environ, "ISAACSIM_LITE_GL_PROFILE": "1"},
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    assert result.returncode == 0, result.stderr[-2000:]
    draws = [int(value) for value in re.findall(r"LITEGLPROF res=\S+ .* draws=(\d+)", result.stderr)]
    assert draws, result.stderr
    # OpenGL logs this when it renders on Mesa's software rasterizer, whether forced or as the fallback.
    return draws[-1], "SOFTWARE rendering" in result.stderr


@pytest.mark.parametrize("backface_cull", [False, True])
@pytest.mark.parametrize("face_colors", [False, True])
def test_batched_draws_match_one_draw_per_mesh_with_shadows_and_translucency(
    face_colors: bool, backface_cull: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Render shadowed cubes as one batch and as separate draws, next to a translucent cube, and compare.

    Args:
        face_colors: Whether each face has its own color, which instances must not share.
        backface_cull: Whether the renderer culls back faces.
        monkeypatch: Sets the renderer's culling option.
    """
    monkeypatch.setenv("ISAACSIM_LITE_GL_BACKFACE_CULL", "1" if backface_cull else "0")
    batched = _render_lit_scene(True, face_colors)
    separate = _render_lit_scene(False, face_colors)
    assert int((batched[..., :3].max(axis=-1) > 10).sum()) > 1000
    batched_draws, software = _lit_scene_draws(True, face_colors)
    separate_draws, _ = _lit_scene_draws(False, face_colors)
    assert batched_draws < separate_draws
    if not backface_cull or software:
        assert np.array_equal(batched, separate)
    else:
        # GL guarantees identical results only for identical command sequences. With culling, one instanced draw
        # and separate draws of the same meshes round a few hardware-rendered pixels to adjacent 8-bit levels;
        # wrong per-mesh data would differ far more. The bound was measured on NVIDIA hardware (at most 18 pixels).
        difference = np.abs(batched.astype(np.int16) - separate.astype(np.int16))
        changed = int(np.count_nonzero(difference.max(axis=-1)))
        assert int(difference.max()) <= 1 and changed <= 40, (int(difference.max()), changed)
