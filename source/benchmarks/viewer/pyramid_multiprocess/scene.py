# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""What both processes share: the simulation's identifier and the stage each one opens over sim_viewer's pyramid."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from isaacsim.context.usd import make_scene_root_layer
from pxr import Gf, Sdf

SIMULATION_ID = "viewer-pyramid-multiprocess"
#: The render product the scene authors; its camera rides on the projectile. Only --chase-camera renders it.
PRODUCT_PATH = "/Render/Product"
#: The product's RenderVars, as the file orders them; the benchmarks render only the first, LdrColor.
RENDER_VAR_PATHS = [f"{PRODUCT_PATH}/{name}" for name in ("LdrColor", "DistanceToCameraSD", "DepthSD", "NormalSD")]
COLOR_PATH = RENDER_VAR_PATHS[0]
PROJECTILE_PATH = "/World/Projectile"
CHASE_CAMERA_PATH = f"{PROJECTILE_PATH}/Camera"
ANIMATED_PATH = "/World/AnimatedProjectile"
#: The fixed camera the benchmark defines by default, as develop's code-built scene did, and its LdrColor product.
VIEWER_CAMERA_PATH = "/Viewer/Camera"
VIEWER_PRODUCT_PATH = f"{VIEWER_CAMERA_PATH}/RenderProduct"
VIEWER_COLOR_PATH = f"{VIEWER_PRODUCT_PATH}/LdrColor"
#: The scene's square layers, its render resolution and the starting X of its animated sphere, as authored.
LAYERS = 14
WIDTH, HEIGHT = 1280, 720
ANIMATED_START_X = 10.0
#: Participant positions in a step: viewer control, physics, then the frame.
POSITIONS = {"viewer_control": 1, "physics": 3, "renderer": 4}
#: Blocks are named by layer, row and column, from 1, with the widest layer first.
BLOCK_PATHS = [
    f"/World/Block_{layer}_{row}_{column}"
    for layer in range(1, LAYERS + 1)
    for row in range(1, LAYERS + 2 - layer)
    for column in range(1, LAYERS + 2 - layer)
]


def scene_path() -> Path:
    """Locate sim_viewer's pyramid scene in the declared ``applications.sim_viewer.host`` dependency.

    Returns:
        The scene file, which both processes open without copying.

    Raises:
        FileNotFoundError: The host dependency is not importable or holds no pyramid scene.
    """
    # find_spec locates the host package without running it.
    spec = importlib.util.find_spec("sim_viewer")
    if spec is None or spec.origin is None:
        raise FileNotFoundError(
            "Missing applications.sim_viewer.host target dependency; prepare this benchmark with isaacsim-cli "
            "or follow the manual setup in README.md"
        )
    scene = Path(spec.origin).resolve().parent.parent / "scenes" / "pyramid.usda"
    if not scene.is_file():
        raise FileNotFoundError(f"The sim_viewer host has no pyramid scene: {scene}")
    return scene


def scene_root_layer(
    physics_device: str,
    width: int = WIDTH,
    height: int = HEIGHT,
    chase_camera: bool = False,
    kinematic_sphere: bool = False,
) -> Sdf.Layer:
    """Make a root layer over the scene file, with overrides for the options that differ from the file.

    Args:
        physics_device: ``"cpu"`` overrides the file's GPU dynamics and broadphase.
        width: Render width in pixels, overriding the chase product's resolution when it differs.
        height: Render height in pixels, overriding the chase product's resolution when it differs.
        chase_camera: Keep the file's product and the camera on the projectile; otherwise both are deactivated.
        kinematic_sphere: Keep the file's kinematic animated sphere; otherwise it is deactivated.

    Returns:
        An anonymous layer that sublayers the unmodified scene and holds only the overrides. With the chase camera,
        the product's ordered RenderVars always list LdrColor alone.
    """
    layer = make_scene_root_layer(scene_path())
    if not kinematic_sphere:
        Sdf.CreatePrimInLayer(layer, ANIMATED_PATH).active = False
    if not chase_camera:
        # The benchmark renders from its fixed camera instead.
        Sdf.CreatePrimInLayer(layer, CHASE_CAMERA_PATH).active = False
        Sdf.CreatePrimInLayer(layer, PRODUCT_PATH).active = False
    if physics_device == "cpu":
        physics_scene = Sdf.CreatePrimInLayer(layer, "/World/PhysicsScene")
        Sdf.AttributeSpec(physics_scene, "physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool).default = False
        broadphase = Sdf.AttributeSpec(
            physics_scene, "physxScene:broadphaseType", Sdf.ValueTypeNames.Token, Sdf.VariabilityUniform
        )
        broadphase.default = "MBP"
    if not chase_camera:
        return layer
    # The benchmarks render RGB only: the product orders LdrColor alone, so no renderer makes the other outputs.
    product = Sdf.CreatePrimInLayer(layer, PRODUCT_PATH)
    ordered_vars = Sdf.RelationshipSpec(product, "orderedVars", custom=True)
    ordered_vars.targetPathList.explicitItems = [Sdf.Path(COLOR_PATH)]
    if (width, height) != (WIDTH, HEIGHT):
        resolution = Sdf.AttributeSpec(product, "resolution", Sdf.ValueTypeNames.Int2)
        resolution.custom = True
        resolution.default = Gf.Vec2i(width, height)
    return layer
