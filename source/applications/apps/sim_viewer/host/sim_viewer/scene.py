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

"""Scene setup: a root layer that sublayers the user's scene and adds the viewer-owned cameras and render products.

Opening a pane clones a private camera/product subtree under ``/ViewerCameras`` in the runtime stage.
The source scene remains unchanged; live pane resources are restored when the world is reset.
"""

from __future__ import annotations

import math
import sys
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

from isaacsim.application.host import (
    NativeParticipant,
    PipelinePositions,
    RendererMode,
    RendererPlan,
    ViewportSpec,
    World,
)

if TYPE_CHECKING:
    from isaacsim.simulation import RationalRate
    from pxr import Usd

__all__ = [
    "CAMERA_SCOPE",
    "RENDERERS",
    "RENDER_SCOPE",
    "SceneMetadata",
    "make_world_opener",
    "available_renderer_modes",
    "available_renderers",
    "read_scene_metadata",
    "root_layer",
    "dynamic_viewport_spec",
]

#: Scope holding the viewer-owned free cameras.
CAMERA_SCOPE = "/ViewerCameras"

#: Authored render-product scope hidden from the viewer stage tree.
RENDER_SCOPE = "/Render"

#: Participant order; the scene writes before the renderer reads, in the same frame.
POSITIONS = PipelinePositions()

#: Orbit radius of the free cameras, in meters.
DEFAULT_DISTANCE_METERS = 15.0


@dataclass(frozen=True)
class SceneMetadata:
    """Root-layer metadata copied from the scene, which a sublayer cannot contribute."""

    #: Stage up axis, Y or Z.
    up_axis: str = "Z"
    #: Stage units in meters.
    meters_per_unit: float = 1.0

    @property
    def up_vector(self) -> tuple[float, float, float]:
        """The up axis as a vector."""
        return (0.0, 1.0, 0.0) if self.up_axis == "Y" else (0.0, 0.0, 1.0)


def read_scene_metadata(scene: Path) -> SceneMetadata:
    """Read authored root-layer axis and unit scale with the USD parser.

    Reuse an open layer or request metadata-only loading, without composing a stage.

    Args:
        scene: Scene file, in text or binary USD format.

    Returns:
        Authored metadata, using Z-up and one meter for missing or invalid fields.
        Unreadable layers use both defaults.
    """
    from pxr import Sdf, Tf

    try:
        layer = Sdf.Layer.Find(str(scene))
        if layer is None:
            layer = Sdf.Layer.OpenAsAnonymous(str(scene), metadataOnly=True)
    except Tf.ErrorException:
        return SceneMetadata()
    if layer is None:
        return SceneMetadata()
    axis = layer.pseudoRoot.GetInfo("upAxis") if layer.pseudoRoot.HasInfo("upAxis") else "Z"
    units = layer.pseudoRoot.GetInfo("metersPerUnit") if layer.pseudoRoot.HasInfo("metersPerUnit") else 1.0
    return SceneMetadata(
        axis if axis in ("Y", "Z") else "Z",
        units if math.isfinite(units) and units > 0 else 1.0,
    )


def _values_vary_over_time(stage: Usd.Stage) -> bool:
    """Return whether any attribute value of a composed stage may change over time.

    Time samples, value clips and splines count, also inside instances. A time sample in any layer the stage uses
    answers without visiting prims; otherwise the authored attributes are checked, each instance prototype once.

    Args:
        stage: The scene's composed stage.

    Returns:
        True when the scene has values to play over time.
    """
    from pxr import Usd

    if any(layer.ListAllTimeSamples() for layer in stage.GetUsedLayers()):
        return True
    return any(
        attribute.ValueMightBeTimeVarying()
        for root in (stage.GetPseudoRoot(), *stage.GetPrototypes())
        for prim in Usd.PrimRange(root)
        for attribute in prim.GetAuthoredAttributes()
    )


def root_layer(scene: Path, specs: Sequence[ViewportSpec], metadata: SceneMetadata) -> str:
    """Compose the scene, clone template, and resources for panes already open at reset.

    Args:
        scene: Scene path to sublayer without modification.
        specs: Currently allocated viewport specifications; empty at initial startup.
        metadata: Root-layer axis and unit scale copied from the scene.

    Returns:
        USD wrapper preserving authored timing and containing the template and existing pane resources.

    Raises:
        ValueError: The scene path cannot be written as a USD asset path, or USD cannot find the source layer.
        pxr.Tf.ErrorException: USD cannot read the source layer.
    """
    asset = scene.resolve().as_posix()
    if "@" in asset:
        raise ValueError(f"scene path cannot contain '@': {asset}")
    from pxr import Sdf

    source = Sdf.Layer.FindOrOpen(asset)
    if source is None:
        raise ValueError(f"Cannot open scene layer: {asset}")
    # Root timing is not inherited from sublayers. Preserve authored fields.
    authored = {
        name: source.pseudoRoot.GetInfo(name)
        for name in ("startTimeCode", "endTimeCode", "timeCodesPerSecond", "framesPerSecond")
        if source.pseudoRoot.HasInfo(name)
    }
    # OpenUSD takes timeCodesPerSecond from framesPerSecond when only the latter is authored, but imported stage
    # metadata, which USD animation reads for its start, holds 24 instead; author the resolved rate.
    if "framesPerSecond" in authored and "timeCodesPerSecond" not in authored:
        authored["timeCodesPerSecond"] = authored["framesPerSecond"]
    timing = [f"    {name} = {value!r}" for name, value in authored.items()]
    trees = _viewport_tree("Template", metadata) + "".join(
        _viewport_tree(spec.camera.split("/")[-2], metadata, spec.resolution) for spec in specs
    )
    return "\n".join(
        [
            "#usda 1.0",
            "(",
            f"    subLayers = [@{asset}@]",
            f'    upAxis = "{metadata.up_axis}"',
            f"    metersPerUnit = {metadata.meters_per_unit!r}",
            *timing,
            ")",
            f'def Scope "{CAMERA_SCOPE.lstrip("/")}"',
            "{",
            trees,
            "}",
            "",
        ]
    )


def dynamic_viewport_spec(index: int, resolution: tuple[int, int]) -> ViewportSpec:
    """Describe one independently owned viewport, allocated when its pane opens.

    Args:
        index: Unique viewport identity.
        resolution: Initial width and height in pixels.

    Returns:
        Independent camera and product paths for the pane.
    """
    root = f"{CAMERA_SCOPE}/Viewport_{index}"
    return ViewportSpec(
        index=index,
        product=f"{root}/Product",
        camera=f"{root}/Camera",
        resolution=resolution,
        distance=DEFAULT_DISTANCE_METERS,
    )


def _viewport_tree(name: str, metadata: SceneMetadata, resolution: tuple[int, int] = (64, 64)) -> str:
    """Build a USD subtree containing an independent camera and color render product.

    Args:
        name: Subtree name under the viewer camera scope.
        metadata: Scene units used to scale the camera clipping range.
        resolution: Initial render-product width and height in pixels.

    Returns:
        USDA text defining the scope, camera, product, and color RenderVar.
    """
    root = f"{CAMERA_SCOPE}/{name}"
    near, far = 0.01 / metadata.meters_per_unit, 100000.0 / metadata.meters_per_unit
    return f"""
 def Scope "{name}" {{
  def Camera "Camera" {{
   float2 clippingRange = ({near}, {far})
   float focalLength = 18.147562
   float horizontalAperture = 20.955
   float verticalAperture = 15.2908
   matrix4d xformOp:transform = ( (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1) )
   uniform token[] xformOpOrder = ["xformOp:transform"]
  }}
  def RenderProduct "Product" {{
   rel camera = <{root}/Camera>
   rel orderedVars = [<{root}/Product/LdrColor>]
   uniform int2 resolution = ({resolution[0]}, {resolution[1]})
   def RenderVar "LdrColor" {{
    uniform string sourceName = "LdrColor"
    uniform token dataType = "color4f"
   }}
  }}
 }}
"""


#: Renderers the viewer creates, in menu order.
RENDERERS = ("full.rtx", "lite.vk", "lite.gl")


def available_renderers() -> tuple[str, ...]:
    """Return the renderers of :data:`RENDERERS` this installation provides, without loading them.

    Only Linux x86-64, Linux aarch64 and Windows x86-64 library builds provide the Vulkan renderer.

    Returns:
        The available renderers, in menu order.

    Example:

        .. code-block:: python

            from sim_viewer.scene import available_renderers

            print(available_renderers())  # ('full.rtx', 'lite.vk', 'lite.gl') where Vulkan is built
    """
    import importlib.util

    has_vulkan = importlib.util.find_spec("isaacsim.rendering.lite.vk") is not None
    return tuple(renderer for renderer in RENDERERS if renderer != "lite.vk" or has_vulkan)


def available_renderer_modes() -> tuple[RendererMode, ...]:
    """Return the render modes the viewer offers with the renderers this installation provides.

    Each renderer offers one mode: RealTimePathTracing for full.rtx, Lit for lite.vk, and OpenGL for lite.gl. An
    installed Vulkan renderer that fails to import is left out with a warning, so the other renderers still start.

    Returns:
        The available modes, in menu order.

    Example:

        .. code-block:: python

            from sim_viewer.scene import available_renderer_modes

            for mode in available_renderer_modes():
                print(mode.label)  # RealTimePathTracing (full.rtx), Lit (lite.vk), OpenGL (lite.gl)
    """
    modes = []
    for renderer in available_renderers():
        if renderer == "lite.vk":
            try:
                from isaacsim.rendering.lite import vk
            except ImportError as error:
                print(
                    f"The Vulkan renderer is installed but cannot be loaded, so it is not offered: {error}",
                    file=sys.stderr,
                )
                continue
            modes.append(RendererMode(renderer, "Lit", settings=vk.VkConfig()))
        else:
            modes.append(RendererMode(renderer, "RealTimePathTracing" if renderer == "full.rtx" else "OpenGL"))
    return tuple(modes)


def make_world_opener(
    specs: Sequence[ViewportSpec],
    rate: RationalRate,
    *,
    device_frames: bool = False,
) -> Callable[..., World]:
    """Return the function the host uses to open a world for a scene.

    Each world plays any USD animation from the scene's authored start, then runs OVPhysX physics and one
    renderer participant per mode of its renderer plan, from :data:`POSITIONS` on, with the host's editing services
    attached. Animation, physics, and the clock suspend together while paused; renderer and capture activations may
    still run. Reopening the open scene, such as to open another renderer, keeps its edits.

    Args:
        specs: Viewport slots.
        rate: Activation rate of capture and rendering.
        device_frames: Retain OVRTX CUDA pixels for GPU-capable presentation providers.

    Returns:
        ``open_world(scene, wake, renderer_plan=plan) -> World``; a plan of modes of :data:`RENDERERS` selects the
        renderers, their settings and the products each renders.
    """
    from isaacsim.viewports.authoring import AuthoringSession

    active_scene: str | None = None
    active_authoring: AuthoringSession | None = None

    def open_world(scene: str, wake: Callable[[], None], *, renderer_plan: RendererPlan) -> World:
        """Open the scene with the planned renderers and viewer authoring participant.

        Args:
            scene: Scene identifier or file path.
            wake: Callback waking the host after new work arrives.
            renderer_plan: Renderers to create, the settings of Vulkan modes, and the products each renders.

        Returns:
            The initialized simulation world.

        Raises:
            ValueError: A planned renderer is not one of :data:`RENDERERS`.
        """
        nonlocal active_scene, active_authoring

        import isaacsim.physics_engines.physx  # noqa: F401 - register the physics backend
        import isaacsim.simulation as simulation_api
        from isaacsim.application.host import attach_editing, attach_inspection, attach_viewports
        from isaacsim.common.interfaces import Query
        from isaacsim.context.local import LocalContext
        from isaacsim.physics.manager import PhysicsConfig, make_physics
        from isaacsim.usd.ovstage import UsdAnimationConfig, make_usd_animation

        unknown = [mode.renderer for mode in renderer_plan.modes if mode.renderer not in RENDERERS]
        if unknown:
            raise ValueError(f"Unknown renderer: {', '.join(unknown)}")

        initial_specs = tuple(specs)
        path = Path(scene)
        metadata = read_scene_metadata(path)
        key = str(path.resolve())
        # Simulation resets retain edits; switching scenes starts a fresh edit layer.
        authoring = active_authoring if key == active_scene and active_authoring is not None else AuthoringSession(key)
        text = authoring.compose(root_layer(path, initial_specs, metadata))
        animation = None
        if _values_vary_over_time(authoring.stage):
            animation_config = UsdAnimationConfig()
            animation_config.rate = simulation_api.RationalRate(rate.numerator, rate.denominator)
            animation = make_usd_animation(animation_config)
        scene_products: list[str] = []
        attached: dict[RendererMode, object] = {}

        def discover_render_products(local_context: LocalContext) -> None:
            """Discover scene products from the loaded stage before renderer registration.

            Args:
                local_context: Finalized context owning the loaded runtime stage.
            """
            viewport_products = {spec.product for spec in initial_specs} | {f"{CAMERA_SCOPE}/Template/Product"}
            products = local_context.read(Query().in_("usd-prim-type", ["RenderProduct"]), "usd-path")
            scene_products.extend(sorted(set(products) - viewport_products))

        def participants() -> list[NativeParticipant]:
            """Create and retain the planned renderers for this world’s lifetime.

            Returns:
                Animation (if the scene has any), physics and renderer participants retained by the world.
            """
            native_rate = simulation_api.RationalRate(rate.numerator, rate.denominator)
            products = [spec.product for spec in initial_specs] + scene_products
            renderers = []
            for index, mode in enumerate(renderer_plan.modes):
                from isaacsim.rendering import manager

                config = manager.RendererConfig()
                if mode.renderer == "lite.gl":
                    from isaacsim.rendering.lite import gl

                    config.provider_config = gl.GlConfig()
                    # This application serves both Electron textures and browser/recording pixels.
                    config.gpu_presentation = True
                    config.cpu_readback = True
                elif mode.renderer == "lite.vk":
                    from isaacsim.rendering.lite import vk

                    # Host pixels remain available; native image export follows viewport demand through the
                    # provider's capability.
                    config.provider_config = vk.VkConfig() if mode.settings is None else mode.settings
                else:
                    from isaacsim.rendering.full import rtx

                    config.provider_config = rtx.RtxConfig()
                    if device_frames:
                        config.device = manager.FrameDevice.CUDA
                # Scene products and new viewports render with the default mode.
                config.render_products = renderer_plan.products_of(mode, products)
                config.rate = native_rate
                attached[mode] = manager.make_renderer(config)
                # Every renderer reads the scene after physics; the default one is the "viewport" participant.
                identity = "viewport" if index == 0 else f"viewport_{index}"
                renderers.append(NativeParticipant(identity, attached[mode], POSITIONS.renderer + index))
            physics = PhysicsConfig()
            physics.engine = "physx"
            physics.rate = native_rate
            animated = []
            if animation is not None:
                animated.append(NativeParticipant("usd_animation", animation, POSITIONS.animation, simulation=True))
            return [
                *animated,
                NativeParticipant("physics", make_physics(physics), POSITIONS.physics, simulation=True),
                *renderers,
            ]

        world = World.open(
            text,
            scene=str(path),
            rate=rate,
            participants=participants,
            prepare_local_context=discover_render_products,
            capture_position=POSITIONS.capture,
            clock_position=POSITIONS.clock,
            on_capture_submit=wake,
            up=metadata.up_vector,
            meters_per_unit=metadata.meters_per_unit,
        )
        attach_viewports(
            world,
            renderers=attached,
            renderer_plan=renderer_plan,
            viewport_specs=initial_specs,
            scene_render_products=scene_products,
            viewport_template=f"{CAMERA_SCOPE}/Template",
        )
        attach_editing(world, authoring=authoring, wake=wake, positions=POSITIONS)
        attach_inspection(world, wake=wake, positions=POSITIONS)
        # Keep the previous session available for fallback until the new world opens successfully.
        active_scene, active_authoring = key, authoring
        return world

    return open_world
