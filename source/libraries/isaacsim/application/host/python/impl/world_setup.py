# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Attach viewport, inspection, and editing capabilities independently to an open world."""

from __future__ import annotations

import threading
from collections.abc import Callable, Iterable, Mapping, Sequence
from concurrent.futures import Future
from typing import TYPE_CHECKING, Any

import numpy as np
from isaacsim.application.host.impl.world import (
    DEFAULT_RENDERER_MODES,
    AttachedRenderer,
    PipelinePositions,
    RendererMode,
    RendererPlan,
)
from isaacsim.common.logging import Logger

if TYPE_CHECKING:
    from isaacsim.application.host.impl.viewports import ViewportSpec
    from isaacsim.application.host.impl.world import World
    from isaacsim.viewports.authoring import AuthoringSession

__all__ = ["attach_viewports", "attach_inspection", "attach_editing"]

_LOGGER = Logger(__name__)

#: Rate of property inspection reads, in hertz.
_INSPECTION_HZ = 10


def attach_viewports(
    world: World,
    *,
    renderers: Mapping[RendererMode, Any],
    renderer_plan: RendererPlan | None = None,
    viewport_specs: Sequence[ViewportSpec] = (),
    scene_render_products: Sequence[str] = (),
    viewport_template: str | None = None,
) -> None:
    """Attach renderer output, picking, and optional client-created viewports without enabling editing.

    Call once after :meth:`World.open`, before the world starts serving. Each renderer must already be attached,
    rendering the products of ``viewport_specs`` and ``scene_render_products`` the plan assigns to its mode. This
    function and :func:`attach_editing` can be called in either order; together they enable editing overlays.

    Args:
        world: World just opened, not yet serving.
        renderers: Native renderer participant of each render mode the world opened.
        renderer_plan: The plan the world was opened for: its modes, the first being the default, and the mode of each
            product. None for a plan of the modes of ``renderers``, in order, that renders every product with the first.
        viewport_specs: Viewport slots already present in the composed stage.
        scene_render_products: RenderProducts authored by the scene, offered as extra viewport sources.
        viewport_template: Prim whose ``Camera`` and ``Product`` children are cloned for each client-created viewport.
            Without it, clients cannot create viewports.

    Raises:
        ValueError: A renderer backend is unknown, the renderers do not match the plan, or viewport services are
            already attached.

    Example:

        .. code-block:: python

            world = World.open(text, scene=scene, rate=rate, participants=participants, on_capture_submit=wake)
            attach_viewports(world, renderers={RendererMode("lite.gl", "OpenGL"): renderer})
            print(world.renderers[0].picker is not None)  # True
    """
    from isaacsim.application.host.impl.renderer_picking import RendererPicker
    from isaacsim.common.exceptions import StatusCode, StatusError
    from isaacsim.viewports.adapters import ContextOutput

    if renderer_plan is None:
        renderer_plan = RendererPlan(tuple(renderers))
    if set(renderers) != set(renderer_plan.modes):
        raise ValueError("renderers must have exactly one participant for each mode of renderer_plan")
    for mode in renderer_plan.modes:
        if mode.renderer not in DEFAULT_RENDERER_MODES:
            raise ValueError(f"Unknown renderer: {mode.renderer}")
    if world.renderer_output_factory is not None:
        raise ValueError("Viewport services are already attached")
    attached = {
        mode: AttachedRenderer(
            mode,
            renderers[mode],
            # OpenGL answers a pick with the nearest prim at the region's center.
            RendererPicker(regions=mode.renderer != "lite.gl"),
        )
        for mode in renderer_plan.modes
    }
    initial_specs = tuple(viewport_specs)
    scene_products = tuple(scene_render_products)
    product_renderers = {
        product: attached[mode] for product, mode in renderer_plan.assignment.items() if mode != renderer_plan.default
    }
    world.renderers = tuple(attached[mode] for mode in renderer_plan.modes)
    world.product_renderers = product_renderers
    world.scene_render_products = scene_products
    world.renderer_output_factory = lambda path, product: ContextOutput(world.local_context, path, product=product)

    desired = {spec.product for spec in initial_specs}
    ready = set(desired)
    # Renderers start with their configured products enabled.
    enabled = set(desired)
    # How often each product was removed, so a move requested before a removal cannot apply after it.
    removals: dict[str, int] = {}
    lifecycle_lock = threading.RLock()

    def set_render_product_enabled(product: str, demanded: bool) -> None:
        """Apply the same viewport demand to rendering and overlay calibration.

        Args:
            product: Render product path.
            demanded: Whether the viewport needs frames.
        """
        with lifecycle_lock:
            (enabled.add if demanded else enabled.discard)(product)
            if product in ready:
                world.renderer_of(product).participant.set_product_enabled(product, demanded)
                if world.gizmo_capture is not None:
                    world.gizmo_capture.set_product_enabled(product, demanded)

    world.set_render_product_enabled = set_render_product_enabled
    world.viewport_specs = initial_specs
    if world._attach_editing_overlays is not None:
        world._attach_editing_overlays()
    if len(attached) > 1 or any(mode.settings is not None for mode in attached):

        def running(mode: RendererMode) -> AttachedRenderer | None:
            """Return the renderer that renders ``mode``, or the one whose participant it shares.

            Args:
                mode: Render mode.

            Returns:
                The attached renderer, or None when the world runs neither.
            """
            with lifecycle_lock:
                return attached.get(mode) or next(
                    (a for a in attached.values() if a.mode.shares_participant(mode)), None
                )

        def apply_settings(mode: RendererMode) -> AttachedRenderer:
            """Apply ``mode``'s settings to the participant it shares, and record that it renders ``mode`` now.

            Every product of that participant switches with it.

            Args:
                mode: Render mode whose participant the world runs with other settings.

            Returns:
                The renderer of ``mode``.

            Raises:
                ValueError: The world runs neither ``mode`` nor a mode that shares its participant.
            """
            source = running(mode)
            if source is None:
                raise ValueError(f"{mode.label} is not open in this world")
            if source.mode == mode:
                return source
            # Waits for a render in progress, so the lifecycle lock is not held; the moves that use it are queued
            # behind this one.
            source.participant.set_provider_config(mode.settings)
            replaced = AttachedRenderer(mode, source.participant, source.picker)
            with lifecycle_lock:
                del attached[source.mode]
                attached[mode] = replaced
                world.renderers = tuple(replaced if other is source else other for other in world.renderers)
                for product, other in tuple(product_renderers.items()):
                    if other is source:
                        product_renderers[product] = replaced
            return replaced

        def move_viewport(spec: ViewportSpec, mode: RendererMode) -> Future:
            """Move a viewport's product to the renderer of ``mode`` at the capture participant's next activation.

            The product keeps its frame attribute, so its last frame stays readable until the new renderer publishes.
            A mode that shares a participant with one the world runs first applies its settings to that participant,
            which switches every product it renders.

            Args:
                spec: Viewport whose product moves.
                mode: One of the world's render modes, or a mode that shares a participant with one.

            Returns:
                Future completed once the move is published; the new renderer renders the product from that frame on.
                It fails with ``ValueError`` when the viewport is removed first, with the renderer's error when the
                new renderer rejects the product or its settings, and when a later scene command in the same frame
                fails.

            Raises:
                ValueError: The world runs neither ``mode`` nor a mode that shares its participant.
            """
            # Validate now; the command resolves the participant again, since moves queued before it may change its
            # settings.
            if running(mode) is None:
                raise ValueError(f"{mode.label} is not open in this world")
            with lifecycle_lock:
                removed = removals.get(spec.product, 0)

            def require_viewport() -> None:
                """Refuse to move a removed viewport; hold the lifecycle lock.

                Queued, running and late moves alike must not assign a removed viewport. A viewport never created yet
                may move; it registers with its new renderer.

                Raises:
                    ValueError: The viewport was removed after the move was requested.
                """
                count = removals.get(spec.product, 0)
                if count != removed or (count and spec.product not in desired):
                    raise ValueError(f"viewport {spec.index} was removed before it moved to {mode.label}")

            def move(view: Any) -> None:
                # Settings are not applied for a viewport already removed, nor is it moved if removed meanwhile.
                with lifecycle_lock:
                    require_viewport()
                target = apply_settings(mode)
                with lifecycle_lock:
                    require_viewport()
                    source = world.renderer_of(spec.product)
                    if source is target:
                        return
                    # A product not registered yet, or not created yet, joins its new renderer when it registers.
                    if spec.product in ready:
                        source.participant.remove_product(spec.product)
                        added = False
                        try:
                            target.participant.add_product(spec.product)
                            added = True
                            target.participant.set_product_enabled(spec.product, spec.product in enabled)
                        except BaseException:
                            # Keep rendering only where the world says the product is.
                            if added:
                                try:
                                    target.participant.remove_product(spec.product)
                                except Exception as error:  # noqa: BLE001 - restore the source first
                                    _LOGGER.error(f"{mode.label} kept {spec.product} after a failed move: {error}")
                            source.participant.add_product(spec.product)
                            source.participant.set_product_enabled(spec.product, spec.product in enabled)
                            raise
                    if target is world.renderers[0]:
                        product_renderers.pop(spec.product, None)
                    else:
                        product_renderers[spec.product] = target

            root = spec.camera.rsplit("/", 1)[0]
            # Moves of one viewport coalesce, so only the newest requested renderer is applied.
            return world.commands.submit(root + "/renderer", "viewport_topology", move)

        world.move_viewport = move_viewport
    if viewport_template is None:
        return

    def create_viewport(spec: ViewportSpec) -> Future:
        """Clone one camera/product subtree through the capture participant's publication boundary.

        Args:
            spec: Viewport subtree to create.

        Returns:
            Future completed after the clone is published and the product registered.
        """
        root = spec.camera.rsplit("/", 1)[0]
        with lifecycle_lock:
            desired.add(spec.product)
            if spec.product in ready:
                done: Future = Future()
                done.set_result(None)
                return done
            # A recreated product must not reuse an output, and its retained frame, from a removed one.
            world.close_renderer_outputs(spec.product)
            # Coalesce a clone with its own cancellation, never with a previous pane's removal.
            removed = removals.get(spec.product, 0)
            key = f"{spec.product}/instance_{removed}"
            cloned = world.commands.submit(
                key, "viewport_topology", lambda view: view.clone_prim(viewport_template, [root])
            )

            def register(view: Any) -> None:
                cloned.result()
                with lifecycle_lock:
                    if spec.product in desired and removals.get(spec.product, 0) == removed:
                        view.write([spec.product], "resolution", np.asarray([spec.resolution], dtype=np.int32))
                        world.renderer_of(spec.product).participant.add_product(spec.product)
                        if world.gizmo_capture is not None:
                            world.gizmo_capture.add_product(spec.product)
                        ready.add(spec.product)

            # Sharing the column with clone forces registration into the next activation.
            return world.commands.submit(key + "/ready", "viewport_topology", register)

    def remove_viewport(spec: ViewportSpec) -> None:
        """Release rendering immediately and publish removal of the runtime subtree.

        Args:
            spec: Viewport subtree to retire.
        """
        root = spec.camera.rsplit("/", 1)[0]

        def remove(view: Any) -> None:
            try:
                view.remove_prim(root)
            except StatusError as error:
                # This removal superseded a clone that was never published, so there is nothing to remove.
                if error.code != StatusCode.NOT_FOUND:
                    raise

        with lifecycle_lock:
            removed = removals.get(spec.product, 0)
            removals[spec.product] = removed + 1
            desired.discard(spec.product)
            enabled.discard(spec.product)
            if spec.product in ready:
                ready.discard(spec.product)
                world.renderer_of(spec.product).participant.remove_product(spec.product)
                if world.gizmo_capture is not None:
                    world.gizmo_capture.remove_product(spec.product)
            product_renderers.pop(spec.product, None)
            world.commands.submit(f"{spec.product}/instance_{removed}", "viewport_topology", remove)
            # Retire the prims even if an output fails to close; report that failure afterwards.
            world.close_renderer_outputs(spec.product)

    world.create_viewport = create_viewport
    world.remove_viewport = remove_viewport


def attach_inspection(
    world: World,
    *,
    wake: Callable[[], None],
    body_paths: Iterable[str] | None = None,
    positions: PipelinePositions = PipelinePositions(),
) -> None:
    """Attach live property sampling without authoring, manipulation, or a renderer.

    Call once from the world opener, before the world starts serving. Ordinary hierarchy and property reads
    are already available on :class:`AppHost`; this adds the participant that samples live inspection demand.

    Args:
        world: Newly opened simulation world.
        wake: Callback waking the host when inspection needs a paused activation.
        body_paths: Rigid bodies whose derived world matrices and live physics velocities are sampled.
            None discovers prims with ``PhysicsRigidBodyAPI`` in the local context during setup.
            Pass an empty iterable to disable live velocity sampling. Poses still reflect runtime stage transforms.
        positions: Inspection participant position, consistent with the world's physics and renderer positions.

    Raises:
        ValueError: Inspection is already attached.

    Example:

        .. code-block:: python

            attach_inspection(world, wake=wake)
            print(world.inspection is not None)  # True
    """
    from isaacsim.application.host.impl.inspection import PropertyInspection
    from isaacsim.application.host.impl.scene_commands import SceneCommands
    from isaacsim.simulation import RationalRate

    if world.inspection is not None:
        raise ValueError("Inspection is already attached")
    if body_paths is None:
        from isaacsim.common.interfaces import Query

        body_paths = world.local_context.read(Query().contains("usd-schemas", "PhysicsRigidBodyAPI"), "usd-path")
    bodies = set(body_paths)
    worker = SceneCommands(rate=RationalRate(_INSPECTION_HZ), on_submit=wake)
    # Editing may be attached after inspection, so look up the authoring session at each capture.
    inspection = PropertyInspection(worker, bodies, world.local_context, authoring=lambda: world.authoring)
    world.simulation.attach_participant("property_inspection", worker.capture, position=positions.inspection)
    world.inspection = inspection
    world.command_sources.append(worker)


def attach_editing(
    world: World,
    *,
    authoring: AuthoringSession,
    wake: Callable[[], None],
    positions: PipelinePositions = PipelinePositions(),
) -> None:
    """Attach authored edits and live manipulation, with overlays when viewports are present.

    Call once from the world opener, before the world starts serving. Headless editing is supported.
    This function and :func:`attach_viewports` can be called in either order; together they enable editing overlays.
    Inspection is independent; use :func:`attach_inspection` when live property sampling is needed.

    Args:
        world: Newly opened simulation world.
        authoring: Edit layer the world's stage was composed from; reuse it across resets of the same scene.
        wake: Callback waking the host when an editing worker queues a command.
        positions: Worker positions, consistent with those given to :meth:`World.open` and the renderer.

    Raises:
        ValueError: Editing is already attached.

    Example:

        .. code-block:: python

            attach_editing(world, authoring=authoring, wake=wake)
            print(world.authoring is authoring)  # True
    """
    from isaacsim.application.host.impl.authoring_sync import AuthoringSync
    from isaacsim.application.host.impl.gizmo_capture import GizmoCapture
    from isaacsim.application.host.impl.manipulation import RigidBodyPoseBackend
    from isaacsim.application.host.impl.scene_commands import SceneCommands
    from isaacsim.application.host.impl.selection_manipulation import SelectionManipulation
    from isaacsim.viewports.authoring import LiveManipulation

    if world.authoring is not None or world.manipulation is not None:
        raise ValueError("Editing is already attached")
    world.authoring = authoring
    world.authoring_revision = authoring.revision
    world.authoring_sync = AuthoringSync(authoring.stage)
    world.pose_backend = RigidBodyPoseBackend.from_stage(authoring.stage, world)
    world.manipulation = SelectionManipulation(LiveManipulation(world.pose_backend), authoring)
    worker = SceneCommands(rate=world.rate, on_submit=wake)
    world.simulation.attach_participant("manipulation", worker.capture, position=positions.manipulation)

    def publish_live(view: object) -> dict:
        try:
            return world.manipulation.tick(view)
        except Exception as error:
            world.simulation.fail(f"Live pose publication failed; reset required: {error}")
            raise

    worker.add_reader("holds", publish_live)
    world.command_sources.append(worker)
    world.manipulation_worker = worker

    def attach_overlays() -> None:
        """Enable overlays once viewport and editing services are both available."""
        output_factory = world.renderer_output_factory
        if output_factory is None:
            return
        # Setup may have probed a raw output already. Future requests must get the wrapped output.
        world.close_renderer_outputs()
        capture = GizmoCapture(
            [spec.product for spec in world.viewport_specs] + list(world.scene_render_products),
            world.authoring_sync.body_paths,
            world.meters_per_unit,
            authoring=authoring,
        )
        capture_worker = SceneCommands(rate=world.rate, on_submit=wake)
        world.simulation.attach_participant("gizmo_capture", capture_worker.capture, position=positions.gizmo_capture)
        capture_worker.add_reader("calibration", capture.capture)
        world.command_sources.append(capture_worker)
        world.gizmo_capture = capture
        world.renderer_output_factory = lambda path, product: capture.wrap(output_factory(path, product), product, path)
        world._attach_editing_overlays = None

    # Retain the editing configuration until viewports exist, without adding work to a headless editor.
    world._attach_editing_overlays = attach_overlays
    attach_overlays()
