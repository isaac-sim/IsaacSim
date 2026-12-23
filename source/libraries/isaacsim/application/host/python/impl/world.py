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

"""A world: one open run of a scene, with its local context, orchestration, capture participant and clock.

A scene is the USD file; a world is one run of it. The host owns one world at a time and replaces it whole to stop
(reset) or to open another scene, so one scene yields many worlds over its lifetime; the orchestration has no reset,
and stopping a simulation is permanent. Viewports, live inspection, and editing are attached independently.

Participants are of two kinds. Presentation participants (the capture participant, the renderer) run whenever the host
steps. Simulation participants (the :class:`SimulationClock`, and any native participant registered with
``simulation=True``, such as physics) run only while the world is running; while it is paused they are suspended, so
the host can still step to render a camera move or an edit without advancing simulation time.
"""

from __future__ import annotations

import functools
import gc
import secrets
import threading
from collections.abc import Callable, Iterator, Mapping, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import TYPE_CHECKING, Any

from isaacsim.application.host.impl.clock import SimulationClock
from isaacsim.application.host.impl.external_client import ExternalClientParticipant
from isaacsim.application.host.impl.scene_commands import SceneCommands
from isaacsim.common.profiling import ovpc

if TYPE_CHECKING:
    from isaacsim.application.host.impl.authoring_sync import AuthoringSync
    from isaacsim.application.host.impl.gizmo_capture import GizmoCapture
    from isaacsim.application.host.impl.inspection import PropertyInspection
    from isaacsim.application.host.impl.viewports import ViewportSpec
    from isaacsim.application.host.impl.world_reader import TimestampedReader
    from isaacsim.context.local import LocalContext
    from isaacsim.simulation import RationalRate
    from isaacsim.viewports.authoring import AuthoringSession


__all__ = [
    "AttachedRenderer",
    "NativeParticipant",
    "PipelinePositions",
    "RendererMode",
    "RendererPlan",
    "World",
]


@dataclass(frozen=True)
class _Reads:
    """The ``SimulationServer`` that serves a world's HTTP reads in process, with its listener."""

    #: The running server.
    server: Any
    #: Its in-process listener, an ``_InProcessReads``.
    listener: Any
    #: The identifier the server names the simulation by.
    simulation_id: str


@dataclass(frozen=True)
class RendererMode:
    """A render mode that one renderer offers; a renderer may offer several.

    Modes of one renderer that both carry ``settings`` are variants of one participant: a world runs one of them, and a
    viewport that switches to another applies its settings to that participant without reopening the world, which
    switches every viewport the participant renders. Modes without settings each have their own participant.

    Args:
        renderer: Renderer the world opener creates, such as ``full.rtx`` or ``lite.gl``.
        mode: Render mode of that renderer, such as ``RealTimePathTracing``.
        settings: Hashable renderer library settings the world opener and the host apply to the participant, such as
            a ``VkConfig``; None for a mode without settings.

    Example:

        .. code-block:: python

            from isaacsim.application.host import RendererMode

            mode = RendererMode("lite.gl", "OpenGL")
            print(mode.label)  # OpenGL (lite.gl)
    """

    #: Renderer the world opener creates, such as ``full.rtx`` or ``lite.gl``.
    renderer: str
    #: Render mode of that renderer, such as ``RealTimePathTracing``.
    mode: str
    #: Hashable renderer library settings applied to the participant; None for a mode without settings.
    settings: Any = None

    def shares_participant(self, other: RendererMode) -> bool:
        """Return whether this mode and ``other`` are settings of one participant of the same renderer.

        Args:
            other: Another render mode.

        Returns:
            True when both name the same renderer and carry settings.

        Example:

            .. code-block:: python

                from isaacsim.application.host import RendererMode

                lit = RendererMode("lite.vk", "Lit", settings=("shading", "lit"))
                unlit = RendererMode("lite.vk", "Unlit", settings=("shading", "unlit"))
                print(lit.shares_participant(unlit))  # True
                print(lit.shares_participant(RendererMode("lite.gl", "OpenGL")))  # False
        """
        return self.renderer == other.renderer and self.settings is not None and other.settings is not None

    @property
    def label(self) -> str:
        """The mode followed by its renderer in parentheses, such as ``OpenGL (lite.gl)``."""
        return f"{self.mode} ({self.renderer})"


#: The render mode of each renderer backend, reported when a world or host names a renderer without render modes.
DEFAULT_RENDERER_MODES = {
    "full.rtx": RendererMode("full.rtx", "RealTimePathTracing"),
    "lite.vk": RendererMode("lite.vk", "Lit"),
    "lite.gl": RendererMode("lite.gl", "OpenGL"),
}


@dataclass(frozen=True)
class RendererPlan:
    """The renderers a world opens, one participant per mode, and the mode that renders each viewport product.

    Args:
        modes: Render modes to open, without repeats or two that share a participant. The first renders every product
            ``assignment`` does not name, such as new viewports and the scene's own RenderProducts.
        assignment: RenderProduct path to the mode that renders it; each mode must be in ``modes``.

    Raises:
        ValueError: ``modes`` is empty, repeats a mode or has two that share a participant, or ``assignment`` names a
            mode outside ``modes``.

    Example:

        .. code-block:: python

            from isaacsim.application.host import RendererMode, RendererPlan

            rtx, gl = RendererMode("full.rtx", "RealTimePathTracing"), RendererMode("lite.gl", "OpenGL")
            plan = RendererPlan((rtx, gl), {"/Viewer/Viewport_1/Product": gl})
            print(plan.mode_of("/Viewer/Viewport_0/Product").label)  # RealTimePathTracing (full.rtx)
    """

    modes: tuple[RendererMode, ...]
    assignment: Mapping[str, RendererMode] = field(default_factory=dict, hash=False)

    def __post_init__(self) -> None:
        """Validate the plan and freeze its modes and assignment.

        Raises:
            ValueError: ``modes`` is empty, repeats a mode or has two that share a participant, or ``assignment`` names
                a mode outside ``modes``.
        """
        modes = tuple(self.modes)
        if not modes or len(set(modes)) != len(modes):
            raise ValueError("a renderer plan needs at least one render mode and must not repeat one")
        for index, mode in enumerate(modes):
            if any(mode.shares_participant(other) for other in modes[index + 1 :]):
                raise ValueError(f"a renderer plan runs one mode of {mode.renderer} with settings")
        stray = set(self.assignment.values()) - set(modes)
        if stray:
            labels = ", ".join(sorted(mode.label for mode in stray))
            raise ValueError(f"the renderer plan assigns modes it does not open: {labels}")
        object.__setattr__(self, "modes", modes)
        object.__setattr__(self, "assignment", MappingProxyType(dict(self.assignment)))

    @property
    def default(self) -> RendererMode:
        """The mode that renders products the assignment does not name."""
        return self.modes[0]

    def mode_of(self, product: str) -> RendererMode:
        """Return the mode that renders ``product``.

        Args:
            product: RenderProduct path.

        Returns:
            The assigned mode, or :attr:`default`.
        """
        return self.assignment.get(product, self.modes[0])

    def products_of(self, mode: RendererMode, products: Sequence[str]) -> list[str]:
        """Select the products ``mode`` renders, in their given order.

        Args:
            mode: One of ``modes``.
            products: RenderProduct paths.

        Returns:
            The products assigned to ``mode``.
        """
        return [product for product in products if self.mode_of(product) == mode]


@dataclass(frozen=True)
class AttachedRenderer:
    """One renderer participant of a world, with the picker that answers queries about its products."""

    #: Render mode the participant renders; its ``renderer`` names the backend, such as ``full.rtx`` or ``lite.gl``.
    mode: RendererMode
    #: Native renderer participant.
    participant: Any
    #: Answers pick queries about the products this renderer renders.
    picker: Any


@dataclass(frozen=True)
class NativeParticipant:
    """A native participant to attach to a new world."""

    #: Unique participant identity.
    identity: str
    #: The participant; a fresh instance per world.
    participant: Any
    #: Pipeline position; above the capture participant's to see its writes in the same frame.
    position: int
    #: Suspend and resume it with the simulation clock, as for physics; it must be fixed-rate.
    simulation: bool = False
    #: Optional exact output frequency. By default, each activation can publish.
    output_rate: RationalRate | None = None


@dataclass(frozen=True)
class PipelinePositions:
    """Participant positions within one activation: the scene writes before physics, and physics before rendering.

    :meth:`World.open` places the capture participant and clock. :func:`attach_inspection` places property sampling;
    :func:`attach_editing` places the editing workers.
    Place an application's animation, physics and renderer participants at :attr:`animation`, :attr:`physics` and
    :attr:`renderer`.
    """

    #: Applies queued scene edits.
    capture: int = 1
    #: Advances simulation time.
    clock: int = 50
    #: Plays time-sampled USD animation, such as a ``make_usd_animation`` participant, before live edits and physics.
    animation: int = 51
    #: Publishes live body poses before physics reads them.
    manipulation: int = 60
    #: Steps physics.
    physics: int = 70
    #: Reads property values after physics.
    inspection: int = 71
    #: Calibrates overlays immediately before rendering.
    gizmo_capture: int = 99
    #: Renders the published scene; several renderers take consecutive positions from here.
    renderer: int = 100


@functools.cache
def _ovstage_bindings() -> Any:
    """Import the native ``isaacsim.usd.ovstage`` bindings once, on first use, so importing this module loads no runtime.

    Returns:
        The bindings module, whose internal ``_read_published`` reads published data.
    """
    from isaacsim.usd.ovstage.bindings import _bindings as native

    return native


class _PublishedState:
    """Read the data a stage's simulation published to World State, as a viewer reads it.

    Internal to the host. Values are those World State stores: an attribute the simulation never published is absent
    rather than its schema fallback. Each value reports the time it was published, except that a value older than the
    retained history reports an upper bound and ``usd-children`` reports the requested state's time.

    Args:
        stage_id: Runtime stage the simulation publishes into.

    Example:

        .. code-block:: python

            values, times = world.published.read_with_timestamps(["/World/Cube"], "size", time=world.current_time)
    """

    def __init__(self, stage_id: int) -> None:
        self.stage_id = stage_id

    def read_with_timestamps(
        self, paths: str | Sequence[str], name: str, time: int | None = None
    ) -> tuple[Any, list[int]]:
        """Read one attribute with the publication time of each prim's own value.

        Args:
            paths: One absolute prim path or a list of them.
            name: Attribute name.
            time: Simulation time in nanoseconds to read the state after, or None for the latest published state.

        Returns:
            The values and one publication time in nanoseconds per path.

        Raises:
            StatusError: A value is absent (INVALID_ARGUMENT), the time is not published or retained, or the read
                fails.
        """  # noqa: DOC502 - raised by the native read
        return _ovstage_bindings()._read_published(self.stage_id, paths, name, time)

    def read(self, paths: str | Sequence[str], name: str, time: int | None = None) -> Any:
        """Read one attribute without looking up publication times.

        Args:
            paths: One absolute prim path or a list of them.
            name: Attribute name.
            time: Simulation time in nanoseconds to read the state after, or None for the latest published state.

        Returns:
            The values, as :meth:`read_with_timestamps` reads them.
        """
        return _ovstage_bindings()._read_published(self.stage_id, paths, name, time, timestamps=False)[0]


class World:
    """One open run of a scene. Create it with :meth:`open`; close it with :meth:`close`.

    A reset or a scene switch replaces the world. Use :func:`attach_viewports` for renderer output, picking, and
    client-created viewports, :func:`attach_inspection` for live property sampling, and :func:`attach_editing` for
    authoring, manipulation, and overlays. Unattached capabilities remain ``None`` and their operations are refused.
    A host given a ``viewport_factory`` also needs ``attach_viewports(viewport_template=...)``.

    Args:
        local_context: The ``LocalContext`` owning the runtime stage and its physics access.
        simulation: The orchestration owner.
        commands: Queued scene edits and their capture participant.
        rate: Frame rate the host steps at.
        scene: Scene path this world was opened from.
        clock: The simulation clock.
        simulation_participants: Identities suspended and resumed together, the clock's first.
        up: Stage up axis as a vector.
        meters_per_unit: Stage units in meters.
        on_external_submit: Wake the host when an external batch arrives.
    """

    def __init__(
        self,
        local_context: LocalContext,
        simulation: Any,
        commands: SceneCommands,
        rate: RationalRate,
        scene: str,
        *,
        clock: SimulationClock,
        simulation_participants: Sequence[str],
        up: tuple[float, float, float] = (0.0, 0.0, 1.0),
        meters_per_unit: float = 1.0,
        on_external_submit: Callable[[], None] | None = None,
    ) -> None:
        self.clock = clock
        self.simulation_participants = tuple(simulation_participants)
        self.running = False
        self.local_context = local_context
        self.simulation = simulation
        self.commands = commands
        self.rate = rate
        from isaacsim.simulation import Period

        self._period = Period(rate)
        self.scene = scene
        self.up = up
        self.meters_per_unit = meters_per_unit
        self.frames_stepped = 0
        #: Creates the output for a ``(render_var, product)`` pair on first use; None while no renderer is attached.
        self.renderer_output_factory: Callable[[str, str], Any] | None = None
        self._renderer_outputs: dict[tuple[str, str], Any] = {}
        self._renderer_outputs_lock = threading.Lock()
        #: Every renderer participant, the default first; empty until :func:`attach_viewports`.
        self.renderers: tuple[AttachedRenderer, ...] = ()
        #: Products rendered by a renderer other than the default, and their renderer.
        self.product_renderers: Mapping[str, AttachedRenderer] = {}
        #: Moves a viewport's product to another of :attr:`renderers`, or to a mode that shares a participant with one
        #: of them, whose settings it applies first; returns a ``concurrent.futures.Future`` that completes once the
        #: move is published. None while a single renderer without settings renders every product.
        self.move_viewport: Callable[[ViewportSpec, RendererMode], Any] | None = None
        #: RenderProducts authored by the scene, offered as viewport sources besides the host's own.
        self.scene_render_products: tuple[str, ...] = ()
        #: Edit layer shared by the worlds of one scene; None when the stage cannot be edited.
        self.authoring: AuthoringSession | None = None
        #: ``authoring.revision`` this world was composed from; a newer revision reopens the world before it runs.
        self.authoring_revision = 0
        #: Mirrors authored edits into the running stage.
        self.authoring_sync: AuthoringSync | None = None
        #: Live body manipulation, applied by :attr:`manipulation_worker`. It must be a group-aware
        #: ``SelectionManipulation`` controller.
        self.manipulation: Any = None
        #: Pose backend of :attr:`manipulation`, whose held poses :meth:`set_running` files as the world resumes.
        self.pose_backend: Any = None
        #: Worker that runs manipulation commands before physics.
        self.manipulation_worker: SceneCommands | None = None
        #: Reads property values after physics.
        self.inspection: PropertyInspection | None = None
        #: Overlay calibration composited into renderer outputs.
        self.gizmo_capture: GizmoCapture | None = None
        # Complete editing setup when viewport outputs become available.
        self._attach_editing_overlays: Callable[[], None] | None = None
        #: Viewport slots composed into this world when it opened.
        self.viewport_specs: tuple[ViewportSpec, ...] = ()
        #: Creates a client viewport's camera and product; returns a ``concurrent.futures.Future`` that completes once
        #: rendering can use them.
        self.create_viewport: Callable[[ViewportSpec], Any] | None = None
        #: Releases a client viewport's camera and product.
        self.remove_viewport: Callable[[ViewportSpec], None] | None = None
        #: Starts or stops rendering one RenderProduct as its viewport becomes visible or hidden.
        self.set_render_product_enabled: Callable[[str, bool], None] | None = None
        external = SceneCommands(rate=rate, on_submit=on_external_submit, participant_type=ExternalClientParticipant)
        self.external_client = external.capture
        #: Application workers whose queued commands keep the host stepping, closed with the world.
        self.command_sources: list[SceneCommands] = [external]
        #: Serves the World State read routes, started last by :meth:`open`; None for a world built directly.
        self._reads: _Reads | None = None

    def renderer_of(self, product: str) -> AttachedRenderer | None:
        """Return the renderer that renders ``product``.

        Args:
            product: RenderProduct path.

        Returns:
            Its renderer, the default renderer for a product no other renderer was given, or None before
            :func:`attach_viewports`.

        Example:

            .. code-block:: python

                attached = world.renderer_of("/ViewerCameras/Viewport_0/Product")
                print(attached.mode.label if attached is not None else "no renderer")
        """
        attached = self.product_renderers.get(product)
        return attached if attached is not None else (self.renderers[0] if self.renderers else None)

    def set_selection_outline(self, paths: Sequence[str]) -> bool:
        """Outline ``paths`` in every renderer that supports selection outlines.

        Args:
            paths: Selected prim paths; empty clears the outline.

        Returns:
            Whether any renderer supports outlines.

        Example:

            .. code-block:: python

                print(world.set_selection_outline(["/World/Cube"]))  # True when a renderer outlines selections
        """
        supported = False
        for attached in self.renderers:
            if attached.participant.supports_selection_outline:
                attached.participant.set_selection_outline(list(paths))
                supported = True
        return supported

    def renderer_output(self, path: str, product: str) -> Any:
        """Return the world's one retained output for a product/variable pair.

        Args:
            path: RenderVar path.
            product: RenderProduct path.

        Returns:
            The cached output, created by ``renderer_output_factory`` on first use, or None without a factory.
        """
        with self._renderer_outputs_lock:
            key = (product, path)
            output = self._renderer_outputs.get(key)
            if output is None and self.renderer_output_factory is not None:
                output = self._renderer_outputs[key] = self.renderer_output_factory(path, product)
            return output

    @contextmanager
    def renderer_output_probe(self, path: str, product: str) -> Iterator[Any]:
        """Lend an output for a one-off inspection without growing the cache.

        Args:
            path: RenderVar path.
            product: RenderProduct path.

        Yields:
            The cached output when one exists, otherwise a temporary output closed on exit, or None without a factory.
        """
        with self._renderer_outputs_lock:
            output = self._renderer_outputs.get((product, path))
        factory = self.renderer_output_factory
        if output is not None or factory is None:
            yield output
            return
        output = factory(path, product)
        try:
            yield output
        finally:
            output.close()

    def close_renderer_outputs(self, product: str | None = None) -> None:
        """Release selected cached outputs, attempting every close even after a failure.

        Args:
            product: RenderProduct whose outputs to release, or None for all.

        Raises:
            ExceptionGroup: One or more outputs failed to close.
        """
        errors = []
        with self._renderer_outputs_lock:
            for key in list(self._renderer_outputs):
                if product is None or key[0] == product:
                    output = self._renderer_outputs.pop(key)
                    try:
                        output.close()
                    except Exception as error:
                        errors.append(error)
        if errors:
            raise ExceptionGroup("Renderer output cleanup failed", errors)

    def has_pending(self) -> bool:
        """Check whether an application participant needs another activation.

        Returns:
            Whether any command source has queued commands.

        Example:

            .. code-block:: python

                print(world.has_pending())  # False when all application queues are empty.
        """
        return self.commands.has_pending() or any(worker.has_pending() for worker in self.command_sources)

    @classmethod
    @ovpc.profile(name="World.open", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX)
    def open(
        cls,
        root_layer: str,
        *,
        scene: str,
        rate: RationalRate,
        participants: Callable[[], Sequence[NativeParticipant]] = tuple,
        prepare_local_context: Callable[[LocalContext], None] | None = None,
        capture_position: int = 1,
        clock_position: int = 50,
        on_capture_submit: Callable[[], None] | None = None,
        up: tuple[float, float, float] = (0.0, 0.0, 1.0),
        meters_per_unit: float = 1.0,
    ) -> World:
        """Author a stage from USD text, create the simulation and attach the participants.

        Args:
            root_layer: USD text of the root layer.
            scene: Scene path, for reporting.
            rate: Frame rate of the capture participant and of host steps.
            participants: Creates the native participants of this world.
            prepare_local_context: Configures the finalized context before orchestration and participant creation.
            capture_position: Pipeline position of the capture participant.
            clock_position: Pipeline position of the simulation clock: after capture and before rendering.
            on_capture_submit: Called when a scene command is queued, to wake the host loop.
            up: Stage up axis, for the viewer's cameras.
            meters_per_unit: Stage units in meters, for the viewer's cameras.

        Returns:
            The world; its simulation is created at time zero with the simulation participants suspended, and a
            ``SimulationServer`` with an in-process listener serves its World State reads.
        """
        import isaacsim.simulation as orchestration
        from isaacsim.context.local import make_local_context

        local_context = make_local_context()
        simulation = commands = clock = world = None
        try:
            local_context.create_from_string(root_layer)
            local_context.finalize()
            if prepare_local_context is not None:
                prepare_local_context(local_context)
            # First-use shader compilation may take several minutes on a cold renderer cache.
            simulation = orchestration.make_simulation(local_context.stage_id, startup_timeout_ns=420_000_000_000)
            simulation.create()
            simulated = []
            for native in participants():
                simulation.attach_participant(
                    native.identity, native.participant, position=native.position, output_rate=native.output_rate
                )
                if native.simulation:
                    simulated.append(native.identity)
            commands = SceneCommands(rate=rate, on_submit=on_capture_submit)
            simulation.attach_participant("capture", commands.capture, position=capture_position)
            clock = SimulationClock(simulation, position=clock_position, rate=rate)
            simulated.insert(0, clock.identity)
            for identity in simulated:
                simulation.suspend_participant(identity)
            clock.start()
            world = cls(
                local_context,
                simulation,
                commands,
                rate,
                scene,
                clock=clock,
                simulation_participants=simulated,
                up=up,
                meters_per_unit=meters_per_unit,
                on_external_submit=on_capture_submit,
            )
            simulation.attach_participant("external_client", world.external_client, position=capture_position + 1)
            from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
            from isaacsim.server.simulation.bindings._bindings import _InProcessReads

            listener = _InProcessReads.create()
            simulation_id = secrets.token_hex(8)
            server = SimulationServer.start(
                simulation, local_context, SimulationServerConfig(simulation_id, [listener])
            )
            world._reads = _Reads(server, listener, simulation_id)
        except BaseException:
            if simulation is not None:
                # Stopping wakes the workers already started; they are joined before the data they use is released.
                simulation.stop()
                if commands is not None:
                    commands.close()
                if world is not None:
                    for inbox in world.command_sources:
                        inbox.close()
                if clock is not None:
                    clock.join()
                simulation.close()
                simulation = None
            gc.collect()
            if local_context.stage_id != -1:
                local_context.close()
            raise
        return world

    @property
    def current_time(self) -> int:
        """Confirmed owner time in nanoseconds, including presentation time while paused."""
        return int(self.simulation.current_time)

    @property
    def published(self) -> TimestampedReader:
        """Reader of the World State the simulation published, with sparse values and their publication times."""
        return _PublishedState(self.local_context.stage_id)

    @property
    def sim_time_ns(self) -> int:
        """Simulation time in nanoseconds, from the simulation clock's timeline."""
        return self.clock.sim_time_ns

    def set_running(self, running: bool) -> None:
        """Resume or suspend the simulation participants. Idempotent.

        Args:
            running: Whether simulation time may advance.
        """
        if running == self.running:
            return
        if running:
            self.clock.prepare_resume(self.current_time)
            # Poses held while physics was suspended are filed while it still is, so physics applies them before
            # its first resumed step, whatever runs first.
            if self.pose_backend is not None:
                self.pose_backend.file_held()
            for identity in self.simulation_participants:
                self.simulation.resume_participant(identity)
        else:
            for identity in self.simulation_participants:
                self.simulation.suspend_participant(identity)
        self.running = running

    def step_simulation_frame(self) -> int:
        """Advance simulation time by exactly one frame: step owner time to the clock's next activation.

        ``Simulation.step`` runs the activations at its target, so the clock runs exactly once. Presentation
        participants run as many times as their activations fall in that span. Exactness applies to the clock; another
        simulation participant at a different rate runs as many times as its own activations fall in the span.

        Returns:
            The simulation time after the step.

        Raises:
            RuntimeError: The clock's next activation is not ahead of owner time, or it did not advance by exactly one
                frame as predicted.
        """
        self.set_running(True)
        index, epoch = self.clock.next_index, self.clock.epoch
        target = self.clock.next_owner_time()
        now = self.current_time
        if target <= now:
            raise RuntimeError(f"the simulation clock's next activation at {target} is not after owner time {now}")
        self.simulation.step(target - now)
        self.frames_stepped += 1
        self.clock.confirm_step(index, epoch)
        return self.sim_time_ns

    def step_frame(self) -> int:
        """Advance past the next frame activation so each running presentation participant runs once.

        While the world is paused this renders a frame without advancing simulation time.

        Returns:
            The owner time of the activation that ran.
        """
        now = self.current_time
        index = self._period.index_at_or_after(now)
        activation = self._period.time_at(index)
        self.simulation.step(activation + 1 - now)
        self.frames_stepped += 1
        return activation

    @ovpc.profile(name="World.close", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX)
    def close(self) -> None:
        """Shut down the read server, stop the simulation, join the clock, and close the simulation before the stage.

        A World State read still in flight answers unavailable, and the server releases the simulation and the context
        before either closes.

        Simulation.close() joins its participant workers before their data is released, and the
        stage outlives the simulation that borrows it. A step or simulation close failure leaves the rest unreleased
        rather than closing something still in use. Cached renderer outputs close first; their failures are raised
        after the stage closes.

        Raises:
            RuntimeError: The clock worker did not exit.
            ExceptionGroup: A cached renderer output failed to close.
            Exception: Closing the simulation or the stage failed.
        """
        if self.simulation is None:
            return
        if self._reads is not None:
            # Reads in flight end as unavailable; the server releases the simulation and context before they close.
            self._reads.server.shutdown()
            self._reads = None
        try:
            self.simulation.stop()
        finally:
            joined = self.clock.join()
        if not joined:
            raise RuntimeError("an application participant did not exit; the simulation is left open")
        self._attach_editing_overlays = None
        self.renderer_output_factory = None
        output_errors = None
        try:
            self.close_renderer_outputs()
        except ExceptionGroup as error:
            output_errors = error
        try:
            try:
                self.simulation.close()
            finally:
                self.commands.close()
                for commands in self.command_sources:
                    commands.close()
            self.simulation = None
            gc.collect()
            self.local_context.close()
        except BaseException as error:
            # Keep output failures visible behind the failure that stops cleanup, without replacing its cause.
            if output_errors is not None:
                error.add_note(f"Renderer output cleanup also failed: {output_errors!r}")
            raise
        if output_errors is not None:
            raise output_errors
