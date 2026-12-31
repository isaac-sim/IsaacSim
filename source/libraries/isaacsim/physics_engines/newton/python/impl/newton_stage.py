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

"""Manage the Newton state associated with an attached ovstage.

The driver borrows a caller-owned ovstage, imports a Newton model with
``ovnewton.add_ovstage``, binds it with ``ovnewton.attach_ovstage``, advances
simulation state, and dispatches registered callbacks. Newton, Warp, ovstage,
and ovnewton imports in this module are deferred. Importing the backend package
still requires Newton and Warp, because the package imports its tensor views.
"""

from __future__ import annotations

import math
import threading
from collections.abc import Callable, Iterator
from contextlib import contextmanager, nullcontext
from typing import TYPE_CHECKING, Any

from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc

from .newton_config import NewtonConfig
from .solver_adapter import create_solver_adapter

if TYPE_CHECKING:
    import warp as wp

_log = Logger("isaacsim.physics_engines.newton.impl")


class NewtonStage:
    """Manage Newton-engine state for a single attached ovstage.

    Args:
        config: Backend configuration, or None to use the default configuration.

    Lifecycle:
        1. Constructor receives an optional :class:`NewtonConfig`.
        2. :meth:`initialize` borrows a caller-owned ovstage, imports a Newton model
           with ``ovnewton.add_ovstage``, binds it with ``ovnewton.attach_ovstage``,
           and creates solver state.
        3. Subsequent calls to :meth:`simulate` advance time.
        4. :meth:`on_detach` / :meth:`close` clear the attachment and mark the stage uninitialized.

    """

    def __init__(self, config: NewtonConfig | None = None) -> None:
        self.config: NewtonConfig = config or NewtonConfig()

        # Stage state
        self._stage_id: int = 0  # 0 = no stage attached (usd_identifier republish)
        # Populated by `NewtonSimulationRegistry.register()` immediately after
        # simulation registration returns. It fills
        # `PhysicsStepContext.simulation_id` when invoking step subscribers;
        # the registration layer forwards a single subscription to all engines,
        # and the context identifies the engine firing each callback.
        self._simulation_id: int = 0
        self._initialized: bool = False
        self._participant_owned: bool = False
        # Native worker threads may initialize participants concurrently; the GIL can switch between check and set.
        self._participant_lock = threading.Lock()

        # Step counters surfaced through the physics registration callbacks.
        self._timestamp: int = 0
        self._step_count: int = 0
        # True when the last engine step raised. The counters are held on
        # failure so a frozen state is observable rather than looking like
        # simulated progress.
        self._last_step_failed: bool = False

        # Subscriber state for contact / step events. Any thread may subscribe or unsubscribe while the step thread
        # dispatches, so the lock guards the id and both maps; callbacks run outside it. It is reentrant because a
        # garbage collection while it is held can run a finalizer that unsubscribes on the same thread.
        self._subscriber_lock = threading.RLock()
        self._next_subscription_id: int = 1
        self._contact_subscribers: dict[int, Callable[[Any, Any, Any], Any]] = {}
        self._step_subscribers: dict[int, tuple[bool, int, Callable[[float, Any], Any]]] = {}

        # Misc state
        self._change_tracking_paused: bool = False

        # Lazy-imported engine handles populated on first ``initialize()``.
        self._ovstage = None  # borrowed caller-owned ovstage.Stage
        self._binding = None  # ovnewton.StageBinding
        self._usd_stage = None  # optional pxr.Usd.Stage for tensor path queries
        self._model = None  # newton.Model
        self._state_0 = None
        self._state_1 = None
        self._external_forces: dict[str, wp.array] = {}
        self._control = None
        self._contacts = None
        self._collision_pipeline = None
        self._solver_adapter = None
        self._graph = None
        self._graph_key = None
        self._kernels_compiled = False
        self._solver = None
        self._solver_is_maximal = False
        self._solver_observables = None
        # Mapping from USD prim path -> Newton body index (for writeback).
        self._body_index: dict[str, int] = {}

    # ------------------------------------------------------------------
    # Stage lifecycle
    # ------------------------------------------------------------------

    def on_attach(self, stage_id: int) -> bool:
        """Record the USD identifier republished for ``get_attached_stage``.

        Args:
            stage_id: Numeric identifier supplied by the physics manager.

        Returns:
            True when the nonzero identifier is accepted, otherwise False.

        """
        if stage_id == 0:
            _log.warning("on_attach called with stage_id=0; ignoring")
            return False
        if stage_id != self._stage_id:
            # The borrowed ovstage belongs to the previously attached stage. Keeping it
            # would let `start_simulation` rebuild Newton from the old scene while
            # `get_attached_stage` reports the new identifier.
            self._clear_stage_attachment()
        self._stage_id = stage_id
        self._initialized = False
        self._timestamp = 0
        self._step_count = 0
        _log.info(f"Attached to stage id {stage_id}")
        return True

    def on_detach(self) -> None:
        """Detach the backend from its current ovstage."""
        if self._ovstage is None and self._stage_id == 0 and not self._initialized:
            return
        _log.info(f"Detaching from stage id {self._stage_id}")
        self._clear_stage_attachment()
        self._stage_id = 0
        self._initialized = False

    def _clear_stage_attachment(self) -> None:
        """Drop the borrowed ovstage, its USD query stage, and all derived Newton state."""
        self._clear_model_state()
        self._ovstage = None
        self._usd_stage = None

    def get_attached_stage(self) -> int:
        """Get the attached USD stage identifier.

        Returns:
            Attached stage identifier, or zero when no stage is attached.

        """
        return self._stage_id

    def has_attached_stage(self) -> bool:
        """Report whether a caller-owned ovstage is still borrowed.

        Distinguishes a retained ovstage (including StageCache id 0) from a
        fully detached backend. Required after a failed ``initialize`` that
        keeps ``_ovstage`` so ``start_simulation`` can retry: the manager uses
        this signal for ``InitializeResult::eFailedDirty`` and owner keepalive.

        Returns:
            True when a borrowed ovstage reference is held, otherwise False.

        """
        return self._ovstage is not None

    # ------------------------------------------------------------------
    # Public accessors used by the Newton tensor adapters.
    # ------------------------------------------------------------------

    @property
    def model(self) -> Any | None:
        """Get the Newton model.

        Returns:
            Newton model after successful model construction, or None before construction or for an empty stage.

        """
        return self._model

    @property
    def state_0(self) -> Any | None:
        """Get the current Newton simulation state.

        Returns:
            Current Newton state after successful model construction, or None when no model is available.

        """
        return self._state_0

    @property
    def state_1(self) -> Any | None:
        """Get the scratch Newton simulation state.

        Returns:
            Scratch Newton state after successful model construction, or None when no model is available.

        """
        return self._state_1

    @property
    def control(self) -> Any | None:
        """Get the Newton control buffer.

        Returns:
            Control buffer after successful model construction, or None when no model is available.

        """
        return self._control

    @property
    def contacts(self) -> Any | None:
        """Get the Newton contact buffer.

        Returns:
            Contact buffer after successful model construction, or None when no model is available.

        """
        return self._contacts

    @property
    def solver(self) -> Any | None:
        """Get the Newton solver.

        Returns:
            Solver after successful model construction, or None when no model is available.

        """
        return self._solver

    @property
    def solver_is_maximal(self) -> bool:
        """Check whether the active solver uses maximal coordinates.

        Returns:
            True when the active solver advances maximal-coordinate state.

        """
        return self._solver_is_maximal

    @property
    def solver_observables(self) -> Any | None:
        """Get the solver observables.

        Returns:
            Observables for the outputs this solver publishes, or None when no model is available.

        """
        return self._solver_observables

    @property
    def initialized(self) -> bool:
        """Check whether initialization has completed.

        Returns:
            True after an initialization attempt completes, including an empty-stage initialization.

        """
        return self._initialized

    @property
    def participant_owned(self) -> bool:
        """Check whether a Physics participant owns this engine.

        Returns:
            True while a participant execution holds the engine, when direct manager calls must not act.

        """
        return self._participant_owned

    def claim_participant(self) -> bool:
        """Claim the engine for a Physics participant.

        Returns:
            True when the claim succeeds; False when a direct manager session or another participant already uses the engine.

        """
        # A direct call holding the lock is attaching or detaching the engine, so the claim loses without waiting.
        if not self._participant_lock.acquire(blocking=False):
            return False
        try:
            if self._participant_owned or self._initialized or self.has_attached_stage():
                return False
            self._participant_owned = True
            return True
        finally:
            self._participant_lock.release()

    @contextmanager
    def direct_access(self) -> Iterator[bool]:
        """Refuse participant claims while a direct manager call runs.

        Yields:
            True when the direct call may proceed; False when a participant owns the engine.

        """
        with self._participant_lock:
            yield not self._participant_owned

    def release_participant(self) -> None:
        """Release a participant claim so direct manager calls act again."""
        self._participant_owned = False

    @property
    def ovstage(self) -> Any | None:
        """Get the borrowed caller-owned ovstage.

        Returns:
            Attached ovstage Stage, or None when no stage is attached.

        """
        return self._ovstage

    @property
    def binding(self) -> Any | None:
        """Get the ovnewton stage binding.

        Returns:
            Active ``ovnewton.StageBinding``, or None before construction or for an empty stage.

        """
        return self._binding

    @property
    def usd_stage(self) -> Any | None:
        """Get an optional pxr USD stage for tensor path queries.

        When ``usd_identifier`` resolves through the StageCache, tensor views use
        this stage for prim-path pattern matching. Physics model construction always
        comes from the borrowed ovstage.

        Returns:
            Cached USD stage, or None when no StageCache entry is available.

        """
        return self._usd_stage

    @property
    def device(self) -> Any:
        """Get the device used by the Newton model.

        Returns:
            Model device when available, otherwise the Warp CPU device. If Warp is unavailable, returns ``"cpu"``.

        """
        if self._model is not None and hasattr(self._model, "device"):
            return self._model.device
        try:
            import warp as wp

            return wp.get_device("cpu")
        except Exception:
            return "cpu"

    # ------------------------------------------------------------------
    # Initialization (lazy ovnewton / Warp import)
    # ------------------------------------------------------------------

    @ovpc.profile(
        name="NewtonStage.initialize", category="isaacsim.physics_engines.newton", modes=ovpc.InstrumentationMode.NVTX
    )
    def initialize(
        self,
        ovstage_obj: Any | None,
        stage_id: int = 0,
        *,
        input_ordinal: int = 1,
        seal_input: bool = True,
    ) -> bool:
        """Borrow an ovstage and build the Newton model through ovnewton.

        Args:
            ovstage_obj: Caller-owned ``ovstage.Stage``, or None for an empty scene.
            stage_id: Numeric identifier republished through :meth:`get_attached_stage`.
            input_ordinal: Sealed stage version containing the authored physics scene.
            seal_input: Whether this driver may seal the input version before model construction.

        Returns:
            True when initialization completes, including an empty stage or unavailable optional dependencies.
            Returns False when model construction raises an exception or a required Stage object is missing.

        """
        self._clear_model_state()
        self._ovstage = ovstage_obj
        self._usd_stage = self._resolve_usd_stage(stage_id) if stage_id else None
        self._stage_id = int(stage_id) if stage_id else 0
        self._timestamp = 0
        self._step_count = 0
        self._initialized = False

        if ovstage_obj is None:
            _log.info("Newton initialized with an empty ovstage (no physics).")
            self._initialized = True
            return True

        try:
            engine_modules = self._import_engine()
        except (ImportError, RuntimeError) as exc:
            # Newton, Warp, ovstage, and ovnewton are optional runtime dependencies, as is
            # ovphysx when the PhysX engine is installed: keep the backend plumbing usable
            # (no model, no physics) instead of failing attach.
            # ``isaacsim.physics_engines.runtime.setup()`` reports an OVStage or OvPhysX runtime
            # that cannot be located or loaded, and invalid storage credentials, as a
            # RuntimeError rather than an ImportError, so both are treated the same way.
            # Only the import step is treated this way -- the same exception raised while
            # ovnewton builds the model is a real failure, not a missing package.
            _log.warning(f"Newton, Warp, ovstage, ovphysx, or ovnewton is not available: {exc}")
            self._initialized = True
            return True

        try:
            self._build_newton_model_from_ovstage(
                ovstage_obj, *engine_modules, input_ordinal=input_ordinal, seal_input=seal_input
            )
        except Exception as exc:
            _log.error(f"Failed to build Newton model from ovstage: {exc}")
            # A half-built binding/model would otherwise be reported through the
            # `binding` / `model` accessors as if the attach had succeeded. `_usd_stage`
            # is deliberately kept: like `_stage_id`, it tracks the identifier the caller
            # supplied and is independent of whether model construction succeeded.
            # Leave `_initialized` False so ``start_simulation`` can retry the build.
            self._clear_model_state()
            self._initialized = False
            return False

        self._initialized = True
        return True

    def _clear_model_state(self) -> None:
        """Drop the ovnewton binding plus Newton model, solver, and body-index state."""
        self._binding = None
        self._model = None
        self._state_0 = None
        self._state_1 = None
        self._external_forces.clear()
        self._control = None
        self._contacts = None
        self._collision_pipeline = None
        self._solver_adapter = None
        self._graph = None
        self._graph_key = None
        self._kernels_compiled = False
        self._solver = None
        self._solver_is_maximal = False
        self._solver_observables = None
        self._body_index = {}

    @staticmethod
    def _import_engine() -> tuple[Any, Any, Any]:
        """Import the optional Newton / ovnewton / Warp runtime.

        Returns:
            The ``newton``, ``ovnewton``, and ``warp`` modules.

        Raises:
            ImportError: If any of the optional runtime packages is unavailable.
            RuntimeError: If the OVStage runtime, or the OvPhysX runtime of an installed PhysX engine,
                cannot be located or loaded, or if storage credentials are misconfigured.

        """
        from isaacsim.physics_engines.runtime import setup

        setup()
        import newton
        import ovnewton
        import warp as wp

        return newton, ovnewton, wp

    @ovpc.profile(
        name="NewtonStage._build_newton_model_from_ovstage",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def _build_newton_model_from_ovstage(
        self,
        ovstage_obj: Any,
        newton: Any,
        ovnewton: Any,
        wp: Any,
        *,
        input_ordinal: int,
        seal_input: bool,
    ) -> None:
        """Build Newton simulation state from a populated ovstage.

        Args:
            ovstage_obj: Caller-owned ovstage Stage containing the physics scene.
            newton: ``newton`` module.
            ovnewton: ``ovnewton`` module.
            wp: ``warp`` module.
            input_ordinal: Sealed stage version read by the importer and binding.
            seal_input: Whether the caller delegates input sealing to this driver.

        Raises:
            Exception: Propagates model-construction failures from ovnewton.

        """
        device = self.config.device
        device_ctx = wp.ScopedDevice(device) if device else nullcontext()
        with device_ctx:
            if seal_input:
                self._ensure_write_floor(ovstage_obj, ordinal=input_ordinal)

            # Resolve the solver class based on the solver configuration.
            self._solver_adapter = create_solver_adapter(self.config.solver, newton.solvers)

            model_builder = newton.ModelBuilder()

            # `add_ovstage` copies these defaults onto shapes and joints that do not author their own values.
            model_builder.default_joint_cfg.limit_ke = self.config.joint_limit_ke
            model_builder.default_joint_cfg.limit_kd = self.config.joint_limit_kd

            self._solver_adapter.prepare_import(model_builder)

            import_result = ovnewton.add_ovstage(model_builder, ovstage_obj, ordinal=input_ordinal)

            self._solver_adapter.prepare_builder(model_builder)

            # Preserve joints authored outside an articulation by skipping Newton's membership check.
            self._model = model_builder.finalize(skip_validation_joints=import_result.has_orphan_joints)

            # Release host-side builder storage before allocating the binding and solver buffers.
            del model_builder

            # Bind the finalized model so stepped state is published back to the stage.
            self._binding = ovnewton.attach_ovstage(ovstage_obj, model=self._model, ordinal=input_ordinal)

            if self._model is None:
                _log.info("ovnewton returned no model; Newton will run empty.")
                return

            self._body_index = {
                str(label): idx for idx, label in enumerate(getattr(self._model, "body_label", []) or []) if label
            }
            self._sync_articulation_labels_from_usd()

            if getattr(self._model, "body_count", 0) == 0:
                _log.info("ovnewton parsed the ovstage but found no rigid bodies.")
                return

            pipeline = self._build_collision_pipeline()
            self._solver = self._solver_adapter.initialize_solver(self._model, pipeline)
            required = self._solver_adapter.required_contact_capacity()
            if pipeline.rigid_contact_max < required:
                pipeline = self._build_collision_pipeline(rigid_contact_max=required)

            self._collision_pipeline = pipeline
            self._contacts = pipeline.contacts()

            self._solver_is_maximal = self._solver_adapter.is_maximal

            self._solver_observables = self._solver_adapter.allocate_observables(
                self.config.solver_outputs, self._contacts
            )

            self._state_0 = self._model.state()
            self._state_1 = self._model.state()
            self._control = self._model.control()

    @ovpc.profile(
        name="NewtonStage._build_collision_pipeline",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def _build_collision_pipeline(self, *, rigid_contact_max: int | None = None) -> Any:
        """Build the collision pipeline from runtime configuration.

        Args:
            rigid_contact_max: Optional capacity override required by the solver.

        Returns:
            Configured collision pipeline instance.
        """
        import newton
        import warp as wp
        from newton.geometry import HydroelasticSDF

        model = self._model

        cc = self.config.collision
        flags = model.shape_flags.numpy()
        has_hydro = bool((flags & int(newton.ShapeFlags.HYDROELASTIC)).any())

        sdf_cfg = None
        if has_hydro and cc.hydroelastic.enabled:
            h = cc.hydroelastic
            sdf_cfg = HydroelasticSDF.Config(
                reduce_contacts=h.reduce_contacts,
                buffer_fraction=h.buffer_fraction,
                buffer_mult_broad=h.buffer_mult_broad,
                buffer_mult_iso=h.buffer_mult_iso,
                buffer_mult_contact=h.buffer_mult_contact,
                normal_matching=h.normal_matching,
                anchor_contact=h.anchor_contact,
                margin_contact_area=h.margin_contact_area,
                output_contact_surface=h.output_contact_surface,
                mc_edge_clamp_min=h.mc_edge_clamp_min,
            )

        # CollisionPipeline builds the hydroelastic narrow phase whenever any
        # shape carries the HYDROELASTIC flag, independent of
        # sdf_hydroelastic_config. Honor a runtime opt-out by masking the flag
        # for construction only, then restoring it so the parsed model is unchanged.
        saved_flags = None
        if has_hydro and not cc.hydroelastic.enabled:
            saved_flags = model.shape_flags
            hydro_bit = flags.dtype.type(int(newton.ShapeFlags.HYDROELASTIC))
            model.shape_flags = wp.array(
                flags & ~hydro_bit,
                dtype=saved_flags.dtype,
                device=saved_flags.device,
            )

        try:
            return newton.CollisionPipeline(
                model,
                rigid_contact_max=rigid_contact_max if rigid_contact_max is not None else cc.rigid_contact_max,
                broad_phase=cc.broad_phase,
                sdf_hydroelastic_config=sdf_cfg,
            )
        finally:
            if saved_flags is not None:
                model.shape_flags = saved_flags

    def _sync_articulation_labels_from_usd(self) -> None:
        """Replace synthetic articulation labels with USD ArticulationRoot paths.

        Tensor views match ``create_articulation_view`` patterns against
        ``model.articulation_label``. ``ovnewton.attach_ovstage`` may leave
        synthetic names such as ``articulation_0`` that never appear on the USD
        stage, so articulation views come back empty. Walk from each
        articulation's root body to the nearest ``ArticulationRootAPI`` prim
        (falling back to the root body path) so labels match USD paths.
        """
        model = self._model
        stage = self._usd_stage
        if model is None or stage is None or getattr(model, "articulation_count", 0) == 0:
            return
        try:
            from pxr import UsdPhysics
        except ImportError:
            return

        # Best effort: label layout differs across Newton versions, and a failure here
        # must not abort an otherwise valid model (it only degrades view matching).
        try:
            arti_starts = model.articulation_start.numpy().tolist()
            joint_child = model.joint_child.numpy().tolist()
            body_label = model.body_label
            for arti_idx in range(model.articulation_count):
                joint_start = arti_starts[arti_idx]
                if joint_start >= len(joint_child):
                    continue  # articulation without joints: no root body to resolve
                root_body_idx = int(joint_child[joint_start])
                if not 0 <= root_body_idx < len(body_label):
                    continue  # free-floating child (e.g. world body index -1)
                body_path = str(body_label[root_body_idx])
                if not body_path.startswith("/"):
                    continue  # synthetic label, not a USD path: nothing to resolve
                resolved = body_path
                prim = stage.GetPrimAtPath(body_path)
                while prim and prim.IsValid():
                    if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                        resolved = str(prim.GetPath())
                        break
                    prim = prim.GetParent()
                model.articulation_label[arti_idx] = resolved
        except Exception as exc:  # noqa: BLE001 -- label fixup is optional
            _log.warning(f"Could not sync articulation labels to USD paths: {exc}")

    @staticmethod
    def _ensure_write_floor(ovstage_obj: Any, ordinal: int) -> None:
        """Seal the ovstage write floor through ``ordinal`` when needed.

        Args:
            ovstage_obj: Caller-owned ovstage Stage.
            ordinal: Population ordinal that ``attach_ovstage`` will read.

        """
        advance = getattr(ovstage_obj, "advance_write_floor", None)
        if advance is None:
            return
        sealed_known = True
        try:
            with ovstage_obj.get_attribute_write_floor() as query:
                sealed = int(query.fetch())
        except Exception as exc:
            # Callers conventionally seal before attach, so assume the floor is behind
            # and advance speculatively -- but record why the state was unreadable.
            _log.verbose(f"Could not read the ovstage write floor ({exc}); advancing to ordinal {ordinal}")
            sealed = 0
            sealed_known = False
        if sealed >= int(ordinal):
            return
        try:
            waitable = advance(int(ordinal))
        except Exception as exc:
            if sealed_known:
                raise
            # The floor was already sealed at or past `ordinal` and advancing it again
            # is rejected. That is the expected state for attach, so do not fail here.
            _log.verbose(f"Speculative advance_write_floor({ordinal}) was rejected: {exc}")
            return
        wait = getattr(waitable, "wait", None)
        if callable(wait):
            wait()

    # ------------------------------------------------------------------
    # Backend-side state accessors (outside the registration callback surface).
    # ------------------------------------------------------------------
    #
    # The registration layer does not commit results to a particular sink.
    # Applications and tests query the engine directly through these helpers
    # rather than introspecting Newton internals.

    def get_body_position(self, prim_path: str) -> tuple[float, float, float] | None:
        """Get the latest position of a Newton rigid body.

        Args:
            prim_path: USD prim path used to identify the body.

        Returns:
            World-space position when the body and current state are available, otherwise None.

        """
        if self._model is None or self._state_0 is None:
            return None
        idx = self._body_index.get(prim_path)
        if idx is None:
            return None
        row = self._state_0.body_q.numpy()[idx]
        return (float(row[0]), float(row[1]), float(row[2]))

    def close(self) -> None:
        """Detach the stage and mark the simulation uninitialized."""
        self.on_detach()

    # ------------------------------------------------------------------
    # Stepping
    # ------------------------------------------------------------------

    def simulate(self, elapsed_time: float, current_time: float) -> None:
        """Advance the simulation and fetch synchronous results.

        Args:
            elapsed_time: Duration of the simulation step in seconds.
            current_time: Current simulation time supplied to the backend.

        """
        self.simulate_asynchronously(elapsed_time, current_time)
        self.fetch_results()

    @ovpc.profile(
        name="NewtonStage.simulate_asynchronously",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def simulate_asynchronously(self, elapsed_time: float, current_time: float) -> None:
        """Advance the simulation and notify pre-step and post-step subscribers.

        Pre-step subscribers run before the solver and post-step subscribers run afterward. Subscribers within each
        phase run by ascending order value. A solver failure leaves the step counters unchanged. A successful step
        leaves the current state on the same state object.

        Args:
            elapsed_time: Duration of the simulation step in seconds.
            current_time: Current simulation time supplied to the backend.

        """
        if not self._initialized:
            return

        try:
            from isaacsim.physics.registration import (
                PhysicsStepContext,
                SimulationId,
            )
        except ImportError:
            PhysicsStepContext = None  # type: ignore[assignment]
            SimulationId = None  # type: ignore[assignment]

        # Populate the context so subscribers can identify the engine firing
        # this callback. `subscribePhysicsOnStepEvents` forwards one
        # subscription to every registered simulation, and simulation_id
        # distinguishes callbacks across engines. `scene_path` stays 0 because
        # each NewtonStage drives a single scene.
        ctx = None
        if PhysicsStepContext is not None:
            ctx = PhysicsStepContext()
            sim_id_int = int(self._simulation_id) if self._simulation_id is not None else 0
            if SimulationId is not None:
                ctx.simulation_id = SimulationId(sim_id_int)
            ctx.scene_path = 0

        pre_subs = []
        post_subs = []
        with self._subscriber_lock:
            step_subscribers = list(self._step_subscribers.values())
        for pre, order, fn in step_subscribers:
            (pre_subs if pre else post_subs).append((order, fn))
        pre_subs.sort(key=lambda kv: kv[0])
        post_subs.sort(key=lambda kv: kv[0])

        for _order, fn in pre_subs:
            try:
                fn(elapsed_time, ctx) if ctx is not None else fn(elapsed_time, None)
            except Exception as exc:  # pragma: no cover
                _log.error(f"Pre-step subscriber raised; continuing: {exc}")

        try:
            self.step(float(elapsed_time))
        except Exception as exc:
            held = "state frozen and step counter held" if self._last_step_failed else "forces may persist"
            _log.error(f"Newton simulation step raised {type(exc).__name__}; {held}: {exc!r}")

        for _order, fn in post_subs:
            try:
                fn(elapsed_time, ctx) if ctx is not None else fn(elapsed_time, None)
            except Exception as exc:  # pragma: no cover
                _log.error(f"Post-step subscriber raised; continuing: {exc}")

    @ovpc.profile(
        name="NewtonStage.step",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD,
    )
    def step(self, dt: float) -> None:
        """Advance the solver by one frame without notifying step subscribers.

        Both direct manager calls and a Physics participant step through this method. A solver failure
        invalidates the captured graph, holds the step counters, and propagates. Forces submitted between steps are
        consumed either way, so they cannot leak into a later step. Without a solver, only the counters advance.

        Args:
            dt: Duration of the step in seconds.

        Raises:
            Exception: The solver or force-clearing failure.

        """
        if self._solver is None or self._model is None:
            self._last_step_failed = False
            self._step_count += 1
            self._timestamp += 1
            return
        try:
            self._advance_physics(dt)
        except Exception:
            self._last_step_failed = True
            self.invalidate_graph()
            try:
                self._clear_forces()
            except Exception as exc:
                # Keep the solver failure as the reported cause.
                _log.error(f"Newton state.clear_forces raised after a failed step: {exc}")
            raise
        self._last_step_failed = False
        self._step_count += 1
        self._timestamp += 1
        self._clear_forces()

    def _clear_forces(self) -> None:
        """Clear external forces on both states; after a step the current state is either one."""
        self._state_0.clear_forces()
        self._state_1.clear_forces()

    def invalidate_graph(self) -> None:
        """Discard captured kernels after solver resources or derived properties change.

        Call this after direct solver mutations that replace device arrays. Tensor
        writes into existing state/control buffers do not require invalidation.
        """
        self._graph = None

    def notify_inertial_properties_changed(self) -> None:
        """Notify the solver that body mass, inertia or center of mass have changed."""
        import newton

        if self.solver is not None:
            self.invalidate_graph()
            self.solver.notify_model_changed(newton.ModelFlags.BODY_INERTIAL_PROPERTIES)
        self._graph_key = None
        self._kernels_compiled = False

    @ovpc.profile(
        name="NewtonStage._advance_physics",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def _advance_physics(self, dt: float) -> None:
        """Warm up and capture physics while keeping callbacks outside the graph.

        Args:
            dt: Duration of the outer physics step in seconds.

        Raises:
            ValueError: If the timestep or configured substep count is invalid.
        """
        import warp as wp

        substeps = self.config.num_substeps
        if isinstance(substeps, bool) or not isinstance(substeps, int) or substeps < 1:
            raise ValueError("num_substeps must be a positive integer")
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("Physics timestep must be finite and positive")
        device = self._model.device
        key = (
            dt,
            substeps,
            str(device),
            repr(self._solver_adapter.config),
            *(
                id(value)
                for value in (
                    self._model,
                    self._solver,
                    self._state_0,
                    self._state_1,
                    self._control,
                    self._contacts,
                    self._collision_pipeline,
                    self._solver_observables,
                )
            ),
        )
        with wp.ScopedDevice(device):
            if not (self.config.use_cuda_graph and self._solver_adapter.supports_cuda_graph):
                self.invalidate_graph()
                self._simulate_substeps(dt, substeps)
                return
            if key != self._graph_key:
                self.invalidate_graph()
                self._graph_key = key
            if not self._kernels_compiled:
                self._simulate_substeps(dt, substeps)
                self._kernels_compiled = True
            else:
                if self._graph is None:
                    with wp.ScopedCapture(device=device) as capture:
                        self._simulate_substeps(dt, substeps)
                    self._graph = capture.graph
                wp.capture_launch(self._graph)

    def _simulate_substeps(self, dt: float, substeps: int) -> None:
        """Advance one frame, holding external forces across all its substeps.

        Detect contacts once per frame. Requested reactions are written to solver
        observables during the step. Retain state-buffer identity for tensor clients
        and graph replay.

        Args:
            dt: Duration of the outer physics step in seconds.
            substeps: Number of solver steps in this frame.
        """
        import warp as wp

        pinned_state = self._state_0
        scratch_state = self._state_1
        state_in, state_out = pinned_state, scratch_state
        self._solver_adapter.prepare_contacts(self._collision_pipeline, state_in, self._contacts)
        if substeps > 1:
            # Solvers can accumulate internal forces into the input state. Snapshot only
            # the caller's external forces, using buffers retained for CUDA graph replay.
            for name in ("body_f", "particle_f"):
                source = getattr(pinned_state, name, None)
                if source is not None:
                    if name not in self._external_forces:
                        self._external_forces[name] = wp.empty_like(source)
                    wp.copy(self._external_forces[name], source)
        for substep in range(substeps):
            if substep:
                for name, forces in self._external_forces.items():
                    wp.copy(getattr(state_in, name), forces)
            self._solver.step(
                state_in,
                state_out,
                self._control,
                self._contacts,
                dt / substeps,
                observables=self._solver_observables,
            )
            state_in, state_out = state_out, state_in
        if state_in is not pinned_state:
            pinned_state.assign(state_in)
        self._solver_adapter.export_contacts(self._contacts, self._solver_observables)
        if self._solver_is_maximal:
            self._sync_generalized_coordinates()
        pinned_state.clear_forces()
        scratch_state.clear_forces()

    def _sync_generalized_coordinates(self) -> None:
        """Recover ``joint_q`` / ``joint_qd`` from the stepped body state via IK.

        Only meaningful for maximal-coordinate solvers (XPBD, semi-implicit,
        VBD), which advance ``State.body_q`` and leave the generalized joint
        coordinates stale. The caller gates this on ``_solver_is_maximal``;
        generalized solvers (MuJoCo, Featherstone) advance ``joint_q`` directly.
        """
        if self._model is None or self._state_0 is None:
            return
        if getattr(self._model, "articulation_count", 0) == 0:
            return
        import newton

        state = self._state_0
        newton.eval_ik(self._model, state, state.joint_q, state.joint_qd)

    @ovpc.profile(
        name="NewtonStage.fetch_results",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def fetch_results(self) -> None:
        """Dispatch an empty compatibility contact report to subscribers.

        Newton tensor views expose contact data directly. This callback notifies
        subscribers with empty header, contact-data, and friction-anchor
        collections.
        """
        if not self._initialized:
            return

        # Applications choose the simulation result sink, such as USD
        # write-back, Fabric, or a native Python tensor view. Callers query body
        # state through backend-specific accessors such as get_body_position,
        # or through separate adapters.
        try:
            from isaacsim.physics.registration import (
                ContactDataVector,
                ContactEventHeaderVector,
                FrictionAnchorsDataVector,
            )
        except ImportError:
            return

        if not self._contact_subscribers:
            return

        headers = ContactEventHeaderVector()
        data = ContactDataVector()
        anchors = FrictionAnchorsDataVector()
        with self._subscriber_lock:
            contact_subscribers = list(self._contact_subscribers.values())
        for cb in contact_subscribers:
            try:
                cb(headers, data, anchors)
            except Exception as exc:  # pragma: no cover
                _log.error(f"Contact subscriber raised; continuing: {exc}")

    def check_results(self) -> bool:
        """Check whether synchronous simulation results are ready.

        Returns:
            Always True because the backend completes work synchronously.

        """
        return True

    def flush_changes(self) -> None:
        """Accept a request to flush pending changes.

        The Newton backend applies no deferred modifications.
        """

        # ------------------------------------------------------------------

    # Change tracking
    # ------------------------------------------------------------------

    def pause_change_tracking(self, pause: bool) -> None:
        """Set whether change tracking is paused.

        Args:
            pause: True to pause change tracking, or False to resume it.

        """
        self._change_tracking_paused = bool(pause)

    def is_change_tracking_paused(self) -> bool:
        """Check whether change tracking is paused.

        Returns:
            True when change tracking is paused.

        """
        return self._change_tracking_paused

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------

    def subscribe_contact_report(self, callback: Callable[[Any, Any, Any], Any]) -> int:
        """Subscribe to contact-report notifications.

        No finalizer may wait for a thread that subscribes or unsubscribes on this stage, since a garbage collection can
        run any object's finalizer while the subscriber lock is held.

        Args:
            callback: Function invoked with contact headers, contact data, and friction-anchor data.

        Returns:
            Identifier used to remove the subscription.

        """
        with self._subscriber_lock:
            sub_id = self._next_subscription_id
            self._next_subscription_id += 1
            self._contact_subscribers[sub_id] = callback
        return sub_id

    def unsubscribe_contact_report(self, subscription_id: int) -> None:
        """Remove a contact-report subscription.

        Args:
            subscription_id: Identifier returned by :meth:`subscribe_contact_report`.

        """
        # Dropped after unlocking, so the removed callback's finalizer runs outside the lock.
        with self._subscriber_lock:
            removed = self._contact_subscribers.pop(subscription_id, None)
        del removed

    def subscribe_step_event(self, pre_step: bool, order: int, callback: Callable[[float, Any], Any]) -> int:
        """Subscribe to simulation-step notifications.

        Any thread may subscribe, including a subscriber during a step. A subscription made while a step notifies its
        subscribers is first notified on the next step. Newton guarantees this beyond the physics manager's contract,
        which forbids subscribing from inside a step callback, so code meant for every engine must not rely on it.
        No finalizer may wait for a thread that subscribes or unsubscribes on this stage, since a garbage collection can
        run any object's finalizer while the subscriber lock is held.

        Args:
            pre_step: True to invoke the callback before the solver step, or False to invoke it afterward.
            order: Ordering value within the selected step phase.
            callback: Function invoked with the step duration and physics-step context.

        Returns:
            Identifier used to remove the subscription.

        """
        entry = (bool(pre_step), int(order), callback)
        with self._subscriber_lock:
            sub_id = self._next_subscription_id
            self._next_subscription_id += 1
            self._step_subscribers[sub_id] = entry
        return sub_id

    def unsubscribe_step_event(self, subscription_id: int) -> None:
        """Remove a simulation-step subscription.

        Any thread may unsubscribe, including a subscriber during a step. A subscription removed while a step notifies
        its subscribers may still be notified once in that step. Newton guarantees this beyond the physics manager's
        contract, which forbids unsubscribing from inside a step callback, so code meant for every engine must not rely
        on it.

        Args:
            subscription_id: Identifier returned by :meth:`subscribe_step_event`.

        """
        # Dropped after unlocking, so the removed callback's finalizer runs outside the lock.
        with self._subscriber_lock:
            removed = self._step_subscribers.pop(subscription_id, None)
        del removed

    # ------------------------------------------------------------------
    # Capabilities
    # ------------------------------------------------------------------

    def is_capable_of_simulating(self, schema_names: list[str]) -> tuple[bool, list[bool]]:
        """Check support for requested USD physics schemas.

        Newton advertises rigid-body and articulation support. Soft-body, fluid, cloth, and vehicle schemas are
        unsupported.

        Args:
            schema_names: Schema type names to query.

        Returns:
            A successful-query flag and one support flag per requested schema.

        """
        supported = {
            "PhysicsRigidBodyAPI",
            "PhysicsCollisionAPI",
            "PhysicsArticulationRootAPI",
            "PhysicsRevoluteJoint",
            "PhysicsPrismaticJoint",
            "PhysicsFixedJoint",
        }
        return (True, [name in supported for name in schema_names])

    # ------------------------------------------------------------------
    # Stage lifecycle (engine-internal; called directly when driving the engine
    # outside the physics registration callbacks)
    # ------------------------------------------------------------------

    def on_update(self, current_time: float, elapsed_secs: float, enable_update: bool) -> None:
        """Advance the backend for an enabled update.

        Args:
            current_time: Current simulation time.
            elapsed_secs: Duration of the update in seconds.
            enable_update: Whether this update should advance simulation.

        """
        if not enable_update or not self._initialized:
            return
        self.simulate(elapsed_secs, current_time)

    def on_resume(self, current_time: float) -> None:  # noqa: D401
        """Record a simulation-resume event.

        Args:
            current_time: Simulation time at resume.

        """
        _log.verbose(f"on_resume(t={current_time:f})")

    def on_pause(self) -> None:
        """Record a simulation-pause event."""
        _log.verbose("on_pause")

    def release_physics_objects(self) -> None:
        """Drop the ovnewton binding and derived Newton simulation objects."""
        self._clear_model_state()

    def start_simulation(self) -> None:
        """Initialize the attached ovstage when simulation has not started."""
        if not self._initialized and (self._ovstage is not None or self._stage_id != 0):
            self.initialize(self._ovstage, self._stage_id)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _resolve_usd_stage(stage_id: int) -> Any | None:
        """Look up a pxr USD stage for tensor path queries.

        Args:
            stage_id: Numeric USD stage-cache identifier.

        Returns:
            Cached USD stage, or None when USD is unavailable or the identifier is not cached.

        """
        try:
            from pxr import Usd, UsdUtils
        except ImportError:
            _log.verbose("pxr or usd-core is not available; tensor prim-path queries are disabled")
            return None
        try:
            stage = UsdUtils.StageCache.Get().Find(Usd.StageCache.Id.FromLongInt(int(stage_id)))
        except Exception as exc:
            # The USD stage is optional, but losing it silently degrades tensor-view
            # prim-path matching, so record why it could not be resolved.
            _log.warning(f"Could not resolve USD stage {stage_id} from the StageCache: {exc}")
            return None
        if stage is None:
            _log.verbose(f"USD stage {stage_id} is not in the StageCache; tensor prim-path queries are disabled")
        return stage

    @property
    def step_count(self) -> int:
        """Get the number of completed simulation steps.

        Returns:
            Number of initialized step callbacks that did not encounter a solver error since attachment or reset.

        """
        return self._step_count

    @property
    def timestamp(self) -> int:
        """Get the simulation timestamp.

        Returns:
            Backend timestamp incremented once per initialized step callback that does not encounter a solver error.

        """
        return self._timestamp

    @property
    def last_step_failed(self) -> bool:
        """Check whether the most recent solver step failed.

        Returns:
            True when the most recent attempted solver step raised an exception.

        """
        return self._last_step_failed
