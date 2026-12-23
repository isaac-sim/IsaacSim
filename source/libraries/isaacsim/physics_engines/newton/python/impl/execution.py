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

"""Run Newton on the stage and versions assigned to a physics participant."""

from __future__ import annotations

import secrets
from typing import Any

import numpy as np
from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc

from .newton_stage import NewtonStage

_log = Logger("isaacsim.physics_engines.newton.impl")

_WORLD_MATRIX = "omni:fabric:worldMatrix"
# Bodies publish their world pose as a local transform that resets the inherited stack. OVStage derives the
# world matrices of the bodies and their descendants from these inputs when the floor advances.
_LOCAL_MATRIX = "omni:xform"
_RESET_XFORM_STACK = "omni:resetXformStack"

# Optional transform journal shared with OVPhysX (isaacsim/common/ovstage/TransformJournal.hpp).
_JOURNAL_PRIM = "/_IsaacSimTransformJournal"
_JOURNAL_ATTRIBUTE = "omni:isaac:transformJournal"
_JOURNAL_MAGIC = 0x4A4E525458465349  # "ISFXTRNJ"
_JOURNAL_VERSION = 1
_JOURNAL_HEADER = np.dtype(
    [
        ("magic", "<u8"),
        ("version", "<u8"),
        ("generation", "<u8"),
        ("base_ordinal", "<u8"),
        ("ordinal", "<u8"),
        ("entry_count", "<u8"),
    ]
)
_JOURNAL_ENTRY = np.dtype([("prim_path", "<u8"), ("world_matrix", "<f8", (16,))])


def _rotation_matrices(quaternions: np.ndarray) -> np.ndarray:
    """Convert Newton ``(x, y, z, w)`` quaternions to column-vector rotation matrices.

    Args:
        quaternions: Array of shape ``(N, 4)``.

    Returns:
        Array of shape ``(N, 3, 3)``.
    """
    norms = np.linalg.norm(quaternions, axis=1, keepdims=True)
    # A degenerate quaternion falls back to identity, as OVPhysX does.
    q = np.where(norms > 0.0, quaternions / np.where(norms > 0.0, norms, 1.0), [0.0, 0.0, 0.0, 1.0])
    x, y, z, w = q.T
    return np.stack(
        [
            np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], axis=1),
            np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], axis=1),
            np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], axis=1),
        ],
        axis=1,
    )


class _BodyPoses:
    """Publish rigid-body world poses and the optional transform journal.

    Each body's world pose is written as its ``omni:xform`` with ``omni:resetXformStack`` set, so OVStage
    derives ``omni:fabric:worldMatrix`` for the bodies and their descendants.

    Args:
        stage: Borrowed native stage.
        paths: Body prim paths in Newton model order.
        body_q: Initial Newton body poses ``(N, 7)`` matching the authored world matrices.
        input_ordinal: Sealed version holding the authored world matrices.
        hierarchy_computation_model: Requested world-transform model, ``"auto"``, ``"cpu"``, or ``"gpu"``.

    Raises:
        ValueError: If the hierarchy computation model is unknown.
        RuntimeError: If a body has no authored world matrix or explicit GPU evaluation is unavailable.
    """

    def __init__(
        self,
        stage: Any,
        paths: list[str],
        body_q: np.ndarray,
        input_ordinal: int,
        hierarchy_computation_model: str = "auto",
    ) -> None:
        import ovstage

        if hierarchy_computation_model not in ("auto", "cpu", "gpu"):
            raise ValueError("Hierarchy computation model must be 'auto', 'cpu', or 'gpu'.")
        self._hierarchy_computation_model = hierarchy_computation_model
        self._stage = stage
        self._paths = ovstage.PathDictionary(stage)
        self._path_list = self._paths.create_path_list_from_strings(paths)
        self._query = None
        self._journal_path_list = None
        self._journal_query = None
        # Consumers tell journal chains apart by generation. Native producers (TransformJournalWriter) draw theirs
        # with the high bit clear, so draw from the high half of the range to keep the chains distinct.
        self._journal_generation = (1 << 63) | secrets.randbits(63)
        self._journal_base_ordinal = 0
        self._last_journal_ordinal = 0
        self._resets_written = False
        try:
            self._attribute = self._paths.intern_token(_WORLD_MATRIX)
            self._local_attribute = self._paths.intern_token(_LOCAL_MATRIX)
            self._reset_attribute = self._paths.intern_token(_RESET_XFORM_STACK)
            if hierarchy_computation_model == "cpu":
                self._hierarchy_model = ovstage.HierarchyComputationModel.CPU_INCREMENTAL
            else:
                self._hierarchy_model = self._offered_gpu_model(stage)
                if hierarchy_computation_model == "gpu" and self._hierarchy_model is None:
                    raise RuntimeError("GPU incremental hierarchy evaluation is unavailable for this attachment")
            self._query = stage.query_from_path_list(self._path_list)
            self._path_ids = np.array([path.raw_id for path in self._paths.get_paths(self._path_list)], dtype=np.uint64)
            self._journal_attribute = self._paths.intern_token(_JOURNAL_ATTRIBUTE)
            self._journal_path_list = self._paths.create_path_list_from_strings([_JOURNAL_PRIM])
            self._journal_query = stage.query_from_path_list(self._journal_path_list)
            authored = self._read_authored(input_ordinal)
            # Keep each body's authored scale: linear = authored world 3x3 times the initial rotation's inverse,
            # in USD's row-vector convention (M[:3, :3] = linear @ R^T). The model's initial body_q comes from
            # these same authored poses, so linear carries no rotation. OVNewton's model import rejects non-uniform
            # scale across a rotated hierarchy, so linear is the body-frame scale and holds no shear.
            self._linear = authored[:, :3, :3] @ _rotation_matrices(body_q[:, 3:7])
        except BaseException:
            self.close()
            raise

    @staticmethod
    def _offered_gpu_model(stage: Any) -> Any:
        """Return OVStage's GPU incremental hierarchy model when offered, or None to leave worlds to the floor advance.

        Args:
            stage: Borrowed OVStage stage.

        Returns:
            The GPU incremental model, or None when it is not offered or cannot be discovered.
        """
        import ovstage

        gpu = ovstage.HierarchyComputationModel.GPU_INCREMENTAL
        try:
            models = {model.model_id for model in stage.get_hierarchy_computation_models()}
        except Exception as error:
            _log.warning(
                f"OVStage hierarchy computation models are unavailable; worlds derive at the floor advance: {error}"
            )
            return None
        return gpu if gpu in models else None

    @ovpc.profile(
        name="_BodyPoses._read_authored",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def _read_authored(self, ordinal: int) -> np.ndarray:
        """Read the bodies' authored world matrices at a sealed ordinal in body order.

        Args:
            ordinal: Sealed version to read.

        Returns:
            Matrices of shape ``(N, 4, 4)``.

        Raises:
            RuntimeError: If a body has no world matrix.
        """
        import ovstage

        matrices = np.full((len(self._path_ids), 4, 4), np.nan)
        with self._stage.read_attributes(self._query, [self._attribute], ovstage.OrdinalRange.latest(ordinal)) as read:
            read.wait()
            group = read.fetch_next()
            while group is not None:
                try:
                    column = group.columns[0]
                    if not column.is_delete and not column.is_array and column.tensor_count:
                        rows = np.asarray(column.array(0)).reshape(-1, 16)
                        for local in range(group.prim_count):
                            matrices[group.prim_index(local)] = rows[column.data_row_index(local)].reshape(4, 4)
                finally:
                    self._stage.release_group(group)
                group = read.fetch_next()
        # The ovnewton binding already requires an authored world matrix per body, so unlike OVPhysX there is
        # no ``worldMatrix`` alias or unit-scale fallback.
        missing = np.flatnonzero(np.isnan(matrices).any(axis=(1, 2)))
        if missing.size:
            path = self._paths.path_to_string(ovstage.PrimPath(int(self._path_ids[missing[0]])))
            raise RuntimeError(f"Newton body has no world matrix: {path}")
        return matrices

    @ovpc.profile(
        name="_BodyPoses.write",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD,
    )
    def write(self, body_q: np.ndarray, input_ordinal: int, output_ordinal: int) -> None:
        """Write the bodies' current poses and the matching transform journal.

        Args:
            body_q: Newton body poses ``(N, 7)``.
            input_ordinal: Host's sealed input version.
            output_ordinal: Reserved output version.

        Raises:
            RuntimeError: If explicit hierarchy evaluation is unavailable or fails.
            Exception: If a stage write or an explicitly requested hierarchy computation fails.
        """
        import ovstage

        matrices = np.zeros((len(body_q), 4, 4))
        matrices[:, :3, :3] = self._linear @ _rotation_matrices(body_q[:, 3:7]).transpose(0, 2, 1)
        matrices[:, 3, :3] = body_q[:, :3]
        matrices[:, 3, 3] = 1.0
        rows = matrices.reshape(-1, 16)
        # The chain's base stays put while publications arrive at consecutive ordinals, so a consumer may skip
        # intermediate frames; any gap starts a new chain at the input version.
        continues_chain = self._last_journal_ordinal != 0 and output_ordinal == self._last_journal_ordinal + 1
        base_ordinal = self._journal_base_ordinal if continues_chain else input_ordinal
        if not self._resets_written:
            # Written once: a reset write at every step would restamp each body's hierarchy input.
            self._stage.write_attribute(
                self._query,
                self._reset_attribute,
                output_ordinal,
                np.ones(len(body_q), dtype=bool),
                is_array=False,
            ).wait()
            self._resets_written = True
        # Enqueue the poses before writing the journal, so the two writes overlap.
        transforms = self._stage.write_attribute(
            self._query,
            self._local_attribute,
            output_ordinal,
            rows,
            is_array=False,
            semantic=ovstage.AttributeSemantic.MATRIX,
        )
        try:
            self._stage.write_attribute(
                self._journal_query,
                self._journal_attribute,
                output_ordinal,
                [self._journal_payload(rows, base_ordinal, output_ordinal)],
                is_array=True,
            ).wait()
        finally:
            transforms.wait()
        if self._hierarchy_model is not None or self._hierarchy_computation_model != "auto":
            self._compute_hierarchy(input_ordinal, output_ordinal)
        self._journal_base_ordinal = base_ordinal
        self._last_journal_ordinal = output_ordinal

    @ovpc.profile(
        name="_BodyPoses._compute_hierarchy",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD,
    )
    def _compute_hierarchy(self, input_ordinal: int, output_ordinal: int) -> None:
        """Derive world transforms with the selected model before the host seals output.

        Args:
            input_ordinal: Host's sealed input version.
            output_ordinal: Host's reserved output version.

        Raises:
            RuntimeError: If explicit GPU evaluation is unavailable.
            Exception: If an explicitly requested hierarchy computation fails.
        """
        import ovstage

        if self._hierarchy_model is None:
            raise RuntimeError("GPU incremental hierarchy evaluation is unavailable for this attachment")
        try:
            self._stage.compute_hierarchy(input_ordinal, output_ordinal, self._hierarchy_model)
        except Exception as error:
            if self._hierarchy_model == ovstage.HierarchyComputationModel.GPU_INCREMENTAL:
                self._hierarchy_model = None
            if self._hierarchy_computation_model != "auto":
                raise
            _log.warning(f"Newton body world matrices are left to the write floor advance: {error}")

    def _journal_payload(self, rows: np.ndarray, base_ordinal: int, output_ordinal: int) -> np.ndarray:
        """Encode one transform journal publication.

        Args:
            rows: Row-major world matrices ``(N, 16)`` in body order.
            base_ordinal: Input version that starts the journal's chain.
            output_ordinal: Reserved output version.

        Returns:
            The journal header followed by its entries, as bytes.
        """
        header = np.zeros(1, dtype=_JOURNAL_HEADER)
        header[0] = (
            _JOURNAL_MAGIC,
            _JOURNAL_VERSION,
            self._journal_generation,
            base_ordinal,
            output_ordinal,
            len(rows),
        )
        entries = np.zeros(len(rows), dtype=_JOURNAL_ENTRY)
        entries["prim_path"] = self._path_ids
        entries["world_matrix"] = rows
        return np.concatenate([header.view(np.uint8), entries.view(np.uint8)])

    def close(self) -> None:
        """Release each query before its path list."""
        if self._journal_query is not None:
            self._stage.release_query(self._journal_query).wait()
            self._journal_query = None
        if self._journal_path_list is not None:
            self._paths.destroy_path_list(self._journal_path_list)
            self._journal_path_list = None
        if self._query is not None:
            self._stage.release_query(self._query).wait()
            self._query = None
        if self._path_list is not None:
            self._paths.destroy_path_list(self._path_list)
            self._path_list = None


class NewtonExecution:
    """Execute one Newton participant without sealing its host's stage.

    Args:
        stage: Registered engine state shared with the Newton tensor factories.
    """

    #: Allow physics steps between scheduled outputs without publishing.
    supports_output_rate: bool = True

    def __init__(self, stage: NewtonStage) -> None:
        self._stage = stage
        self._borrowed: Any | None = None
        self._world_matrices: _BodyPoses | None = None
        self._attached: bool = False
        self._elapsed_ns: int | None = None
        self._solver_dt = 0.0
        self._hierarchy_computation_model = "auto"
        self._publish_transforms = True
        self._published = False
        self._last_output_writes = "none"

    def set_publish_transforms(self, enabled: bool) -> None:
        """Choose whether this execution writes body transforms before attaching it.

        When disabled, initialization and steps write nothing to the stage, the hierarchy computation model is not
        evaluated, and entity views keep reading body state from Newton.

        Args:
            enabled: True to publish body poses and the transform journal; False to publish nothing.

        Raises:
            RuntimeError: If the execution is already attached.

        Example:

            .. code-block:: python

                from isaacsim.physics.manager import PhysicsConfig, make_physics
                from isaacsim.physics_engines.newton import NewtonConfig

                config = PhysicsConfig()
                config.engine = "newton"
                config.engine_config = NewtonConfig(device="cpu")
                config.publish_transforms = False
                participant = make_physics(config)
                participant.close()
        """
        if self._attached:
            raise RuntimeError("Cannot change transform publication after Newton is attached")
        self._publish_transforms = enabled

    def set_hierarchy_computation_model(self, model: str) -> None:
        """Choose world-transform evaluation before attaching this execution.

        Args:
            model: ``"cpu"`` or ``"gpu"`` for explicit incremental evaluation, or ``"auto"`` for optional GPU
                evaluation with the stage default as fallback.

        Raises:
            ValueError: If the requested model is unknown.
            RuntimeError: If the execution is already attached.

        Example:

            .. code-block:: python

                from isaacsim.physics.manager import PhysicsConfig, make_physics
                from isaacsim.physics_engines.newton import NewtonConfig

                config = PhysicsConfig()
                config.engine = "newton"
                config.engine_config = NewtonConfig(device="cpu")
                config.hierarchy_computation_model = "cpu"
                participant = make_physics(config)
                participant.close()
        """
        if model not in ("auto", "cpu", "gpu"):
            raise ValueError("Hierarchy computation model must be 'auto', 'cpu', or 'gpu'.")
        if self._attached:
            raise RuntimeError("Cannot change hierarchy computation model after Newton is attached")
        self._hierarchy_computation_model = model

    def initialize(self, stage_pointer: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
        """Import the host's input version and publish the initial Newton state, unless publication is off.

        Args:
            stage_pointer: Pointer to the borrowed stage.
            stage_id: USD stage identifier used by entity views.
            input_ordinal: Sealed version containing the scene.
            output_ordinal: Version reserved for initial physics output.

        Raises:
            RuntimeError: If Newton is already attached or cannot build a model.
        """
        # Claim ownership before runtime loading or ctypes calls can release the GIL.
        # From here the host owes close(), including after setup or borrowing fails.
        if self._attached or not self._stage.claim_participant():
            raise RuntimeError("Newton is already attached to a simulation")
        self._attached = True
        self._published = False
        self._last_output_writes = "none"
        from isaacsim.physics_engines.runtime import setup
        from isaacsim.usd.ovstage import borrow_stage

        setup()
        # The host keeps the stage alive until close() succeeds, as for any engine execution.
        self._borrowed = borrow_stage(stage_pointer)
        if not self._stage.initialize(self._borrowed, stage_id, input_ordinal=input_ordinal, seal_input=False):
            raise RuntimeError("Newton could not build the participant's physics model")
        model = self._stage.model
        if model is None:
            raise RuntimeError("Newton participant requires the Newton, Warp, and OVNewton runtimes")
        # Without publication there are no body poses to write, so no hierarchy model is evaluated either.
        if self._publish_transforms:
            if model.body_count:
                self._world_matrices = _BodyPoses(
                    self._borrowed,
                    list(model.body_label),
                    self._stage.state_0.body_q.numpy(),
                    input_ordinal,
                    self._hierarchy_computation_model,
                )
            elif self._hierarchy_computation_model == "gpu" and _BodyPoses._offered_gpu_model(self._borrowed) is None:
                raise RuntimeError("GPU incremental hierarchy evaluation is unavailable for this attachment")
        self._publish(input_ordinal, output_ordinal)

    def execute(self, time_ns: int, elapsed_ns: int, input_ordinal: int, output_ordinal: int | None) -> bool:
        """Integrate elapsed time and publish state at the host's output version, unless publication is off.

        Step subscribers of the direct manager path are not notified: the host owns stage access during this activation.
        Time zero integrates no timestep and publishes the initial state when publication is on.

        Args:
            time_ns: Activation time in nanoseconds.
            elapsed_ns: Time to integrate in nanoseconds.
            input_ordinal: Sealed input version of this activation.
            output_ordinal: Version reserved for physics output, or None to step without publishing.

        Returns:
            Whether physics wrote output.

        Raises:
            RuntimeError: If execution is detached or the solver fails.
        """
        self._last_output_writes = "none"
        if not self._attached or not self._stage.initialized:
            raise RuntimeError("Newton participant is not initialized")
        if elapsed_ns:
            # Newton keys its captured CUDA graph on the timestep. Rational cadences round each
            # activation time to the nearest nanosecond, so their intervals alternate between adjacent
            # integers (16666667 and 16666666 ns at 60 Hz). Reuse the anchored timestep when the
            # difference is at most 1 ns and one part per million. The solver clock then differs from
            # the host clock by under a nanosecond per step.
            difference = abs(elapsed_ns - self._elapsed_ns) if self._elapsed_ns is not None else None
            if difference is None or difference > 1 or difference > elapsed_ns * 1.0e-6:
                self._elapsed_ns = elapsed_ns
                self._solver_dt = float(np.float32(elapsed_ns * 1.0e-9))
            self._stage.step(self._solver_dt)
        return output_ordinal is not None and self._publish(input_ordinal, output_ordinal)

    def last_output_writes(self) -> str:
        """Report what the latest publication wrote to the stage.

        The simulation asks after every ``execute`` that may publish output and does not fail, and treats the output
        of ``initialize`` as structure without asking. ``initialize`` publishes the initial state, which writes the
        bodies' first stack resets and the transform journal prim, so each publication of ``execute`` writes only
        values that the bodies and the journal already hold.

        Returns:
            ``"existing_values"`` after a publication of ``execute``, ``"none"`` after an ``execute`` that published
            nothing, or ``"structure"`` after the publication of ``initialize``.
        """
        return self._last_output_writes

    def _publish(self, input_ordinal: int, output_ordinal: int) -> bool:
        """Publish body poses and the transform journal without advancing the write floor.

        Only rigid-body transforms are published; velocities, joint state, and particles stay in the engine,
        where entity views read them.

        Args:
            input_ordinal: Host's sealed input version.
            output_ordinal: Host's reserved output version.

        Returns:
            Whether any body transform was written.
        """
        if self._world_matrices is None:
            self._last_output_writes = "none"
            return False
        self._world_matrices.write(self._stage.state_0.body_q.numpy(), input_ordinal, output_ordinal)
        self._last_output_writes = "existing_values" if self._published else "structure"
        self._published = True
        return True

    def close(self) -> None:
        """Release Newton resources before dropping the borrowed native stage view.

        Newton detaches from the stage and releases its claim even when releasing its publication queries fails,
        because a view left attached would reach the stage after the host destroys it.

        Raises:
            Exception: Propagates a failure to release the publication queries after detaching.
        """
        try:
            if self._world_matrices is not None:
                world_matrices, self._world_matrices = self._world_matrices, None
                world_matrices.close()
        finally:
            if self._attached:
                self._stage.close()
                self._stage.release_participant()
                self._attached = False
            if self._borrowed is not None:
                self._borrowed.destroy()
                self._borrowed = None
