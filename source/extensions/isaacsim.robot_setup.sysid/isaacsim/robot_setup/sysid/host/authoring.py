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

"""Host-owned parameter/provenance authoring and rollback; never saves a stage."""

from __future__ import annotations

from dataclasses import dataclass

import carb

from ..calibration.optimizers.optimizer_base import OptimizationIterationStatus, OptimizerConfig
from ..ingest.trajectory_segments import ChunkValidationMetric
from ..usd.write_layer import resolve_multiphysics_write_targets
from .controller import SysIdPreparedRun, write_optimized_parameters_to_usd
from .provenance import ProvenanceWriter, build_provenance_record


@dataclass
class _LayerSnapshot:
    """Rollback state for one USD layer."""

    layer: object
    prim_paths: tuple[str, ...] = ()
    existing_paths: tuple[str, ...] = ()
    backup_layer: object | None = None
    serialized_content: str | None = None


@dataclass(frozen=True)
class RunAuthoringOptions:
    """Existing host write flags, separate from evaluation policy."""

    apply_params_to_usd: bool = True
    write_usd_provenance: bool = True
    export_provenance_sidecar: bool = False
    provenance_sidecar_path: str = ""
    robot_path: str = ""
    instance_local_writeback: bool = False


@dataclass(frozen=True)
class RunAuthoringResult:
    """Existing write outcomes; saving remains the caller's responsibility."""

    parameters_written: bool
    live_parameters_applied: bool
    provenance_path: str


class RunAuthoring:
    """Own snapshots until the session has successfully constructed its result.

    The session calls rollback on failure/cancellation, including errors after
    authoring returns. USD layers and the live articulation are restored with
    the same best-effort semantics as before extraction. Sidecar files retain
    their existing nontransactional behavior.

    Args:
        prepared: Prepared inputs and host stage to author.
        options: Host authoring and provenance flags.
    """

    def __init__(self, prepared: SysIdPreparedRun, options: RunAuthoringOptions) -> None:
        self.prepared = prepared
        self.options = options
        self._layer_snapshots: list[_LayerSnapshot] = []
        self._live_apply_attempted = False
        self._bridge: object | None = None
        self._authored_theta: object | None = None

    def author(
        self,
        selected: OptimizationIterationStatus,
        bridge: object | None,
        authored_theta: object,
        validation_metrics: list[ChunkValidationMetric],
        validation_comparison: dict,
    ) -> RunAuthoringResult:
        """Author accepted values and provenance after successful replay.

        Args:
            selected: Accepted parameter candidate and solve metadata.
            bridge: Runtime supporting optional host authoring/live operations.
            authored_theta: Launch values used for live rollback.
            validation_metrics: Selected candidate replay metrics.
            validation_comparison: Authored-versus-selected comparison payload.

        Returns:
            Parameter/live write outcomes and the optional provenance sidecar path.

        Raises:
            RuntimeError: Requested writeback fails or writes no parameter.
        """
        prepared = self.prepared
        config = prepared.config
        stage = prepared.stage
        self._bridge = bridge
        self._authored_theta = authored_theta
        params_written = False
        live_params_applied = False
        # Durable writes happen only after the accepted candidate and the
        # authored baseline have both replayed successfully.  Temporary
        # explicit-actuator promotions remain session-layer-only until here.
        if self.options.apply_params_to_usd:
            if stage is None:
                raise RuntimeError("USD parameter writeback was requested, but the prepared run has no stage.")
            bridge = self._bridge
            try:
                neutral_write_target = None
                solver_write_target = None
                physics_backend = str(getattr(prepared, "physics_backend", ""))
                if self.options.instance_local_writeback:
                    # Interactive runs must affect only the selected robot instance.  A root-layer
                    # override is stronger than the referenced multi-physics asset and is saved
                    # with the open stage rather than mutating a shared asset payload.
                    neutral_write_target = stage.GetRootLayer()
                    solver_write_target = neutral_write_target
                elif self.options.robot_path and physics_backend in ("newton", "physx"):
                    physics_solver = str(getattr(prepared, "physics_solver", ""))
                    solver_layer_name = "physx" if physics_backend == "physx" else ""
                    if physics_backend == "newton" and physics_solver == "mujoco":
                        solver_layer_name = "mujoco"
                    write_targets = resolve_multiphysics_write_targets(
                        stage,
                        self.options.robot_path,
                        solver_layer_name=solver_layer_name,
                    )
                    if write_targets is not None:
                        neutral_write_target = write_targets.neutral
                        solver_write_target = write_targets.solver
                self._layer_snapshots = _snapshot_stage_layers(
                    stage,
                    _writeback_prim_paths(
                        prepared,
                        bridge,
                        robot_path=self.options.robot_path,
                        include_provenance=self.options.write_usd_provenance,
                    ),
                    _current_edit_target(stage),
                    _root_layer(stage),
                    neutral_write_target,
                    solver_write_target,
                )
                params_written = write_optimized_parameters_to_usd(
                    stage,
                    prepared.parameter_space,
                    config,
                    selected.theta,
                    max(1, len(prepared.link_paths)),
                    bridge,
                    physics_backend=str(getattr(prepared, "physics_backend", "")),
                    neutral_write_layer=neutral_write_target,
                    solver_write_layer=solver_write_target,
                )
                live_apply = getattr(bridge, "apply_accepted_parameters_to_live_articulation", None)
                if params_written and physics_backend == "physx" and callable(live_apply):
                    self._live_apply_attempted = True
                    live_params_applied = bool(live_apply(selected.theta, config.param_entries))
                    self._live_apply_attempted = live_params_applied
            except Exception as exc:
                live_rollback_error = _try_restore_live_parameters(
                    bridge,
                    authored_theta,
                    getattr(config, "param_entries", []),
                    required=self._live_apply_attempted,
                )
                self._live_apply_attempted = False
                try:
                    _restore_stage_layers(self._layer_snapshots)
                except Exception as rollback_exc:
                    raise RuntimeError(
                        f"Requested USD parameter writeback failed: {exc}; rollback also failed: {rollback_exc}"
                    ) from exc
                self._layer_snapshots = []
                if live_rollback_error:
                    raise RuntimeError(
                        f"Requested USD parameter writeback failed: {exc}; "
                        f"live rollback also failed: {live_rollback_error}"
                    ) from exc
                raise RuntimeError(f"Requested USD parameter writeback failed: {exc}") from exc
            if not params_written:
                reason = "USD parameter writeback was requested, but no selected parameter was written."
                try:
                    _restore_stage_layers(self._layer_snapshots)
                except Exception as rollback_exc:
                    raise RuntimeError(f"{reason}; rollback also failed: {rollback_exc}") from rollback_exc
                finally:
                    self._layer_snapshots = []
                raise RuntimeError(reason)

        provenance_path = ""
        if stage is not None and (self.options.write_usd_provenance or self.options.export_provenance_sidecar):
            if self.options.write_usd_provenance and not self._layer_snapshots:
                self._layer_snapshots = _snapshot_stage_layers(
                    stage,
                    _minimal_prim_paths([self.options.robot_path]),
                    _current_edit_target(stage),
                )
            provenance_path = _write_provenance(
                stage,
                prepared,
                config,
                selected,
                backend_label=prepared.backend_label,
                robot_path=self.options.robot_path,
                validation_metrics=validation_metrics,
                validation_comparison=validation_comparison,
                write_usd=self.options.write_usd_provenance,
                export_sidecar=self.options.export_provenance_sidecar,
                sidecar_path=self.options.provenance_sidecar_path,
            )

        return RunAuthoringResult(params_written, live_params_applied, provenance_path)

    def rollback(self, reason: str) -> None:
        """Best-effort rollback after failure or cancellation; preserve the original exception."""
        live_rollback_error = _try_restore_live_parameters(
            self._bridge,
            self._authored_theta,
            getattr(self.prepared.config, "param_entries", []),
            required=self._live_apply_attempted,
        )
        if live_rollback_error:
            carb.log_error(f"SysId: live-parameter rollback after {reason} failed: {live_rollback_error}")
        if self._layer_snapshots:
            try:
                _restore_stage_layers(self._layer_snapshots)
            except Exception as exc:
                carb.log_error(f"SysId: USD rollback after {reason} failed: {exc}")


def _writeback_prim_paths(
    prepared: SysIdPreparedRun,
    bridge: object | None,
    *,
    robot_path: str,
    include_provenance: bool,
) -> list[str]:
    """Return prim paths that can receive parameter or provenance opinions.

    Args:
        prepared: Prepared run containing USD baseline paths.
        bridge: Runtime bridge that may own explicit actuator prims.
        robot_path: Robot prim used for provenance.
        include_provenance: Include the robot prim that receives provenance attributes.

    Returns:
        Minimal set of prim paths needed for transactional rollback.
    """
    link_paths = list(getattr(prepared, "link_paths", []) or [])
    joint_paths = list(getattr(prepared, "joint_paths", []) or [])
    paths = [str(path) for path in (*link_paths, *joint_paths) if str(path)]
    baseline = getattr(getattr(prepared, "parameter_space", None), "baseline", None)
    for collection_name in ("usd_link_snapshots", "usd_joint_snapshots"):
        for snapshot in getattr(baseline, collection_name, []) or []:
            path = str(getattr(snapshot, "path", "") or "")
            if path:
                paths.append(path)
    metadata = getattr(bridge, "actuator_metadata", {}) or {}
    if isinstance(metadata, dict):
        paths.extend(str(path) for path in metadata.get("temporary_promotions", []) if str(path))
        paths.extend(
            str(item.get("prim_path"))
            for item in metadata.get("actuators", [])
            if isinstance(item, dict) and item.get("prim_path")
        )
    if include_provenance and robot_path:
        paths.append(str(robot_path))
    return _minimal_prim_paths(paths)


def _minimal_prim_paths(paths: list[str]) -> list[str]:
    """Remove duplicate and descendant prim paths from a rollback set.

    Args:
        paths: Candidate absolute prim paths.

    Returns:
        Minimal set of unique ancestor paths.
    """
    ordered = sorted({path.rstrip("/") for path in paths if path.startswith("/") and path != "/"}, key=len)
    result: list[str] = []
    for path in ordered:
        if any(path == parent or path.startswith(parent + "/") for parent in result):
            continue
        result.append(path)
    return result


def _current_edit_target(stage: object) -> object | None:
    """Return a stage edit target when the stage exposes one.

    Args:
        stage: USD stage or compatible test double.

    Returns:
        Current edit target, or None when unavailable.
    """
    getter = getattr(stage, "GetEditTarget", None)
    return getter() if callable(getter) else None


def _root_layer(stage: object) -> object | None:
    """Return the stage root layer when the stage exposes one.

    Args:
        stage: USD stage or compatible test double.

    Returns:
        Root layer, or None when unavailable.
    """
    getter = getattr(stage, "GetRootLayer", None)
    return getter() if callable(getter) else None


def _snapshot_stage_layers(
    stage: object,
    prim_paths: list[str],
    *extra_layers: object,
) -> list[_LayerSnapshot]:
    """Capture affected USD prim specs so a failed write can roll back.

    Real USD layers use prim-scoped anonymous backups. Lightweight test doubles
    fall back to serialized content, but only for the explicitly supplied write
    targets rather than every layer in the stage.

    Args:
        stage: USD stage that owns the write-target layers.
        prim_paths: Prim paths whose authored specs may change.
        *extra_layers: Additional layers that may receive parameter opinions.

    Returns:
        Layer snapshots suitable for :func:`_restore_stage_layers`.
    """

    def as_layer(candidate: object) -> object:
        """Return the candidate's layer when it has a ``GetLayer`` method, otherwise the candidate itself."""
        get_layer = getattr(candidate, "GetLayer", None)
        return get_layer() if callable(get_layer) else candidate

    # A Usd.EditTarget carries a composition mapping in addition to its layer.
    # Snapshot the mapped spec paths, not the composed stage paths, otherwise a
    # payload/reference write can escape rollback even though its layer was saved.
    #
    # The session layer is not skipped: it only reaches this function when it is
    # an actual write target, and a write target that is not snapshotted escapes
    # rollback entirely.
    layer_entries: dict[int, tuple[object, set[str], bool]] = {}
    for candidate in extra_layers:
        layer = as_layer(candidate)
        if layer is None:
            continue
        mapped_paths = set(prim_paths)
        force_serialized = False
        map_to_spec_path = getattr(candidate, "MapToSpecPath", None)
        if callable(map_to_spec_path):
            try:
                from pxr import Sdf

                mapped_paths = {
                    str(mapped)
                    for path_text in prim_paths
                    if (mapped := map_to_spec_path(Sdf.Path(path_text))) is not None and str(mapped)
                }
            except Exception:
                # A full-layer snapshot is slower but preserves rollback if a
                # custom edit target cannot expose its mapping reliably.
                force_serialized = True
        if prim_paths and not mapped_paths:
            # Mapping produced no spec paths, so a prim-scoped snapshot would
            # cover nothing and rollback would be a silent no-op.
            force_serialized = True
        key = id(layer)
        if key in layer_entries:
            current_layer, current_paths, current_serialized = layer_entries[key]
            current_paths.update(mapped_paths)
            layer_entries[key] = (current_layer, current_paths, current_serialized or force_serialized)
        else:
            layer_entries[key] = (layer, mapped_paths, force_serialized)

    snapshots: list[_LayerSnapshot] = []
    for layer, layer_prim_paths, force_serialized in layer_entries.values():
        try:
            from pxr import Sdf

            if force_serialized:
                raise TypeError("edit-target mapping requires a serialized fallback")
            if not callable(getattr(layer, "GetPrimAtPath", None)):
                raise TypeError("layer does not expose prim-spec lookup")
            backup = Sdf.Layer.CreateAnonymous("sysid_rollback.usda")
            existing: list[str] = []
            snapshot_paths = tuple(sorted(layer_prim_paths))
            for path_text in snapshot_paths:
                path = Sdf.Path(path_text)
                if layer.GetPrimAtPath(path) is None:
                    continue
                parent = path.GetParentPath()
                if str(parent) not in ("", "/"):
                    Sdf.CreatePrimInLayer(backup, parent)
                Sdf.CopySpec(layer, path, backup, path)
                existing.append(path_text)
            snapshots.append(
                _LayerSnapshot(
                    layer=layer,
                    prim_paths=snapshot_paths,
                    existing_paths=tuple(existing),
                    backup_layer=backup,
                )
            )
        except Exception as exc:
            export = getattr(layer, "ExportToString", None)
            if not callable(export):
                # Dropping the layer here would leave the caller believing the
                # write is transactional while nothing could be restored.
                raise RuntimeError(
                    "Cannot snapshot write-target layer "
                    f"'{getattr(layer, 'identifier', '<unknown>')}' for rollback: {exc}"
                ) from exc
            snapshots.append(_LayerSnapshot(layer=layer, serialized_content=str(export())))
    return snapshots


def _restore_stage_layers(snapshots: list[_LayerSnapshot]) -> None:
    """Restore a stage snapshot after failed parameter or actuator writeback.

    Args:
        snapshots: Prim-scoped or serialized layer rollback state.
    """
    failures: list[str] = []
    for snapshot in reversed(snapshots):
        layer = snapshot.layer
        try:
            if snapshot.serialized_content is not None:
                restore = getattr(layer, "ImportFromString", None)
                if callable(restore) and restore(snapshot.serialized_content) is False:
                    failures.append(str(getattr(layer, "identifier", "<unknown>")))
                continue
            from pxr import Sdf

            existing = set(snapshot.existing_paths)
            for path_text in sorted(snapshot.prim_paths, key=len, reverse=True):
                path = Sdf.Path(path_text)
                if layer.GetPrimAtPath(path) is not None:
                    edit = Sdf.BatchNamespaceEdit()
                    edit.Add(Sdf.NamespaceEdit.Remove(path))
                    if layer.Apply(edit) is False:
                        raise RuntimeError(f"could not remove current prim spec at {path_text}")
                if path_text in existing and snapshot.backup_layer is not None:
                    Sdf.CopySpec(snapshot.backup_layer, path, layer, path)
        except Exception as exc:
            failures.append(f"{getattr(layer, 'identifier', '<unknown>')}: {exc}")
    if failures:
        raise RuntimeError("Failed to restore USD layer snapshot(s): " + "; ".join(failures))


def _try_restore_live_parameters(
    bridge: object | None,
    authored_theta: object,
    param_entries: list,
    *,
    required: bool,
) -> str:
    """Try to restore the live articulation and return an error message on failure.

    Args:
        bridge: Runtime bridge that may support live rollback.
        authored_theta: Authored launch values to restore.
        param_entries: Parameter definitions corresponding to the values.
        required: Whether live restoration is required for this rollback.

    Returns:
        Empty text on success, otherwise a restoration error message.
    """
    if not required:
        return ""
    restore = getattr(bridge, "restore_parameters_on_live_articulation", None)
    if not callable(restore):
        return "the bridge does not support live parameter rollback"
    if authored_theta is None:
        return "authored launch parameters are unavailable"
    try:
        if restore(authored_theta, param_entries) is not True:
            return "the bridge did not confirm live parameter restoration"
    except Exception as exc:
        return str(exc)
    return ""


def _write_provenance(
    stage,  # noqa: ANN001
    prepared: SysIdPreparedRun,
    config: OptimizerConfig,
    final: OptimizationIterationStatus,
    *,
    backend_label: str,
    robot_path: str,
    validation_metrics: list[ChunkValidationMetric],
    validation_comparison: dict,
    write_usd: bool,
    export_sidecar: bool,
    sidecar_path: str,
) -> str:
    """Author provenance to USD and/or a JSON sidecar. Returns the sidecar path (or '').

    Args:
        stage: USD stage used by the operation.
        prepared: Prepared SysID run state.
        config: Configuration for the operation.
        final: Selected optimization status to record.
        backend_label: Optimizer backend label.
        robot_path: Robot prim receiving stage metadata.
        validation_metrics: Per-chunk validation measurements.
        validation_comparison: Untuned-versus-tuned validation delta payload.
        write_usd: Whether to author provenance on the USD stage.
        export_sidecar: Whether to export a JSON sidecar.
        sidecar_path: Destination for the optional JSON sidecar.

    Returns:
        Written sidecar path, or an empty string when no sidecar was requested.
    """  # noqa: DOC107
    record = build_provenance_record(
        config=config,
        final_status=final,
        optimizer_backend=backend_label,
        robot_prim_path=robot_path,
        validation_metrics=validation_metrics,
        simulation_engine=str(getattr(prepared, "simulation_engine", "")),
        newton_config=getattr(prepared, "newton_config", None),
        validation_comparison=validation_comparison,
    )
    writer = ProvenanceWriter()
    if write_usd:
        writer.write_to_stage(stage, robot_path, record)
    if export_sidecar and sidecar_path:
        return writer.export_json_sidecar(sidecar_path, record)
    return ""
