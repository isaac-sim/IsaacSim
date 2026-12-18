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

"""Apply an already evaluated SysID theta to a copied USD stage.

This diagnostic helper is intentionally not a solver: it loads a SysIdRunSpec,
extracts a selected theta from a result JSON, writes those parameter values onto
a copy of the input USD, and saves the copy for visual/interactive inspection.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import sys
from pathlib import Path
from typing import Any

from headless_sysid_solve import (
    _enable_extension,
    _ensure_extension_package_visible,
    _extension_root,
    _load_spec,
    _next_updates,
    _rerun_with_bundled_python,
    _write_json,
)


def _parse_args() -> argparse.Namespace:
    """Parse the command-line arguments of the apply-theta tool."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-spec", required=True, help="SysIdRunSpec JSON used to define selected parameters.")
    parser.add_argument("--result-json", required=True, help="Result/report JSON containing selected_status.theta.")
    parser.add_argument("--stage", default="", help="Input USD. Overrides stage.input_path from the run spec.")
    parser.add_argument("--output-stage", required=True, help="New USD path to write. The source USD is not modified.")
    parser.add_argument("--summary-json", default="", help="Optional JSON summary/provenance sidecar path.")
    parser.add_argument(
        "--status-key",
        default="selected_status",
        choices=("selected_status", "final_status", "last_accepted_status"),
        help="Which status payload from result JSON supplies theta.",
    )
    parser.add_argument(
        "--no-enable-extension",
        action="store_true",
        help="Do not ask Kit's extension manager to enable isaacsim.robot_setup.sysid.",
    )
    parser.add_argument("--timeline-warmup-updates", type=int, default=3)
    parser.add_argument("--overwrite", action="store_true", help="Allow replacing an existing output USD.")
    return parser.parse_args()


def _load_result_status(result_json: Path, status_key: str) -> tuple[dict[str, Any], dict[str, Any]]:
    """Load a result JSON file and return (result payload, status payload) for the requested status key.

    Raises:
        ValueError: If the status key is not an object or its ``theta`` list is missing or empty.
    """
    with result_json.expanduser().open("r", encoding="utf-8") as stream:
        result_payload = json.load(stream)
    status = result_payload.get(status_key)
    if not isinstance(status, dict):
        raise ValueError(f"Result JSON does not contain object key '{status_key}'.")
    theta = status.get("theta")
    if not isinstance(theta, list) or not theta:
        raise ValueError(f"Result JSON key '{status_key}.theta' is missing or empty.")
    return result_payload, status


def _copy_stage(
    source: Path,
    destination: Path,
    *,
    overwrite: bool,
    solver_layer_name: str = "",
) -> tuple[Path, Path | None]:
    """Create output-owned layers while preserving the source composition.

    Args:
        source: Input USD stage path.
        destination: Output USD stage path.
        overwrite: Whether existing output layers may be replaced.
        solver_layer_name: Optional solver layer for parameter overrides.

    Returns:
        Paths to the output-owned neutral and optional solver layers.
    """
    from isaacsim.robot_setup.sysid.usd.write_layer import create_physics_override_stage

    return create_physics_override_stage(source, destination, overwrite=overwrite, solver_layer_name=solver_layer_name)


async def _run(args: argparse.Namespace) -> dict[str, Any]:
    """Copy the source stage, write the result's theta and a provenance record to the copy, and save it.

    Args:
        args: Parsed command-line arguments.

    Returns:
        Summary of the written stage. It is also written to the summary JSON path when one is given.

    Raises:
        RuntimeError: If applying theta modified layers outside the output stage, or a layer or the stage cannot be
            saved.
    """
    if not args.no_enable_extension:
        await _enable_extension()
    else:
        print("[sysid] skipping extension-manager enable.", flush=True)
    _ensure_extension_package_visible()

    from isaacsim.robot_setup.sysid.calibration.optimizers.optimizer_base import OptimizationIterationStatus
    from isaacsim.robot_setup.sysid.contracts.actuator_compatibility import resolve_simulation_compatibility
    from isaacsim.robot_setup.sysid.headless_job import (
        dirty_saveable_layers,
        resolve_stage,
        save_stage,
        start_timeline,
    )
    from isaacsim.robot_setup.sysid.host.controller import (
        SysIdRunController,
        write_optimized_parameters_to_usd,
    )
    from isaacsim.robot_setup.sysid.host.provenance import (
        ProvenanceWriter,
        build_provenance_record,
    )

    spec = _load_spec(Path(args.run_spec))
    source_stage = Path(args.stage or spec.stage.input_path).expanduser().resolve()
    output_stage = Path(args.output_stage).expanduser().resolve()
    result_payload, status_payload = _load_result_status(Path(args.result_json), args.status_key)
    theta = [float(value) for value in status_payload["theta"]]

    compatibility = resolve_simulation_compatibility(spec.simulation)
    solver_layer_name = ""
    if compatibility.physics_backend == "physx":
        solver_layer_name = "physx"
    elif compatibility.physics_backend == "newton" and compatibility.physics_solver == "mujoco":
        solver_layer_name = "mujoco"

    physics_layer_path, solver_layer_path = _copy_stage(
        source_stage,
        output_stage,
        overwrite=bool(args.overwrite),
        solver_layer_name=solver_layer_name,
    )
    stage = await resolve_stage(str(output_stage))
    from pxr import Sdf, Usd

    physics_write_layer = Sdf.Layer.FindOrOpen(str(physics_layer_path))
    solver_write_layer = Sdf.Layer.FindOrOpen(str(solver_layer_path)) if solver_layer_path is not None else None
    if physics_write_layer is None or (solver_layer_path is not None and solver_write_layer is None):
        raise RuntimeError("Could not open the output physics write layers.")
    await start_timeline(max(0, int(args.timeline_warmup_updates)))

    controller = SysIdRunController(spec)
    print(f"[sysid] loading trajectory: {spec.telemetry.source_path}", flush=True)
    trajectory = controller.load_trajectory()
    prepared = controller.prepare(stage, trajectory=trajectory, timeline_playing=True, enforce_check=False)
    try:
        if len(theta) != len(prepared.config.param_entries):
            raise ValueError(
                f"Theta length ({len(theta)}) does not match selected parameter count "
                f"({len(prepared.config.param_entries)})."
            )

        bridge = prepared.optimizer.get_bridge()
        parameters_written = write_optimized_parameters_to_usd(
            stage,
            prepared.parameter_space,
            prepared.config,
            theta,
            max(1, len(prepared.link_paths)),
            bridge,
            physics_backend=compatibility.physics_backend,
            neutral_write_layer=physics_write_layer,
            solver_write_layer=solver_write_layer if solver_write_layer is not None else physics_write_layer,
        )
        if not parameters_written:
            raise RuntimeError("No selected parameter was written to the copied USD stage.")

        final_status = OptimizationIterationStatus(
            iteration=int(status_payload.get("iteration", 0)),
            cost=float(status_payload.get("cost", 0.0)),
            damping=float(status_payload.get("damping", 0.0)),
            accepted=bool(status_payload.get("accepted", True)),
            theta=theta,
        )
        validation_metrics = result_payload.get("tuned_validation_metrics", [])
        if not isinstance(validation_metrics, list):
            validation_metrics = []
        record = build_provenance_record(
            config=prepared.config,
            final_status=final_status,
            optimizer_backend=str(result_payload.get("backend", prepared.backend_label)),
            robot_prim_path=spec.simulation.robot_prim_path,
            validation_metrics=validation_metrics,
            simulation_engine=prepared.simulation_engine,
            newton_config=prepared.newton_config,
        )
        writer = ProvenanceWriter()
        # The record belongs to the output stage; a session-layer edit target would not be saved.
        with Usd.EditContext(stage, stage.GetRootLayer()):
            writer.write_to_stage(stage, spec.simulation.robot_prim_path, record)

        # Saving the stage writes every dirty layer it uses, and the source layers are among them.
        output_layers = {stage.GetRootLayer().identifier, physics_write_layer.identifier}
        if solver_write_layer is not None:
            output_layers.add(solver_write_layer.identifier)
        foreign_layers = [
            layer.identifier for layer in dirty_saveable_layers(stage) if layer.identifier not in output_layers
        ]
        if foreign_layers:
            raise RuntimeError(
                "Refusing to save: applying theta modified layers outside the output stage: "
                + ", ".join(foreign_layers)
            )

        if physics_write_layer is not None and not physics_write_layer.Save():
            raise RuntimeError(f"Failed to save the output physics layer: {physics_write_layer.realPath}")
        if solver_write_layer is not None and not solver_write_layer.Save():
            raise RuntimeError(f"Failed to save the output solver layer: {solver_write_layer.realPath}")
        await _next_updates(2)
        saved = await save_stage(stage)
        if not saved:
            raise RuntimeError(f"Failed to save the copied USD stage: {output_stage}")

        summary = {
            "ok": True,
            "source_stage": str(source_stage),
            "output_stage": str(output_stage),
            "run_spec": str(Path(args.run_spec).expanduser().resolve()),
            "result_json": str(Path(args.result_json).expanduser().resolve()),
            "status_key": args.status_key,
            "robot_prim_path": spec.simulation.robot_prim_path,
            "parameters_written": True,
            "provenance_written_to_usd": True,
            "stage_saved": True,
            "theta": theta,
            "source_tuning_assessment": result_payload.get("tuning_assessment", {}),
            "inspection_note": (
                "This USD contains the physical theta values only. Command timing delay diagnostics are not "
                "physical USD parameters and must be reproduced by the playback/validation setup."
            ),
        }
        if args.summary_json:
            sidecar = Path(args.summary_json).expanduser().resolve()
            summary["summary_json"] = str(sidecar)
            summary["provenance"] = record.to_dict()
            _write_json(sidecar, summary)
        return summary
    finally:
        await prepared.optimizer.cleanup_bridge_async(remove_clones=True)


def main() -> int:  # noqa: D103
    """Start a headless Isaac Sim app, apply theta to a copy of the stage and print the summary as JSON.

    When ``isaacsim`` cannot be imported, the script is re-run with the bundled Isaac Sim Python launcher if one is
    found.

    Returns:
        Process exit code. 0 on success and 1 on failure, or the exit code of the re-run.
    """
    args = _parse_args()
    sys.path.insert(0, str(_extension_root()))
    try:
        from isaacsim import SimulationApp
    except ImportError as exc:
        code = _rerun_with_bundled_python()
        if code is not None:
            return code
        print(
            "[sysid] ERROR: could not import isaacsim.SimulationApp and no bundled Isaac Sim Python "
            "launcher was found.",
            file=sys.stderr,
            flush=True,
        )
        print(f"[sysid] import detail: {exc}", file=sys.stderr, flush=True)
        return 1

    simulation_app = SimulationApp(
        {
            "headless": True,
            "create_new_stage": False,
            "disable_viewport_updates": True,
        }
    )
    exit_code = 1
    try:
        loop = asyncio.get_event_loop()
        task = loop.create_task(_run(args))
        print("[sysid] Kit update pump started.", flush=True)
        while not task.done():
            simulation_app.update()
        print("[sysid] Kit update pump stopped.", flush=True)
        summary = task.result()
        print(json.dumps(summary, indent=2), flush=True)
        exit_code = 0 if summary.get("ok") else 1
    except Exception as exc:
        print(f"[sysid] ERROR: {exc}", file=sys.stderr, flush=True)
        exit_code = 1
    finally:
        # Fast shutdown terminates the process inside `close()`, so the status must be passed here.
        simulation_app.close(exit_code=exit_code)
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
