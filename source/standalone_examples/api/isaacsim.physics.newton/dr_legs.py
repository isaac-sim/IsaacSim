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

# [example-start]
"""Simulate DR Legs closed-loop linkages using Newton's Kamino solver.

./python.sh standalone_examples/api/isaacsim.physics.newton/dr_legs.py
./python.sh standalone_examples/api/isaacsim.physics.newton/dr_legs.py --test
"""

from __future__ import annotations

import argparse
import json
import math
import traceback
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pxr import Usd

ASSET_RELATIVE_PATH = "Isaac/Robots/DisneyResearch/dr_legs/dr_legs.usda"
ROBOT_PATH = "/World/DrLegs"
ROOT_PATH = f"{ROBOT_PATH}/pelvis"
# Closing edges remain physical constraints outside the articulation tree.
CLOSURE_NAMES = ("j5_l_i", "j5_r_i", "j9_l_i", "j9_l_o", "j9_r_i", "j9_r_o")
DT = 1.0 / 240.0


# [overlay-start]
def configure_robot(stage: Usd.Stage, asset_path: str) -> list[str]:
    """Reference the hosted model and author only local articulation/drive overrides.

    Args:
        stage: Destination USD stage, with meters as its length unit.
        asset_path: Resolved DR Legs USD file, including its mesh dependencies.

    Returns:
        Paths of the twelve joints that already have authored angular drives.
    """
    from isaacsim.storage.native import is_local_path
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    # Anchor local references so nested mesh paths resolve in the anonymous stage.
    # The storage helper considers file URLs local; leave those URLs intact for USD.
    if is_local_path(asset_path) and not asset_path.lower().startswith("file:"):
        asset_path = str(Path(asset_path).expanduser().resolve())
    robot = UsdGeom.Xform.Define(stage, ROBOT_PATH)
    robot.GetPrim().GetReferences().AddReference(asset_path)
    robot.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.4))
    root = stage.GetPrimAtPath(ROOT_PATH)
    if not root or not root.HasAPI(UsdPhysics.RigidBodyAPI):
        raise ValueError(f"Expected the DR Legs pelvis at {ROOT_PATH}: {asset_path}")
    UsdPhysics.ArticulationRootAPI.Apply(root)
    root.ApplyAPI("NewtonArticulationRootAPI")
    root.GetAttribute("newton:selfCollisionEnabled").Set(False)

    # Anchor the pelvis to a fixed test stand.
    anchor = UsdPhysics.FixedJoint.Define(stage, "/World/Anchor")
    pelvis_world = UsdGeom.XformCache().GetLocalToWorldTransform(root)
    anchor.CreateBody0Rel().ClearTargets(True)
    anchor.CreateBody1Rel().SetTargets([root.GetPath()])
    anchor.CreateLocalPos0Attr(Gf.Vec3f(pelvis_world.ExtractTranslation()))
    anchor.CreateLocalRot0Attr(Gf.Quatf(pelvis_world.ExtractRotationQuat()))
    anchor.CreateLocalPos1Attr(Gf.Vec3f(0))
    anchor.CreateLocalRot1Attr(Gf.Quatf(1))

    for name in CLOSURE_NAMES:
        joint = UsdPhysics.Joint(stage.GetPrimAtPath(f"{ROBOT_PATH}/Joints/{name}"))
        if not joint:
            raise ValueError(f"Missing closing joint: {name}")
        joint.CreateExcludeFromArticulationAttr(True)
        # physics:jointEnabled remains True so the solver enforces loop closure.

    driven_paths = []
    for prim in Usd.PrimRange(robot.GetPrim()):
        if prim.HasAPI(UsdPhysics.DriveAPI, "angular"):
            drive = UsdPhysics.DriveAPI(prim, "angular")
            drive.CreateStiffnessAttr(10.0)
            drive.CreateDampingAttr(2.0)
            # Retain the authored pose targets and effort limits.
            driven_paths.append(str(prim.GetPath()))
    if len(driven_paths) != 12:
        raise ValueError(f"Expected twelve authored actuators, found {len(driven_paths)}")
    return driven_paths


# [overlay-end]


# [diagnostics-start]
def max_closure_error() -> float:
    """Return the largest distance in meters between the six revolute loop anchors.

    Returns:
        Largest world-space anchor separation, in meters, among the six closing joints.

    Raises:
        RuntimeError: The closing joints differ from the expected set, or body poses or velocities are
            not finite.
    """
    import numpy as np
    import warp as wp
    from isaacsim.physics.newton import acquire_stage

    runtime = acquire_stage()
    model = runtime.model
    closure_indices = np.flatnonzero(model.joint_articulation.numpy() < 0)
    closure_names = {model.joint_label[j].rsplit("/", 1)[-1] for j in closure_indices}
    if closure_names != set(CLOSURE_NAMES):
        raise RuntimeError(f"Expected closing joints {CLOSURE_NAMES}; found {sorted(closure_names)}")
    parents, children = model.joint_parent.numpy(), model.joint_child.numpy()
    parent_frames, child_frames = model.joint_X_p.numpy(), model.joint_X_c.numpy()
    body_poses = runtime.state_0.body_q.numpy()
    if not (np.isfinite(body_poses).all() and np.isfinite(runtime.state_0.body_qd.numpy()).all()):
        raise RuntimeError("DR Legs rigid-body poses or velocities contain non-finite values")
    errors = []
    for joint in closure_indices:
        parent = wp.transform_point(wp.transform(*body_poses[parents[joint]]), wp.vec3(*parent_frames[joint, :3]))
        child = wp.transform_point(wp.transform(*body_poses[children[joint]]), wp.vec3(*child_frames[joint, :3]))
        errors.append(float(np.linalg.norm(np.asarray(parent) - np.asarray(child))))
    return max(errors)


# [diagnostics-end]


async def run(
    asset_path: str | None = None,
    device: str = "cuda:0",
    seconds: float = 6.0,
    test: bool = False,
    dynamics_solver: str = "padmm",
) -> None:
    """Create, simulate, and validate a fixed-base DR Legs scene.

    Args:
        asset_path: Optional custom asset location; otherwise use the configured Isaac Sim asset root.
        device: Newton physics device (``cpu`` or ``cuda:0``).
        seconds: Simulated duration per play cycle; at least three seconds.
        test: Also verify stop/play reinitialization with a second complete cycle.
        dynamics_solver: Kamino dynamics method, ``padmm`` or ``scc``.
    """
    import newton
    import omni.usd
    from isaacsim.core.experimental.objects import DistantLight, DomeLight, GroundPlane
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.experimental.utils import app as app_utils
    from isaacsim.core.rendering_manager import ViewportManager
    from isaacsim.core.simulation_manager import NewtonKaminoScene, SimulationManager
    from isaacsim.physics.newton import KaminoSolverConfig, NewtonConfig, acquire_stage, configure_newton
    from isaacsim.storage.native import get_assets_root_path, path_join
    from pxr import UsdGeom

    if not math.isfinite(seconds) or seconds < 3.0:
        raise ValueError("Run at least three seconds of physics")
    app_utils.stop()
    await app_utils.update_app_async()
    await omni.usd.get_context().new_stage_async()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    if not SimulationManager.switch_physics_engine("newton"):
        raise RuntimeError("Could not activate the Newton backend")
    SimulationManager.set_device(device)

    # [scene-start]
    scene = NewtonKaminoScene("/World/PhysicsScene")
    scene.set_dt(DT)
    scene.set_gravity((0.0, 0.0, -9.81))
    scene.set_dynamics_solver(dynamics_solver)
    scene.set_max_solver_iterations(20)
    if dynamics_solver == "padmm":
        scene.set_padmm_tolerances(1e-4, 1e-4, 1e-4)
    else:
        scene.prim.GetAttribute("newton:kamino:scc:tolerance").Set(1e-4)
    configure_newton(
        NewtonConfig(
            solver_cfg=KaminoSolverConfig(),  # Read solver settings and the time step from the USD scene.
            time_step_app=False,  # This example, not the app update, owns physics stepping.
            use_cuda_graph=True,
        )
    )
    # [scene-end]
    if asset_path is None:
        asset_root = get_assets_root_path()
        if asset_root is None:
            raise RuntimeError("Isaac Sim assets unavailable; configure the asset root or pass --asset-path")
        asset_path = path_join(asset_root, ASSET_RELATIVE_PATH)
    driven_paths = configure_robot(stage, asset_path)
    GroundPlane("/World/Ground", sizes=4.0, colors="gray", templates=None)
    DomeLight("/World/DomeLight").set_intensities(500.0)
    DistantLight("/World/KeyLight").set_intensities(1500.0)
    ViewportManager.set_camera_view("/OmniverseKit_Persp", eye=[1.2, -1.2, 0.9], target=[0, 0, 0.25])

    # [query-start]
    robot = Articulation(ROOT_PATH)
    pre_play = (robot.num_dofs, robot.dof_names, robot.dof_paths, robot.dof_types)
    if robot.num_dofs != 30:  # Twelve actuated and eighteen passive tree coordinates.
        raise RuntimeError(f"Expected 30 tree DOFs, found {robot.num_dofs}")
    driven_indices = [robot.dof_paths[0].index(path) for path in driven_paths]
    if len(set(driven_indices)) != 12:
        raise RuntimeError(f"Expected twelve distinct actuated tree coordinates, found {len(set(driven_indices))}")
    print(f"DR Legs: {robot.num_dofs} tree DOFs, {len(driven_indices)} actuators, six loop constraints")
    # [query-end]
    for cycle in range(2 if test else 1):
        app_utils.play()
        await app_utils.update_app_async(steps=3)
        runtime = acquire_stage()
        if not runtime.initialized or not isinstance(runtime.solver, newton.solvers.SolverKamino):
            raise RuntimeError("Expected an initialized Newton Kamino solver")
        if runtime.solver._config.dynamics_solver != dynamics_solver:
            raise RuntimeError(f"Expected Kamino dynamics solver {dynamics_solver}")
        if (robot.num_dofs, robot.dof_names, robot.dof_paths, robot.dof_types) != pre_play:
            raise RuntimeError("Articulation metadata changed after physics initialization")
        if runtime.model.body_count != 31:
            raise RuntimeError(f"Expected 31 rigid bodies, found {runtime.model.body_count}")
        max_error = max_closure_error()
        for frame in range(math.ceil(seconds / DT)):
            SimulationManager.step()
            if frame % 24 == 0:
                max_error = max(max_error, max_closure_error())
                await app_utils.update_app_async()
        max_error = max(max_error, max_closure_error())
        if not math.isfinite(max_error) or max_error >= 1e-3:
            raise RuntimeError(f"Loop anchors separated by {max_error:.6g} m")
        print(
            json.dumps(
                {
                    "device": device,
                    "dynamics_solver": dynamics_solver,
                    "cycle": cycle,
                    "seconds": seconds,
                    "max_closure_error_m": max_error,
                }
            )
        )
        app_utils.stop()
        await app_utils.update_app_async(steps=3)
        if (robot.num_dofs, robot.dof_names, robot.dof_paths, robot.dof_types) != pre_play:
            raise RuntimeError("Articulation metadata changed after stopping physics")


def main() -> None:
    """Bootstrap Isaac Sim and run the walkthrough as a standalone script."""
    from isaacsim import SimulationApp

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--asset-path", help="DR Legs USD path; defaults to the configured Isaac Sim asset root")
    parser.add_argument("--device", choices=("cpu", "cuda:0"), default="cuda:0")
    parser.add_argument("--dynamics-solver", choices=("padmm", "scc"), default="padmm")
    parser.add_argument("--seconds", type=float, default=6.0)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--test", action="store_true", help="Run two three-second stop/play validation cycles")
    args, _ = parser.parse_known_args()
    simulation_app = SimulationApp(
        {
            "headless": args.headless or args.test,
            "width": 1280,
            "height": 720,
            "renderer": "RayTracedLighting",
            "extra_args": ["--enable", "isaacsim.physics.newton", "--enable", "isaacsim.physics.newton.tensors"],
        }
    )
    exit_code = 0
    try:
        # The supported runner pumps Kit updates and re-raises validation failures.
        simulation_app.run_coroutine(
            run(args.asset_path, args.device, 3.0 if args.test else args.seconds, args.test, args.dynamics_solver)
        )
    except BaseException:
        traceback.print_exc()
        exit_code = 1
    finally:
        # Fast shutdown ends the process inside close(), so pass the failure status to it.
        simulation_app.close(exit_code=exit_code)
    if exit_code:
        raise SystemExit(exit_code)


if __name__ == "__main__":
    main()

# [example-end]
