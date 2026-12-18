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

"""Drive a Clearpath Dingo-D (DD100) with Nav2 past a behavior-tree human that yields to the robot.

This script loads the DD100 robot asset with its ROS 2 graphs into a warehouse and writes the occupancy map.
A behavior-tree human then carries boxes across the robot's aisle. When the robot comes near, the human stops
and watches it pass. If the human is in the robot's lane, it first steps to the nearer side.
When the robot is far away, the human carries on with the same box.

In a second terminal, source ROS 2 Jazzy and the Isaac Sim ROS workspace, then start Nav2 with the command
that this script prints. Send a goal in RViz, or publish it. The waypoint at (1.5, 7.5) keeps the robot in
the aisle of the human:

    ros2 action send_goal /dd100_0000/navigate_through_poses nav2_msgs/action/NavigateThroughPoses \
      "{poses: [{header: {frame_id: map}, pose: {position: {x: 1.5, y: 7.5}, orientation: {z: 0.7071, w: 0.7071}}},
      {header: {frame_id: map}, pose: {position: {x: 2.0, y: 29.5}, orientation: {z: 0.7071, w: 0.7071}}}]}"
"""

import argparse
import json
import math
import os
from collections.abc import Callable

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--setup-path", default="~/dd100", help="Directory for generated files.")
parser.add_argument("--headless", action="store_true", help="Run without a viewport.")
parser.add_argument("--test", action="store_true", help="Exit after a short run.")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.app
import omni.kit.commands

for extension in (
    "isaacsim.ros2.bridge",
    "isaacsim.robot.wheeled_robots",
    "isaacsim.sensors.experimental.rtx",
    "isaacsim.asset.gen.omap",
    "isaacsim.replicator.agent.core",
):
    app_utils.enable_extension(extension)
simulation_app.update()

import omni.anim.behavior.core as bh_core
import omni.anim.navigation.core as navigation
import yaml
from isaacsim.asset.gen.omap import compute_coordinates, generate_image, update_location
from isaacsim.asset.gen.omap.bindings import _omap
from isaacsim.core.experimental.prims import XformPrim
from isaacsim.replicator.agent.core import api as IRA
from isaacsim.replicator.agent.core.randomizer import Randomizer
from isaacsim.replicator.agent.core.scene_assembly import CharacterLoader
from isaacsim.ros2.nodes import Ros2ClockGraphConfig, create_ros2_clock_graph, set_isaac_namespace
from isaacsim.storage.native import get_assets_root_path
from PIL import Image
from pxr import Sdf, Usd, UsdGeom, UsdSkel

NAMESPACE = "dd100_0000"
SETUP = os.path.abspath(os.path.expanduser(args.setup_path))
os.makedirs(SETUP, exist_ok=True)
ENV_USD = f"{SETUP}/warehouse_navmesh.usda"
MAP_NAME = "dd100_warehouse_navigation"
ASSETS_ROOT = get_assets_root_path()
WAREHOUSE_USD = f"{ASSETS_ROOT}/Isaac/Environments/Simple_Warehouse/full_warehouse.usd"
# The asset includes the ROS 2 graphs: cmd_vel, platform/odom, tf, platform/joint_states and the sensor topics.
ROBOT_USD = f"{ASSETS_ROOT}/Isaac/Samples/ROS2/Robots/dd100_ROS.usda"

ROBOT_PRIM = "/World/dd100"
CHASSIS_LINK = f"{ROBOT_PRIM}/Geometry/base_link/chassis_link"
# Start at (2, -1) and face +y (yaw 90 degrees, quaternion wxyz).
ROBOT_POSITION = [2.0, -1.0, 0.0]
ROBOT_ORIENTATION = [0.7071068, 0.0, 0.0, 0.7071068]

# The human carries boxes from the left side of the aisle (x = BOX_X) to pads on the right side (x = PAD_X).
BOX_USD = f"{ASSETS_ROOT}/Isaac/Environments/Simple_Warehouse/Props/SM_CardBoxB_01.usd"
BOX_ROWS = (16.0, 16.7, 17.4, 18.1, 18.8, 19.5, 20.2)
BOX_X = 0.5
PAD_X = 3.3
HUMAN_START = [2.0, 15.0, 0.0]
YIELD_SPOT = "/World/YieldSpot"
# The human yields when the robot is closer than YIELD_DISTANCE.
# It goes back to work only when the robot is farther than RESUME_DISTANCE.
# A human with x inside ROBOT_LANE steps toward the nearer x in SIDES. Other humans stop in place.
# MoveTo stops about 0.5 m before a prim target, so the human stops at about x = 0.8 or x = 3.2.
ROBOT_LANE = (1.3, 2.7)
SIDES = (0.3, 3.7)
YIELD_DISTANCE = 4.0
RESUME_DISTANCE = 5.0


def create_environment() -> None:
    """Create the warehouse stage with a navmesh volume for the human, and the tutorial occupancy map."""
    stage = stage_utils.create_new_stage(template="empty")
    stage_utils.set_stage_up_axis("Z")
    stage_utils.set_stage_units(meters_per_unit=1.0)
    warehouse = stage_utils.add_reference_to_stage(WAREHOUSE_USD, "/World/warehouse")
    while stage_utils.is_stage_loading():
        simulation_app.update()

    box = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_]).ComputeWorldBound(warehouse)
    box = box.ComputeAlignedRange()
    lower, upper, center = box.GetMin(), box.GetMax(), box.GetMidpoint()

    omni.kit.commands.execute("CreateNavMeshVolumeCommand", parent_prim_path=Sdf.Path("/World"))
    XformPrim(
        "/World/NavMeshVolume",
        positions=[center[0], center[1], 0.5],
        scales=[upper[0] - lower[0], upper[1] - lower[1], 2.0],
        reset_xform_op_properties=True,
    )
    generate_occupancy_map((lower[0], lower[1], 0.2), (upper[0], upper[1], 0.62))
    stage.GetRootLayer().Export(ENV_USD)


def generate_occupancy_map(
    lower_bound: tuple[float, float, float], upper_bound: tuple[float, float, float], cell_size: float = 0.05
) -> None:
    """Generate the tutorial occupancy map: origin (0, 0, 0), warehouse bounds, z from 0.2 to 0.62 m."""
    om = _omap.acquire_omap_interface()
    om.set_cell_size(cell_size)
    update_location(om, (0.0, 0.0, 0.0), lower_bound, upper_bound)
    app_utils.play()
    simulation_app.update()
    om.generate()
    simulation_app.update()
    app_utils.stop()

    # Default image rotation in the Occupancy Map window is 180 degrees.
    _, bottom_left, _, _, _ = compute_coordinates(om, cell_size)
    dims = om.get_dimensions()
    pixels = generate_image(om, [0, 0, 0, 255], [127, 127, 127, 255], [255, 255, 255, 255])
    Image.frombytes("RGBA", (dims.x, dims.y), bytes(pixels)).rotate(-180, expand=True).save(f"{SETUP}/{MAP_NAME}.png")
    with open(f"{SETUP}/{MAP_NAME}.yaml", "w") as f:
        yaml.safe_dump(
            {
                "image": f"{MAP_NAME}.png",
                "resolution": cell_size,
                "origin": [float(bottom_left[0]), float(bottom_left[1]), 0.0],
                "negate": 0,
                "occupied_thresh": 0.65,
                "free_thresh": 0.196,
            },
            f,
        )


def behavior_tree() -> dict:
    """Carry the boxes across the aisle. Yield to the robot when it comes closer than YIELD_DISTANCE.

    To yield, the human stops in place, or steps aside when it is in the robot lane (see ``update_yield_spot``).
    The ``Yielding`` entry keeps the human there until the robot is farther than RESUME_DISTANCE.
    The ``Phase`` blackboard entry records the carry step, so the human resumes the same box after a yield.
    """

    def node(node_type: str, name: str, source: str = "omni.anim.behavior.tree", **fields: object) -> dict:
        """Return a behavior tree node of the given type."""
        return {"type": node_type, "source": source, "name": name, **fields}

    core = "omni.behavior.tree.core"
    robot = {"type": "SdfPath", "value": CHASSIS_LINK}
    box = {"type": "blackboard", "value": "Box"}
    pad = {"type": "blackboard", "value": "Pad"}

    def set_entry(name: str, key: str, value: str, **fields: object) -> dict:
        """Return a node that sets a blackboard entry."""
        ports = {"slot": {"type": "BlackboardRef", "value": f"@{key}"}, "value": value}
        return node("SetBlackboard", name, core, portOverrides=ports, **fields)

    def set_phase(name: str, phase: str, **fields: object) -> dict:
        """Return a node that sets the Phase blackboard entry."""
        return set_entry(name, "Phase", phase, **fields)

    def check_entry(key: str, value: str) -> dict:
        """Return a condition that checks a blackboard entry."""
        ports = {"key": key, "query": "Equals", "compare_value": value}
        return node("CheckBlackboard", f"Is_{key}_{value}", core, portOverrides=ports)

    def in_phase(phase: str) -> dict:
        """Return a condition that checks the Phase blackboard entry."""
        return check_entry("Phase", phase)

    def robot_distance(name: str, comparison: str, threshold: float, **fields: object) -> dict:
        """Return a modifier that compares the distance to the robot with a threshold."""
        ports = {"target": robot, "threshold": threshold, "comparison": comparison}
        return node("CheckAgentDistance", name, portOverrides=ports, **fields)

    yield_spot = {"type": "SdfPath", "value": YIELD_SPOT}

    def pop(name: str, queue: str, item: dict) -> dict:
        """Return a node that pops the next item from a blackboard queue."""
        ports = {"queue": {"type": "BlackboardRef", "value": f"@{queue}"}, "on_empty": "Fail", "item": item}
        return node("PopQueue", name, core, portOverrides=ports)

    def pickup(name: str, **fields: object) -> dict:
        """Return a node that picks up the current box."""
        return node("PickupObject", name, portOverrides={"target": box}, **fields)

    def place(name: str) -> dict:
        """Return a node that places the current box on the current pad."""
        return node("PlaceObject", name, portOverrides={"target": box, "placement_target": pad})

    def watch(name: str) -> dict:
        """Return a node that idles while facing the robot."""
        return node("Idle", name, portOverrides={"facing": robot, "duration": 1.0})

    # lower_priority aborts the box work as soon as the robot comes near.
    # KeepYielding comes first, so the human does not walk to the yield spot again while it waits there.
    step_aside = node(
        "Sequence",
        "StepAside",
        core,
        modifiers=[robot_distance("RobotIsNear", "LessThan", YIELD_DISTANCE, abortMode="lower_priority")],
        children=[
            # The yield spot is at the human when it is out of the robot lane. Then the human stops in place.
            node(
                "Selector",
                "StopOrStepAside",
                core,
                children=[
                    node(
                        "Idle",
                        "StopInPlace",
                        portOverrides={"facing": robot, "duration": 1.0},
                        modifiers=[
                            node(
                                "CheckAgentDistance",
                                "AtYieldSpot",
                                portOverrides={"target": yield_spot, "threshold": 0.3, "comparison": "LessThan"},
                            )
                        ],
                    ),
                    node("MoveTo", "GoToYieldSpot", portOverrides={"target": yield_spot}),
                ],
            ),
            set_entry("StartYield", "Yielding", "yes"),
        ],
    )
    keep_yielding = node(
        "Selector",
        "KeepYielding",
        core,
        modifiers=[check_entry("Yielding", "yes")],
        children=[
            set_entry(
                "EndYield",
                "Yielding",
                "no",
                modifiers=[robot_distance("RobotIsFar", "GreaterThan", RESUME_DISTANCE)],
            ),
            watch("WaitForRobot"),
        ],
    )
    work = node(
        "Selector",
        "Work",
        core,
        children=[
            node(
                "Sequence",
                "ResumePlace",
                core,
                modifiers=[in_phase("holding")],
                children=[place("ResumePlaceBox"), set_phase("ResumeDone", "idle")],
            ),
            node(
                "Sequence",
                "ResumePick",
                core,
                modifiers=[in_phase("picking")],
                children=[
                    pickup(
                        "ResumePickupBox",
                        modifiers=[node("ForceStatus", "IgnoreHeld", core, portOverrides={"status": "success"})],
                    ),
                    set_phase("ResumeHolding", "holding"),
                ],
            ),
            node(
                "Sequence",
                "NextBox",
                core,
                children=[
                    set_phase(
                        "Picking", "picking", modifiers=[pop("PopBox", "Boxes", box), pop("PopPad", "Pads", pad)]
                    ),
                    pickup("PickupBox"),
                    set_phase("Holding", "holding"),
                    place("PlaceBox"),
                    set_phase("Done", "idle"),
                ],
            ),
        ],
    )
    rest = node("Idle", "Rest", portOverrides={"duration": 2.0})
    return {
        "schemaVersion": "2.0.0",
        "nodeLibraries": [{"name": core, "version": "1.2"}, {"name": "omni.anim.behavior.tree", "version": "0.3"}],
        "root": node(
            "Selector",
            "Root",
            core,
            modifiers=[node("Repeat", "Repeat", core)],
            children=[keep_yielding, step_aside, work, rest],
        ),
    }


def yield_x(x: float) -> float:
    """Return the x where a human at x yields: the nearer side of the aisle when x is in ROBOT_LANE, else x."""
    if ROBOT_LANE[0] < x < ROBOT_LANE[1]:
        return min(SIDES, key=lambda side: abs(side - x))
    return x


def create_props() -> str:
    """Create boxes on one side of the aisle, place pads on the other side, and the blackboard with both queues."""
    path = f"{SETUP}/box_props.usda"
    stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    boxes, pads = [], []
    for i, y in enumerate(BOX_ROWS):
        box = stage.DefinePrim(f"/World/Boxes/Box_{i}", "Xform")
        box.GetReferences().AddReference(BOX_USD)
        UsdGeom.XformCommonAPI(box).SetTranslate((BOX_X, y, 0.0))
        pad = UsdGeom.Xform.Define(stage, f"/World/Pads/Pad_{i}")
        UsdGeom.XformCommonAPI(pad).SetTranslate((PAD_X, y, 0.0))
        # PlaceObject needs a target with a bounding box. A guide cube gives one and does not render.
        cube = UsdGeom.Cube.Define(stage, f"/World/Pads/Pad_{i}/PlacementPad")
        cube.CreateSizeAttr(0.02)
        cube.CreatePurposeAttr(UsdGeom.Tokens.guide)
        boxes.append({"type": "SdfPath", "value": str(box.GetPath())})
        pads.append({"type": "SdfPath", "value": str(pad.GetPath())})
    spot = UsdGeom.Xform.Define(stage, YIELD_SPOT)
    UsdGeom.XformCommonAPI(spot).SetTranslate((yield_x(HUMAN_START[0]), HUMAN_START[1], 0.0))
    data = {"schemaVersion": "2.0.0", "data": {"Boxes": boxes, "Pads": pads, "Yielding": "no"}}
    blackboard = stage.DefinePrim("/BehaviorTreeBlackboard", "BehaviorTreeBlackboard")
    blackboard.CreateAttribute("data", Sdf.ValueTypeNames.String, variability=Sdf.VariabilityUniform).Set(
        json.dumps(data)
    )
    stage.Save()
    return path


def setup_human() -> None:
    """Load the environment, bake its navmesh and spawn one behavior-tree human.

    Raises:
        RuntimeError: If config loading, stage opening, navmesh baking or character loading fails.
    """
    bt_path = f"{SETUP}/box_mover_bt.json"
    with open(bt_path, "w") as f:
        json.dump(behavior_tree(), f, indent=2)
    config = {
        "isaacsim.replicator.agent": {
            "version": "1.7.0",
            "seed": 1,
            "simulation_duration": 36000,
            "environment": {"base_stage_asset_path": ENV_USD, "prop_asset_paths": [create_props()]},
            "character": {
                "groups": {
                    "worker": {
                        "num": 1,
                        "behavior_tree": bt_path,
                        "spawn_positions": [HUMAN_START],
                        "spawn_orientations": [180.0],
                    }
                }
            },
        }
    }
    config_path = f"{SETUP}/ira_config.yaml"
    with open(config_path, "w") as f:
        yaml.safe_dump(config, f)
    if not IRA.load_config_file(config_path):
        raise RuntimeError(f"Failed to load IRA config {config_path}")
    config = IRA.get_config_file()
    opened, stage = stage_utils.open_stage(config.environment.base_stage_asset_path)
    if not opened:
        raise RuntimeError("Failed to open tutorial environment")
    stage.GetSessionLayer().subLayerPaths = config.environment.prop_asset_paths
    while stage_utils.is_stage_loading():
        simulation_app.update()
    # Keep this stage open: full IRA setup reopens it and discards the completed bake.
    if not navigation.acquire_interface().start_navmesh_baking_and_wait():
        raise RuntimeError("Navmesh baking failed")
    stage.SetTimeCodesPerSecond(30)
    stage.SetEndTimeCode(30 * config.simulation_duration)
    loader = CharacterLoader(config.character, Randomizer(config.seed), stage)
    if simulation_app.run_coroutine(loader.load()) != 1:
        raise RuntimeError("Failed to load the behavior-tree human")


def add_robot() -> None:
    """Add the DD100 asset at the start pose, with its ROS 2 graphs in NAMESPACE, and the scene clock graph."""
    stage_utils.add_reference_to_stage(ROBOT_USD, ROBOT_PRIM)
    XformPrim(ROBOT_PRIM, positions=[ROBOT_POSITION], orientations=[ROBOT_ORIENTATION], reset_xform_op_properties=True)
    set_isaac_namespace(ROBOT_PRIM, NAMESPACE)
    create_ros2_clock_graph(Ros2ClockGraphConfig(graph_path="/World/clock"))


def update_yield_spot(robot: UsdGeom.Xformable, human: str) -> Callable:
    """Return an update callback that keeps YIELD_SPOT where the human must stand when the robot comes near.

    The behavior tree has no node that checks the position of the human, so the script does this check.
    The spot is the position of the human, or the nearer side of the aisle when the human is in ROBOT_LANE.
    The spot does not move while the human yields.
    """
    stage = robot.GetPrim().GetStage()
    spot = stage.GetPrimAtPath(YIELD_SPOT).GetAttribute("xformOp:translate")
    yielding = False

    def on_update(_event: object) -> None:
        """Move YIELD_SPOT for the current robot and human positions."""
        nonlocal yielding
        agent = bh_core.acquire_interface().get_agent(human)
        if agent is None:
            return
        x, y, _ = agent.get_world_translation()
        r = robot.ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
        distance = math.hypot(r[0] - x, r[1] - y)
        if yielding:
            yielding = distance < RESUME_DISTANCE
            return
        yielding = distance < YIELD_DISTANCE
        # Write to the session layer. The edit target is weaker than the props layer that defines the spot.
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            spot.Set((yield_x(x), y, 0.0))

    return on_update


create_environment()
setup_human()

stage = stage_utils.get_current_stage()
add_robot()
human = next(p for p in Usd.PrimRange(stage.GetPrimAtPath("/World/Characters")) if p.IsA(UsdSkel.Root))
yield_spot_update = (
    omni.kit.app.get_app()
    .get_update_event_stream()
    .create_subscription_to_pop(
        update_yield_spot(UsdGeom.Xformable(stage.GetPrimAtPath(CHASSIS_LINK)), str(human.GetPath()))
    )
)

print(f"Map: {SETUP}/{MAP_NAME}.yaml")
print(
    "Nav2: ros2 launch isaacsim_clearpath_nav2 dd100_navigation.launch.xml "
    f"namespace:={NAMESPACE} map:={SETUP}/{MAP_NAME}.yaml "
    f"initial_pose_x:={ROBOT_POSITION[0]} initial_pose_y:={ROBOT_POSITION[1]} initial_pose_yaw:=1.5708"
)

app_utils.play()
frame = 0
while simulation_app.is_running():
    simulation_app.update()
    frame += 1
    if args.test and frame > 300:
        break

app_utils.stop()
simulation_app.close()
