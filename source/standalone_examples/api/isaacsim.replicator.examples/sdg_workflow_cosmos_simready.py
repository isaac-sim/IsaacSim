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

"""Drop SimReady assets into a bin and capture the result with CosmosWriter.

Requires an Isaac 6.3 asset root. Set ISAACSIM_ASSET_ROOT before starting Isaac Sim;
see the SimReady catalog section in the Accessing assets guide.
"""

import argparse
import os
import random
from itertools import cycle

from isaacsim import SimulationApp

simulation_app = SimulationApp(launch_config={"headless": False})

import carb
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.physics as physics_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.replicator.core as rep
from isaacsim.storage.native import get_assets_root_path
from pxr import Usd, UsdPhysics

NUM_ASSETS = 10
SEED = 42
NUM_SIMULATION_FRAMES = 60
DROP_HEIGHT = 0.1  # First spawn height above the bin origin (m)
DROP_HEIGHT_STEP = 0.02  # Vertical spacing between consecutive drops (m)
DROP_XY_JITTER = 0.2  # Random XY offset per asset (m)

parser = argparse.ArgumentParser()
parser.add_argument("--num-frames", type=int, default=NUM_SIMULATION_FRAMES, help="Number of frames to capture.")
args, _ = parser.parse_known_args()

BIN_URL = (
    "/Isaac/SimReady/Industrial/Warehouse/Containers/Sm_Box_Cardboard_Open_A02_01/2026.10.09/"
    "sm_box_cardboard_open_a02_01.usd"
)
ASSET_URLS = [
    (
        "/Isaac/SimReady/Industrial/Tools/Power_Tools/HandTool_Socket_5_8in_A01/2026.10.09/"
        "sm_handTool_socket_5_8in_a01_01.usd"
    ),
    (
        "/Isaac/SimReady/Industrial/Tools/Power_Tools/HandTool_Socket_1_2in_B01/2026.10.09/"
        "sm_handTool_socket_1_2in_b01_01.usd"
    ),
    (
        "/Isaac/SimReady/Industrial/Tools/Power_Tools/HandTool_Socket_13_16in_A01/2026.10.09/"
        "sm_handTool_socket_13_16in_a01_01.usd"
    ),
    (
        "/Isaac/SimReady/Industrial/Tools/Power_Tools/HandTool_Socket_7_16in_B01/2026.10.09/"
        "sm_handTool_socket_7_16in_b01_01.usd"
    ),
]


def run_example(num_frames: int) -> None:
    """Author the bin scene, simulate the asset drop, and write Cosmos frames.

    Args:
        num_frames: Number of simulation frames to capture.
    """
    stage_utils.create_new_stage()
    assets_root_path = get_assets_root_path()
    if assets_root_path is None:
        carb.log_error("[SDG] Could not resolve assets root path; aborting.")
        return

    # CosmosWriter requires script nodes, and frames are captured with an orchestrator step.
    carb.settings.get_settings().set_bool("/app/omni.graph.scriptnode/opt_in", True)
    carb.settings.get_settings().set("rtx/post/dlss/execMode", 2)
    rep.orchestrator.set_capture_on_play(False)

    rng = random.Random(SEED)
    rep.functional.create.xform(name="World")
    rep.functional.create.dome_light(intensity=500, parent="/World", name="DomeLight")
    camera = rep.functional.create.camera(position=(0, -1, 1), look_at=(0, 0, 0), parent="/World", name="Camera")

    floor = rep.functional.create.cube(parent="/World", name="Floor", position=(0, 0, -0.5), scale=(5, 5, 1))
    rep.functional.physics.apply_collider(floor)

    rep.functional.create.reference(usd_path=assets_root_path + BIN_URL, parent="/World", name="Bin")
    asset_prims = []
    for i, asset_url in zip(range(NUM_ASSETS), cycle(ASSET_URLS)):
        asset_prims.append(
            rep.functional.create.reference(
                usd_path=assets_root_path + asset_url,
                parent="/World",
                name=f"Asset_{i}",
                position=(
                    rng.uniform(-DROP_XY_JITTER, DROP_XY_JITTER),
                    rng.uniform(-DROP_XY_JITTER, DROP_XY_JITTER),
                    DROP_HEIGHT + i * DROP_HEIGHT_STEP,
                ),
                rotation=(rng.uniform(0, 60), rng.uniform(0, 60), rng.uniform(0, 360)),
            )
        )
    print(f"[SDG] Added the bin and {len(asset_prims)} assets")
    app_utils.update_app()
    # Clear `instanceable` so the collision properties can be changed.
    for root in asset_prims:
        for prim in list(Usd.PrimRange(root)):
            if prim.IsInstance():
                prim.SetInstanceable(False)
    app_utils.update_app()
    # Simplify collision to avoid tunneling when the assets drop into the box.
    collision_count = 0
    for root in asset_prims:
        for prim in Usd.PrimRange(root):
            if prim.HasAPI(UsdPhysics.MeshCollisionAPI):
                physics_utils.apply_collision(prim, approximation="convexHull")
                collision_count += 1
    print(f"[SDG] Simplified {collision_count} collision meshes to convexHull")

    render_product = rep.create.render_product(camera, (640, 480))
    # Keep the render product disabled until capture.
    render_product.hydra_texture.set_updates_enabled(False)
    output_dir = os.path.join(os.getcwd(), "_out_cosmos_simready")
    backend = rep.backends.get("DiskBackend")
    backend.initialize(output_dir=output_dir)
    cosmos_writer = rep.WriterRegistry.get("CosmosWriter")
    cosmos_writer.initialize(backend=backend)
    cosmos_writer.attach(render_product)
    print(f"[SDG] Initialized CosmosWriter: {output_dir}")

    # Simulate the drop and write each frame.
    print(f"[SDG] Capturing {num_frames} frames")
    render_product.hydra_texture.set_updates_enabled(True)
    app_utils.play()
    for _ in range(num_frames):
        app_utils.update_app()
        rep.orchestrator.step(delta_time=0.0, pause_timeline=False, rt_subframes=8)
    app_utils.pause()
    render_product.hydra_texture.set_updates_enabled(False)
    rep.orchestrator.wait_until_complete()
    print(f"[SDG] Finished writing {cosmos_writer.num_written} frames")
    cosmos_writer.detach()
    render_product.destroy()


run_example(args.num_frames)

# <start-sdg-workflow-cosmos-simready-test>
test_parser = argparse.ArgumentParser()
test_parser.add_argument(
    "--test",
    action="store_true",
    help="Validate captured output files against expected counts and exit.",
)
test_args, _ = test_parser.parse_known_args()

if test_args.test:
    import sys

    from isaacsim.core.utils.extensions import enable_extension

    enable_extension("isaacsim.test.utils")
    from isaacsim.test.utils.file_validation import get_folder_file_summary, validate_folder_contents

    # One PNG per modality per frame, plus one MP4 per modality.
    cosmos_modalities = ("rgb", "depth", "segmentation", "shaded_seg", "edges")
    expected_counts = {"png": args.num_frames * len(cosmos_modalities), "mp4": len(cosmos_modalities)}
    out_dir = os.path.join(os.getcwd(), "_out_cosmos_simready")
    ok = validate_folder_contents(
        path=out_dir,
        recursive=True,
        expected_counts=expected_counts,
        fail_on_empty_files=True,
    )
    if not ok:
        summary = get_folder_file_summary(out_dir, recursive=True)
        print(f"[SDG][Test][FAIL] Output validation failed for {out_dir}: expected {expected_counts}, found {summary}")
        sys.exit(1)
    print(f"[SDG][Test][PASS] Output validation succeeded for {out_dir}")
# <end-sdg-workflow-cosmos-simready-test>

simulation_app.close()
