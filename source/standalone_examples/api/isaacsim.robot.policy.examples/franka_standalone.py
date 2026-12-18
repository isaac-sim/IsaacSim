# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Run the Franka drawer-opening example with PhysX or Newton.

The scene uses the active policy's episode duration in simulation seconds.
At each episode boundary, the robot and cabinet return to their initial
states and the policy starts another attempt.
"""

import argparse
import traceback

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="Select simulation engine and device.")
parser.add_argument("--test", action="store_true", help="Verify that the drawer reopens after an automatic reset")
parser.add_argument("--device", type=str, choices=["cpu", "cuda"], default="cuda", help="Simulation device")
parser.add_argument("--engine", type=str, choices=["physx", "newton"], default="physx", help="Physics engine")

args, unknown = parser.parse_known_args()
extra_args = [f"--/exts/isaacsim.core.simulation_manager/default_engine={args.engine}"]
if args.engine == "newton":
    extra_args.extend(["--enable", "isaacsim.physics.newton", "--enable", "isaacsim.physics.newton.tensors"])
simulation_app = SimulationApp({"headless": False, "extra_args": extra_args})

import isaacsim.core.experimental.utils.app as app_utils
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot.policy.examples.interactive.franka import FrankaExample


def _verify_episode_reset(sample: FrankaExample, app: SimulationApp) -> None:
    """Check that the drawer opens before and after the first automatic reset."""
    drawer = sample.cabinet.get_dof_indices("drawer_top_joint")
    end_time = SimulationManager.get_simulation_time() + 2.0 * sample._episode_length_s
    previous_elapsed = sample._time_elapsed
    openings = [0.0, 0.0]
    attempt = 0

    while app.is_running() and SimulationManager.get_simulation_time() < end_time:
        app.update()
        if sample._policy_failed:
            raise RuntimeError("The Franka policy failed before completing the reset check.")
        if sample._time_elapsed < previous_elapsed:
            attempt += 1
            if attempt == len(openings):
                break
        previous_elapsed = sample._time_elapsed

        position = float(sample.cabinet.get_dof_positions(dof_indices=drawer).numpy()[0][0])
        openings[attempt] = max(openings[attempt], position)
        if min(openings) > 0.30:
            print(f"Drawer opened to {openings[0]:.3f} m before reset and {openings[1]:.3f} m after reset.")
            return

    raise RuntimeError(f"The drawer did not open past 0.30 m before and after reset; got {openings}.")


print(f"Using engine: {args.engine}")
print(f"Using device: {args.device}")

sample = FrankaExample()
sample.set_world_settings(device=args.device)
exit_code = 0
try:
    simulation_app.run_coroutine(sample.load_world_async())
    if args.test:
        _verify_episode_reset(sample, simulation_app)
    else:
        while simulation_app.is_running():
            simulation_app.update()
except (Exception, KeyboardInterrupt):
    exit_code = 1
    traceback.print_exc()
finally:
    app_utils.stop()
    sample.physics_cleanup()
    simulation_app.close(exit_code=exit_code)

if exit_code:
    raise SystemExit(exit_code)
