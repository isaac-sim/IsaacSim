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

"""Run the Script Editor scene-interaction example in a standalone application."""

import runpy
import time
from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

try:
    script_path = Path(__file__).with_name("run_scene_interaction.py")
    namespace = runpy.run_path(str(script_path))
    simulation_app.run_coroutine(namespace["main"]())

    # Keep the results visible for two seconds while the window remains responsive.
    print("\nClosing in two seconds...")
    close_time = time.monotonic() + 2.0
    while simulation_app.is_running() and time.monotonic() < close_time:
        simulation_app.update()
finally:
    simulation_app.close()
