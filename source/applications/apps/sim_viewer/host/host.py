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

"""Entry point of the Isaac Sim Viewer host.

    ./isaacsim-cli.sh run applications.sim_viewer -- --ui-backend web

Opens a USD scene in an OVStage simulation with a Viewport participant and serves the viewer's HTTP protocol to the
Electron client (``--ui-backend native``) or to a browser (``--ui-backend web``).
"""

from __future__ import annotations

import importlib
import sys

from sim_viewer.cli import parse_arguments
from sim_viewer.desktop import launch_desktop


def main(argv: list[str]) -> int:
    """Run the host.

    Args:
        argv: Arguments without the program name.

    Returns:
        Process exit status.
    """
    arguments = parse_arguments(argv)
    if not (arguments.serve or arguments.self_test):
        print("Pick a mode: --serve or --self-test.", file=sys.stderr)
        return 1
    if arguments.ui_backend == "native" and not arguments.self_test:
        return launch_desktop(arguments, argv)
    runtime = importlib.import_module("sim_viewer.runtime_entry")
    return runtime.run_self_test(arguments) if arguments.self_test else runtime.serve(arguments)


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv[1:]))
    except KeyboardInterrupt:
        # Ctrl+C before serve() handles it, reported as serve() would: 130 is 128 + SIGINT. The handler uses only
        # `sys`, which the examples runner's interrupt-handler test requires.
        sys.exit(130)
