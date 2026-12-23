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

"""Run the viewer's pytest suite; the ``suites`` test of ``isaacsim.toml`` calls this.

python host/run_suites.py [PYTEST_ARGUMENT ...]
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

HOST = Path(__file__).resolve().parent
SUITES = (HOST / "tests",)

#: Printed when every suite passed; the examples runner's ``test`` action matches on it.
SUITES_PASSED = "SIM_VIEWER_SUITES_PASSED"


def main(argv: list[str]) -> int:
    """Run the suites without writing bytecode or a cache into the source tree.

    Args:
        argv: Extra pytest arguments.

    Returns:
        The pytest exit status.
    """
    command = [sys.executable, "-B", "-m", "pytest", "-q", "-p", "no:cacheprovider", *map(str, SUITES), *argv]
    status = subprocess.run(command, env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"}, check=False).returncode
    if status == 0:
        print(SUITES_PASSED, flush=True)
    return status


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
