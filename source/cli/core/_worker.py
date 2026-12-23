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

"""Execute one example request file in this interpreter: ``python _worker.py REQUEST``.

The CLI directory loads as a private package without ``isaacsim_cli`` and without bytecode, so a checkout or a
saved workspace interpreter runs the worker by file path, also with ``python -I``.
"""

import importlib
import sys
from pathlib import Path
from types import ModuleType


def _main() -> int:
    """Decode the request file, then execute it with termination signals treated as interrupts."""
    if len(sys.argv) != 2:
        print("Usage: _worker.py REQUEST", file=sys.stderr)
        return 2
    directory = Path(__file__).resolve().parents[1]
    package = "_isaacsim_cli_" + directory.as_posix().encode().hex()
    sys.modules[package] = ModuleType(package)
    sys.modules[package].__path__ = [str(directory)]
    sys.dont_write_bytecode = True
    contract = importlib.import_module(".core.contract", package)
    request_path = Path(sys.argv[1])
    try:
        request = contract.read_request(request_path)
    except (OSError, ValueError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 2
    importlib.import_module(".core.process", package)._interrupt_on_termination()
    actions = importlib.import_module(".core.actions", package)
    status = actions.execute_request(request, worker_path=Path(__file__).resolve(), request_path=request_path)
    return 128 - status if status < 0 else status


if __name__ == "__main__":
    raise SystemExit(_main())
