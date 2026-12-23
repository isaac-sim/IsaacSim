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

"""Test the imported-robot simulation."""

from __future__ import annotations

import tempfile

import main as example

_TOLERANCE_RAD = 0.02


def main() -> None:
    """Verify both joints settle at their position targets.

    Raises:
        RuntimeError: The joints do not reach their targets.
    """
    with tempfile.TemporaryDirectory(prefix="simulate_robot_test_") as work_dir:
        positions = example.main(work_dir)
    errors = {name: abs(position - example._JOINT_TARGETS[name]) for name, position in positions.items()}
    if set(errors) != set(example._JOINT_TARGETS) or max(errors.values()) > _TOLERANCE_RAD:
        raise RuntimeError(f"Joints did not reach their targets: {positions}")
    print("Imported robot simulation test passed.")


if __name__ == "__main__":
    main()
