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

"""Test the public API of the controllers extension."""

from __future__ import annotations

import omni.kit.test

_FROZEN_PUBLIC_API = [
    "AckermannController",
    "DifferentialDriveController",
    "HolonomicController",
    "DifferentialIKController",
    "JointImpedanceController",
    "OperationalSpaceController",
]


class TestPublicApi(omni.kit.test.AsyncTestCase):

    def test_public_import_path_and_frozen_all(self) -> None:
        """Verify the public import path and frozen API names."""
        import isaacsim.robot_motion.controllers as controllers

        self.assertEqual(set(controllers.__all__), set(_FROZEN_PUBLIC_API))
        for symbol in _FROZEN_PUBLIC_API:
            self.assertTrue(hasattr(controllers, symbol), f"missing public symbol: {symbol}")
