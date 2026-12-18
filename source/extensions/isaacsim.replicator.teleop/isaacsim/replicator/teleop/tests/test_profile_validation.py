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


"""Profile validation accepts script-built numeric types and still rejects wrong ones."""

from __future__ import annotations

import numpy as np
import omni.kit.test
import yaml
from isaacsim.replicator.teleop.profile_validation import validate_teleop_profile
from isaacsim.replicator.teleop.teleop_profiles import TeleopProfile


class TestProfileValidation(omni.kit.test.AsyncTestCase):
    """Check scalar type handling for profiles assembled in code."""

    def _errors(self, profile: TeleopProfile) -> list[str]:
        return [issue.code for issue in validate_teleop_profile(profile) if issue.severity == "error"]

    def test_numpy_scalars_are_valid_floats_and_serialize(self) -> None:
        """A numpy float from a calculation neither fails validation nor breaks YAML export."""
        profile = TeleopProfile()
        profile.session.anchor_x = np.float64(1.5)
        profile.session.anchor_y = np.float32(0.25)
        profile.session.anchor_z = np.int64(2)
        self.assertEqual(self._errors(profile), [])
        dumped = yaml.safe_dump(profile.to_dict())
        self.assertEqual(yaml.safe_load(dumped)["session"]["anchor_x"], 1.5)

    def test_booleans_and_strings_are_still_not_floats(self) -> None:
        """Bool is an int subclass but never a valid number here."""
        for value in (True, np.bool_(True), "1.0"):
            with self.subTest(value=repr(value)):
                profile = TeleopProfile()
                profile.session.anchor_x = value
                self.assertIn("invalid_type", self._errors(profile))

    def test_nonfinite_numpy_scalar_is_rejected(self) -> None:
        """Nonfinite values stay invalid regardless of container type."""
        profile = TeleopProfile()
        profile.session.anchor_x = np.float64("nan")
        self.assertIn("nonfinite_value", self._errors(profile))
