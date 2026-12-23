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

"""Tests for the Python types of the sensor models and the provider that a sensor library creates.

The concrete models, and how a participant takes a provider, are tested with a sensor library that creates them,
such as ``isaacsim.sensors.physics.sensor``.
"""

import pytest
from isaacsim.sensors.interfaces import SensorModel, SensorProvider


def test_a_provider_comes_from_a_sensor_library():
    with pytest.raises(TypeError):
        SensorProvider()


def test_a_sensor_model_comes_from_a_sensor_library():
    with pytest.raises(TypeError):
        SensorModel()
