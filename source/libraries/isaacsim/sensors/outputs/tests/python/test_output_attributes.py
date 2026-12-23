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

"""Tests for the names of the output attributes, and for what the package exports and loads."""

import subprocess
import sys

import isaacsim.sensors.outputs as outputs
from isaacsim.sensors.outputs.bindings._bindings import (
    FRAME_END_TIME_ATTRIBUTE,
    FRAME_ID_ATTRIBUTE,
    FRAME_SCHEMA_VERSION_ATTRIBUTE,
    FRAME_START_TIME_ATTRIBUTE,
    FRAME_VALID_ATTRIBUTE,
    MISSING_DIMENSION,
    OUTPUT_SCHEMA_VERSION,
    SHAPE_SUFFIX,
    VALUE_SUFFIX,
    output_attribute,
)


def test_common_frame_attributes_are_under_sensor_frame():
    assert FRAME_SCHEMA_VERSION_ATTRIBUTE == "sensor:frame:schemaVersion"
    assert FRAME_VALID_ATTRIBUTE == "sensor:frame:valid"
    assert FRAME_ID_ATTRIBUTE == "sensor:frame:frameId"
    assert FRAME_START_TIME_ATTRIBUTE == "sensor:frame:frameStartTime"
    assert FRAME_END_TIME_ATTRIBUTE == "sensor:frame:frameEndTime"
    assert OUTPUT_SCHEMA_VERSION == 1
    assert MISSING_DIMENSION == -1


def test_field_attributes_are_qualified_by_the_aov():
    assert output_attribute("imu", "SpecificForce", VALUE_SUFFIX) == "sensor:output:imu:SpecificForce:value"
    assert output_attribute("imu", "SpecificForce", SHAPE_SUFFIX) == "sensor:output:imu:SpecificForce:shape"
    # A simple output has no field component.
    assert output_attribute("SpecificForce", "", VALUE_SUFFIX) == "sensor:output:SpecificForce:value"


def test_reading_frames_loads_no_ovstage():
    # A fresh interpreter, so modules other tests loaded do not count.
    script = (
        "import sys\n"
        "import isaacsim.sensors.outputs\n"
        "loaded = sorted(name for name in sys.modules if name.startswith('isaacsim.usd'))\n"
        "assert not loaded, loaded\n"
    )
    subprocess.run([sys.executable, "-c", script], check=True)


def test_the_package_exports_the_reader_alone():
    # The attribute names, suffixes and encoding are the writer's; readers name RenderVars and fields.
    assert sorted(outputs.__all__) == [
        "OutputField",
        "OutputFieldStatus",
        "OutputFrame",
        "OutputFrameStatus",
        "OutputFrames",
        "OutputSelection",
        "SIMPLE_FIELD",
        "read_output_frames",
    ]
    for name in ("FRAME_VALID_ATTRIBUTE", "VALUE_SUFFIX", "output_attribute"):
        assert not hasattr(outputs, name), name
