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

"""Python API of the measurement models over Warp arrays.

The models take arrays on the CPU or CUDA. ``ImuModel`` returns its arrays on the device of its inputs. The contact model
builds its results on the CPU, whatever the device of the records: ``ContactModel.contacts_tensor`` and
``ContactModel.select`` with a radius return CPU arrays.
"""

from isaacsim.sensors.models.bindings._bindings import ContactChannel as ContactChannel
from isaacsim.sensors.models.bindings._bindings import ContactModel as ContactModel
from isaacsim.sensors.models.bindings._bindings import ContactReading as ContactReading
from isaacsim.sensors.models.bindings._bindings import ContactRecords as ContactRecords
from isaacsim.sensors.models.bindings._bindings import ContactThreshold as ContactThreshold
from isaacsim.sensors.models.bindings._bindings import ImuModel as ImuModel
from isaacsim.sensors.models.bindings._bindings import ImuSample as ImuSample
from isaacsim.sensors.models.bindings._bindings import JointStateSample as JointStateSample
from isaacsim.sensors.models.bindings._bindings import is_valid_threshold as is_valid_threshold

__all__ = [
    "ContactChannel",
    "ContactModel",
    "ContactReading",
    "ContactRecords",
    "ContactThreshold",
    "ImuModel",
    "ImuSample",
    "JointStateSample",
    "is_valid_threshold",
]
