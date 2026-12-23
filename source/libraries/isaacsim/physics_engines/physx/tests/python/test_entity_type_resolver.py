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

"""Validate entity-type resolution on a running OvPhysX simulation."""

from __future__ import annotations

import os
import sys

_TENSORS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TENSORS_DIR not in sys.path:
    sys.path.append(_TENSORS_DIR)

from _legacy_runner import cpu_device, run_scenario  # noqa: E402
from common.entity_type_resolver import EntityTypeResolverCommon  # noqa: E402


class TestEntityTypeResolver:
    """Validate that the physics manager classifies paths on the attached stage."""

    def test_entity_type_resolver_ovphysx_cc(self) -> None:
        """Check rigid-body and rigid-contact classification with CPU simulation and CPU tensors."""
        run_scenario(self, EntityTypeResolverCommon, "physx", cpu_device())
