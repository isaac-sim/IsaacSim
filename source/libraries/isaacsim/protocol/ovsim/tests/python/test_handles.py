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

"""Use the OV Sim backend handles from Python."""

from __future__ import annotations

import sys

import pytest
from isaacsim.protocol.ovsim import IWorldStateConnection, IWorldStateListener
from isaacsim_test import find_mapped_grpc_libraries


@pytest.mark.parametrize("handle", [IWorldStateConnection, IWorldStateListener])
def test_handles_are_made_only_by_a_transport(handle: type) -> None:
    """A handle has no constructor of its own."""
    with pytest.raises(TypeError):
        handle()


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="reads the process's memory map")
def test_importing_the_protocol_maps_no_grpc_library() -> None:
    """The protocol depends on Protobuf only, so importing it maps no gRPC library and no library of the transport."""
    assert find_mapped_grpc_libraries("isaacsim.protocol.ovsim") == []
