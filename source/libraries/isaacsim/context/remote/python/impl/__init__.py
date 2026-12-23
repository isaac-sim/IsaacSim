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

"""Join, from another process, a simulation that a simulation server serves.

A process joins with the simulation context ``RemoteContext``, or steps one participant through its execution endpoint
``RemoteExecutionEndpoint``. Both call the host over a connection of a transport, such as a ``GrpcConnection`` of
``isaacsim.transport.grpc``.
"""

from __future__ import annotations

from isaacsim.common.exceptions import StatusCode, StatusError  # isort: skip
from isaacsim.common.interfaces import IPrim as _IPrim, IStage as _IStage  # isort: skip
import isaacsim.context.local  # noqa: F401  # isort: skip
import isaacsim.simulation  # noqa: F401  # isort: skip
from isaacsim.context.remote.bindings._bindings import (  # isort: skip
    RemoteContext,
    RemoteExecutionEndpoint,
    RemoteExecutionEndpointConfig,
    make_remote_context,
)

_IPrim.register(RemoteContext)
_IStage.register(RemoteContext)

__all__ = [
    "RemoteContext",
    "RemoteExecutionEndpoint",
    "RemoteExecutionEndpointConfig",
    "StatusCode",
    "StatusError",
    "make_remote_context",
]
