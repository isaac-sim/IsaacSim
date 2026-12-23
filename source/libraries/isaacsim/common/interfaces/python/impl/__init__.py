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

"""Base types of the common simulation interfaces."""

# Load the exceptions package before the bindings: it registers the StatusError translator the bindings raise.
import isaacsim.common.exceptions  # noqa: F401  # isort: skip
from isaacsim.common.interfaces.bindings._bindings import (
    Cadence,
    IContext,
    IData,
    IExecutionEndpoint,
    IParticipant,
    ISimulation,
    ISimulationView,
    IViewParticipant,
    ParticipantActivation,
    Period,
    PrimPaths,
    Query,
    RationalRate,
    SimulationState,
    SimulationTiming,
    SimulationViewContext,
    TypedRead,
)

import abc  # isort: skip  # Keep after the bindings, which must follow the exceptions package.


class IPrim(abc.ABC):  # noqa: B024  # Implementations bind the operations; the interface only identifies them.
    """Prim authoring: definition, removal, schemas, variants, attributes, relationships and property metadata.

    Python binds each implementation with ``IContext`` as its base, so the operations, such as ``define_prim`` or
    ``apply_api``, are methods of each implementation. Implementations register themselves as virtual subclasses, so
    ``isinstance(context, IPrim)`` identifies the objects that support prim authoring.
    """


class IStage(abc.ABC):  # noqa: B024  # Implementations bind the operations; the interface only identifies them.
    """Scene lifecycle and configuration: creation, saving, references and parameters.

    Python binds each implementation with ``IContext`` as its base, so the operations, such as ``create``, ``save`` or
    ``set_parameter``, are methods of each implementation. Implementations register themselves as virtual
    subclasses, so ``isinstance(context, IStage)`` identifies them.
    """


IPrim.register(ISimulationView)


__all__ = [
    "Cadence",
    "IContext",
    "IData",
    "IExecutionEndpoint",
    "IParticipant",
    "IPrim",
    "ISimulation",
    "ISimulationView",
    "IStage",
    "IViewParticipant",
    "ParticipantActivation",
    "Period",
    "PrimPaths",
    "Query",
    "RationalRate",
    "SimulationState",
    "SimulationTiming",
    "SimulationViewContext",
    "TypedRead",
]
