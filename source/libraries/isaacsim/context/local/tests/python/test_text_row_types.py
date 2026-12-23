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

"""A finalized stage reads populated strings as dictionary ids; they hold only a declared ``string``."""

from collections.abc import Iterator

import pytest
from isaacsim.context.local import StatusCode, StatusError, make_local_context
from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation
from isaacsim_test import SIMULATION_STAGE_HEADER

_SCENE = SIMULATION_STAGE_HEADER + """
def Xform "US"
{
    string includedPurposes = "abc"
}
def Xform "US2"
{
    string includedPurposes = "def"
}
def RenderSettings "R"
{
}
def RenderSettings "R2"
{
}
def RenderSettings "RS"
{
    string includedPurposes = "abc"
}
"""


@pytest.mark.parametrize("paths", [["/US", "/R"], ["/R", "/US"], ["/RS", "/US"], ["/US", "/RS"]])
def test_string_ids_beside_a_declared_token_array_refuse(paths: list[str]) -> None:
    """A string id does not hold the token[] that RenderSettings declares, stored or as its fallback."""
    context = make_local_context()
    try:
        context.create_from_string(_SCENE)
        context.finalize()
        with pytest.raises(StatusError) as refused:
            context.read(paths, "includedPurposes")
        assert refused.value.code == StatusCode.INVALID_ARGUMENT
        assert dict(refused.value.details).get("incompatible_rows") is True
        # Prims of one declaration, or of none, pass.
        assert context.read(["/R", "/R2"], "includedPurposes") == [["default", "render"], ["default", "render"]]
        assert context.read(["/US", "/US2"], "includedPurposes").shape == (2, 1)
    finally:
        context.close()


def _idle(_view: object) -> Iterator[None]:
    """A participant that does nothing at each step."""
    while True:
        yield


def test_string_ids_beside_a_declared_token_array_refuse_at_a_published_time() -> None:
    """The published state's string ids hold no token[] either, and prims of no declaration pass."""
    context = make_local_context()
    try:
        context.create_from_string(_SCENE)
        context.finalize()
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("idle", PythonParticipant(_idle, rate=RationalRate(1000)), position=1)
            simulation.step(1_000_000)
            at = simulation.current_time
            with pytest.raises(StatusError) as refused:
                context.read(["/US", "/R"], "includedPurposes", at)
            assert dict(refused.value.details).get("incompatible_rows") is True
            assert context.read(["/US", "/US2"], "includedPurposes", at).shape == (2,)
            simulation.stop()
    finally:
        context.close()
