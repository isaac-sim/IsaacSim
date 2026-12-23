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

"""``read_typed`` of a ``UsdContext`` names the stored type and refuses a text mix."""

from __future__ import annotations

from collections.abc import Iterator

import numpy as np
import pytest
from isaacsim.common.interfaces import TypedRead
from isaacsim.context.usd import (
    Backend,
    StatusCode,
    StatusError,
    UsdContext,
    make_usd_context,
)
from isaacsim_test import SIMULATION_STAGE_HEADER

_SCENE = SIMULATION_STAGE_HEADER + """
def Xform "T1"
{
    custom token label = "a"
    custom asset file = @a.usd@
    custom token[] tags = ["x", "y"]
    custom token[] none = []
    custom float3 v = (1, 2, 3)
    custom float[] f = [1, 2]
}
def Xform "T2"
{
    custom token label = "b"
}
def Xform "S"
{
    custom string label = "c"
}
def Xform "X"
{
    custom token sourceName = "t"
}
def RenderVar "Var"
{
}
def Xform "R1" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{
    string isaac:description = "one"
    string isaac:version = "1"
    string[] isaac:changelog = ["a", "bb"]
    custom string note = "c"
}
def Xform "R2" (
    prepend apiSchemas = ["IsaacRobotAPI"]
)
{
    string isaac:description = "two"
    string isaac:version = "2"
    string[] isaac:changelog = []
}
"""


@pytest.fixture(params=[Backend.OPENUSD, Backend.OVSTAGE], ids=["openusd", "ovstage"])
def stage(request: pytest.FixtureRequest) -> Iterator[UsdContext]:
    """A stage over the scene on each backend."""
    context = make_usd_context(request.param)
    context.create_from_string(_SCENE)
    try:
        yield context
    finally:
        context.close()


def _same(typed: TypedRead, plain: object) -> None:
    """The typed read's values are what ``read()`` returns."""
    if isinstance(plain, list):
        assert typed.values == plain
    else:
        np.testing.assert_array_equal(typed.values.numpy(), plain.numpy())


@pytest.mark.parametrize(
    "paths, attribute, type_name",
    [
        (["/T1"], "label", "token"),
        (["/T1", "/T2"], "label", "token"),
        (["/T1"], "file", "asset"),
        (["/T1"], "tags", "token_array"),
        (["/T1"], "none", "token_array"),
        (["/T1"], "v", None),
        (["/T1"], "f", None),
    ],
)
def test_a_typed_read_names_the_stored_type(
    stage: UsdContext, paths: list[str], attribute: str, type_name: str
) -> None:
    """Text names its stored type, for one prim or several of one type; numbers name none on this source."""
    typed = stage.read_typed(paths, attribute)
    assert typed.type_name == type_name
    assert typed.timestamps is None
    _same(typed, stage.read(paths, attribute))


@pytest.mark.parametrize("paths", [["/T1", "/S"], ["/S", "/T1"]])
def test_a_typed_read_refuses_a_token_beside_a_string(stage: UsdContext, paths: list[str]) -> None:
    """The binding's one-type scope reaches the stage's read: a genuine text mix raises, and plain read() succeeds."""
    plain = stage.read(paths, "label")
    assert sorted(plain) == ["a", "c"]
    if stage.backend == Backend.OVSTAGE:
        # OVStage stores a populated string as a token and names it so (a known issue of OVStage strings): no mix.
        assert stage.read_typed(["/S"], "label").type_name == "token"
        assert stage.read_typed(paths, "label").type_name == "token"
        return
    assert stage.read_typed(["/S"], "label").type_name == "string"
    with pytest.raises(StatusError) as refused:
        stage.read_typed(paths, "label")
    assert refused.value.code == StatusCode.INVALID_ARGUMENT
    assert dict(refused.value.details) == {
        "attribute": "label",
        "incompatible_rows": True,
    }
    assert "token on /T1" in str(refused.value)
    assert "string on /S" in str(refused.value)


def test_typed_metadata_and_timestamps_fail_or_name_as_the_plain_reads_do(
    stage: UsdContext,
) -> None:
    """``upAxis`` names ``token`` where the stage reads it; publication times fail as ``read_with_timestamps()`` does."""
    if stage.backend == Backend.OVSTAGE:
        assert stage.read_typed("/", "usd-metadata:upAxis").type_name == "token"
    else:
        with pytest.raises(StatusError):
            stage.read("/", "usd-metadata:upAxis")
    with pytest.raises(StatusError) as plain:
        stage.read_with_timestamps("/T1", "label")
    with pytest.raises(StatusError) as typed:
        stage.read_typed("/T1", "label", timestamps=True)
    assert typed.value.code == plain.value.code == StatusCode.NOT_SUPPORTED


def test_openusd_counts_a_schema_fallback_as_its_declared_type(stage: UsdContext) -> None:
    """On OpenUSD, a token beside RenderVar's unauthored string is a text mix; OVStage reads the fallback as absent."""
    paths = ["/X", "/Var"]
    if stage.backend == Backend.OVSTAGE:
        for read in (stage.read, stage.read_typed):
            with pytest.raises(StatusError):
                read(paths, "sourceName")
        return
    assert stage.read(paths, "sourceName") == ["t", ""]
    with pytest.raises(StatusError) as refused:
        stage.read_typed(paths, "sourceName")
    assert dict(refused.value.details) == {"attribute": "sourceName", "incompatible_rows": True}


@pytest.mark.parametrize(
    "paths, attribute, type_name, text",
    [
        (["/R1", "/R2"], "isaac:description", "string", ["one", "two"]),
        (["/R1", "/R2"], "isaac:changelog", "string_array", [["a", "bb"], []]),
    ],
)
def test_declared_string_names_read_as_text(
    stage: UsdContext, paths: list[str], attribute: str, type_name: str, text: list
) -> None:
    """The string names Isaac's schemas declare read as text named ``string`` on both backends."""
    typed = stage.read_typed(paths, attribute)
    assert (typed.type_name, typed.values) == (type_name, text)
    assert stage.read(paths, attribute) == text
    # An undeclared populated string keeps OVStage's dictionary ids.
    note = stage.read(["/R1"], "note")
    assert note == ["c"] if stage.backend == Backend.OPENUSD else note.numpy().dtype == np.uint64


def test_one_id_written_to_two_declared_strings_broadcasts_as_stored() -> None:
    """A write lays values out by the stored ``uint64`` layout: one id fills every prim, as on develop."""
    context = make_usd_context(Backend.OVSTAGE)
    context.create_from_string(_SCENE)
    try:
        # The id of the text "c", which the undeclared string `note` stores.
        identifier = context.read(["/R1"], "note").numpy().ravel()
        context.write(["/R1", "/R2"], "isaac:version", identifier.reshape(1))
        assert context.read(["/R1", "/R2"], "isaac:version") == ["c", "c"]
    finally:
        context.close()
