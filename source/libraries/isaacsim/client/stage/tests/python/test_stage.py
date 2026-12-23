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

"""Test the Python bindings of the stage view.

The native tests (tests/cpp/Stage.cpp) cover the stage operations and their error codes; these tests cover the
binding: accepted contexts, argument names and conversion, ``None`` results, and error translation.
"""

from typing import Any

import hypothesis
import hypothesis.strategies as st
import isaacsim_test
import pytest
from isaacsim.client.stage import Stage
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import IContext
from isaacsim.context.usd import Backend, make_usd_context

from .fixtures import context  # noqa: F401 - imported so pytest can discover the fixture


def _create_stage() -> Stage:
    context = make_usd_context(Backend.OPENUSD)
    context.create()
    return Stage(context)


def test_context(capsys: Any, context: Any) -> None:
    """Test that the view requires and retains a simulation data context.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    assert Stage(context).get_context() is context
    with pytest.raises(TypeError):
        Stage(None)
    with pytest.raises(TypeError):
        Stage(object())
    with pytest.raises(TypeError):
        Stage(context, "openusd")


def test_stage_accepts_a_simulation_view() -> None:
    """A simulation view is a context, so client wrappers accept it."""
    from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    try:
        with make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("viewer", position=1)
            view = simulation.bind_view(SimulationViewContext("viewer", rate=RationalRate(30)))
            assert isinstance(view, IContext)
            assert Stage(view).get_context() is view
    finally:
        stage.close()


def test_stage_refuses_a_simulation() -> None:
    """A simulation handles the lifecycle only and is no context, so the stage view refuses it."""
    from isaacsim.simulation import make_simulation

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    try:
        with make_simulation(stage.stage_id) as simulation:
            assert not isinstance(simulation, IContext)
            with pytest.raises(TypeError):
                Stage(simulation)
    finally:
        stage.close()


def test_close_stage(capsys: Any) -> None:
    """Test that closing returns None, and that closing again raises StatusError.

    Args:
        capsys: Pytest output-capture fixture.
    """
    stage = _create_stage()
    assert stage.close_stage() is None
    assert stage.get_context().stage_id == -1
    with pytest.raises(StatusError) as error:
        stage.close_stage()
    assert error.value.code == StatusCode.PRECONDITION_FAILED


def test_save_and_export(capsys: Any, tmp_path: Any) -> None:
    """Test saving to a file and exporting to a string.

    Args:
        capsys: Pytest output-capture fixture.
        tmp_path: Temporary directory supplied by pytest.
    """
    output_path = tmp_path / "saved.usda"
    stage = _create_stage()
    stage.define_prim("/World/Cube", "Cube")
    assert stage.save_stage(str(output_path)) is None
    assert output_path.exists()
    # saving to a non-USD file raises
    with pytest.raises(StatusError) as error:
        stage.save_stage(str(tmp_path / "saved.txt"))
    assert error.value.code == StatusCode.INVALID_ARGUMENT
    assert 'def Cube "Cube"' in stage.export_stage_to_string()
    stage.close_stage()

    # saving or exporting a closed stage raises
    with pytest.raises(StatusError) as error:
        stage.save_stage(str(output_path))
    assert error.value.code == StatusCode.PRECONDITION_FAILED
    with pytest.raises(StatusError):
        stage.export_stage_to_string()


def test_add_reference(capsys: Any, context: Any) -> None:
    """Test the keyword-only arguments of add_reference and the conversion of the variant selection.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    usd_path = isaacsim_test.resolve_resource_path("variant.usda")
    view = Stage(context)
    variants = {"color": "blue", "radius": "large"}
    assert view.add_reference(usd_path, "/World/Reference", type_name="Sphere", variants=variants) is None
    assert context.read("/World/Reference", "usd-prim-type")[0] == "Sphere"
    assert context.get_variant_selection("/World/Reference")[0] == variants
    with pytest.raises(TypeError):
        view.add_reference(usd_path, "/World/Other", "Xform")
    with pytest.raises(TypeError):
        view.add_reference(usd_path, "/World/Other", variants={"color": 0})
    # an unknown variant selection raises and leaves the reference added
    with pytest.raises(StatusError) as error:
        view.add_reference(usd_path, "/World/Variant", variants={"color": "green"})
    assert error.value.code == StatusCode.INVALID_ARGUMENT
    assert context.read("/World/Variant", "usd-prim-type")[0] == "Xform"


def test_prim_edits(capsys: Any, context: Any) -> None:
    """Test the argument names of the prim edits and their None results.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    view = Stage(context)
    assert view.define_prim("/World/A") is None
    assert view.define_prim(path="/World/B", type_name="Cube") is None
    assert view.move_prim(path="/World/A", destination_path="/World/C") is None
    assert view.remove_prim(path="/World/C") is None
    # /World is the typeless ancestor that define_prim created
    assert view.generate_string_representation(mode="list") == "/World ()\n/World/B (Cube)"
    with pytest.raises(StatusError) as error:
        view.remove_prim("/World/Missing")
    assert error.value.code == StatusCode.NOT_FOUND


def test_up_axis(capsys: Any, context: Any) -> None:
    """Test the up-axis round-trip, and that an axis other than Z raises StatusError.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    view = Stage(context)
    assert view.set_up_axis(up_axis="Z") is None
    assert view.get_up_axis() == "Z"
    # Simulation stages are Z-up.
    for axis in ("Y", "X"):
        with pytest.raises(StatusError) as error:
            view.set_up_axis(axis)
        assert error.value.code == StatusCode.INVALID_ARGUMENT
    assert view.get_up_axis() == "Z"

    # The getter reports the axis of a stage in another convention, which the OpenUSD context opens for authoring.
    other = make_usd_context(Backend.OPENUSD)
    other.create_from_string('#usda 1.0\n(upAxis = "Y")\n')
    try:
        assert Stage(other).get_up_axis() == "Y"
    finally:
        other.close()


def test_units(capsys: Any, context: Any) -> None:
    """Test that units round-trip as Python floats, and that units other than meters and kilograms raise StatusError.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    view = Stage(context)
    view.set_units(meters_per_unit=1.0, kilograms_per_unit=1.0)
    assert view.get_units() == (1.0, 1.0)
    # Values within 1e-6 of 1 are accepted; the OpenUSD context stores them in single precision.
    view.set_units(meters_per_unit=1.0000005, kilograms_per_unit=0.9999995)
    assert view.get_units() == pytest.approx((1.0, 1.0), rel=1e-6)
    view.set_units()
    for units in ({"meters_per_unit": 0.01}, {"kilograms_per_unit": 0.001}, {"meters_per_unit": 1.00001}):
        with pytest.raises(StatusError) as error:
            view.set_units(**units)
        assert error.value.code == StatusCode.INVALID_ARGUMENT
    assert view.get_units() == pytest.approx((1.0, 1.0), rel=1e-6)
    with pytest.raises(TypeError):
        view.set_units(1.0)

    # The getter reports the units of a stage in another convention, which the OpenUSD context opens for authoring.
    other = make_usd_context(Backend.OPENUSD)
    other.create_from_string("#usda 1.0\n(metersPerUnit = 0.01; kilogramsPerUnit = 0.001)\n")
    try:
        assert Stage(other).get_units() == pytest.approx((0.01, 0.001), rel=1e-6)
    finally:
        other.close()


@hypothesis.given(
    start_time_code=st.floats(min_value=0.0, max_value=10.0, allow_nan=False, allow_infinity=False),
    end_time_code=st.floats(min_value=0.0, max_value=10.0, allow_nan=False, allow_infinity=False),
    time_codes_per_second=st.floats(min_value=1.0, max_value=1000000.0, allow_nan=False, allow_infinity=False),
)
def test_time_code(
    capsys: Any, context: Any, start_time_code: float, end_time_code: float, time_codes_per_second: float
) -> None:
    """Test that time codes round-trip as Python floats through the keyword-only arguments.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        start_time_code: Start time code values.
        end_time_code: End time code values.
        time_codes_per_second: Time codes per second values.
    """
    view = Stage(context)
    view.set_time_code(
        start_time_code=start_time_code, end_time_code=end_time_code, time_codes_per_second=time_codes_per_second
    )
    # The OpenUSD context stores time codes in single precision
    expected = (start_time_code, end_time_code, time_codes_per_second)
    assert view.get_time_code() == pytest.approx(expected, rel=1e-6, abs=1e-6)
    with pytest.raises(TypeError):
        view.set_time_code(start_time_code)


def test_string_representation(capsys: Any, context: Any) -> None:
    """Test __str__, the keyword-only mode, and the translation of an invalid mode to ValueError.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    view = Stage(context)
    view.define_prim("/World")
    view.define_prim("/World/A", "Cube")
    tree = view.generate_string_representation()
    assert tree == "\n".join(["/ ()", "├─ World (Xform)", "│  ├─ A (Cube)"])
    assert str(view) == tree
    with pytest.raises(TypeError):
        view.generate_string_representation("list")
    with pytest.raises(ValueError):
        view.generate_string_representation(mode="invalid")
