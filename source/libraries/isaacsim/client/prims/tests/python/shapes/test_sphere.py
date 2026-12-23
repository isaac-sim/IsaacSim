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

"""Test sphere behavior.

The constructor, ``define`` and ``are_of_type`` contracts are tested for every shape in ``test_shape.py``.
"""

from collections.abc import Iterator

import hypothesis
import hypothesis.extra.numpy
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.shapes import Sphere as Shape
from isaacsim.common.exceptions import StatusError
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import UsdContext
from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation
from isaacsim_test import SIMULATION_STAGE_HEADER

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_prims

"""
Utility functions.
"""


def _get_prims(context: UsdContext, populate: bool) -> Shape:
    return get_test_prims(context, Shape, "Sphere", populate)


"""
Test cases.
"""


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_radii(context: UsdContext, populate: bool, values: np.ndarray) -> None:
    """Test radii.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_radii()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    # round-trip values
    prims.set_radii(values)
    output = prims.get_radii()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(values, output)


@pytest.mark.parametrize("populate", [True, False])
def test_update_extents(context: UsdContext, populate: bool) -> None:
    """Test update extents.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    # the geometry setters keep the extents in sync
    prims.set_radii([1.0])
    expected = np.tile([[-1.0, -1.0, -1.0], [1.0, 1.0, 1.0]], (5, 1, 1))
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    # only the selected prims are processed
    prims.set_radii([2.0], indices=[1, 3])
    expected[[1, 3]] = [[-2.0, -2.0, -2.0], [2.0, 2.0, 2.0]]
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    # geometry authored by other means is synced on request
    prims.set_attribute_values("radius", np.array([3.0], dtype=np.float32), indices=[0])
    prims.update_extents(indices=[0])
    expected[0] = [[-3.0, -3.0, -3.0], [3.0, 3.0, 3.0]]
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())


def test_define_initializers(context: UsdContext) -> None:
    """Test that ``define`` authors the given values.

    Args:
        context: Simulation context used by the test.
    """
    paths = [f"/World/Prim{index}" for index in range(5)]
    values = np.linspace(1.0, 2.0, 5, dtype=np.float32).reshape(5, 1)
    prims = Shape.define(context, paths, radii=values, colors="red")
    isaacsim_test.check_allclose(values, prims.get_radii())
    isaacsim_test.check_allclose(
        np.tile([1.0, 0.0, 0.0], (5, 1)), prims.get_attribute_values("primvars:displayColor").numpy().reshape(-1, 3)
    )


def test_radii_of_a_finalized_context() -> None:
    """Read two Spheres' radii, a name schemas also declare as a float, from a simulation's stage and published state."""

    def task(_view: object) -> Iterator[None]:
        while True:
            yield

    context = make_local_context()
    context.create_from_string(
        SIMULATION_STAGE_HEADER
        + 'def Sphere "A"\n{\n    double radius = 2\n}\ndef Sphere "B"\n{\n}\n'
        + 'def Xform "X"\n{\n    int inputs:angle = 3\n}\ndef DistantLight "L"\n{\n}\n'
    )
    context.finalize()
    try:
        prims = Shape(context, ["/A", "/B"])
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("stepper", PythonParticipant(task, rate=RationalRate(1000)), position=1)
            simulation.step(1_000_000)
            published = simulation.current_time
            # Paused, from the stage, and at the published time.
            np.testing.assert_allclose(prims.get_radii().numpy(), [[2.0], [1.0]])
            np.testing.assert_allclose(context.read(["/A", "/B"], "radius", published).numpy(), [[2.0], [1.0]])
            # Control: the published route checks the rows, so an int beside a light's float fallback is refused.
            with pytest.raises(StatusError, match="inputs:angle"):
                context.read(["/X", "/L"], "inputs:angle", published)
            simulation.stop()
    finally:
        context.close()
