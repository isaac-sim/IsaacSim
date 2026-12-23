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

"""Test non-visual material behavior."""

from typing import Any

import hypothesis
import hypothesis.strategies
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Prim
from isaacsim.client.prims.materials.non_visual_materials import NonVisualMaterial

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_materials

RESOURCE_CONTEXT = [{"usd_path": isaacsim_test.resolve_resource_path("materials.usda")}]

BASES = [
    "none",
    "aluminum",
    "steel",
    "oxidized_steel",
    "iron",
    "oxidized_iron",
    "silver",
    "brass",
    "bronze",
    "oxidized_Bronze_Patina",
    "tin",
    "plastic",
    "fiberglass",
    "carbon_fiber",
    "vinyl",
    "plexiglass",
    "pvc",
    "nylon",
    "polyester",
    "clear_glass",
    "frosted_glass",
    "one_way_mirror",
    "mirror",
    "ceramic_glass",
    "asphalt",
    "concrete",
    "leaf_grass",
    "dead_leaf_grass",
    "rubber",
    "wood",
    "bark",
    "cardboard",
    "paper",
    "fabric",
    "skin",
    "fur_hair",
    "leather",
    "marble",
    "brick",
    "stone",
    "gravel",
    "dirt",
    "mud",
    "water",
    "salt_water",
    "snow",
    "ice",
    "calibration_lambertian",
]
COATINGS = [
    "none",
    "paint",
    "clearcoat",
    "paint_clearcoat",
]
ATTRIBUTES = [
    "none",
    "emissive",
    "retroreflective",
    "single_sided",
    "visually_transparent",
]


def _names(values: list[str]) -> Any:
    return hypothesis.strategies.lists(hypothesis.strategies.sampled_from(values), min_size=5, max_size=5)


@hypothesis.given(bases=_names(BASES), coatings=_names(COATINGS))
@pytest.mark.parametrize("wrap", [True, False])
def test_bases_and_coatings(context: Any, wrap: bool, bases: list[str], coatings: list[str]) -> None:
    """Test bases and coatings.

    Args:
        context: Simulation context used by the test.
        wrap: Whether to wrap the defined materials through the constructor.
        bases: Base materials.
        coatings: Coatings.
    """
    materials = get_test_materials(context, NonVisualMaterial, wrap)
    isaacsim_test.check_equal(["none"] * 5, materials.get_bases())
    isaacsim_test.check_equal(["none"] * 5, materials.get_coatings())
    materials.set_bases(bases)
    materials.set_coatings(coatings)
    isaacsim_test.check_equal(bases, materials.get_bases())
    isaacsim_test.check_equal(coatings, materials.get_coatings())
    # broadcast a single value to a subset of the materials
    materials.set_bases("steel", indices=[0, 4])
    isaacsim_test.check_equal(["steel", "steel"], materials.get_bases(indices=[0, 4]))
    with pytest.raises(ValueError, match="Invalid base"):
        materials.set_bases("invalid")
    with pytest.raises(ValueError, match="Invalid coating"):
        materials.set_coatings("<reserved>")


@hypothesis.given(
    attribute_sets=hypothesis.strategies.lists(
        hypothesis.strategies.lists(hypothesis.strategies.sampled_from(ATTRIBUTES), min_size=1, max_size=3),
        min_size=5,
        max_size=5,
    )
)
@pytest.mark.parametrize("wrap", [True, False])
def test_attributes(context: Any, wrap: bool, attribute_sets: list[list[str]]) -> None:
    """Test attributes.

    Args:
        context: Simulation context used by the test.
        wrap: Whether to wrap the defined materials through the constructor.
        attribute_sets: One set of attributes per material.
    """
    materials = get_test_materials(context, NonVisualMaterial, wrap)
    isaacsim_test.check_equal([["none"]] * 5, materials.get_attributes())
    materials.set_attributes(attribute_sets)
    isaacsim_test.check_equal(attribute_sets, materials.get_attributes())
    # a single attribute, and a list of attributes, are shared by all the selected materials
    materials.set_attributes("emissive")
    isaacsim_test.check_equal([["emissive"]] * 5, materials.get_attributes())
    materials.set_attributes(["emissive", "single_sided"], indices=[1, 2])
    isaacsim_test.check_equal([["emissive", "single_sided"]] * 2, materials.get_attributes(indices=[1, 2]))
    with pytest.raises(ValueError, match="Invalid attribute"):
        materials.set_attributes([["emissive"], ["invalid"], ["none"], ["none"], ["none"]])
    with pytest.raises(ValueError):
        materials.set_attributes([["emissive"], ["none"]])


def test_define(context: Any) -> None:
    """Test defining non-visual materials with initialization arguments.

    Args:
        context: Simulation context used by the test.
    """
    materials = NonVisualMaterial.define(
        context,
        ["/World/A", "/World/B"],
        bases="aluminum",
        coatings=["paint", "clearcoat"],
        attributes=[["emissive"], ["retroreflective", "visually_transparent"]],
    )
    isaacsim_test.check_equal(["aluminum", "aluminum"], materials.get_bases())
    isaacsim_test.check_equal(["paint", "clearcoat"], materials.get_coatings())
    isaacsim_test.check_equal([["emissive"], ["retroreflective", "visually_transparent"]], materials.get_attributes())
    with pytest.raises(RuntimeError):
        NonVisualMaterial.define(context, "/World/A")
    # the defined prims are removed when the initialization fails
    with pytest.raises(ValueError, match="Invalid base"):
        NonVisualMaterial.define(context, "/World/C", bases="invalid")
    NonVisualMaterial.define(context, "/World/C", bases="steel")


# The first example pays for the one-time initialization of the encoding path, which exceeds the default deadline.
@hypothesis.settings(deadline=None)
@hypothesis.given(base=hypothesis.strategies.sampled_from(BASES), coating=hypothesis.strategies.sampled_from(COATINGS))
def test_encode_decode_material_ids(context: Any, base: str, coating: str) -> None:
    """Test encoding and decoding material IDs.

    Args:
        context: Simulation context used by the test.
        base: Base material.
        coating: Coating.
    """
    materials = get_test_materials(context, NonVisualMaterial, wrap=False, count=2)
    materials.set_bases(base)
    materials.set_coatings(coating)
    materials.set_attributes([["none"], ["emissive", "single_sided"]])
    ids = NonVisualMaterial.encode_material_ids(context, materials.paths)
    isaacsim_test.check_array(ids, shape=(2, 1), dtype=wp.uint16, device="cpu")
    base_id, coating_id = BASES.index(base), COATINGS.index(coating)
    isaacsim_test.check_equal(
        np.array([[base_id + (coating_id << 8)], [base_id + (coating_id << 8) + (5 << 11)]], dtype=np.uint16), ids
    )
    decoded = NonVisualMaterial.decode_material_ids(ids)
    assert decoded == [(base, coating, ["none"]), (base, coating, ["emissive", "single_sided"])]


def test_decode_material_ids_errors() -> None:
    """Test decoding material IDs outside the valid range."""
    assert NonVisualMaterial.decode_material_ids([[0], [0xFFFF]])[0] == ("none", "none", ["none"])
    with pytest.raises(ValueError):
        NonVisualMaterial.decode_material_ids([0x10000])
    with pytest.raises(ValueError):
        NonVisualMaterial.decode_material_ids([-1])


@pytest.mark.parametrize("context", RESOURCE_CONTEXT, indirect=True)
def test_wrap(context: Any) -> None:
    """Test wrapping existing materials, with former and missing semantics.

    Args:
        context: Simulation context used by the test.
    """
    materials = NonVisualMaterial(context, ["/World/Looks/NonVisual", "/World/Looks/OmniPBR"])
    # the attributes are authored with the former custom string type on the first material, and missing on the second
    isaacsim_test.check_equal(["steel", "none"], materials.get_bases())
    isaacsim_test.check_equal(["clearcoat", "none"], materials.get_coatings())
    isaacsim_test.check_equal([["retroreflective"], ["none"]], materials.get_attributes())
    # steel (2) + clearcoat (2 << 8) + retroreflective (2 << 11)
    isaacsim_test.check_equal(
        np.array([[4610], [0]], dtype=np.uint16), NonVisualMaterial.encode_material_ids(context, materials.paths)
    )
    # the semantics are authored on a visual material on first set
    materials.set_attributes("emissive", indices=[1])
    isaacsim_test.check_equal([["emissive"]], materials.get_attributes(indices=[1]))
    # the attributes authored with the former custom string type are re-authored as a token array
    materials.set_attributes(["emissive", "retroreflective"], indices=[0])
    isaacsim_test.check_equal([["emissive", "retroreflective"]], materials.get_attributes(indices=[0]))
    with pytest.raises(RuntimeError):
        NonVisualMaterial(context, "/World")


@pytest.mark.parametrize("context", RESOURCE_CONTEXT, indirect=True)
def test_are_of_type(context: Any) -> None:
    """Test that non-visual materials are USD Materials with an authored base.

    Args:
        context: Simulation context used by the test.
    """
    output = NonVisualMaterial.are_of_type(context, ["/World", "/World/Looks/NonVisual", "/World/Looks/OmniPBR"])
    isaacsim_test.check_array(output, shape=(3, 1), dtype=wp.bool, device="cpu")
    isaacsim_test.check_equal(np.array([[False], [True], [False]]), output)
    NonVisualMaterial.define(context, "/World/Looks/Defined")
    assert NonVisualMaterial.are_of_type(context, "/World/Looks/Defined").numpy().item()


def test_counts_validated_before_authoring(context: Any) -> None:
    """Test that a wrong number of bases or coatings leaves the materials without the semantics.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim(["/World/A", "/World/B"], "Material")
    materials = NonVisualMaterial(context, ["/World/A", "/World/B"])
    with pytest.raises(ValueError):
        materials.set_bases(["steel", "steel", "steel"])
    with pytest.raises(ValueError):
        materials.set_coatings(["paint", "paint", "paint"])
    assert not NonVisualMaterial.are_of_type(context, materials.paths).numpy().any()
    assert "omni:simready:nonvisual" not in context.export_to_string()
    # an empty selection writes nothing
    materials.set_bases("steel", indices=[])
    assert not NonVisualMaterial.are_of_type(context, materials.paths).numpy().any()


def test_non_string_semantics_read_as_none(context: Any) -> None:
    """Test that a base authored with a non-string type reads as ``"none"``.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim(["/World/A"], "Material")
    prim = Prim(context, "/World/A")
    prim.create_attribute("omni:simready:nonvisual:base", "float")
    prim.set_attribute_values("omni:simready:nonvisual:base", np.array([[1.0]], dtype=np.float32))
    isaacsim_test.check_equal(["none"], NonVisualMaterial(context, "/World/A").get_bases())
