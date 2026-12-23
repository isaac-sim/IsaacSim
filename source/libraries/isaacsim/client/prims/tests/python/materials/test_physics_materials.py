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

"""Test physics material behavior."""

from typing import Any

import hypothesis
import hypothesis.extra.numpy
import hypothesis.strategies
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Prim
from isaacsim.client.prims.materials.physics_materials import (
    DeformableMaterial,
    PhysicsMaterial,
    RigidBodyMaterial,
    SurfaceDeformableMaterial,
    VolumeDeformableMaterial,
)
from isaacsim.common.exceptions import StatusError

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_materials

RESOURCE_CONTEXT = [{"usd_path": isaacsim_test.resolve_resource_path("materials.usda")}]
COMBINE_MODES = ["average", "max", "min", "multiply"]


def _float_values(columns: int = 1) -> Any:
    return hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, columns), elements=isaacsim_test.finite_float_elements()
    )


"""
Rigid-body materials.
"""


@hypothesis.given(static_frictions=_float_values(), dynamic_frictions=_float_values())
@pytest.mark.parametrize("wrap", [True, False])
def test_rigid_body_friction_coefficients(
    context: Any, wrap: bool, static_frictions: np.ndarray, dynamic_frictions: np.ndarray
) -> None:
    """Test rigid-body friction coefficients.

    Args:
        context: Simulation context used by the test.
        wrap: Whether to wrap the defined materials through the constructor.
        static_frictions: Static friction coefficients.
        dynamic_frictions: Dynamic friction coefficients.
    """
    materials = get_test_materials(context, RigidBodyMaterial, wrap)
    materials.set_friction_coefficients(static_frictions, dynamic_frictions)
    output = materials.get_friction_coefficients()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose([static_frictions, dynamic_frictions], output)
    # set only one of them
    materials.set_friction_coefficients(dynamic_frictions=static_frictions)
    isaacsim_test.check_allclose([static_frictions, static_frictions], materials.get_friction_coefficients())
    with pytest.raises(ValueError):
        materials.set_friction_coefficients()


@hypothesis.given(values=_float_values())
@pytest.mark.parametrize("wrap", [True, False])
def test_rigid_body_restitution_coefficients_and_densities(context: Any, wrap: bool, values: np.ndarray) -> None:
    """Test rigid-body restitution coefficients and densities.

    Args:
        context: Simulation context used by the test.
        wrap: Whether to wrap the defined materials through the constructor.
        values: Values exercised by the test.
    """
    materials = get_test_materials(context, RigidBodyMaterial, wrap)
    materials.set_restitution_coefficients(values)
    output = materials.get_restitution_coefficients()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(values, output)
    materials.set_densities(values)
    output = materials.get_densities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    frictions=hypothesis.strategies.lists(hypothesis.strategies.sampled_from(COMBINE_MODES), min_size=5, max_size=5),
    restitutions=hypothesis.strategies.sampled_from(COMBINE_MODES),
    dampings=hypothesis.strategies.lists(hypothesis.strategies.sampled_from(COMBINE_MODES), min_size=5, max_size=5),
)
def test_rigid_body_combine_modes(context: Any, frictions: list, restitutions: str, dampings: list) -> None:
    """Test rigid-body combine modes.

    Args:
        context: Simulation context used by the test.
        frictions: Friction combine modes.
        restitutions: Restitution combine mode, shared by all materials.
        dampings: Damping combine modes.
    """
    materials = get_test_materials(context, RigidBodyMaterial, wrap=False)
    materials.set_combine_modes(frictions, restitutions, dampings)
    isaacsim_test.check_equal([frictions, [restitutions] * 5, dampings], list(materials.get_combine_modes()))
    # set a subset of the materials
    materials.set_combine_modes(restitutions="multiply", indices=[1, 3])
    output = materials.get_combine_modes(indices=[1, 3])[1]
    isaacsim_test.check_equal(["multiply", "multiply"], output)
    with pytest.raises(ValueError):
        materials.set_combine_modes()
    with pytest.raises(ValueError):
        materials.set_combine_modes(frictions="invalid")


@pytest.mark.parametrize("context", RESOURCE_CONTEXT, indirect=True)
def test_rigid_body_combine_modes_validate_before_authoring(context: Any) -> None:
    """Test that invalid combine modes leave a plain material without the PhysX material API.

    Args:
        context: Simulation context used by the test.
    """
    plain = RigidBodyMaterial(context, "/World/Looks/NonVisual")
    assert not plain.has_api("PhysxMaterialAPI").numpy().item()
    with pytest.raises(ValueError, match="'frictions'"):
        plain.set_combine_modes(frictions=["average", "max"])
    with pytest.raises(ValueError, match="'restitutions'"):
        plain.set_combine_modes(frictions="max", restitutions="invalid")
    assert not plain.has_api("PhysxMaterialAPI").numpy().item()
    # an empty selection writes nothing, and does not check the number of values against it
    plain.set_combine_modes(frictions="max", indices=[])
    plain.set_combine_modes(frictions=["average", "max"], indices=[])
    assert not plain.has_api("PhysxMaterialAPI").numpy().item()
    plain.set_combine_modes(frictions=["max"])
    assert plain.has_api("PhysxMaterialAPI").numpy().item()
    assert plain.get_combine_modes()[0] == ["max"]


def test_missing_optional_arguments_are_named(context: Any) -> None:
    """Test that setters without any optional argument name the arguments in their Python form.

    Args:
        context: Simulation context used by the test.
    """
    rigid_body = RigidBodyMaterial.define(context, "/World/RigidBody")
    with pytest.raises(ValueError, match="'static_frictions' and 'dynamic_frictions'"):
        rigid_body.set_friction_coefficients()
    with pytest.raises(ValueError, match="'frictions', 'restitutions' and 'dampings'"):
        rigid_body.set_combine_modes()
    with pytest.raises(ValueError, match="'stiffnesses' and 'dampings'"):
        rigid_body.set_compliant_contact_gains()
    surface = SurfaceDeformableMaterial.define(context, "/World/Surface")
    with pytest.raises(ValueError, match="'static_frictions' and 'dynamic_frictions'"):
        surface.set_friction_coefficients()
    with pytest.raises(ValueError, match="'stretch_stiffnesses', 'shear_stiffnesses' and 'bend_stiffnesses'"):
        surface.set_surface_stiffnesses()


@hypothesis.given(
    enabled=hypothesis.extra.numpy.arrays(dtype=np.bool_, shape=(5, 1)),
    stiffnesses=_float_values(),
    dampings=_float_values(),
)
def test_rigid_body_compliant_contacts(
    context: Any, enabled: np.ndarray, stiffnesses: np.ndarray, dampings: np.ndarray
) -> None:
    """Test rigid-body compliant contacts.

    Args:
        context: Simulation context used by the test.
        enabled: Compliant contact enabled states.
        stiffnesses: Compliant contact stiffnesses.
        dampings: Compliant contact dampings.
    """
    materials = get_test_materials(context, RigidBodyMaterial, wrap=False)
    materials.set_compliant_contact_gains(stiffnesses, dampings)
    output = materials.get_compliant_contact_gains()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose([stiffnesses, dampings], output)
    materials.set_enabled_compliant_contacts(enabled)
    output = materials.get_enabled_compliant_contacts()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    isaacsim_test.check_equal(enabled, output)
    with pytest.raises(ValueError):
        materials.set_compliant_contact_gains()


def test_rigid_body_define(context: Any) -> None:
    """Test defining rigid-body materials with initialization arguments.

    Args:
        context: Simulation context used by the test.
    """
    materials = RigidBodyMaterial.define(
        context, ["/World/A", "/World/B"], static_frictions=0.5, dynamic_frictions=[[0.1], [0.2]], densities=10.0
    )
    assert all(materials.has_api("PhysicsMaterialAPI").numpy())
    assert all(materials.has_api("PhysxMaterialAPI").numpy())
    isaacsim_test.check_allclose([np.full((2, 1), 0.5), [[0.1], [0.2]]], materials.get_friction_coefficients())
    isaacsim_test.check_allclose(np.full((2, 1), 10.0), materials.get_densities())
    with pytest.raises(RuntimeError):
        RigidBodyMaterial.define(context, "/World/A")
    # the defined prims are removed when the initialization fails
    with pytest.raises(StatusError):
        RigidBodyMaterial.define(context, ["/World/C", "/World/D"], densities=[1.0, 2.0, 3.0])
    RigidBodyMaterial.define(context, ["/World/C", "/World/D"])


@pytest.mark.parametrize("context", RESOURCE_CONTEXT, indirect=True)
def test_rigid_body_wrap(context: Any) -> None:
    """Test wrapping existing rigid-body and plain materials.

    Args:
        context: Simulation context used by the test.
    """
    materials = RigidBodyMaterial(context, "/World/Looks/RigidBody")
    isaacsim_test.check_allclose(np.full((1, 1), 0.8), materials.get_friction_coefficients()[0])
    # the API schemas are applied to a plain material on first access
    plain = RigidBodyMaterial(context, "/World/Looks/NonVisual")
    assert not plain.has_api("PhysicsMaterialAPI").numpy().item()
    plain.set_restitution_coefficients(0.5)
    assert plain.has_api("PhysicsMaterialAPI").numpy().item()
    with pytest.raises(RuntimeError):
        RigidBodyMaterial(context, "/World")


"""
Deformable-body materials.
"""


@hypothesis.given(
    static_frictions=_float_values(),
    dynamic_frictions=_float_values(),
    youngs_moduli=_float_values(),
    poissons_ratios=_float_values(),
    densities=_float_values(),
)
@pytest.mark.parametrize("wrapper_class", [SurfaceDeformableMaterial, VolumeDeformableMaterial])
@pytest.mark.parametrize("wrap", [True, False])
def test_deformable_properties(
    context: Any,
    wrap: bool,
    wrapper_class: Any,
    static_frictions: np.ndarray,
    dynamic_frictions: np.ndarray,
    youngs_moduli: np.ndarray,
    poissons_ratios: np.ndarray,
    densities: np.ndarray,
) -> None:
    """Test deformable material properties.

    Args:
        context: Simulation context used by the test.
        wrap: Whether to wrap the defined materials through the constructor.
        wrapper_class: Deformable material class under test.
        static_frictions: Static friction coefficients.
        dynamic_frictions: Dynamic friction coefficients.
        youngs_moduli: Young's moduli.
        poissons_ratios: Poisson's ratios.
        densities: Densities.
    """
    materials = get_test_materials(context, wrapper_class, wrap)
    materials.set_friction_coefficients(static_frictions, dynamic_frictions)
    materials.set_youngs_moduli(youngs_moduli)
    materials.set_poissons_ratios(poissons_ratios)
    materials.set_densities(densities)
    outputs = [
        *materials.get_friction_coefficients(),
        materials.get_youngs_moduli(),
        materials.get_poissons_ratios(),
        materials.get_densities(),
    ]
    isaacsim_test.check_array(outputs, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(
        [static_frictions, dynamic_frictions, youngs_moduli, poissons_ratios, densities], outputs
    )
    with pytest.raises(ValueError):
        materials.set_friction_coefficients()


@hypothesis.given(thicknesses=_float_values(), stretch=_float_values(), shear=_float_values(), bend=_float_values())
@pytest.mark.parametrize("wrap", [True, False])
def test_surface_deformable_properties(
    context: Any, wrap: bool, thicknesses: np.ndarray, stretch: np.ndarray, shear: np.ndarray, bend: np.ndarray
) -> None:
    """Test surface deformable material properties.

    Args:
        context: Simulation context used by the test.
        wrap: Whether to wrap the defined materials through the constructor.
        thicknesses: Surface thicknesses.
        stretch: Surface stretch stiffnesses.
        shear: Surface shear stiffnesses.
        bend: Surface bend stiffnesses.
    """
    materials = get_test_materials(context, SurfaceDeformableMaterial, wrap)
    materials.set_surface_thicknesses(thicknesses)
    output = materials.get_surface_thicknesses()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(thicknesses, output)
    materials.set_surface_stiffnesses(stretch, shear, bend)
    output = materials.get_surface_stiffnesses()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose([stretch, shear, bend], output)
    materials.set_surface_stiffnesses(bend_stiffnesses=stretch)
    isaacsim_test.check_allclose(stretch, materials.get_surface_stiffnesses()[2])
    with pytest.raises(ValueError):
        materials.set_surface_stiffnesses()


def test_deformable_define(context: Any) -> None:
    """Test defining deformable materials, with initialization arguments and physics defaults.

    Args:
        context: Simulation context used by the test.
    """
    surfaces = SurfaceDeformableMaterial.define(context, "/World/Surface", youngs_moduli=1.0e6, densities=1000.0)
    volumes = VolumeDeformableMaterial.define(context, ["/World/Volume0", "/World/Volume1"], poissons_ratios=0.3)
    isaacsim_test.check_allclose([[[0.5]], [[0.25]]], list(surfaces.get_friction_coefficients()))
    isaacsim_test.check_allclose(np.array([[1.0e6]]), surfaces.get_youngs_moduli())
    isaacsim_test.check_allclose(np.array([[1000.0]]), surfaces.get_densities())
    isaacsim_test.check_allclose(np.array([[0.001]]), surfaces.get_surface_thicknesses())
    isaacsim_test.check_allclose([np.zeros((1, 1))] * 3, list(surfaces.get_surface_stiffnesses()))
    isaacsim_test.check_allclose(np.full((2, 1), 5.0e5), volumes.get_youngs_moduli())
    isaacsim_test.check_allclose(np.full((2, 1), 0.3), volumes.get_poissons_ratios())
    isaacsim_test.check_allclose(np.full((2, 1), -1.0), volumes.get_densities())
    for wrapper_class in (SurfaceDeformableMaterial, VolumeDeformableMaterial):
        materials = wrapper_class.define(
            context, f"/World/{wrapper_class.__name__}", static_frictions=0.7, dynamic_frictions=0.6
        )
        isaacsim_test.check_allclose([[[0.7]], [[0.6]]], list(materials.get_friction_coefficients()))
    # the defined prims are removed when the initialization fails
    with pytest.raises(StatusError):
        SurfaceDeformableMaterial.define(context, ["/World/C", "/World/D"], densities=[1.0, 2.0, 3.0])
    SurfaceDeformableMaterial.define(context, ["/World/C", "/World/D"])


@pytest.mark.parametrize("context", RESOURCE_CONTEXT, indirect=True)
def test_deformable_wrap(context: Any) -> None:
    """Test wrapping existing deformable materials, of the expected kind only.

    Args:
        context: Simulation context used by the test.
    """
    SurfaceDeformableMaterial(context, "/World/Looks/SurfaceDeformable")
    VolumeDeformableMaterial(context, "/World/Looks/VolumeDeformable")
    with pytest.raises(RuntimeError):
        SurfaceDeformableMaterial(context, "/World/Looks/VolumeDeformable")
    with pytest.raises(RuntimeError):
        VolumeDeformableMaterial(context, "/World/Looks/SurfaceDeformable")
    with pytest.raises(RuntimeError):
        VolumeDeformableMaterial(context, "/World/Looks/RigidBody")


"""
Type checks.
"""


@pytest.mark.parametrize("context", RESOURCE_CONTEXT, indirect=True)
def test_are_of_type(context: Any) -> None:
    """Test the type checks of the physics material classes.

    Args:
        context: Simulation context used by the test.
    """
    paths = ["/World", "/World/Looks/RigidBody", "/World/Looks/SurfaceDeformable", "/World/Looks/VolumeDeformable"]
    expected = {
        PhysicsMaterial: [False, True, True, True],
        RigidBodyMaterial: [False, True, False, False],
        DeformableMaterial: [False, False, True, True],
        SurfaceDeformableMaterial: [False, False, True, False],
        VolumeDeformableMaterial: [False, False, False, True],
    }
    for wrapper_class, flags in expected.items():
        output = wrapper_class.are_of_type(context, paths)
        isaacsim_test.check_array(output, shape=(4, 1), dtype=wp.bool, device="cpu")
        isaacsim_test.check_equal(np.array(flags).reshape((-1, 1)), output)


@pytest.mark.parametrize("wrapper_class", [PhysicsMaterial, DeformableMaterial])
def test_abstract_define(context: Any, wrapper_class: Any) -> None:
    """Test that the abstract base classes cannot define prims.

    Args:
        context: Simulation context used by the test.
        wrapper_class: Abstract base class under test.
    """
    assert issubclass(wrapper_class, Prim)
    with pytest.raises(TypeError, match=f"{wrapper_class.__name__} cannot define prims"):
        wrapper_class.define(context, "/World/A")
    assert Prim.resolve_paths(context, "/World/A") == ([], ["/World/A"])
