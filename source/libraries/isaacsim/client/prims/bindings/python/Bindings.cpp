// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "isaacsim/client/prims/Camera.hpp"
#include "isaacsim/client/prims/Prim.hpp"
#include "isaacsim/client/prims/Xform.hpp"
#include "isaacsim/common/array/nanobind/ArrayCaster.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/ValuesConversion.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <optional>
#include <string>
#include <variant>

namespace nb = nanobind;
using namespace isaacsim::client::prims;

void bindShapes(nb::module_& parent);
void bindLights(nb::module_& parent);
void bindMeshes(nb::module_& parent);
void bindRender(nb::module_& parent);
void bindComposites(nb::module_& parent);
void bindPhysicsScenes(nb::module_& parent);
void bindMaterials(nb::module_& parent);
void bindPhysics(nb::module_& parent);
void bindSensors(nb::module_& parent);
void bindPhysicsSensors(nb::module_& parent);

// Keep registrations separate so optimizing module initialization stays inexpensive.
namespace
{

void bindPrim(nb::module_& m)
{
    nb::class_<Prim>(m, "Prim", R"doc(Wrap one or more USD prims in the context.

Methods that take ``indices`` process only the wrapped prims at those positions; negative indices count from the end.
If ``indices`` is not defined, all wrapped prims are processed. These methods raise IndexError for an out-of-range
index, and raise StatusError when the context rejects an operation, for example for a missing property or an
operation the context does not support (NOT_SUPPORTED).

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.
    resolve_paths: Whether to expand regular expressions and check that every path resolves to an existing prim. If
        false, the paths are used as given.

Raises:
    StatusError: If the context does not provide data access (NOT_SUPPORTED).
    RuntimeError: If ``resolve_paths`` is true and a path does not resolve to an existing prim: it does not exist, is
        malformed, is a regular expression that matches no prim, or existing and non-existing paths are mixed.

Example:

.. code-block:: python

    >>> import numpy as np
    >>> from isaacsim.client.prims import Prim

    >>> paths = ["/World/Mesh_0", "/World/Mesh_1"]
    >>> context.define_prim(paths, "Mesh")
    >>> for name, type_name in [("normals", "normal3f[]"), ("primvars:st", "texCoord2f[]"),
    ...                         ("primvars:displayColor", "color3f[]")]:
    ...     context.create_prim_attribute(paths, name, type_name)
    >>> prims = Prim(context, "/World/Mesh_.*")
    >>> prims.paths
    ['/World/Mesh_0', '/World/Mesh_1']
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&, bool>(), nb::arg("context"),
             nb::arg("paths"), nb::kw_only(), nb::arg("resolve_paths") = true)
        .def_prop_ro("paths", &Prim::paths, "The resolved paths wrapped by this object.")
        .def("__len__", &Prim::size, "Get the number of wrapped prims.")
        .def("get_context", &Prim::getContext, "Get the retained simulation data context.")
        .def("get_stage", &Prim::getStage, "Get a stage view that shares the retained context.")
        .def_static("resolve_paths", &Prim::resolvePaths, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("raise_on_mixed_paths") = true,
                    R"doc(Resolve literal and regular-expression paths against the context.

Each path that matches existing prims contributes every matching prim path. A path that matches nothing is reported
as non-existing if it is a valid prim path, and is otherwise invalid.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.
    raise_on_mixed_paths: Whether to raise for invalid paths and for a mix of existing and non-existing paths. If
        false, invalid paths are left out of both returned lists.

Returns:
    Tuple of (existing paths, non-existing paths).

Raises:
    RuntimeError: If ``raise_on_mixed_paths`` is true and the paths mix existing and non-existing prims, or a path is
        invalid (malformed, or a regular expression that matches no prim).
)doc")
        .def("get_relationship_targets", &Prim::getRelationshipTargets, nb::arg("relationship_name"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Read ordered direct relationship targets without forwarding.

Args:
    relationship_name: Relationship name.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One target list per selected prim, empty for an absent relationship.

Example:

.. code-block:: python

    >>> prims.set_relationship_targets("orderedVars", [["/Vars/Color"], ["/Vars/Depth"]])
    >>> prims.get_relationship_targets("orderedVars", indices=[1])
    [['/Vars/Depth']]
)doc")
        .def("set_relationship_targets", &Prim::setRelationshipTargets, nb::arg("relationship_name"),
             nb::arg("targets"), nb::kw_only(), nb::arg("indices") = nb::none(), R"doc(Replace relationship targets.

Args:
    relationship_name: Relationship name. A missing relationship is created as non-custom.
    targets: One list of absolute prim paths per selected prim. One list broadcasts; an empty inner list clears.
        Target prims need not exist yet. An empty selection writes nothing.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If the number of target lists does not match the selection and is not one.

Example:

.. code-block:: python

    >>> prims.set_relationship_targets("orderedVars", [["/Vars/Color", "/Vars/Depth"]])
    >>> prims.get_relationship_targets("orderedVars")
    [['/Vars/Color', '/Vars/Depth'], ['/Vars/Color', '/Vars/Depth']]
    >>> prims.set_relationship_targets("orderedVars", [[]], indices=[1])
    >>> prims.get_relationship_targets("orderedVars", indices=[1])
    [[]]
)doc")
        .def(
            "get_property_metadata",
            [](const Prim& self, const std::string& propertyName, const std::string& key,
               const std::optional<array::Array>& indices)
            {
                return std::visit([](const auto& storage)
                                  { return interfaces::bindings::valuesToPython(interfaces::Values(storage)); },
                                  self.getPropertyMetadata(propertyName, key, indices));
            },
            nb::arg("property_name"), nb::arg("key"), nb::kw_only(), nb::arg("indices") = nb::none(),
            nb::sig("def get_property_metadata(self, property_name: str, key: str, *, indices: warp.array | None = None) "
                    "-> list[str] | list[list[str]] | warp.array | tuple[warp.array, ...]"),
            R"doc(Read one metadata field of a property on the selected prims.

Args:
    property_name: Attribute or relationship name.
    key: Metadata field name, such as ``"interpolation"`` or ``"elementSize"``.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One value per selected prim, returned like attribute values (strings, lists of strings, or an array with one row
    per prim). A field that is not authored reads as an empty string, an empty list, or zeros.

Raises:
    StatusError: If a prim or the property does not exist (NOT_FOUND), or the context does not support property
        metadata (NOT_SUPPORTED).

Example:

.. code-block:: python

    >>> prims.set_property_metadata("normals", "interpolation", ["vertex", "faceVarying"])
    >>> prims.get_property_metadata("normals", "interpolation", indices=[1])
    ['faceVarying']
    >>> prims.set_property_metadata("primvars:st", "elementSize", np.array([2], dtype=np.int32))
    >>> prims.get_property_metadata("primvars:st", "elementSize").numpy().tolist()
    [[2], [2]]
)doc")
        .def(
            "set_property_metadata",
            [](const Prim& self, const std::string& propertyName, const std::string& key, nb::handle values,
               const std::optional<array::Array>& indices)
            {
                auto converted = interfaces::bindings::valuesFromPython(values);
                std::visit([&](const auto& storage) { self.setPropertyMetadata(propertyName, key, storage, indices); },
                           converted.getStorage());
            },
            nb::arg("property_name"), nb::arg("key"), nb::arg("values"), nb::kw_only(), nb::arg("indices") = nb::none(),
            nb::sig("def set_property_metadata(self, property_name: str, key: str, values: str | "
                    "collections.abc.Sequence[str] | collections.abc.Sequence[collections.abc.Sequence[str]] | bool | "
                    "int | float | warp.array | tuple[warp.array, ...], *, indices: warp.array | None = None) -> None"),
            R"doc(Author one metadata field of an existing property on the selected prims.

Args:
    property_name: Attribute or relationship name.
    key: Metadata field name, such as ``"interpolation"`` or ``"elementSize"``.
    values: One value per selected prim, given as attribute values are and converted to the field's type. A single
        string, a scalar, or a batch of one value applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    StatusError: If a prim or the property does not exist (NOT_FOUND), the number of values does not match the selection
        and is not one, or the values do not match the field's type (INVALID_ARGUMENT), or the context does not support
        property metadata (NOT_SUPPORTED).

Example:

.. code-block:: python

    >>> prims.set_property_metadata("primvars:displayColor", "interpolation", "constant")
    >>> prims.get_property_metadata("primvars:displayColor", "interpolation")
    ['constant', 'constant']
)doc")
        .def("get_name", &Prim::getName, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the names (last path elements) of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One prim name per selected prim.
)doc")
        .def("get_type_name", &Prim::getTypeName, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the USD type names of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One type name per selected prim.
)doc")
        .def("get_parent", &Prim::getParent, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the parent paths of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One parent path per selected prim.
)doc")
        .def("get_children", &Prim::getChildren, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the child paths of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One list of child prim paths per selected prim.
)doc")
        .def("get_variant_sets", &Prim::getVariantSets, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the available variants grouped by variant set for the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One dictionary per selected prim that maps each variant set name to its variant names.
)doc")
        .def("get_variant_selection", &Prim::getVariantSelection, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the current variant selections of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One dictionary per selected prim that maps each variant set name to its selected variant.
)doc")
        .def("set_variant_selection", &Prim::setVariantSelection, nb::arg("variants"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set variant selections on the selected prims.

Args:
    variants: Mapping of variant set name to the variant to select, applied to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("is_a", &Prim::isA, nb::arg("schema_type"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Check whether the selected prims conform to a typed schema.

Args:
    schema_type: Typed schema name, such as ``"Mesh"`` or ``"Xformable"``.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``, one per selected prim.
)doc")
        .def("has_api", &Prim::hasApi, nb::arg("schema_type"), nb::kw_only(), nb::arg("instance_name") = nb::none(),
             nb::arg("indices") = nb::none(), R"doc(Check whether the selected prims have an applied API schema.

Args:
    schema_type: API schema name, such as ``"PhysicsRigidBodyAPI"``.
    instance_name: Instance name for a multiple-apply schema. If not defined, the schema is single-apply.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``, one per selected prim.
)doc")
        .def("apply_api", &Prim::applyApi, nb::arg("schema_type"), nb::kw_only(), nb::arg("instance_name") = nb::none(),
             nb::arg("indices") = nb::none(), R"doc(Apply an API schema to the selected prims.

Args:
    schema_type: API schema name, such as ``"PhysicsRigidBodyAPI"``.
    instance_name: Instance name for a multiple-apply schema. If not defined, the schema is single-apply.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``, one per selected prim: ``True`` if the schema is applied (including when it was
    already applied) and ``False`` if it cannot be applied to that prim.
)doc")
        .def("remove_api", &Prim::removeApi, nb::arg("schema_type"), nb::kw_only(), nb::arg("instance_name") = nb::none(),
             nb::arg("indices") = nb::none(), R"doc(Remove an applied API schema from the selected prims.

Args:
    schema_type: API schema name, such as ``"PhysicsRigidBodyAPI"``.
    instance_name: Instance name for a multiple-apply schema. If not defined, the schema is single-apply.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``, one per selected prim: ``False`` if the schema could not be removed from that
    prim.
)doc")
        .def("get_applied_schemas", &Prim::getAppliedSchemas, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the applied API schema names of the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    One list of applied API schema names per selected prim.
)doc")
        .def(
            "get_attribute_values",
            [](const Prim& self, const std::string& attribute, const std::optional<array::Array>& indices)
            {
                auto value = self.getAttributeValues(attribute, indices);
                return std::visit(
                    [](const auto& storage) {
                        return isaacsim::common::interfaces::bindings::valuesToPython(
                            isaacsim::common::interfaces::Values(storage));
                    },
                    value);
            },
            nb::arg("attribute_name"), nb::kw_only(), nb::arg("indices") = nb::none(),
            nb::sig("def get_attribute_values(self, attribute_name: str, *, indices: warp.array | None = None) -> "
                    "list[str] | list[list[str]] | warp.array | tuple[warp.array, ...]"),
            R"doc(Get an attribute value from each selected prim.

Args:
    attribute_name: Attribute name.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    A list of strings for string and token attributes, or an array with one row per prim for numeric and boolean
    attributes, with one value per selected prim.

Raises:
    StatusError: If a prim or the attribute value does not exist (INVALID_ARGUMENT, naming the first such prim in
        ``details``), or the context cannot read the attribute. On OVStage, which applies no schema defaults, a
        value that was never written does not exist; OpenUSD returns the schema default.
)doc")
        .def("create_attribute", &Prim::createAttribute, nb::arg("attribute_name"), nb::arg("type_name"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Create a custom attribute on each selected prim.

Args:
    attribute_name: Attribute name.
    type_name: USD value type name, such as ``int``, ``bool``, or ``token[]``.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``, all ``True``. Failures raise StatusError instead.

Raises:
    StatusError: If a prim does not exist (NOT_FOUND), or the type name is unknown or the attribute exists with another
        type (INVALID_ARGUMENT).

Example:

.. code-block:: python

    >>> prims.create_attribute("omni:rtx:quality", "int", indices=[1]).numpy().tolist()
    [[True]]
    >>> prims.set_attribute_values("omni:rtx:quality", 100, indices=[1])
    >>> prims.get_attribute_values("omni:rtx:quality", indices=[1]).numpy().tolist()
    [[100]]
)doc")
        .def("remove_attribute", &Prim::removeAttribute, nb::arg("attribute_name"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Remove a custom attribute from each selected prim.

Args:
    attribute_name: Attribute name.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``, all ``True``. Failures raise StatusError instead.

Raises:
    StatusError: If a prim does not exist (NOT_FOUND), or the context cannot remove the attribute.

Example:

.. code-block:: python

    >>> _ = prims.create_attribute("omni:rtx:quality", "int", indices=[1])
    >>> prims.remove_attribute("omni:rtx:quality", indices=[1]).numpy().tolist()
    [[True]]
)doc")
        .def(
            "set_attribute_values",
            [](const Prim& self, const std::string& attribute, nb::handle value, const std::optional<array::Array>& indices)
            {
                auto values = interfaces::bindings::valuesFromPython(value);
                std::visit([&](const auto& storage) { self.setAttributeValues(attribute, storage, indices); },
                           values.getStorage());
            },
            nb::arg("attribute_name"), nb::arg("values"), nb::kw_only(), nb::arg("indices") = nb::none(),
            nb::sig("def set_attribute_values(self, attribute_name: str, values: str | collections.abc.Sequence[str] | "
                    "collections.abc.Sequence[collections.abc.Sequence[str]] | bool | int | float | warp.array | "
                    "tuple[warp.array, ...], *, indices: warp.array | None = None) -> None"),
            R"doc(Set an attribute value on each selected prim.

Args:
    attribute_name: Attribute name.
    values: One value per selected prim, or a single value that applies to every selected prim. Strings and lists of
        strings set string and token attributes; numbers and arrays set numeric and boolean attributes. A write
        the context refuses as invalid is retried with the attribute's stored type only on text and on numbers in
        its element dtype. The retry converts no numbers; the context converts them only before the first start or
        to a type that a schema declares, so during a run or while paused float64 values for a ``float`` attribute
        that no schema declares keep the refusal.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    StatusError: If the number of values does not match the selection or the attribute is read-only
        (INVALID_ARGUMENT), or the context cannot write the attribute.
)doc");
}

void bindXform(nb::module_& m)
{
    nb::class_<Xform, Prim>(m, "Xform", R"doc(Wrap one or more existing transformable USD prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not transformable
        (its type is not, and does not derive from, ``Xformable``).
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &Xform::define, nb::arg("context"), nb::arg("paths"),
                    R"doc(Define one or more new USD Xform prims and wrap them.

The transform operation order of the new prims is reset (see ``reset_xform_op_properties``).

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
)doc")
        .def_static("are_of_type", &Xform::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify transformable (``Xformable``) prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_visibilities", &Xform::setVisibilities, nb::arg("visibilities"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Author the visibility tokens of the selected prims.

``True`` authors ``inherited`` and ``False`` authors ``invisible``. A prim set to ``True`` stays invisible if an
ancestor is invisible.

Args:
    visibilities: Visibility flags, one per selected prim, or a single flag that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_visibilities", &Xform::getVisibilities, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the authored visibility of the selected prims.

The authored visibility token is read, not the visibility computed from ancestors: a prim under an invisible ancestor
reads ``True``.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``: ``False`` where the token is ``invisible``, ``True`` otherwise.

Raises:
    StatusError: If the context cannot read the attribute. On OVStage, which applies no schema defaults, a
        ``visibility`` that was never written cannot be read; OpenUSD returns the schema default.
)doc")
        .def("bind_materials", &Xform::bindMaterials, nb::arg("materials"), nb::kw_only(), nb::arg("purpose") = "all",
             nb::arg("weaker_than_descendants") = nb::none(), nb::arg("indices") = nb::none(),
             R"doc(Bind materials to the selected prims.

Applies the ``MaterialBindingAPI`` schema and authors the binding relationship of the given purpose.

Args:
    materials: Wrapper over the USD Material prims to bind: one material (broadcast to all selected prims) or one
        material per selected prim. Visual, non-visual and physics material wrappers are all accepted.
    purpose: Binding purpose: ``"all"`` (``material:binding``, USD's all-purpose binding, for visual and non-visual
        materials) or ``"physics"`` (``material:binding:physics``, for physics materials). To bind one material for
        both rendering and physics, call this method once per purpose.
    weaker_than_descendants: Boolean flags indicating whether descendant bindings take precedence (shape ``(N, 1)``
        or ``(N,)``), authored as the ``bindMaterialAs`` metadata of the binding relationship. A single flag applies to
        every selected prim. If not defined, the authored binding strength is left unchanged.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``purpose`` is not supported, ``materials`` wraps neither one prim nor one prim per selected
        prim, a wrapped prim is not a USD Material, or ``weaker_than_descendants`` holds neither one boolean flag nor
        one per selected prim. Invalid arguments leave the prims untouched.
    IndexError: If an index is out of range. Nothing is authored.
    StatusError: If ``weaker_than_descendants`` is defined and the context does not support property metadata
        (NOT_SUPPORTED). The binding is authored before the strength, so it is kept.

Example:

.. code-block:: python

    >>> from isaacsim.client.prims import Prim, Xform
    >>> from isaacsim.client.prims.materials.physics_materials import RigidBodyMaterial

    >>> context.define_prim("/World/Xform", "Xform")
    >>> context.define_prim("/World/Looks/Visual", "Material")
    >>> prims = Xform(context, "/World/Xform")
    >>> visual_material = Prim(context, "/World/Looks/Visual")
    >>> physics_material = RigidBodyMaterial.define(context, "/World/Looks/Physics")
    >>> prims.bind_materials(visual_material)
    >>> prims.bind_materials(physics_material, purpose="physics")
    >>> prims.get_bound_materials(purpose="physics")
    ['/World/Looks/Physics']
)doc")
        .def("get_bound_materials", &Xform::getBoundMaterials, nb::kw_only(), nb::arg("purpose") = "all",
             nb::arg("indices") = nb::none(), R"doc(Get the paths of the materials directly bound to the selected prims.

Inherited bindings (authored on ancestor prims) are not resolved.

Args:
    purpose: Binding purpose: ``"all"`` or ``"physics"``.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Material paths, one per selected prim (an empty string if the prim has no binding of ``purpose``).

Raises:
    ValueError: If ``purpose`` is not supported.
)doc")
        .def("get_world_poses", &Xform::getWorldPoses, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("rotation_format") = "xyzw", R"doc(Get world positions and orientations for the selected prims.

The poses are computed from the ``omni:fabric:worldMatrix`` transforms the context serves. A world transform
that mirrors reads as a negative scale on every axis, with the matching orientation.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
    rotation_format: Quaternion component order, ``"xyzw"`` or ``"wxyz"``.

Returns:
    Tuple of (positions shaped ``(N, 3)``, orientation quaternions shaped ``(N, 4)`` in ``rotation_format`` order).

Raises:
    ValueError: If ``rotation_format`` is not ``"xyzw"`` or ``"wxyz"``.
    StatusError: If the context cannot read the transform attributes.
)doc")
        .def("get_local_poses", &Xform::getLocalPoses, nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("rotation_format") = "xyzw", R"doc(Get local translations and orientations for the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
    rotation_format: Quaternion component order, ``"xyzw"`` or ``"wxyz"``.

Returns:
    Tuple of (translations shaped ``(N, 3)``, orientation quaternions shaped ``(N, 4)`` in ``rotation_format``
    order), relative to the parent prims, computed from the ``omni:xform`` transforms the context serves.

Raises:
    ValueError: If ``rotation_format`` is not ``"xyzw"`` or ``"wxyz"``.
    StatusError: If the context cannot read the transform attributes.
)doc")
        .def("get_local_scales", &Xform::getLocalScales, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get local scales for the selected prims.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Scale factors shaped ``(N, 3)``. A transform that mirrors reads as a negative scale on every axis.

Raises:
    StatusError: If the context cannot read the transform attributes.
)doc")
        .def("set_local_scales", &Xform::setLocalScales, nb::arg("scales"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set local scales on the selected prims.

The translation and rotation are kept; a shear of the transform is not.

Args:
    scales: Scale factors shaped ``(N, 3)``, or a single scale that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If ``scales`` holds neither one row nor one row per selected prim.
    StatusError: If the context cannot read or write the transform attributes, for example on the OpenUSD
        backend if a prim lacks the canonical transform operation order.
)doc")
        .def("set_local_poses", &Xform::setLocalPoses, nb::arg("translations") = nb::none(),
             nb::arg("orientations") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("rotation_format") = "xyzw",
             R"doc(Set local translations and/or orientations of the selected prims.

The local scale is kept; a shear of the transform is not.

Args:
    translations: Translations relative to the parent prims, shaped ``(N, 3)``, or ``None`` to leave them unchanged.
    orientations: Orientation quaternions shaped ``(N, 4)`` in ``rotation_format`` order, or ``None`` to leave them
        unchanged.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
    rotation_format: Quaternion component order, ``"xyzw"`` or ``"wxyz"``.

Raises:
    ValueError: If ``rotation_format`` is not ``"xyzw"`` or ``"wxyz"``, both ``translations`` and
        ``orientations`` are ``None``, or a value holds neither one row nor one row per selected prim.
    StatusError: If the context cannot read or write the transform attributes, for example on the OpenUSD
        backend if a prim lacks the canonical transform operation order.
)doc")
        .def("set_world_poses", &Xform::setWorldPoses, nb::arg("positions") = nb::none(),
             nb::arg("orientations") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             nb::arg("rotation_format") = "xyzw", R"doc(Set world positions and/or orientations of the selected prims.

The local scale is kept. When only ``positions`` are given and no selected ancestor moves, only the local
translations change. A selected descendant of another selected prim reaches its own given pose, and a prim that
resets the transform stack takes its world pose as its local one. Under a parent that is scaled non-uniformly and
rotated, the world transform is sheared and the requested orientation is reached only approximately: the local
rotation is the one nearest to it. A mirrored prim keeps its mirrored scale.

Args:
    positions: World positions shaped ``(N, 3)``, or ``None`` to leave them unchanged.
    orientations: World orientation quaternions shaped ``(N, 4)`` in ``rotation_format`` order, or ``None`` to leave
        them unchanged.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
    rotation_format: Quaternion component order, ``"xyzw"`` or ``"wxyz"``.

Raises:
    ValueError: If ``rotation_format`` is not ``"xyzw"`` or ``"wxyz"``, both ``positions`` and ``orientations``
        are ``None``, or a value holds neither one row nor one row per selected prim.
    StatusError: If the context cannot read or write the transform attributes, for example on the OpenUSD
        backend if a prim lacks the canonical transform operation order.
    RuntimeError: If the world transform of a prim's parent, or of a selected ancestor, is singular.
)doc")
        .def("reset_xform_op_properties", &Xform::resetXformOpProperties,
             R"doc(Normalize the transform operation stacks of all wrapped prims.

Unsupported or redundant transform operations are removed, leaving ``xformOp:translate``, ``xformOp:orient`` and
``xformOp:scale`` in ``xformOpOrder``, in that order. The pose is not preserved: rotation and matrix values held by
removed operations are discarded.

Raises:
    StatusError: If the context does not support resetting the operation order, or the write fails.
)doc");
}

void bindCamera(nb::module_& m)
{
    nb::class_<Camera, Xform>(m, "Camera", R"doc(Wrap one or more existing USD Camera prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD Camera.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &Camera::define, nb::arg("context"), nb::arg("paths"),
                    R"doc(Define one or more new USD Camera prims and wrap them.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
)doc")
        .def_static("are_of_type", &Camera::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD Camera prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_focal_lengths", &Camera::setFocalLengths, nb::arg("focal_lengths"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the focal lengths of the selected cameras.

Args:
    focal_lengths: Focal lengths in scene units shaped ``(N, 1)``, or a single value that applies to every selected
        prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_focal_lengths", &Camera::getFocalLengths, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the focal lengths of the selected cameras.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Focal lengths in scene units shaped ``(N, 1)``.
)doc")
        .def("set_fields_of_view", &Camera::setFieldsOfView, nb::arg("fields_of_view"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the horizontal fields of view of the selected cameras.

Each focal length is set so the camera's current horizontal aperture spans the requested angle. Changing the
aperture afterwards changes the field of view again.

Args:
    fields_of_view: Fields of view in degrees shaped ``(N, 1)``, or a single value that applies to every selected
        prim. Each value must be greater than 0 and less than 180.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a value is outside the open interval (0, 180), the number of values matches neither one nor
        the selection, or a selected camera's horizontal aperture is not positive.
)doc")
        .def("get_fields_of_view", &Camera::getFieldsOfView, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the horizontal fields of view of the selected cameras.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Fields of view in degrees shaped ``(N, 1)``, derived from the horizontal aperture and focal length. A camera
    whose focal length is zero reads 180, or NaN if its aperture is also zero. A negative focal length reads a
    negative angle.
)doc")
        .def("set_focus_distances", &Camera::setFocusDistances, nb::arg("focus_distances"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the focus distances of the selected cameras.

Args:
    focus_distances: Focus distances in scene units shaped ``(N, 1)``, or a single value that applies to every selected
        prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_focus_distances", &Camera::getFocusDistances, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the focus distances of the selected cameras.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Focus distances in scene units shaped ``(N, 1)``.
)doc")
        .def("set_stereo_roles", &Camera::setStereoRoles, nb::arg("roles"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the stereo roles of the selected cameras.

Args:
    roles: Stereo role tokens, such as ``"mono"``, ``"left"`` or ``"right"``, one per selected prim, or a single token
        that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_stereo_roles", &Camera::getStereoRoles, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the stereo roles of the selected cameras.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Stereo role tokens, one per selected prim.
)doc")
        .def("set_fstops", &Camera::setFStops, nb::arg("fstops"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the f-stops (aperture numbers) of the selected cameras.

Args:
    fstops: F-stops shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_fstops", &Camera::getFStops, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the f-stops (aperture numbers) of the selected cameras.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    F-stops shaped ``(N, 1)``.
)doc")
        .def("set_apertures", &Camera::setApertures, nb::arg("horizontal_apertures") = nb::none(),
             nb::arg("vertical_apertures") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the horizontal and/or vertical apertures of the selected cameras.

Args:
    horizontal_apertures: Horizontal apertures in scene units shaped ``(N, 1)``, or ``None`` to leave them unchanged.
    vertical_apertures: Vertical apertures in scene units shaped ``(N, 1)``, or ``None`` to leave them unchanged.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If both ``horizontal_apertures`` and ``vertical_apertures`` are ``None``.
)doc")
        .def("get_apertures", &Camera::getApertures, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the horizontal and vertical apertures of the selected cameras.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Tuple of (horizontal apertures, vertical apertures) in scene units, each shaped ``(N, 1)``.
)doc")
        .def("set_aperture_offsets", &Camera::setApertureOffsets, nb::arg("horizontal_offsets") = nb::none(),
             nb::arg("vertical_offsets") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the horizontal and/or vertical aperture offsets of the selected cameras.

Args:
    horizontal_offsets: Horizontal aperture offsets in scene units shaped ``(N, 1)``, or ``None`` to leave them
        unchanged.
    vertical_offsets: Vertical aperture offsets in scene units shaped ``(N, 1)``, or ``None`` to leave them unchanged.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If both ``horizontal_offsets`` and ``vertical_offsets`` are ``None``.
)doc")
        .def("get_aperture_offsets", &Camera::getApertureOffsets, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the horizontal and vertical aperture offsets of the selected cameras.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Tuple of (horizontal offsets, vertical offsets) in scene units, each shaped ``(N, 1)``.
)doc")
        .def("set_projections", &Camera::setProjections, nb::arg("projections"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the projection types of the selected cameras.

Args:
    projections: Projection tokens, such as ``"perspective"`` or ``"orthographic"``, one per selected prim, or a single
        token that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_projections", &Camera::getProjections, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the projection types of the selected cameras.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Projection tokens, one per selected prim.
)doc")
        .def("set_clipping_ranges", &Camera::setClippingRanges, nb::arg("near_distances") = nb::none(),
             nb::arg("far_distances") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the near and/or far clipping distances of the selected cameras.

Args:
    near_distances: Near clipping distances in scene units shaped ``(N, 1)``, or ``None`` to leave them unchanged.
    far_distances: Far clipping distances in scene units shaped ``(N, 1)``, or ``None`` to leave them unchanged.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If both ``near_distances`` and ``far_distances`` are ``None``.
)doc")
        .def("get_clipping_ranges", &Camera::getClippingRanges, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the near and far clipping distances of the selected cameras.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Tuple of (near distances, far distances) in scene units, each shaped ``(N, 1)``.
)doc")
        .def("set_shutter_times", &Camera::setShutterTimes, nb::arg("open_times") = nb::none(),
             nb::arg("close_times") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the shutter open and/or close times of the selected cameras.

Args:
    open_times: Shutter open times relative to the current frame shaped ``(N, 1)``, or ``None`` to leave them unchanged.
    close_times: Shutter close times relative to the current frame shaped ``(N, 1)``, or ``None`` to leave them
        unchanged.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If both ``open_times`` and ``close_times`` are ``None``.
)doc")
        .def("get_shutter_times", &Camera::getShutterTimes, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the shutter open and close times of the selected cameras.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Tuple of (open times, close times) relative to the current frame, each shaped ``(N, 1)``.

Raises:
    StatusError: If the context cannot read the attributes. On OVStage, which applies no schema defaults, a shutter
        time that was never written cannot be read; OpenUSD returns the schema default.
)doc")
        .def("enforce_square_pixels", &Camera::enforceSquarePixels, nb::arg("resolutions"), nb::kw_only(),
             nb::arg("modes") = "horizontal", nb::arg("indices") = nb::none(),
             R"doc(Adjust the apertures of the selected cameras so that the given resolutions have square pixels.

Args:
    resolutions: Pixel resolutions as ``(width, height)`` pairs shaped ``(N, 2)``, as
        ``RenderProduct.set_resolutions`` takes them, or a single pair that applies to every selected prim.
    modes: ``"horizontal"`` keeps the horizontal aperture and adjusts the vertical one; ``"vertical"`` keeps the
        vertical aperture and adjusts the horizontal one. One mode per selected prim, or a single mode that applies to
        every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a mode is not ``"horizontal"`` or ``"vertical"``, or ``modes`` is an empty list or its length is
        neither one nor the number of selected prims. No aperture is changed.
)doc");
}

} // namespace

NB_MODULE(_bindings, m)
{
    m.doc() = "Batched USD scene-object wrappers over a simulation data context.";
    // Register the context base type and the StatusError translator.
    nb::module_::import_("isaacsim.common.interfaces");
    nb::module_::import_("isaacsim.common.exceptions");

    bindPrim(m);
    bindXform(m);
    bindShapes(m);
    bindLights(m);
    bindMeshes(m);
    bindRender(m);
    bindCamera(m);
    bindComposites(m);
    bindPhysicsScenes(m);
    bindPhysics(m);
    bindMaterials(m);
    bindSensors(m);
    bindPhysicsSensors(m);
}
