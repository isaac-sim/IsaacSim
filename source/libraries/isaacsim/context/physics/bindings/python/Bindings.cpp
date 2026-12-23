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

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/nanobind/InterfaceBindings.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/usd/ovstage/nanobind/BlockingWaitHook.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>

#include <cstdint>
#include <optional>

namespace nb = nanobind;
namespace interfaces = isaacsim::common::interfaces;
namespace physics = isaacsim::context::physics;

NB_MODULE(_bindings, module)
{
    module.doc() = "Physics engine data behind the common simulation stage interface.";
    // A data call waits for another thread's call without the GIL, which that call's engine callbacks may need.
    isaacsim::usd::ovstage::bindings::installBlockingWaitHook();
    // isaacsim.common.exceptions registers the translator that raises StatusError in Python.
    nb::module_::import_("isaacsim.common.exceptions");
    // isaacsim.common.interfaces registers the IContext base class.
    nb::module_::import_("isaacsim.common.interfaces");

    auto contextClass = nb::class_<physics::PhysicsContext, interfaces::IContext>(
                            module, "PhysicsContext",
                            R"doc(Physics engine data behind the common simulation stage interface.

Reads and writes go to the entity views of the physics manager, which the caller initializes and steps. The manager's
active engine resolves the entity types, such as ``articulation`` or ``rigid-body``, that can wrap a selection, and the
first of them, in the engine's order, whose view serves the attribute is used. An attribute is ``prim-paths``, an
operation's ``<operation>:shape``, a tensor operation such as ``transforms``, or a metadata entry such as
``num-dofs``. Multi-buffer operations read and write tuples of arrays. Reading ``physics-entity-types`` returns the
resolved entity types for each path. For absolute literal prim paths, each row belongs to the given path that is its
prim or its nearest ancestor, and rows follow the given paths; a path listed more than once repeats the row of its first
listing, and several rows for one prim raise ``NOT_SUPPORTED``. For patterns, rows follow the engine's order. A literal
path that owns no row is absent. When the orders differ, reads reorder prim paths and tensors whose getter has one
leading row per entity, and writes reorder values for a setter with one leading row per entity and fixed other
dimensions. A scoped numeric field can also use the supplied tensor's shape for dynamic trailing dimensions when its
rank and known extents match. Other operation values, such as multi-buffer operations, raise ``NOT_SUPPORTED``.
Shape mismatches for a fixed-shape setter raise ``INVALID_ARGUMENT`` in either order.

Every context shares the process's physics engine, which takes one data call at a time. A call on another thread waits
for the active call without holding the GIL. A call from an engine callback, on the thread of the call that invoked it,
cannot wait for that call: when the applicable engine catalogs omit a field, such a ``read`` raises it as absent
(``INVALID_ARGUMENT`` with the absence detail) and such a ``write`` raises ``NOT_FOUND``. Scoped fields use the named
entity's catalog. Every other such call, including a batch call, raises ``UNAVAILABLE``, and so do the unpublished
articulation topology fields (``articulation:dof-paths``, ``dof-types``, ``joint-paths``, ``joint-types`` and
``link-paths``) although the catalogs omit them, since only the views can tell whether physics simulates the prim. An
engine callback must not wait for a data call that another thread makes, nor drive the simulation, such as by starting
or stopping its run, since a waiting call may hold off the simulation. A context made over a stage that the engine does
not simulate raises ``PRECONDITION_FAILED`` for every data call instead, without waiting for a call in progress.

Engines do not publish the paths or types of an articulation's DOFs, joints and links. For an articulation that physics
simulates, reading ``articulation:dof-paths``, ``articulation:dof-types``, ``articulation:joint-paths``,
``articulation:joint-types`` or ``articulation:link-paths`` raises ``NOT_SUPPORTED`` with the ``physics_owned``
detail. Read them before the simulation starts and pair them by name with ``dof-names``, ``joint-names`` and
``link-names``.

A view whose rows the engine does not identify by prim path serves a ``read``, ``read_batch`` or ``write`` of one path,
or a ``write`` of values that repeat one row, in its own order, since their values cannot be misplaced. Other calls,
including ``read_attributes``, raise ``NOT_SUPPORTED``. Failures of a name that a view serves carry the
``physics_owned`` detail, except a missing name or prim, so a caller does not retry them on the stage.

Entity types are cached by engine and path list, and views by engine, entity type and path list, until the physics
manager is initialized or invalidated. Reads and writes raise ``StatusError``: ``PRECONDITION_FAILED`` unless exactly
one engine is active, or, for a context made over a stage, while the engine simulates another stage, and
``INVALID_ARGUMENT`` for empty paths. A ``Query`` other than a path list raises ``NOT_SUPPORTED``. Stage, prim and
parameter operations, and reads or writes at an explicit time, raise ``NOT_SUPPORTED``. Two stage queries need no
engine, so that prim wrappers can be built over this context: reading ``usd-prim-type`` returns an empty type name for
each path, and ``is_a(paths, "Xformable")`` returns ``True`` for each path.

Example:

.. code-block:: python

    >>> from isaacsim.context.physics import PhysicsContext
    >>>
    >>> context = PhysicsContext()
    >>> context.read(["/World/A", "/World/B"], "usd-prim-type")
    ['', '']
)doc")
                            .def(nb::init<>(), "Construct the physics data context.");
    interfaces::bindings::bindDataOperations(contextClass);
    interfaces::bindings::bindPrimOperations(contextClass);
    interfaces::bindings::bindStageOperations(contextClass);

    module.def(
        "make_physics_context",
        [](std::optional<int64_t> stageId)
        { return stageId ? physics::makePhysicsContext(*stageId) : physics::makePhysicsContext(); },
        nb::arg("stage_id") = nb::none(),
        R"doc(Construct a physics data context.

Without a stage, the context uses the active engine whatever stage it is attached to. Over a stage, the context uses
the active engine unless the engine reports that it is attached to another stage, or cannot report its stage; then its
data calls raise ``PRECONDITION_FAILED``, as without an active engine. An engine that reports no stage, as 0, is used.

Args:
    stage_id: Stage the context reads and writes the physics of, or None for any stage.

Returns:
    The context.

Example:

.. code-block:: python

    >>> from isaacsim.context.physics import make_physics_context
    >>>
    >>> context = make_physics_context()
    >>> context.is_a(["/World/A"], "Xformable")
    [True]
)doc");
}
