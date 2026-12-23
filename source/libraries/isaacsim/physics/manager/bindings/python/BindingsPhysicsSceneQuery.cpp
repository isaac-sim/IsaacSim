// SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include "BindingsPhysics.hpp"
// Provides the nanobind STL type casters these bindings rely on.
#include "NanobindHelpers.hpp" // IWYU pragma: keep

#include <isaacsim/physics/manager/PhysicsSceneQuery.hpp>
#include <isaacsim/physics/registration/Types.hpp>
#include <isaacsim/physics/registration/simulator/SceneQuery.hpp>

#include <functional>
#include <memory>
#include <utility>

namespace nb = nanobind;

namespace
{
template <typename HitType>
std::function<bool(const HitType&)> asReportFunction(nb::callable reportFunction)
{
    // A native backend receives the report function by value and may copy or drop it off the calling thread;
    // share one GilSafeCallable holder so that never touches the Python reference count without the GIL.
    return [reportFunction = std::make_shared<isaacsim::physics::registration::details::GilSafeCallable>(
                std::move(reportFunction))](const HitType& hit) -> bool
    {
        nb::gil_scoped_acquire gil;
        return nb::cast<bool>(reportFunction->function(hit));
    };
}
} // namespace

void isaacsim::physics::manager::details::bindPhysicsSceneQuery(nb::module_& module)
{
    using namespace isaacsim::physics::manager;
    using namespace isaacsim::physics::registration;

    module.def(
        "raycast_closest",
        [](const Float3& origin, const Float3& unitDirection, float distance, bool bothSides)
        {
            RaycastHit hit;
            bool hasHit = raycastClosest(origin, unitDirection, distance, hit, bothSides);
            return std::make_pair(hasHit, hit);
        },
        nb::arg("origin"), nb::arg("unit_direction"), nb::arg("distance"), nb::arg("both_sides"),
        R"doc(Return the closest hit along a ray.

Exceptions raised by a backend query propagate and skip later backends.

Args:
    origin: Ray origin ``(x, y, z)`` in world coordinates.
    unit_direction: Normalized direction ``(x, y, z)``.
    distance: Maximum distance in scene length units. Must be nonnegative.
    both_sides: Whether both sides of mesh triangles take part in the query.

Returns:
    ``(hit_found, hit)``. ``hit`` holds the closest hit and is meaningful only when ``hit_found`` is True.)doc");
    module.def(
        "raycast_any",
        [](const Float3& origin, const Float3& unitDirection, float distance, bool bothSides)
        { return raycastAny(origin, unitDirection, distance, bothSides); },
        nb::arg("origin"), nb::arg("unit_direction"), nb::arg("distance"), nb::arg("both_sides"),
        R"doc(Return whether a ray hits any physics object.

Exceptions raised by a backend query propagate and skip later backends.

Args:
    origin: Ray origin ``(x, y, z)`` in world coordinates.
    unit_direction: Normalized direction ``(x, y, z)``.
    distance: Maximum distance in scene length units. Must be nonnegative.
    both_sides: Whether both sides of mesh triangles take part in the query.

Returns:
    True if the ray hits an object.)doc");
    module.def(
        "raycast_all",
        [](const Float3& origin, const Float3& unitDirection, float distance, nb::callable reportFunction, bool bothSides) {
            raycastAll(
                origin, unitDirection, distance, asReportFunction<RaycastHit>(std::move(reportFunction)), bothSides);
        },
        nb::arg("origin"), nb::arg("unit_direction"), nb::arg("distance"), nb::arg("report_function"),
        nb::arg("both_sides"),
        R"doc(Report every hit along a ray to a callback.

Exceptions raised by ``report_function`` or a backend query propagate and skip later backends.

Args:
    origin: Ray origin ``(x, y, z)`` in world coordinates.
    unit_direction: Normalized direction ``(x, y, z)``.
    distance: Maximum distance in scene length units. Must be nonnegative.
    report_function: Called with each hit. Return True to continue the current backend's traversal or False to
        stop it.
    both_sides: Whether both sides of mesh triangles take part in the query.)doc");
    module.def(
        "sweep_sphere_closest",
        [](float radius, const Float3& origin, const Float3& unitDirection, float distance, bool bothSides)
        {
            SweepHit hit;
            bool hasHit = sweepSphereClosest(radius, origin, unitDirection, distance, hit, bothSides);
            return std::make_pair(hasHit, hit);
        },
        nb::arg("radius"), nb::arg("origin"), nb::arg("unit_direction"), nb::arg("distance"), nb::arg("both_sides"),
        R"doc(Return the closest hit from sweeping a sphere.

Exceptions raised by a backend query propagate and skip later backends.

Args:
    radius: Sphere radius in scene length units. Must be nonnegative.
    origin: Initial sphere center ``(x, y, z)`` in world coordinates.
    unit_direction: Normalized direction ``(x, y, z)``.
    distance: Maximum distance in scene length units. Must be nonnegative.
    both_sides: Whether both sides of mesh triangles take part in the query.

Returns:
    ``(hit_found, hit)``. ``hit`` holds the closest hit and is meaningful only when ``hit_found`` is True.)doc");
    module.def(
        "sweep_sphere_any",
        [](float radius, const Float3& origin, const Float3& unitDirection, float distance, bool bothSides)
        { return sweepSphereAny(radius, origin, unitDirection, distance, bothSides); },
        nb::arg("radius"), nb::arg("origin"), nb::arg("unit_direction"), nb::arg("distance"), nb::arg("both_sides"),
        R"doc(Return whether sweeping a sphere hits any physics object.

Exceptions raised by a backend query propagate and skip later backends.

Args:
    radius: Sphere radius in scene length units. Must be nonnegative.
    origin: Initial sphere center ``(x, y, z)`` in world coordinates.
    unit_direction: Normalized direction ``(x, y, z)``.
    distance: Maximum distance in scene length units. Must be nonnegative.
    both_sides: Whether both sides of mesh triangles take part in the query.

Returns:
    True if the sphere hits an object.)doc");
    module.def(
        "sweep_sphere_all",
        [](float radius, const Float3& origin, const Float3& unitDirection, float distance, nb::callable reportFunction,
           bool bothSides)
        {
            sweepSphereAll(radius, origin, unitDirection, distance,
                           asReportFunction<SweepHit>(std::move(reportFunction)), bothSides);
        },
        nb::arg("radius"), nb::arg("origin"), nb::arg("unit_direction"), nb::arg("distance"),
        nb::arg("report_function"), nb::arg("both_sides"), R"doc(Report every hit from sweeping a sphere to a callback.

Exceptions raised by ``report_function`` or a backend query propagate and skip later backends.

Args:
    radius: Sphere radius in scene length units. Must be nonnegative.
    origin: Initial sphere center ``(x, y, z)`` in world coordinates.
    unit_direction: Normalized direction ``(x, y, z)``.
    distance: Maximum distance in scene length units. Must be nonnegative.
    report_function: Called with each hit. Return True to continue the current backend's traversal or False to
        stop it.
    both_sides: Whether both sides of mesh triangles take part in the query.)doc");
    module.def(
        "overlap_sphere",
        [](float radius, const Float3& position, nb::callable reportFunction)
        { return overlapSphere(radius, position, asReportFunction<OverlapHit>(std::move(reportFunction))); },
        nb::arg("radius"), nb::arg("position"), nb::arg("report_function"),
        R"doc(Report every physics object overlapping a sphere to a callback.

Exceptions raised by ``report_function`` or a backend query propagate and skip later backends.

Args:
    radius: Sphere radius in scene length units. Must be nonnegative.
    position: Sphere center ``(x, y, z)`` in world coordinates.
    report_function: Called with each hit. Return True to continue the current backend's traversal or False to
        stop it.

Returns:
    Sum of the overlap counts of all active backends. It can exceed the number of ``report_function`` calls.)doc");
    module.def(
        "overlap_sphere_any", [](float radius, const Float3& position) { return overlapSphereAny(radius, position); },
        nb::arg("radius"), nb::arg("position"), R"doc(Return whether a sphere overlaps any physics object.

Exceptions raised by a backend query propagate and skip later backends.

Args:
    radius: Sphere radius in scene length units. Must be nonnegative.
    position: Sphere center ``(x, y, z)`` in world coordinates.

Returns:
    True if the sphere overlaps an object.)doc");
    module.def(
        "overlap_box",
        [](const Float3& halfExtent, const Float3& position, const Float4& rotation, nb::callable reportFunction)
        { return overlapBox(halfExtent, position, rotation, asReportFunction<OverlapHit>(std::move(reportFunction))); },
        nb::arg("half_extent"), nb::arg("position"), nb::arg("rotation"), nb::arg("report_function"),
        R"doc(Report every physics object overlapping a box to a callback.

Exceptions raised by ``report_function`` or a backend query propagate and skip later backends.

Args:
    half_extent: Box half-extents in scene length units. Each component must be nonnegative.
    position: Box center ``(x, y, z)`` in world coordinates.
    rotation: Box orientation as an ``(x, y, z, w)`` quaternion.
    report_function: Called with each hit. Return True to continue the current backend's traversal or False to
        stop it.

Returns:
    Sum of the overlap counts of all active backends. It can exceed the number of ``report_function`` calls.)doc");
    module.def(
        "overlap_box_any",
        [](const Float3& halfExtent, const Float3& position, const Float4& rotation)
        { return overlapBoxAny(halfExtent, position, rotation); },
        nb::arg("half_extent"), nb::arg("position"), nb::arg("rotation"),
        R"doc(Return whether a box overlaps any physics object.

Exceptions raised by a backend query propagate and skip later backends.

Args:
    half_extent: Box half-extents in scene length units. Each component must be nonnegative.
    position: Box center ``(x, y, z)`` in world coordinates.
    rotation: Box orientation as an ``(x, y, z, w)`` quaternion.

Returns:
    True if the box overlaps an object.)doc");
    module.def(
        "sweep_box_closest",
        [](const Float3& halfExtent, const Float3& position, const Float4& rotation, const Float3& unitDirection,
           float distance, bool bothSides)
        {
            SweepHit hit;
            bool hasHit = sweepBoxClosest(halfExtent, position, rotation, unitDirection, distance, hit, bothSides);
            return std::make_pair(hasHit, hit);
        },
        nb::arg("half_extent"), nb::arg("position"), nb::arg("rotation"), nb::arg("unit_direction"),
        nb::arg("distance"), nb::arg("both_sides"), R"doc(Return the closest hit from sweeping a box.

Exceptions raised by a backend query propagate and skip later backends.

Args:
    half_extent: Box half-extents in scene length units. Each component must be nonnegative.
    position: Initial box center ``(x, y, z)`` in world coordinates.
    rotation: Box orientation as an ``(x, y, z, w)`` quaternion.
    unit_direction: Normalized direction ``(x, y, z)``.
    distance: Maximum distance in scene length units. Must be nonnegative.
    both_sides: Whether both sides of mesh triangles take part in the query.

Returns:
    ``(hit_found, hit)``. ``hit`` holds the closest hit and is meaningful only when ``hit_found`` is True.)doc");
    module.def(
        "sweep_box_any",
        [](const Float3& halfExtent, const Float3& position, const Float4& rotation, const Float3& unitDirection,
           float distance, bool bothSides)
        { return sweepBoxAny(halfExtent, position, rotation, unitDirection, distance, bothSides); },
        nb::arg("half_extent"), nb::arg("position"), nb::arg("rotation"), nb::arg("unit_direction"),
        nb::arg("distance"), nb::arg("both_sides"), R"doc(Return whether sweeping a box hits any physics object.

Exceptions raised by a backend query propagate and skip later backends.

Args:
    half_extent: Box half-extents in scene length units. Each component must be nonnegative.
    position: Initial box center ``(x, y, z)`` in world coordinates.
    rotation: Box orientation as an ``(x, y, z, w)`` quaternion.
    unit_direction: Normalized direction ``(x, y, z)``.
    distance: Maximum distance in scene length units. Must be nonnegative.
    both_sides: Whether both sides of mesh triangles take part in the query.

Returns:
    True if the box hits an object.)doc");
    module.def(
        "sweep_box_all",
        [](const Float3& halfExtent, const Float3& position, const Float4& rotation, const Float3& unitDirection,
           float distance, nb::callable reportFunction, bool bothSides)
        {
            sweepBoxAll(halfExtent, position, rotation, unitDirection, distance,
                        asReportFunction<SweepHit>(std::move(reportFunction)), bothSides);
        },
        nb::arg("half_extent"), nb::arg("position"), nb::arg("rotation"), nb::arg("unit_direction"), nb::arg("distance"),
        nb::arg("report_function"), nb::arg("both_sides"), R"doc(Report every hit from sweeping a box to a callback.

Exceptions raised by ``report_function`` or a backend query propagate and skip later backends.

Args:
    half_extent: Box half-extents in scene length units. Each component must be nonnegative.
    position: Initial box center ``(x, y, z)`` in world coordinates.
    rotation: Box orientation as an ``(x, y, z, w)`` quaternion.
    unit_direction: Normalized direction ``(x, y, z)``.
    distance: Maximum distance in scene length units. Must be nonnegative.
    report_function: Called with each hit. Return True to continue the current backend's traversal or False to
        stop it.
    both_sides: Whether both sides of mesh triangles take part in the query.)doc");
}
