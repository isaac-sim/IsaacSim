..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-usd-openusd-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/usd/openusd/Usd.hpp``. Link ``isaacsim::usd-openusd``. All declarations are in
the ``isaacsim::usd::openusd`` namespace.

.. code-block:: cpp

    #include <isaacsim/usd/openusd/Usd.hpp>
    #include <cmath>

    using namespace isaacsim::usd::openusd;

The :ref:`createStage <isaacsim-usd-openusd-api-cpp-stage>` and :ref:`openStage
<isaacsim-usd-openusd-api-cpp-stage>` functions return an opaque ``int64_t`` handle that identifies
the stage. Pass this handle to every subsequent call. A value of ``-1`` indicates failure or an
invalid stage.

.. _isaacsim-usd-openusd-api-cpp-stage:

Stage
=====

``createStage`` and ``openStage`` return an opaque stage identifier. Every other function in this
section takes that identifier as its first argument. All prim paths are absolute ``SdfPath`` strings
(for example, ``"/World/Prim"``).

.. code-block:: cpp

    // Create a new, empty in-memory stage.
    int64_t stageId = createStage();

    bool valid = isStageValid(stageId);

To edit an existing file, initialize the stage with ``openStage("/path/to/scene.usd")`` in place
of ``createStage()``.

Authoring prims
---------------

.. code-block:: cpp

    // Define a prim, creating any missing ancestors as untyped prims.
    definePrim(stageId, "/World/Prim", "Xform");

    // Move a prim to a new path.
    auto [ok, newPath] = movePrim(stageId, "/World/Prim", "/World/NewName");

    // Remove the moved prim and its descendants.
    if (ok)
    {
        removePrim(stageId, newPath);
    }

    // Add a USD reference arc, defining the prim first if it does not exist.
    addReferenceToStage(stageId, "/World/Prim", "/path/to/prim.usd", "Xform");

Traversal
---------

``traversePrim`` visits every prim in the subtree rooted at ``path``. Return ``false`` from the
callback to stop early:

.. code-block:: cpp

    traversePrim(stageId, "/World",
        [](const std::string& primPath) -> bool
        {
            // process primPath ...
            return true; // continue
        });

    // Find prims whose full path starts with a match of an ECMAScript regular expression.
    std::vector<std::string> matches =
        findMatchingPrimPaths(stageId, ".*Prim.*", /*traverse=*/true);

Stage metadata
--------------

.. code-block:: cpp

    // Physical units.
    auto [metersPerUnit, kilogramsPerUnit] = getStageUnits(stageId);
    setStageUnits(stageId, /*metersPerUnit=*/0.01f);   // cm, leave kg unchanged

    // Up-axis.
    std::string upAxis = getStageUpAxis(stageId);      // "Y" or "Z"
    setStageUpAxis(stageId, "Z");

    // Time code range and playback rate.
    auto [start, end, fps] = getStageTimeCode(stageId);
    setStageTimeCode(stageId,
                     /*startTimeCode=*/0.0f,
                     /*endTimeCode=*/240.0f,
                     /*timeCodesPerSecond=*/60.0f);

Stage representation
--------------------

``generateStageRepresentation`` produces a human-readable summary of the stage hierarchy. Supported
``mode`` values are ``"tree"`` (indented parent-child tree) and ``"list"`` (flat list of paths):

.. code-block:: cpp

    std::string tree = generateStageRepresentation(stageId, "tree");
    std::string list = generateStageRepresentation(stageId, "list");

.. _isaacsim-usd-openusd-api-cpp-sdfpath:

SdfPath
=======

.. code-block:: cpp

    bool validPath = isValidPathString("/World/Prim");    // true
    bool invalidPath = isValidPathString("/World//Prim"); // false

.. _isaacsim-usd-openusd-api-cpp-prim:

Prim
====

Validity and hierarchy
----------------------

.. code-block:: cpp

    bool exists   = isPrimValid(stageId, "/World/Prim");
    std::string name     = getName(stageId, "/World/Prim");   // "Prim"
    std::string typeName = getTypeName(stageId, "/World/Prim"); // e.g. "Xform"
    std::string parent   = getParent(stageId, "/World/Prim");   // "/World"
    std::vector<std::string> children = getChildren(stageId, "/World");

Schema type and API schemas
---------------------------

``isA`` tests whether a prim's type is or derives from a given schema type. ``hasApi``,
``applyApi``, and ``removeApi`` operate on applied API schemas. Pass a non-empty ``instanceName``
for multiple-apply schemas:

.. code-block:: cpp

    bool isMesh = isA(stageId, "/World/Mesh", "Mesh");

    bool hasPhysics = hasApi(stageId, "/World/Prim", "PhysicsRigidBodyAPI");

    // Single-apply API schema.
    applyApi(stageId, "/World/Prim", "PhysicsRigidBodyAPI");

    // Multiple-apply API schema (e.g. material binding).
    applyApi(stageId, "/World/Prim", "MaterialBindingAPI", "preview");
    removeApi(stageId, "/World/Prim", "MaterialBindingAPI", "preview");

    std::vector<std::string> schemas = getAppliedSchemas(stageId, "/World/Prim");

Variants
--------

``getVariants`` returns either the selected variant per set (``selection=true``) or all available
variants (``selection=false``):

.. code-block:: cpp

    // Query the current selection.
    auto selected = getVariants(stageId, "/World/Asset", /*selection=*/true);
    // { "lod": ["high"], "color": ["red"] }

    // Query all available variants.
    auto available = getVariants(stageId, "/World/Asset", /*selection=*/false);
    // { "lod": ["low", "medium", "high"], "color": ["red", "blue"] }

    // Apply a variant selection.
    setVariants(stageId, "/World/Asset", { {"lod", {"low"}} });

.. _isaacsim-usd-openusd-api-cpp-attribute:

Prim Attribute
==============

Creating and removing attributes
---------------------------------

.. code-block:: cpp

    // Create a "float" attribute named "mass" on the prim.
    bool created = createPrimAttribute(stageId, "/World/Prim", "mass", "float");

    // Remove it.
    bool removed = removePrimAttribute(stageId, "/World/Prim", "mass");

Inspecting attributes
----------------------

.. code-block:: cpp

    std::string attributeTypeName =
        getPrimAttributeTypeName(stageId, "/World/Prim", "mass"); // "float"

    std::vector<std::string> attrNames =
        getPrimAttributeNames(stageId, "/World/Prim");

Reading and writing values
---------------------------

``getPrimAttributeValues`` and ``setPrimAttributeValues`` operate on multiple prims in a single call
to minimize USD round trips:

.. code-block:: cpp

    std::vector<std::string> cubePaths = { "/World/Cube1", "/World/Cube2" };

    // Read "size" from both prims.
    auto values = getPrimAttributeValues(stageId, cubePaths, "size");

    if (auto* arr = std::get_if<array::Array>(&values))
    {
        // Numeric attribute - process arr ...
    }

    // Write new values to both prims.
    array::Array newSizes(std::vector<float>{ 1.0f, 2.0f });
    std::vector<bool> success = setPrimAttributeValues(stageId, cubePaths, "size", newSizes);

A numeric read returns one row per prim, so every prim's value must have the same shape. A read of
arrays of different lengths, such as the ``points`` of meshes with different vertex counts, throws
``isaacsim::common::interfaces::StatusError`` with ``StatusCode::eInvalidArgument`` and the
``incompatible_rows`` detail, which ``isaacsim::common::interfaces::details::isIncompatibleRows()``
tests; read such prims one at a time. Text beside numbers is refused the same way, while numeric
values of one shape and different element types are converted to the first prim's type.
``getPrimPropertyMetadata`` reads numeric metadata the same way.

.. _isaacsim-usd-openusd-api-cpp-xform:

Xform
=====

All Xform functions operate on **Xformable** prims (for example, ``Xform`` and ``Mesh``).
Translations and positions use ``[x, y, z]`` order. Orientations are quaternions in
``[x, y, z, w]`` order. Scale vectors use ``[sx, sy, sz]`` order.

The setters, ``setXformLocalScales``, ``setXformLocalPoses``, ``setXformWorldPoses`` and
``setXformLocalMatrices``, take a prim whose ops are in the canonical order ``[xformOp:translate,
xformOp:orient, xformOp:scale]`` and throw ``std::invalid_argument`` for any other prim, such as one
with only a matrix op. The examples in this section define their own prims at paths the stage does
not use yet, and give them the canonical ops with ``resetXformOpProperties``. Do not call
``resetXformOpProperties`` on an existing prim to meet the requirement: it discards the values of
rotate and matrix ops and the ``!resetXformStack!`` entry, which changes the prim's pose.

Scales
------

.. code-block:: cpp

    // New prims at paths the stage does not use yet.
    std::vector<std::string> paths = { "/World/XformA", "/World/XformB" };
    for (const auto& path : paths)
    {
        definePrim(stageId, path, "Xform");
        // A new Xform has no transform ops: add the canonical translate, orient and scale ops.
        resetXformOpProperties(stageId, path);
    }

    // Read local scales - returns an Array of shape (N, 3).
    array::Array scales = getXformLocalScales(stageId, paths);

    // Write local scales - preserves the existing local translation and rotation.
    array::Array newScales(std::vector<std::vector<double>>{ { 2.0, 3.0, 4.0 },
                                                             { 5.0, 6.0, 7.0 } });
    setXformLocalScales(stageId, paths, newScales);

Local poses
-----------

``getXformLocalPoses`` returns a tuple of two arrays: the translations (shape ``(N, 3)``) and the
orientations (shape ``(N, 4)``).

``setXformLocalPoses`` accepts optional translations and orientations. Pass ``std::nullopt`` to
leave a component unchanged. The function always preserves the existing local scale.

.. code-block:: cpp

    // Read local poses.
    auto [translations, orientations] = getXformLocalPoses(stageId, paths);
    auto t = translations.get<std::vector<std::vector<double>>>();  // [x, y, z]
    auto q = orientations.get<std::vector<std::vector<double>>>(); // [x, y, z, w]

    // Write both translation and orientation.
    array::Array newTranslations(std::vector<std::vector<double>>{ { 1.0, 2.0, 3.0 },
                                                                   { 4.0, 5.0, 6.0 } });
    array::Array newOrientations(std::vector<std::vector<double>>{ { 0.0, 0.0, 0.0, 1.0 },
                                                                   { 0.0, 0.0, 0.0, 1.0 } });
    setXformLocalPoses(stageId, paths, newTranslations, newOrientations);

World poses
-----------

``getXformWorldPoses`` returns the same tuple layout as ``getXformLocalPoses`` but in world space.
``setXformWorldPoses`` calculates the necessary local transform that puts the prim at the requested
world pose. The function preserves the existing local scale.

.. code-block:: cpp

    // Read world poses.
    auto [positions, worldOrientations] = getXformWorldPoses(stageId, paths);

    // Move both prims to new world positions, keeping their current orientations.
    array::Array newPositions(std::vector<std::vector<double>>{ { 10.0, 0.0, 0.0 },
                                                                {  0.0, 5.0, 0.0 } });
    setXformWorldPoses(stageId, paths, newPositions, std::nullopt);

    // Set world orientation only.
    const double s = std::sqrt(2.0) / 2.0;          // 90° around Z
    array::Array zRotation(std::vector<std::vector<double>>{ { 0.0, 0.0, s, s } });
    setXformWorldPoses(stageId, { "/World/XformA" }, std::nullopt, zRotation);

Matrices
--------

``getXformLocalMatrices`` and ``getXformWorldMatrices`` return one row-major 4x4 matrix per prim
(shape ``(N, 16)``, float64) in USD's row-vector convention, with the translation in the last row.
The world matrices honor transform stack resets, which ``getXformResetXformStacks`` reports per
prim and ``setXformResetXformStacks`` sets by adding or removing ``!resetXformStack!`` at the start of
the prim's ``xformOpOrder``; a prim that is not Xformable can only be set not to reset.
``setXformLocalMatrices`` factors each matrix into the translate, orient and scale ops, so it
needs the canonical transform ops order and drops shear. It keeps the signs of the authored scale
where the matrix allows, and does not rewrite an op whose value is unchanged, so a matrix that only
moves a prim leaves its orient and scale ops as authored. A matrix that is not finite, not affine
(last column (0, 0, 0, 1)) or singular is refused, and nothing is written.

.. code-block:: cpp

    array::Array locals = getXformLocalMatrices(stageId, paths);
    array::Array worlds = getXformWorldMatrices(stageId, paths);
    std::vector<bool> resets = getXformResetXformStacks(stageId, paths);
    setXformResetXformStacks(stageId, paths, resets);

    // Write the local matrices back: the translate, orient and scale ops keep their values.
    setXformLocalMatrices(stageId, paths, locals);

Save and close the stage
========================

Save the root layer if you want to keep the edits, then release the stage identifier:

.. code-block:: cpp

    bool saved = saveStage(stageId, "/path/to/output.usd");
    bool closed = closeStage(stageId);
