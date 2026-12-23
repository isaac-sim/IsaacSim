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

.. _isaacsim-client-utils-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

All declarations are in the ``isaacsim::client::utils`` namespace. The prim and
semantics functions take a non-null simulation context
(``std::shared_ptr<isaacsim::common::interfaces::IContext>``) as their first
argument and throw ``std::invalid_argument`` for a null one. Failed context
operations throw ``isaacsim::common::interfaces::StatusError``. Link ``isaacsim::client-utils`` and,
when creating a local stage as below, ``isaacsim::context-usd``.

.. code-block:: cpp

    #include <isaacsim/client/utils/Context.hpp>
    #include <isaacsim/client/utils/Prim.hpp>
    #include <isaacsim/client/utils/Semantics.hpp>
    #include <isaacsim/context/usd/UsdContext.hpp>

    using namespace isaacsim::client::utils;

    auto context = isaacsim::context::usd::makeUsdContext();
    take(context->create()); // throws StatusError on failure

.. _isaacsim-client-utils-api-cpp-prim:

Prim
====

Prim functions traverse the hierarchy of the context. Paths are absolute USD
path strings (for example, ``"/World/Cube"``).

Path validation
---------------

``isValidPrimPath`` checks, without a context, whether a string is an absolute
prim path whose names are USD identifiers. It rejects the pseudo-root ``"/"``
and regular expressions:

.. code-block:: cpp

    isValidPrimPath("/World/Robot_0"); // true
    isValidPrimPath("/World/.*");      // false

Path search
-----------

``findMatchingPrimPaths`` matches a literal path or regex pattern against prims
in the context:

.. code-block:: cpp

    // All descendants of /World/Robot
    std::vector<std::string> paths =
        findMatchingPrimPaths(context, "/World/Robot", /*traverse=*/true);

    // Prims whose path matches a pattern, segment by segment
    std::vector<std::string> matches =
        findMatchingPrimPaths(context, ".*Cube.*", /*traverse=*/false);

BFS traversal
-------------

``getAllMatchingChildPrims`` collects every prim in a subtree that satisfies a
predicate.  ``getFirstMatchingChildPrim`` stops at the first match:

.. code-block:: cpp

    auto isMesh = [](const std::string& p) { return p.find("Mesh") != std::string::npos; };

    std::vector<std::string> meshes =
        getAllMatchingChildPrims(context, "/World", isMesh,
                                /*includeSelf=*/false,
                                /*maxDepth=*/std::nullopt);

    std::optional<std::string> first =
        getFirstMatchingChildPrim(context, "/World", isMesh);

``getFirstMatchingParentPrim`` searches up the parent chain and returns the first
ancestor that satisfies the predicate:

.. code-block:: cpp

    std::optional<std::string> root =
        getFirstMatchingParentPrim(context, "/World/Robot/Arm/Link",
                                   [](const std::string& p) { return p == "/World/Robot"; });

.. _isaacsim-client-utils-api-cpp-semantics:

Semantics
=========

Semantic labels are stored as ``SemanticsLabelsAPI`` multiple-apply schemas
keyed by taxonomy (default: ``"class"``).

.. code-block:: cpp

    // Add labels
    addLabels(context, "/World/Cube", "vehicle");
    addLabels(context, "/World/Cube", std::vector<std::string>{"vehicle", "car"}, "type");

    // Query labels (optionally including descendants)
    std::unordered_map<std::string, std::vector<std::string>> labels =
        getLabels(context, "/World/Cube", /*includeDescendants=*/false);
    // e.g. { "class": ["vehicle"], "type": ["vehicle", "car"] }

    // Remove specific labels
    removeLabels(context, "/World/Cube", "vehicle");
    removeLabels(context, "/World/Cube", std::vector<std::string>{"vehicle", "car"},
                 /*taxonomy=*/"type", /*includeDescendants=*/false);

    // Clear all labels; pass removeTaxonomies=true to also unapply the schema
    removeAllLabels(context, "/World/Cube", /*removeTaxonomies=*/false,
                    /*includeDescendants=*/false);

.. _isaacsim-client-utils-api-cpp-context:

Context
=======

``Context.hpp`` holds the helpers that the client modules use to access a
context only through the ``isaacsim.common.interfaces`` types:

* ``take`` returns the value of a ``Result`` by value or throws its failure as a
  ``StatusError``.
* ``requireContext`` rejects a null context.
* ``getDataInterface``, ``getPrimInterface`` and ``getStageInterface`` cast the
  context to ``IData``, ``IPrim`` or ``IStage``, and throw a
  ``StatusError`` with ``StatusCode::eNotSupported`` when the context does not have
  that capability.
* ``readChildren``, ``readStrings``, and ``readStringLists`` read generated
  attributes such as ``usd-children`` and ``usd-prim-type`` for a batch of
  prims. An empty batch returns an empty list without accessing the context,
  even a null one.

.. code-block:: cpp

    take(getPrimInterface(context).definePrim("/World/Cube", "Cube"));
    std::vector<std::vector<std::string>> roots = readChildren(context, { "/" });
    std::vector<std::string> types = readStrings(context, { "/World/Cube" }, "usd-prim-type");
