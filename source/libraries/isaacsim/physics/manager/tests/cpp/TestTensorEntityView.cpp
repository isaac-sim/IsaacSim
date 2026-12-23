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

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Metadata.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/TensorTypes.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace isaacsim::physics::manager;
using namespace isaacsim::physics::registration;

namespace
{

// Concrete subclass for testing — exposes the protected `registerImplementation` /
// `registerMetadata` calls and lets tests stage callbacks.
class TestableEntityView : public EntityView
{
public:
    explicit TestableEntityView(std::vector<std::string> paths) : EntityView(std::move(paths))
    {
    }

    using EntityView::registerImplementation;
    using EntityView::registerMetadata;
};

// Holds a float buffer and hands out arrays viewing it, standing in for a provider that reads into
// storage it owns.
class OwnedFloatTensor
{
public:
    std::vector<float> storage;
    std::vector<int64_t> shape;

    OwnedFloatTensor(std::vector<float> data, std::vector<int64_t> dimensions)
        : storage(std::move(data)), shape(std::move(dimensions))
    {
    }

    array::Array array() const
    {
        return array::Array::fromBuffer(
            std::shared_ptr<std::byte[]>(
                std::shared_ptr<void>{}, reinterpret_cast<std::byte*>(const_cast<float*>(storage.data()))),
            storage.size() * sizeof(float), array::Shape(shape), array::Dtype::Float32(), array::Device::Cpu());
    }
};

// Stubs for registrations whose callback is never invoked: these cases only exercise discoverability
// and the specification gates. A read must produce an array, so the read stubs throw rather than
// fabricate one.
const auto g_kUnusedGet = [](const std::optional<array::Array>&, const std::optional<array::Array>&) -> array::Array
{ throw std::logic_error("unused get callback invoked"); };
const auto g_kUnusedSet = [](const array::Array&, const std::optional<array::Array>&) {};
const auto g_kUnusedMultiGet = [](const std::optional<array::Array>&,
                                  const std::optional<std::vector<array::Array>>&) -> std::vector<array::Array>
{ throw std::logic_error("unused multi-get callback invoked"); };
const auto g_kUnusedMultiSet = [](const std::vector<array::Array>&, const std::optional<array::Array>&) {};

TensorSpecification makeFloat32Specification(bool indexedRead = false, bool indexedWrite = false, bool maskedWrite = false)
{
    TensorSpecification specification;
    specification.dtype = array::Dtype::Float32();
    specification.device = array::Device::Cpu();
    specification.supports = true;
    specification.supportsIndexedRead = indexedRead;
    specification.supportsIndexedWrite = indexedWrite;
    specification.supportsMaskedWrite = maskedWrite;
    return specification;
}

} // namespace

//=============================================================================
// TEST: construction
//=============================================================================
TEST_CASE("EntityView: construction stores the path list and count")
{
    SUBCASE("Default construction — empty paths, zero count")
    {
        TestableEntityView view({});
        REQUIRE(view.getPrimPathPatterns().empty());
        REQUIRE(view.getEntityCount() == 0);
    }

    SUBCASE("Path list construction stores the paths")
    {
        std::vector<std::string> paths{ "/World/robot_0", "/World/robot_1", "/World/robot_2" };
        TestableEntityView view(paths);
        REQUIRE(view.getPrimPathPatterns().size() == 3);
        REQUIRE(view.getPrimPathPatterns()[0] == "/World/robot_0");
        REQUIRE(view.getPrimPathPatterns()[2] == "/World/robot_2");
    }

    SUBCASE("Without resolved paths, the construction paths name the rows")
    {
        EntityView view(std::vector<std::string>{ "/World/robot_.*" });
        REQUIRE(view.getResolvedPrimPaths() == std::vector<std::string>{ "/World/robot_.*" });
    }

    SUBCASE("A provider view keeps its patterns apart from the resolved paths in row order")
    {
        EntityView view(std::vector<std::string>{ "/World/robot_.*" },
                        std::vector<std::string>{ "/World/robot_1", "/World/robot_0" });
        REQUIRE(view.getPrimPathPatterns() == std::vector<std::string>{ "/World/robot_.*" });
        REQUIRE(view.getResolvedPrimPaths() == std::vector<std::string>{ "/World/robot_1", "/World/robot_0" });
    }

    SUBCASE("An empty resolved list means the view resolved no prims")
    {
        EntityView view(std::vector<std::string>{ "/World/missing" }, std::vector<std::string>{});
        REQUIRE(view.getResolvedPrimPaths().empty());
    }

    SUBCASE("setEntityCount updates the resolved-entity count")
    {
        TestableEntityView view({});
        REQUIRE(view.getEntityCount() == 0);
        view.setEntityCount(42);
        REQUIRE(view.getEntityCount() == 42);
    }
}

//=============================================================================
// TEST: registerImplementation + listImplementations + hasImplementation + getImplementationSpecification
//=============================================================================
TEST_CASE("EntityView: implementation registration discoverability")
{
    TestableEntityView view({});

    SUBCASE("Initial state — no implementations")
    {
        REQUIRE(view.listImplementations(ImplementationKind::eGet).empty());
        REQUIRE(view.listImplementations(ImplementationKind::eSet).empty());
        REQUIRE_FALSE(view.hasImplementation("dof-position", ImplementationKind::eGet));
    }

    SUBCASE("registerImplementation publishes the implementation name + specification")
    {
        TensorSpecification specification = makeFloat32Specification(/*indexedRead=*/true);
        specification.shapeHint = { -1, 7 };
        bool first = view.registerImplementation("dof-position", GetImplementationFunction(g_kUnusedGet), specification);
        REQUIRE(first == true);
        REQUIRE(view.hasImplementation("dof-position", ImplementationKind::eGet));
        REQUIRE_FALSE(view.hasImplementation("dof-position", ImplementationKind::eSet));

        TensorSpecification retrieved = view.getImplementationSpecification("dof-position", ImplementationKind::eGet);
        REQUIRE(retrieved.dtype == array::Dtype::Float32());
        REQUIRE(retrieved.supportsIndexedRead == true);
        REQUIRE(retrieved.shapeHint.size() == 2);
        REQUIRE(retrieved.shapeHint[0] == -1);
        REQUIRE(retrieved.shapeHint[1] == 7);

        auto getImplementations = view.listImplementations(ImplementationKind::eGet);
        REQUIRE(getImplementations.size() == 1);
        REQUIRE(getImplementations[0] == "dof-position");
    }

    SUBCASE("Get and Set kinds are tracked independently")
    {
        view.registerImplementation("dof-position", GetImplementationFunction(g_kUnusedGet), makeFloat32Specification());
        view.registerImplementation("dof-position", SetImplementationFunction(g_kUnusedSet),
                                    makeFloat32Specification(/*indexedRead=*/false, /*indexedWrite=*/true));

        REQUIRE(view.hasImplementation("dof-position", ImplementationKind::eGet));
        REQUIRE(view.hasImplementation("dof-position", ImplementationKind::eSet));

        REQUIRE(view.listImplementations(ImplementationKind::eGet).size() == 1);
        REQUIRE(view.listImplementations(ImplementationKind::eSet).size() == 1);

        // Get and Set specifications are stored separately.
        auto getSpecification = view.getImplementationSpecification("dof-position", ImplementationKind::eGet);
        auto setSpecification = view.getImplementationSpecification("dof-position", ImplementationKind::eSet);
        REQUIRE(getSpecification.supportsIndexedWrite == false);
        REQUIRE(setSpecification.supportsIndexedWrite == true);
    }

    SUBCASE("hasImplementation returns false for missing names regardless of kind")
    {
        view.registerImplementation("dof-position", GetImplementationFunction(g_kUnusedGet), makeFloat32Specification());
        REQUIRE_FALSE(view.hasImplementation("dof-velocity", ImplementationKind::eGet));
        REQUIRE_FALSE(view.hasImplementation("dof-velocity", ImplementationKind::eSet));
    }

    SUBCASE("getImplementationSpecification for an unknown implementation throws std::out_of_range")
    {
        // Callers must `hasImplementation(...)` first — `getImplementationSpecification` doesn't
        // silently return a default; an unknown implementation is a bug worth
        // surfacing as an exception.
        REQUIRE_THROWS_AS(
            view.getImplementationSpecification("nonexistent", ImplementationKind::eGet), std::out_of_range);
    }

    SUBCASE("single and multi GET callbacks cannot share one registration identity")
    {
        view.registerImplementation("shared-name", GetImplementationFunction(g_kUnusedGet), makeFloat32Specification());
        REQUIRE_THROWS_AS(view.registerImplementation("shared-name", GetMultiImplementationFunction(g_kUnusedMultiGet),
                                                      makeFloat32Specification()),
                          std::invalid_argument);

        TestableEntityView reverseView({});
        reverseView.registerImplementation(
            "shared-name", GetMultiImplementationFunction(g_kUnusedMultiGet), makeFloat32Specification());
        REQUIRE_THROWS_AS(reverseView.registerImplementation(
                              "shared-name", GetImplementationFunction(g_kUnusedGet), makeFloat32Specification()),
                          std::invalid_argument);
    }

    SUBCASE("single and multi SET callbacks cannot share one registration identity")
    {
        view.registerImplementation(
            "shared-name", SetMultiImplementationFunction(g_kUnusedMultiSet), makeFloat32Specification());
        REQUIRE_THROWS_AS(view.registerImplementation(
                              "shared-name", SetImplementationFunction(g_kUnusedSet), makeFloat32Specification()),
                          std::invalid_argument);

        TestableEntityView reverseView({});
        reverseView.registerImplementation(
            "shared-name", SetImplementationFunction(g_kUnusedSet), makeFloat32Specification());
        REQUIRE_THROWS_AS(
            reverseView.registerImplementation(
                "shared-name", SetMultiImplementationFunction(g_kUnusedMultiSet), makeFloat32Specification()),
            std::invalid_argument);
    }

    SUBCASE("registering a name again replaces it and returns false for every overload")
    {
        const auto withShape = [](std::vector<int64_t> shapeHint)
        {
            TensorSpecification specification = makeFloat32Specification();
            specification.shapeHint = std::move(shapeHint);
            return specification;
        };
        // Each callback records which registration served the call.
        int served = 0;
        const auto getServedBy = [&served](int registration)
        {
            return GetImplementationFunction(
                [&served, registration](const std::optional<array::Array>&, const std::optional<array::Array>&)
                {
                    served = registration;
                    return array::Array(1.f);
                });
        };
        const auto setServedBy = [&served](int registration)
        {
            return SetImplementationFunction(
                [&served, registration](const array::Array&, const std::optional<array::Array>&)
                { served = registration; });
        };
        const auto getMultiServedBy = [&served](int registration)
        {
            return GetMultiImplementationFunction(
                [&served, registration](
                    const std::optional<array::Array>&, const std::optional<std::vector<array::Array>>&)
                {
                    served = registration;
                    return std::vector<array::Array>{};
                });
        };
        const auto setMultiServedBy = [&served](int registration)
        {
            return SetMultiImplementationFunction(
                [&served, registration](const std::vector<array::Array>&, const std::optional<array::Array>&)
                { served = registration; });
        };

        REQUIRE(view.registerImplementation("get", getServedBy(1), withShape({ 1 })));
        REQUIRE_FALSE(view.registerImplementation("get", getServedBy(2), withShape({ 2 })));
        REQUIRE(view.getImplementationSpecification("get", ImplementationKind::eGet).shapeHint ==
                std::vector<int64_t>{ 2 });
        served = 0;
        view.getData("get", std::nullopt, std::nullopt);
        REQUIRE(served == 2);

        REQUIRE(view.registerImplementation("set", setServedBy(1), withShape({ 1 })));
        REQUIRE_FALSE(view.registerImplementation("set", setServedBy(2), withShape({ 2 })));
        REQUIRE(view.getImplementationSpecification("set", ImplementationKind::eSet).shapeHint ==
                std::vector<int64_t>{ 2 });
        served = 0;
        view.setData("set", array::Array(1.f), std::nullopt);
        REQUIRE(served == 2);

        REQUIRE(view.registerImplementation("multi-get", getMultiServedBy(1), withShape({ 1 })));
        REQUIRE_FALSE(view.registerImplementation(
            "multi-get", getMultiServedBy(2), std::vector<TensorSpecification>{ withShape({ 2 }), withShape({ 3 }) }));
        REQUIRE(view.getImplementationSpecification("multi-get", ImplementationKind::eGet).shapeHint ==
                std::vector<int64_t>{ 2 });
        REQUIRE(view.getMultiImplementationSpecifications("multi-get", ImplementationKind::eGet).size() == 2);
        served = 0;
        view.getDataMulti("multi-get", std::nullopt, std::nullopt);
        REQUIRE(served == 2);

        REQUIRE(view.registerImplementation("multi-set", setMultiServedBy(1), withShape({ 1 })));
        REQUIRE_FALSE(view.registerImplementation("multi-set", setMultiServedBy(2), withShape({ 2 })));
        REQUIRE(view.getImplementationSpecification("multi-set", ImplementationKind::eSet).shapeHint ==
                std::vector<int64_t>{ 2 });
        served = 0;
        view.setDataMulti("multi-set", std::vector<array::Array>{}, std::nullopt);
        REQUIRE(served == 2);

        REQUIRE(view.registerMetadata("count", MetadataImplementationFunction([] { return Metadata(int64_t{ 1 }); })));
        REQUIRE_FALSE(
            view.registerMetadata("count", MetadataImplementationFunction([] { return Metadata(int64_t{ 2 }); })));
        REQUIRE(std::get<int64_t>(view.getMetadata("count")) == 2);
    }
}

//=============================================================================
// TEST: getData / setData round-trip — the GetImplementationFunction / SetImplementationFunction callbacks
// fire and receive the right array arguments.
//=============================================================================
TEST_CASE("EntityView: getData / setData dispatch to registered callback")
{
    TestableEntityView view({});

    SUBCASE("getData invokes the registered callback and returns its array")
    {
        OwnedFloatTensor result({ 1.0f, 2.0f, 3.0f }, { 3 });

        bool called = false;
        view.registerImplementation("dof-position",
                                    GetImplementationFunction(
                                        [&](const std::optional<array::Array>& /*indices*/,
                                            const std::optional<array::Array>& /*output*/) -> array::Array
                                        {
                                            called = true;
                                            return result.array();
                                        }),
                                    makeFloat32Specification());

        const array::Array returned = view.getData("dof-position");
        REQUIRE(called == true);
        REQUIRE(returned.dtype() == array::Dtype::Float32());
        REQUIRE(returned.ndim() == 1);
        REQUIRE(returned.shape()[0] == 3);
        REQUIRE(returned.data() == result.storage.data());
    }

    SUBCASE("setData forwards data + indices to the callback verbatim")
    {
        std::optional<array::Array> capturedData;
        std::optional<array::Array> capturedIndices;
        view.registerImplementation("dof-position",
                                    SetImplementationFunction(
                                        [&](const array::Array& data, const std::optional<array::Array>& indices)
                                        {
                                            capturedData = data;
                                            capturedIndices = indices;
                                        }),
                                    makeFloat32Specification(/*indexedRead=*/false, /*indexedWrite=*/true));

        const array::Array data(std::vector<float>{ 4.0f, 5.0f, 6.0f });
        const array::Array indices(std::vector<int32_t>{ 7, 11 });

        view.setData("dof-position", data, indices);
        REQUIRE(capturedData.has_value());
        REQUIRE(capturedData->data() == data.data());
        REQUIRE(capturedData->ndim() == 1);
        REQUIRE(capturedData->shape()[0] == 3);
        REQUIRE(capturedIndices.has_value());
        REQUIRE(capturedIndices->ndim() == 1);
        REQUIRE(capturedIndices->shape()[0] == 2);
    }

    SUBCASE("an omitted selection reaches the callback as std::nullopt")
    {
        OwnedFloatTensor result({ 1.0f }, { 1 });
        bool sawSelection = true;
        view.registerImplementation("dof-position",
                                    GetImplementationFunction(
                                        [&](const std::optional<array::Array>& indices,
                                            const std::optional<array::Array>& /*output*/) -> array::Array
                                        {
                                            sawSelection = indices.has_value();
                                            return result.array();
                                        }),
                                    makeFloat32Specification());

        view.getData("dof-position");
        REQUIRE(sawSelection == false);
    }

    SUBCASE("getData on an unknown implementation throws std::out_of_range")
    {
        REQUIRE_THROWS_AS(view.getData("nonexistent"), std::out_of_range);
    }

    SUBCASE("setData on an unknown implementation throws std::out_of_range")
    {
        REQUIRE_THROWS_AS(view.setData("nonexistent", array::Array(std::vector<float>{ 1.0f })), std::out_of_range);
    }
}

//=============================================================================
// TEST: registerMetadata + getMetadata
//=============================================================================
TEST_CASE("EntityView: metadata registration")
{
    TestableEntityView view({});

    SUBCASE("getMetadata for an unregistered implementation returns a default Metadata")
    {
        Metadata metadata = view.getMetadata("dof-position");
        // Default Metadata is a "value-not-set" sentinel; no guarantee on
        // what the variant holds, just that the call doesn't throw.
        static_cast<void>(metadata);
    }

    SUBCASE("listMetadata names the metadata providers only")
    {
        REQUIRE(view.listMetadata().empty());
        view.registerMetadata("num-dofs", MetadataImplementationFunction([] { return Metadata(int64_t{ 3 }); }));
        view.registerMetadata("dof-names", MetadataImplementationFunction([] { return Metadata(std::string("a")); }));
        auto names = view.listMetadata();
        std::sort(names.begin(), names.end());
        REQUIRE(names == std::vector<std::string>{ "dof-names", "num-dofs" });
        REQUIRE(view.listImplementations(ImplementationKind::eGet).empty());
    }

    SUBCASE("registered metadata callback fires on getMetadata")
    {
        Metadata payload;
        // Stash an int into the metadata variant — the exact value isn't
        // semantically important; we just want to verify round-trip.
        payload = Metadata(int64_t{ 42 });

        bool called = false;
        view.registerMetadata("dof-position", MetadataImplementationFunction(
                                                  [&]() -> Metadata
                                                  {
                                                      called = true;
                                                      return payload;
                                                  }));

        Metadata returned = view.getMetadata("dof-position");
        REQUIRE(called == true);
        // The variant should now hold our value. Cast through the int64
        // accessor used by the legacy adapter.
        // (Metadata's value-type accessors are tested in the variant's own
        // unit suite; this test pins only the dispatch round-trip.)
        static_cast<void>(returned);
    }
}

//=============================================================================
// TEST: shape-specification advertising — `supports=false` is functionally equivalent
// to "not registered" for callers. `hasImplementation` returns false for them, so the
// API surface stays uniform across engines without false omissions.
//=============================================================================
TEST_CASE("EntityView: TensorSpecification supports flag hides the implementation from hasImplementation")
{
    TestableEntityView view({});

    TensorSpecification unsupported = makeFloat32Specification();
    unsupported.supports = false;
    view.registerImplementation("spatial-tendon-stiffness", GetImplementationFunction(g_kUnusedGet), unsupported);

    // Callers see this implementation as unavailable — the contract is "registered
    // with supports=false" == "not registered" from the consumer side.
    REQUIRE_FALSE(view.hasImplementation("spatial-tendon-stiffness", ImplementationKind::eGet));
    // Calling get/set on a supports=false implementation raises so callers don't
    // silently get bad data.
    REQUIRE_THROWS_AS(view.getData("spatial-tendon-stiffness"), std::runtime_error);
}

//=============================================================================
// TEST: device
//=============================================================================
TEST_CASE("EntityView: device defaults to host and round-trips")
{
    EntityView view;

    SUBCASE("an unset device reports host memory")
    {
        REQUIRE(view.getDevice() == array::Device::Cpu());
    }

    SUBCASE("a stored device is reported back")
    {
        view.setDevice(array::Device::Cuda(3));
        REQUIRE(view.getDevice() == array::Device::Cuda(3));
        view.setDevice(array::Device::Cpu());
        REQUIRE(view.getDevice() == array::Device::Cpu());
    }

    SUBCASE("an engine view may report a device it resolves on each access")
    {
        // The accessor is virtual so an engine that only learns its device once stepping has begun is
        // still observed correctly through a base reference.
        class LateDeviceView : public EntityView
        {
        public:
            array::Device getDevice() const noexcept override
            {
                return resolved;
            }
            array::Device resolved{ array::Device::Cpu() };
        };

        LateDeviceView engineView;
        const EntityView& asBase = engineView;
        REQUIRE(asBase.getDevice() == array::Device::Cpu());
        engineView.resolved = array::Device::Cuda(7);
        REQUIRE(asBase.getDevice() == array::Device::Cuda(7));
    }
}

//=============================================================================
// TEST: every engine write through a view raises the engine generation before and after it
//=============================================================================
TEST_CASE("EntityView: setData and setDataMulti raise the engine generation on entry and on exit")
{
    const auto generation = [] { return isaacsim::physics::manager::details::engineGeneration(); };
    TestableEntityView view({});
    std::optional<uint64_t> during;
    bool throws = false;
    view.registerImplementation("velocities",
                                SetImplementationFunction(
                                    [&](const array::Array&, const std::optional<array::Array>&)
                                    {
                                        during = generation();
                                        if (throws)
                                        {
                                            throw std::runtime_error("engine failure");
                                        }
                                    }),
                                makeFloat32Specification());
    view.registerImplementation(
        "dof-limits",
        SetMultiImplementationFunction([&](const std::vector<array::Array>&, const std::optional<array::Array>&)
                                       { during = generation(); }),
        makeFloat32Specification());

    const auto before = generation();
    view.setData("velocities", array::Array(std::vector<float>{ 1.0f }), std::nullopt);
    REQUIRE(during.has_value());
    CHECK_GT(*during, before);
    CHECK_GT(generation(), *during);

    const auto beforeMulti = generation();
    view.setDataMulti("dof-limits", { array::Array(std::vector<float>{ 1.0f }) }, std::nullopt);
    CHECK_GT(*during, beforeMulti);
    CHECK_GT(generation(), *during);

    // A write that throws may have changed the engine before it failed.
    throws = true;
    const auto beforeFailure = generation();
    CHECK_THROWS_AS(
        view.setData("velocities", array::Array(std::vector<float>{ 1.0f }), std::nullopt), std::runtime_error);
    CHECK_GT(*during, beforeFailure);
    CHECK_GT(generation(), *during);

    // A write refused before the engine is called changes nothing.
    const auto beforeRefusal = generation();
    CHECK_THROWS_AS(view.setData("unknown", array::Array(std::vector<float>{ 1.0f }), std::nullopt), std::out_of_range);
    CHECK_EQ(generation(), beforeRefusal);
}
