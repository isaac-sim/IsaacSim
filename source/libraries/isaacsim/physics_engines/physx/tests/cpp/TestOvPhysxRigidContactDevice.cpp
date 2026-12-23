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

// Real-engine checks of PhysX DirectGPU contact and articulation views.

#include "ovstage/ovstage.h"
#include "ovstage/ovstage_population.h"

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/Metadata.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
#include <ovphysx/ovphysx_population.h>
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovstage/ovstage_api/ovstage_api_utils.h>
#include <ovstage/ovstage_types.h>
#include <ovx/string_types.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{

namespace array = isaacsim::common::array;
namespace manager = isaacsim::physics::manager;
namespace registration = isaacsim::physics::registration;
namespace physx = isaacsim::physics_engines::physx;

constexpr int g_kWarmupSteps = 10;

bool cudaAvailable()
{
    try
    {
        (void)array::zeros(array::Shape(std::vector<int64_t>{ 1 }), array::Dtype::Float32(), array::Device::Cuda(0));
        return true;
    }
    catch (const std::exception&)
    {
        return false;
    }
}

// Populates an ovstage from a bundled scene, like the ovstage attach test does before attaching it.
ovstage_instance_t* populate(const std::string& path)
{
    ovstage_instance_desc_t description{};
    description.name = "ovphysx-directgpu-view-test";
    ovstage_instance_t* stage = nullptr;
    REQUIRE(ovstage_create_instance(&description, &stage) == OVSTAGE_OK);
    REQUIRE(stage != nullptr);
    // A failed check below throws, so the stage is released here unless the caller takes it over.
    struct StageGuard
    {
        ovstage_instance_t* stage;
        ~StageGuard()
        {
            if (stage)
            {
                ovstage_destroy_instance(stage);
            }
        }
    } guard{ stage };

    ovx_string_t file{ path.c_str(), path.size() };
    const ovstage_population_enqueue_result_t enqueued =
        ovstage_population_open_usd_from_file_with_desc(stage, file, 1, 0.0, ovphysx_get_physics_population_desc(), 1);
    REQUIRE(enqueued.status == OVSTAGE_OK);
    ovstage_population_op_wait_result_t wait{};
    REQUIRE(ovstage_population_wait_op(stage, enqueued.op_index, OVSTAGE_TIMEOUT_INFINITE, &wait) == OVSTAGE_OK);
    REQUIRE(wait.error_op_id_count == 0);

    ovstage_write_floor_desc_t floorDescription{};
    floorDescription.ordinal = 1;
    floorDescription.scope = OVSTAGE_SCOPE_ALL;
    const ovstage_enqueue_result_t floor = ovstage_advance_write_floor(stage, &floorDescription);
    REQUIRE(floor.status == OVSTAGE_OK);
    REQUIRE(ovstage_wait_op(stage, floor.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) == OVSTAGE_OK);
    (void)ovstage_release_op(stage, floor.op_index);
    guard.stage = nullptr;
    return stage;
}

// Starts a DirectGPU simulation of the requested test scene. Everything it changes is undone by the destructor, which
// runs even when a check in start() fails because the object exists before start() is called.
struct CudaSimulation
{
    CudaSimulation() = default;

    void start(const std::string& scene)
    {
        REQUIRE(physx::activate());
        // The scene reads the setting when it is created, so both are declared before the stage is attached.
        physx::setSuppressReadback(true);
        physx::setTensorDeviceOrdinal(0);
        stage = populate(scene);
        auto& physicsManager = manager::PhysicsManager::getInstance();
        physicsManager.setup(1.0f / 60.0f);
        REQUIRE(physicsManager.initialize(stage, 0));
        for (int step = 0; step < g_kWarmupSteps; ++step)
        {
            physicsManager.step();
        }
    }

    ~CudaSimulation()
    {
        auto& physicsManager = manager::PhysicsManager::getInstance();
        if (physicsManager.isInitialized())
        {
            static_cast<void>(physicsManager.invalidate());
        }
        physx::shutdown();
        physx::setSuppressReadback(false);
        physx::setTensorDeviceOrdinal(-1);
        if (stage)
        {
            ovstage_destroy_instance(stage);
        }
    }

    CudaSimulation(const CudaSimulation&) = delete;
    CudaSimulation& operator=(const CudaSimulation&) = delete;

    ovstage_instance_t* stage = nullptr;
};

std::shared_ptr<manager::EntityView> createContactView()
{
    registration::EntityOptions options;
    options.emplace("max-contact-data-count", registration::Metadata(int64_t{ 16 }));
    std::shared_ptr<manager::EntityView> view =
        manager::PhysicsManager::getInstance().createEntity("physx", "rigid-contact", { "/World/box" }, options);
    REQUIRE(static_cast<bool>(view));
    return view;
}

std::vector<int64_t> toInts(const array::Array& values)
{
    return values.toDevice(array::Device::Cpu()).flatten().toDtype(array::Dtype::Int64()).get<std::vector<int64_t>>();
}

} // namespace

// Reported as skipped, not passed, when the machine has no CUDA device.
TEST_CASE("PhysX raw contact data on a CUDA simulation uses the public seven-output layout" *
          doctest::skip(!cudaAvailable()))
{
    CudaSimulation simulation;
    simulation.start("ContactBox.usda");
    const std::shared_ptr<manager::EntityView> view = createContactView();
    REQUIRE(view->getDevice().isCuda());

    // The box rests on the ground, so its contact is reported; the view needs a few steps after its creation.
    for (int step = 0; step < g_kWarmupSteps; ++step)
    {
        manager::PhysicsManager::getInstance().step();
    }

    SUBCASE("The engine allocates device buffers")
    {
        const std::vector<array::Array> data = view->getDataMulti("raw-contact-data");
        REQUIRE_EQ(data.size(), 7);
        for (const array::Array& buffer : data)
        {
            CHECK(buffer.device().isCuda());
        }
        CHECK_EQ(data[0].shape()[0], 16);
        CHECK_EQ(data[4].shape()[0], 1);
        const std::vector<int64_t> counts = toInts(data[4]);
        REQUIRE_EQ(counts.size(), 1);
        CHECK_GT(counts[0], 0);
        CHECK_EQ(toInts(data[5]), std::vector<int64_t>{ 0 });
        // Every record names the other actor, which is the ground plane for each of the box's contacts, so the
        // identifiers of the reported records agree with each other.
        const std::vector<int64_t> others = toInts(data[6]);
        REQUIRE_GE(others.size(), static_cast<size_t>(counts[0]));
        for (int64_t record = 1; record < counts[0]; ++record)
        {
            CHECK_EQ(others[record], others[0]);
        }
    }

    SUBCASE("Net contact forces land on the device")
    {
        const array::Array forces = view->getData("net-contact-forces");
        CHECK(forces.device().isCuda());
        CHECK_EQ(forces.shape()[0], 1);
        CHECK_EQ(forces.shape()[1], 3);
        // The box rests on the ground, so the ground pushes it up.
        const std::vector<float> host = forces.toDevice(array::Device::Cpu()).flatten().get<std::vector<float>>();
        CHECK_GT(host[2], 0.0f);
    }

    SUBCASE("The caller's device buffers are filled")
    {
        const array::Device device = array::Device::Cuda(0);
        const array::Shape scalar(std::vector<int64_t>{ 16, 1 });
        const array::Shape vector(std::vector<int64_t>{ 16, 3 });
        const array::Shape perBody(std::vector<int64_t>{ 1 });
        const array::Shape perContact(std::vector<int64_t>{ 16 });
        std::vector<array::Array> output = { array::zeros(scalar, array::Dtype::Float32(), device),
                                             array::zeros(vector, array::Dtype::Float32(), device),
                                             array::zeros(vector, array::Dtype::Float32(), device),
                                             array::zeros(scalar, array::Dtype::Float32(), device),
                                             array::zeros(perBody, array::Dtype::Int32(), device),
                                             array::zeros(perBody, array::Dtype::Int32(), device),
                                             array::zeros(perContact, array::Dtype::Int64(), device) };
        const void* forces = output[0].data();
        (void)view->getDataMulti("raw-contact-data", std::nullopt, output);
        CHECK_EQ(output[0].data(), forces);
        const std::vector<int64_t> counts = toInts(output[4]);
        REQUIRE_EQ(counts.size(), 1);
        CHECK_GT(counts[0], 0);
        // The reported records name the other actor, which is the same ground plane for all of them.
        const std::vector<int64_t> others = toInts(output[6]);
        for (int64_t record = 1; record < counts[0]; ++record)
        {
            CHECK_EQ(others[record], others[0]);
        }
        // The first contact of the box has a force of its own.
        CHECK_GT(output[0].toDevice(array::Device::Cpu()).flatten().get<std::vector<float>>()[0], 0.0f);

        // Whatever the identifier of the ground is, the engine writes it: a second read into identifiers that start
        // from a different value reports the same one, which a record that was never written could not.
        std::vector<array::Array> filledWithOnes = { array::zeros(scalar, array::Dtype::Float32(), device),
                                                     array::zeros(vector, array::Dtype::Float32(), device),
                                                     array::zeros(vector, array::Dtype::Float32(), device),
                                                     array::zeros(scalar, array::Dtype::Float32(), device),
                                                     array::zeros(perBody, array::Dtype::Int32(), device),
                                                     array::zeros(perBody, array::Dtype::Int32(), device),
                                                     array::ones(perContact, array::Dtype::Int64(), device) };
        (void)view->getDataMulti("raw-contact-data", std::nullopt, filledWithOnes);
        const std::vector<int64_t> counts2 = toInts(filledWithOnes[4]);
        REQUIRE_EQ(counts2.size(), 1);
        REQUIRE_GT(counts2[0], 0);
        const std::vector<int64_t> others2 = toInts(filledWithOnes[6]);
        for (int64_t record = 0; record < std::min(counts[0], counts2[0]); ++record)
        {
            CHECK_EQ(others2[record], others[record]);
        }
    }
}


TEST_CASE("PhysX DirectGPU articulation views honor native indexed reads and target writes" *
          doctest::skip(!cudaAvailable()))
{
    CudaSimulation simulation;
    simulation.start("DrivenHinges.usda");
    auto& physics = manager::PhysicsManager::getInstance();
    const auto createView = [&physics](const std::vector<std::string>& paths)
    {
        auto view = physics.createEntity("physx", "articulation", paths, {});
        REQUIRE(static_cast<bool>(view));
        return view;
    };
    const auto view = createView({ "/World/HingeA", "/World/HingeB" });
    const auto first = createView({ "/World/HingeA" });
    const auto second = createView({ "/World/HingeB" });
    const auto device = array::Device::Cuda(0);
    REQUIRE_EQ(view->getDevice(), device);
    const auto hostValues = [](const array::Array& data)
    { return data.toDevice(array::Device::Cpu()).flatten().get<std::vector<float>>(); };
    const auto joint = [&](float position)
    {
        return array::Array(std::vector<float>{ position }, array::Dtype::Float32(), device).reshape(array::Shape({ 1, 1 }));
    };
    const auto table = [&](float firstValue, float secondValue)
    {
        return array::Array(std::vector<float>{ firstValue, secondValue }, array::Dtype::Float32(), device)
            .reshape(array::Shape({ 2, 1 }));
    };

    SUBCASE("Default reads use per-field placement")
    {
        for (const std::string& name : std::vector<std::string>{ "root-transforms", "root-velocities", "dof-positions",
                                                                 "dof-velocities", "dof-position-targets" })
        {
            CAPTURE(name);
            CHECK_EQ(view->getData(name).device(), device);
        }
        CHECK(view->getData("dof-velocity-targets").device().isCpu());
        CHECK(view->getData("dof-limits").device().isCpu());
    }

    SUBCASE("Indexed output preserves row order, duplicates, and invalid markers")
    {
        first->setData("dof-positions", joint(0.35f));
        second->setData("dof-positions", joint(-0.2f));
        const array::Array indices(std::vector<int32_t>{ 1, 0, 1, -1, 2 }, array::Dtype::Int32(), device);
        const auto output = array::zeros(array::Shape({ 5, 1 }), array::Dtype::Float32(), device);
        const auto read = view->getData("dof-positions", indices, output);
        CHECK_EQ(read.device(), device);
        CHECK_EQ(read.data(), output.data());
        const auto actual = hostValues(read);
        REQUIRE_EQ(actual.size(), 5);
        CHECK(actual[0] == doctest::Approx(-0.2f));
        CHECK(actual[1] == doctest::Approx(0.35f));
        CHECK(actual[2] == doctest::Approx(-0.2f));
        for (size_t index : { size_t{ 3 }, size_t{ 4 } })
        {
            uint32_t marker = 0;
            std::memcpy(&marker, &actual[index], sizeof(marker));
            CHECK_EQ(marker, std::numeric_limits<uint32_t>::max());
        }
    }

    SUBCASE("Device reads match host reads of joint state and targets")
    {
        // The host gather is an independent implementation of the same mapping and unit conversion, so a
        // device write followed by a device read cannot hide an error that both directions share.
        first->setData("dof-positions", joint(0.35f));
        second->setData("dof-positions", joint(-0.2f));
        first->setData("dof-velocities", joint(0.6f));
        second->setData("dof-velocities", joint(-0.8f));
        view->setData("dof-position-targets", table(0.25f, -0.15f));
        const std::vector<std::pair<std::string, std::vector<float>>> expected{
            { "dof-positions", { 0.35f, -0.2f } },
            { "dof-velocities", { 0.6f, -0.8f } },
            { "dof-position-targets", { 0.25f, -0.15f } },
        };
        for (const auto& [name, values] : expected)
        {
            CAPTURE(name);
            const array::Array deviceRead = view->getData(name);
            REQUIRE_EQ(deviceRead.device(), device);
            const auto hostOutput = array::zeros(array::Shape({ 2, 1 }), array::Dtype::Float32(), array::Device::Cpu());
            const array::Array hostRead = view->getData(name, std::nullopt, hostOutput);
            REQUIRE(hostRead.device().isCpu());
            const auto onDevice = hostValues(deviceRead);
            const auto onHost = hostValues(hostRead);
            REQUIRE_EQ(onDevice.size(), values.size());
            REQUIRE_EQ(onHost.size(), values.size());
            for (size_t row = 0; row < values.size(); ++row)
            {
                CAPTURE(row);
                CHECK(onHost[row] == doctest::Approx(values[row]));
                CHECK(onDevice[row] == doctest::Approx(onHost[row]));
            }
        }
    }

    SUBCASE("A partial target write leaves the unselected articulation driving its original target")
    {
        // The fixture authors no drive target. Give the unselected hinge a nonzero one first, so that a row
        // overwritten with zero is as visible as a row overwritten with the source value.
        view->setData("dof-position-targets", table(0.3f, 0.1f));
        const auto settle = [&physics]()
        {
            for (int step = 0; step < 180; ++step)
            {
                physics.step();
            }
        };
        settle();
        const auto secondRow = array::Array(std::vector<int32_t>{ 1 }, array::Dtype::Int32(), device);
        view->setData("dof-position-targets", table(0.5f, -0.4f), secondRow);
        const auto targets = hostValues(view->getData("dof-position-targets"));
        REQUIRE_EQ(targets.size(), 2);
        CHECK(targets[0] == doctest::Approx(0.3f));
        CHECK(targets[1] == doctest::Approx(-0.4f));
        settle();
        const auto firstPosition = hostValues(first->getData("dof-positions"));
        const auto secondPosition = hostValues(second->getData("dof-positions"));
        REQUIRE_EQ(firstPosition.size(), 1);
        REQUIRE_EQ(secondPosition.size(), 1);
        CHECK(firstPosition[0] == doctest::Approx(0.3f).epsilon(0.01));
        CHECK(secondPosition[0] == doctest::Approx(-0.4f).epsilon(0.01));
    }
}
