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

// ovstage attach test: exercises the exact create -> populate(file) -> wait ->
// attach sequence the umbrella OvPhysxAdapter uses, against a self-contained
// bundled scene (CartPole.usda has a PhysicsScene + rigid bodies). It steps once
// so the (lazily-created) PxScene exists, asserts it resolves via
// a native-pointer read session, then detaches
// and re-attaches a second Stage to exercise the per-test re-init path. This
// makes a broken attach fail loudly at the C API seam rather than as a downstream
// tensor mismatch in the Python suite.

#include "OvPhysxTasks.hpp"
#include "ovphysx/ovphysx.h"
#include "ovstage/ovstage.h"
#include "ovstage/ovstage_population.h"

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <ovphysx/ovphysx_attributes.h>
#include <ovphysx/ovphysx_population.h>
#include <ovphysx/ovphysx_types.h>
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovstage/ovstage_api/ovstage_api_utils.h>
#include <ovstage/ovstage_types.h>
#include <ovx/string_types.h>
#include <ovx/types.h>

#include <cstdint>
#include <string>
#include <variant>
#include <vector>

namespace
{

ovx_string_t createOvxString(const std::string& string)
{
    ovx_string_t value;
    value.ptr = string.c_str();
    value.length = string.size();
    return value;
}

// Mirror OvPhysxAdapter::attachUsdFile: create + populate + wait + attach.
ovstage_instance_t* attach(ovphysx_instance_handle_t handle, const std::string& path)
{
    ovstage_instance_desc_t description{};
    description.name = "ovphysx-ovstage-test";

    ovstage_instance_t* stage = nullptr;
    if (ovstage_create_instance(&description, &stage) != OVSTAGE_OK || !stage)
    {
        FAIL("ovstage_create_instance failed");
        return nullptr;
    }

    ovstage_population_enqueue_result_t enqueueResult = ovstage_population_open_usd_from_file_with_desc(
        stage, createOvxString(path), 1, 0.0, ovphysx_get_physics_population_desc(), 1);
    if (enqueueResult.status != OVSTAGE_OK)
    {
        ovx_string_t errorString = ovstage_population_get_last_error();
        const std::string error(errorString.ptr ? errorString.ptr : "", errorString.ptr ? errorString.length : 0);
        ovstage_destroy_instance(stage);
        FAIL("open_usd_from_file failed: " << error);
        return nullptr;
    }

    ovstage_population_op_wait_result_t wait{};
    ovstage_api_status_t waitStatus =
        ovstage_population_wait_op(stage, enqueueResult.op_index, OVSTAGE_TIMEOUT_INFINITE, &wait);
    if (waitStatus != OVSTAGE_OK || wait.error_op_id_count != 0)
    {
        ovstage_destroy_instance(stage);
        FAIL("population_wait_op failed (status=" << static_cast<int>(waitStatus)
                                                  << ", errors=" << wait.error_op_id_count << ")");
        return nullptr;
    }

    ovstage_write_floor_desc_t floorDescription{};
    floorDescription.ordinal = 1;
    floorDescription.scope = OVSTAGE_SCOPE_ALL;
    const ovstage_enqueue_result_t floor = ovstage_advance_write_floor(stage, &floorDescription);
    if (floor.status != OVSTAGE_OK ||
        ovstage_wait_op(stage, floor.op_index, OVSTAGE_TIMEOUT_INFINITE, nullptr) != OVSTAGE_OK)
    {
        ovstage_destroy_instance(stage);
        FAIL("ovstage_advance_write_floor failed");
        return nullptr;
    }
    (void)ovstage_release_op(stage, floor.op_index);

    const auto attached =
        isaacsim::physics_engines::physx::details::completeTask(handle, ovphysx_attach_ovstage(handle, stage, 1));
    if (attached.status != OVPHYSX_API_SUCCESS)
    {
        ovstage_destroy_instance(stage);
        FAIL("ovphysx_attach_ovstage failed: " << attached.error);
        return nullptr;
    }
    return stage;
}

// Mirror OvPhysxAdapter::_detachOvstage: destroy the caller-owned Stage only when
// detach succeeds -- on failure ovphysx still owns the pointer, so retain it.
bool detach(ovphysx_instance_handle_t handle, ovstage_instance_t* stage)
{
    const auto result = isaacsim::physics_engines::physx::details::completeTask(handle, ovphysx_detach_ovstage(handle));
    if (result.status != OVPHYSX_API_SUCCESS)
    {
        FAIL("ovphysx_detach_ovstage failed: " << result.error);
        return false;
    }
    ovstage_destroy_instance(stage);
    return true;
}

// Step once (creating the lazy PxScene) and confirm the live scene resolves.
bool stepAndCheckScene(ovphysx_instance_handle_t handle)
{
    if (ovphysx_step_sync(handle, 1.0f / 60.0f).status != OVPHYSX_API_SUCCESS)
    {
        FAIL("ovphysx_step_sync failed");
        return false;
    }
    using isaacsim::physics_engines::physx::details::completeTask;
    ovphysx_query_handle_t query{};
    REQUIRE(completeTask(handle, ovphysx_query(handle, OVPHYSX_QUERY_TARGET_SCENE, OVPHYSX_SCOPE_ALL, &query, nullptr))
                .status == OVPHYSX_API_SUCCESS);
    const ovx_token_or_string_t attribute{ OVX_INVALID_TOKEN,
                                           { OVPHYSX_ATTR_PHYSX_POINTER, sizeof(OVPHYSX_ATTR_PHYSX_POINTER) - 1 } };
    ovphysx_read_handle_t read{};
    REQUIRE(completeTask(handle, ovphysx_read(handle, query, &attribute, 1, {}, &read, nullptr)).status ==
            OVPHYSX_API_SUCCESS);
    const ovstage_read_group_t* group = nullptr;
    REQUIRE(completeTask(handle, ovphysx_fetch_read_next(handle, read, &group)).status == OVPHYSX_API_SUCCESS);
    REQUIRE(group != nullptr);
    REQUIRE(group->column_count == 1);
    REQUIRE(group->columns[0].data.tensor_count == 1);
    const DLTensor& tensor = group->columns[0].data.tensors[0];
    REQUIRE(tensor.device.device_type == kDLCPU);
    REQUIRE(tensor.dtype.bits == 64);
    REQUIRE(tensor.data != nullptr);
    const auto* pointer =
        reinterpret_cast<const uint64_t*>(static_cast<const unsigned char*>(tensor.data) + tensor.byte_offset);
    CHECK(*pointer != 0);
    CHECK(completeTask(handle, ovphysx_release_read(handle, read)).status == OVPHYSX_API_SUCCESS);
    CHECK(completeTask(handle, ovphysx_release_query(handle, query)).status == OVPHYSX_API_SUCCESS);
    return true;
}

} // namespace

TEST_CASE("ovphysx ovstage attach: create->populate->wait->attach + re-attach")
{
    const std::string asset = "CartPole.usda";

    // Activation registers the separately packaged PhysX and Newton schemas before population.
    REQUIRE(isaacsim::physics_engines::physx::activate());
    isaacsim::physics_engines::physx::shutdown();
    REQUIRE(ovphysx_initialize().status == OVPHYSX_API_SUCCESS);
    ovphysx_instance_handle_t handle = OVPHYSX_INVALID_HANDLE;
    REQUIRE(ovphysx_create_instance(&handle).status == OVPHYSX_API_SUCCESS);

    // First attach: populate + attach + step + confirm the scene is live.
    ovstage_instance_t* stage = attach(handle, asset);
    REQUIRE(stage != nullptr);
    REQUIRE(stepAndCheckScene(handle));

    // Physics population has initialized the shared USD registry. A later rendering
    // import must still resolve the backend-only ParticleField definitions.
    const auto particles =
        isaacsim::usd::ovstage::importStageFromString("#usda 1.0\ndef ParticleField3DGaussianSplat \"Particles\" {}\n");
    REQUIRE(particles >= 0);
    const auto degree =
        isaacsim::usd::ovstage::getPrimAttributeValues(particles, { "/Particles" }, "radiance:sphericalHarmonicsDegree");
    REQUIRE(std::holds_alternative<isaacsim::common::array::Array>(degree));
    CHECK(std::get<isaacsim::common::array::Array>(degree).flatten().get<std::vector<int32_t>>() ==
          std::vector<int32_t>{ 3 });
    REQUIRE(isaacsim::usd::ovstage::closeStage(particles));

    // Physics-first population must also register the independently packaged sensor types.
    const auto sensors = isaacsim::usd::ovstage::importStageFromString(
        "#usda 1.0\ndef IsaacContactSensor \"Contact\" {}\n"
        "def IsaacImuSensor \"Imu\" {}\ndef IsaacRaycastSensor \"Raycast\" {}\n");
    REQUIRE(sensors >= 0);
    for (const auto* path : { "/Contact", "/Imu", "/Raycast" })
    {
        CHECK(isaacsim::usd::ovstage::isA(sensors, path, "OmniSensor"));
        CHECK(isaacsim::usd::ovstage::hasApi(sensors, path, "OmniSensorAPI"));
    }
    const auto radius = isaacsim::usd::ovstage::getPrimAttributeValues(sensors, { "/Contact" }, "radius");
    REQUIRE(std::holds_alternative<isaacsim::common::array::Array>(radius));
    CHECK(std::get<isaacsim::common::array::Array>(radius).flatten().get<std::vector<float>>() ==
          std::vector<float>{ -1.f });
    REQUIRE(isaacsim::usd::ovstage::closeStage(sensors));

    // Publication defaults must remain available after physics initializes the registry.
    const auto product = isaacsim::usd::ovstage::importStageFromString(
        "#usda 1.0\ndef RenderProduct \"Product\" (prepend apiSchemas = [\"IsaacSensorPublicationAPI\"]) {}\n");
    REQUIRE(product >= 0);
    CHECK(isaacsim::usd::ovstage::hasApi(product, "/Product", "IsaacSensorPublicationAPI"));
    const auto enabled = isaacsim::usd::ovstage::getPrimAttributeValues(product, { "/Product" }, "isaac:sensor:enabled");
    REQUIRE(std::holds_alternative<isaacsim::common::array::Array>(enabled));
    CHECK(std::get<isaacsim::common::array::Array>(enabled).flatten().get<std::vector<bool>>() ==
          std::vector<bool>{ true });
    REQUIRE(isaacsim::usd::ovstage::closeStage(product));

    // Re-init path: detach + destroy, then attach a second Stage on the same
    // instance (what _doInitialize does per test) and confirm it works too.
    REQUIRE(detach(handle, stage));
    ovstage_instance_t* stage2 = attach(handle, asset);
    REQUIRE(stage2 != nullptr);
    REQUIRE(stepAndCheckScene(handle));
    REQUIRE(detach(handle, stage2));

    ovphysx_destroy_instance(handle);
    ovphysx_shutdown();
}
