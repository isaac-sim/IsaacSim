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

// Session-backed tensors. Rows are gathered from the local ovphysx columns:
// dofJointPath / dofAxisIndex / dofAxisKind for DOFs (angular axes converted
// between degrees and radians), linkPath for per-link tensors, the tendon
// root/instance columns for tendon slots, and GPU array groups for deformables.
// A name absent from g_kKDescriptors still keeps its legacy binding.
//
// A rigid-body pose or velocity write whose selection contains a root link
// (linkPath slot 0) is applied to that articulation's root state. A non-root
// link is skipped with a warning. disableSimulation on a link is rejected.
// Wake and sleep skip articulation links and are unavailable on an attachment with a DirectGPU scene.

#include "OvPhysxSession.hpp"

#include "../OvPhysxTasks.hpp"
#include "OvPhysxDofBundlePatterns.hpp"

#include <dlpack/dlpack.h>
#include <foundation/PxMath.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/ManagedAccess.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/array/details/CudaIndexedCopy.hpp>
#include <isaacsim/common/cuda/CudaRuntime.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/logging/details/LogMacros.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <ovphysx/ovphysx.h>
#include <ovphysx/ovphysx_attributes.h>
#include <ovphysx/ovphysx_geometry_query.h>
#include <ovphysx/ovphysx_legacy.h>
#include <ovphysx/ovphysx_legacy_types.h>
#include <ovphysx/ovphysx_types.h>
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovstage/ovstage_api/ovstage_api_utils.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>
#include <ovx/string_types.h>
#include <solver/PxSolverDefs.h>

#include <PxArticulationJointReducedCoordinate.h>
#include <PxScene.h>
#include <PxSceneDesc.h>
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{
namespace details
{

namespace array = common::array;

namespace
{

enum class Pack
{
    eScalar,
    eVec3,
    eMat9,
    ePose7,
    eTwist6,
    eFlag,
    eShapeScalar,
    eShapeVec3,
    eWrench9,
    eJacobian,
    eMassMatrix,
    eGeneralized,
    eCentroidal,
};

// A flat descriptor is one session row per consumer row. The other cohorts
// rebuild a padded [N, inner, *] tensor from a different query target.
enum class Cohort
{
    eFlat,
    eDof,
    eLink,
    eTendon,
    eMesh,
};

struct Descriptor
{
    ovphysx_tensor_type_t type;
    ovphysx_query_target_t target;
    Pack pack;
    const char* attributes[4];
    int attributeCount;
    Cohort cohort{ Cohort::eFlat };
    int tail{ 0 };
    bool asBytes{ false };
    bool asIndices{ false };
    int units[3]{ 0, 0, 0 };
    const char* span{ nullptr };
    ovphysx_query_target_t valueTarget{};
};

const Descriptor g_kKDescriptors[] = {
    { OVPHYSX_TENSOR_RIGID_BODY_POSE_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::ePose7,
      { OVPHYSX_ATTR_POSITION, OVPHYSX_ATTR_ORIENTATION, nullptr, nullptr },
      2 },
    { OVPHYSX_TENSOR_RIGID_BODY_VELOCITY_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eTwist6,
      { OVPHYSX_ATTR_LINEAR_VELOCITY, OVPHYSX_ATTR_ANGULAR_VELOCITY, nullptr, nullptr },
      2 },
    { OVPHYSX_TENSOR_RIGID_BODY_ACCELERATION_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eTwist6,
      { OVPHYSX_ATTR_LINEAR_ACCELERATION, OVPHYSX_ATTR_ANGULAR_ACCELERATION, nullptr, nullptr },
      2 },
    { OVPHYSX_TENSOR_RIGID_BODY_MASS_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eScalar,
      { OVPHYSX_ATTR_MASS, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_RIGID_BODY_INV_MASS_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eScalar,
      { OVPHYSX_ATTR_INVERSE_MASS, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_RIGID_BODY_INERTIA_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eMat9,
      { OVPHYSX_ATTR_INERTIA, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_RIGID_BODY_INV_INERTIA_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eMat9,
      { OVPHYSX_ATTR_INVERSE_INERTIA, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_RIGID_BODY_COM_POSE_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::ePose7,
      { OVPHYSX_ATTR_CENTER_OF_MASS_POSITION, OVPHYSX_ATTR_CENTER_OF_MASS_ORIENTATION, nullptr, nullptr },
      2 },
    { OVPHYSX_TENSOR_RIGID_BODY_FORCE_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eVec3,
      { OVPHYSX_ATTR_FORCE, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_RIGID_BODY_WRENCH_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eWrench9,
      { OVPHYSX_ATTR_WRENCH, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_RIGID_BODY_DISABLE_SIMULATION_BOOL,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eFlag,
      { OVPHYSX_ATTR_DISABLE_SIMULATION, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_RIGID_BODY_DISABLE_GRAVITY_BOOL,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eFlag,
      { OVPHYSX_ATTR_DISABLE_GRAVITY, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_RIGID_BODY_SHAPE_FRICTION_AND_RESTITUTION_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eShapeVec3,
      { OVPHYSX_ATTR_STATIC_FRICTION, OVPHYSX_ATTR_DYNAMIC_FRICTION, OVPHYSX_ATTR_RESTITUTION, nullptr },
      3 },
    { OVPHYSX_TENSOR_RIGID_BODY_CONTACT_OFFSET_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eShapeScalar,
      { OVPHYSX_ATTR_CONTACT_OFFSET, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_RIGID_BODY_REST_OFFSET_F32,
      OVPHYSX_QUERY_TARGET_RIGID_BODY,
      Pack::eShapeScalar,
      { OVPHYSX_ATTR_REST_OFFSET, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_ARTICULATION_ROOT_POSE_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::ePose7,
      { OVPHYSX_ATTR_ROOT_POSITION, OVPHYSX_ATTR_ROOT_ORIENTATION, nullptr, nullptr },
      2 },
    { OVPHYSX_TENSOR_ARTICULATION_ROOT_VELOCITY_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eTwist6,
      { OVPHYSX_ATTR_ROOT_LINEAR_VELOCITY, OVPHYSX_ATTR_ROOT_ANGULAR_VELOCITY, nullptr, nullptr },
      2 },
    { OVPHYSX_TENSOR_ARTICULATION_MASS_CENTER_WORLD_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eVec3,
      { OVPHYSX_ATTR_CENTER_OF_MASS_WORLD, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_ARTICULATION_MASS_CENTER_LOCAL_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eVec3,
      { OVPHYSX_ATTR_CENTER_OF_MASS_LOCAL, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_ARTICULATION_JACOBIAN_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eJacobian,
      { OVPHYSX_ATTR_JACOBIAN, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_ARTICULATION_MASS_MATRIX_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eMassMatrix,
      { OVPHYSX_ATTR_MASS_MATRIX, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_ARTICULATION_CORIOLIS_AND_CENTRIFUGAL_FORCE_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eGeneralized,
      { OVPHYSX_ATTR_CORIOLIS_FORCE, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_ARTICULATION_GRAVITY_FORCE_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eGeneralized,
      { OVPHYSX_ATTR_GRAVITY_FORCE, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_ARTICULATION_CENTROIDAL_MOMENTUM_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eCentroidal,
      { OVPHYSX_ATTR_CENTROIDAL_MOMENTUM, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_YOUNGS_MODULUS_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_MATERIAL,
      Pack::eScalar,
      { OVPHYSX_ATTR_DEFORMABLE_YOUNGS_MODULUS, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_POISSONS_RATIO_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_MATERIAL,
      Pack::eScalar,
      { OVPHYSX_ATTR_DEFORMABLE_POISSONS_RATIO, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_DYNAMIC_FRICTION_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_MATERIAL,
      Pack::eScalar,
      { OVPHYSX_ATTR_DEFORMABLE_DYNAMIC_FRICTION, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_ELASTICITY_DAMPING_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_MATERIAL,
      Pack::eScalar,
      { OVPHYSX_ATTR_DEFORMABLE_ELASTICITY_DAMPING, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_BENDING_STIFFNESS_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_MATERIAL,
      Pack::eScalar,
      { OVPHYSX_ATTR_DEFORMABLE_BENDING_STIFFNESS, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_THICKNESS_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_MATERIAL,
      Pack::eScalar,
      { OVPHYSX_ATTR_DEFORMABLE_THICKNESS, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_BENDING_DAMPING_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_MATERIAL,
      Pack::eScalar,
      { OVPHYSX_ATTR_DEFORMABLE_BENDING_DAMPING, nullptr, nullptr, nullptr },
      1 },

    { OVPHYSX_TENSOR_ARTICULATION_DOF_POSITION_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_POSITION, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      false,
      false,
      { 1, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_VELOCITY_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_VELOCITY, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      false,
      false,
      { 1, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_POSITION_TARGET_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_POSITION_TARGET, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      false,
      false,
      { 1, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_VELOCITY_TARGET_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_VELOCITY_TARGET, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      false,
      false,
      { 1, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_ACTUATION_FORCE_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_ACTUATION_FORCE, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_PROJECTED_JOINT_FORCE_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_PROJECTED_FORCE, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_STIFFNESS_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_STIFFNESS, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      false,
      false,
      { 2, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_DAMPING_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_DAMPING, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      false,
      false,
      { 2, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_MAX_VELOCITY_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_MAX_VELOCITY, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      false,
      false,
      { 1, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_MAX_FORCE_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_MAX_FORCE, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_ARMATURE_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_ARMATURE, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_LIMIT_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_LIMIT, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      2,
      false,
      false,
      { 1, 1, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_FRICTION_PROPERTIES_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_STATIC_FRICTION, OVPHYSX_ATTR_JOINT_DYNAMIC_FRICTION, OVPHYSX_ATTR_JOINT_VISCOUS_FRICTION,
        nullptr },
      3,
      Cohort::eDof,
      3,
      false,
      false,
      { 0, 0, 2 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_DRIVE_MODEL_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_JOINT_SPEED_EFFORT_GRADIENT, OVPHYSX_ATTR_JOINT_MAX_ACTUATOR_VELOCITY,
        OVPHYSX_ATTR_JOINT_VELOCITY_DEPENDENT_RESISTANCE, nullptr },
      3,
      Cohort::eDof,
      3,
      false,
      false,
      { 1, 1, 2 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },
    { OVPHYSX_TENSOR_ARTICULATION_DOF_DRIVE_TYPE_U8,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eFlag,
      { OVPHYSX_ATTR_JOINT_DRIVE_TYPE, nullptr, nullptr, nullptr },
      1,
      Cohort::eDof,
      0,
      true,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_DOF_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT },

    { OVPHYSX_TENSOR_ARTICULATION_LINK_POSE_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::ePose7,
      { OVPHYSX_ATTR_POSITION, OVPHYSX_ATTR_ORIENTATION, nullptr, nullptr },
      2,
      Cohort::eLink,
      7,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_LINK_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_LINK },
    { OVPHYSX_TENSOR_ARTICULATION_LINK_VELOCITY_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eTwist6,
      { OVPHYSX_ATTR_LINEAR_VELOCITY, OVPHYSX_ATTR_ANGULAR_VELOCITY, nullptr, nullptr },
      2,
      Cohort::eLink,
      6,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_LINK_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_LINK },
    { OVPHYSX_TENSOR_ARTICULATION_LINK_ACCELERATION_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eTwist6,
      { OVPHYSX_ATTR_LINEAR_ACCELERATION, OVPHYSX_ATTR_ANGULAR_ACCELERATION, nullptr, nullptr },
      2,
      Cohort::eLink,
      6,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_LINK_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_LINK },
    { OVPHYSX_TENSOR_ARTICULATION_BODY_MASS_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_MASS, nullptr, nullptr, nullptr },
      1,
      Cohort::eLink,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_LINK_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_LINK },
    { OVPHYSX_TENSOR_ARTICULATION_BODY_INV_MASS_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_INVERSE_MASS, nullptr, nullptr, nullptr },
      1,
      Cohort::eLink,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_LINK_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_LINK },
    { OVPHYSX_TENSOR_ARTICULATION_BODY_COM_POSE_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::ePose7,
      { OVPHYSX_ATTR_CENTER_OF_MASS_POSITION, OVPHYSX_ATTR_CENTER_OF_MASS_ORIENTATION, nullptr, nullptr },
      2,
      Cohort::eLink,
      7,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_LINK_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_LINK },
    { OVPHYSX_TENSOR_ARTICULATION_BODY_INERTIA_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eMat9,
      { OVPHYSX_ATTR_INERTIA, nullptr, nullptr, nullptr },
      1,
      Cohort::eLink,
      9,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_LINK_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_LINK },
    { OVPHYSX_TENSOR_ARTICULATION_BODY_INV_INERTIA_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eMat9,
      { OVPHYSX_ATTR_INVERSE_INERTIA, nullptr, nullptr, nullptr },
      1,
      Cohort::eLink,
      9,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_LINK_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_LINK },
    { OVPHYSX_TENSOR_ARTICULATION_BODY_DISABLE_GRAVITY_BOOL,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eFlag,
      { OVPHYSX_ATTR_DISABLE_GRAVITY, nullptr, nullptr, nullptr },
      1,
      Cohort::eLink,
      0,
      true,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_LINK_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_LINK },
    { OVPHYSX_TENSOR_ARTICULATION_LINK_INCOMING_JOINT_FORCE_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eTwist6,
      { OVPHYSX_ATTR_LINK_INCOMING_JOINT_FORCE, nullptr, nullptr, nullptr },
      1,
      Cohort::eLink,
      6,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_LINK_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_LINK },
    { OVPHYSX_TENSOR_ARTICULATION_LINK_WRENCH_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eWrench9,
      { OVPHYSX_ATTR_WRENCH, nullptr, nullptr, nullptr },
      1,
      Cohort::eLink,
      9,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_LINK_COUNT,
      OVPHYSX_QUERY_TARGET_ARTICULATION_LINK },

    { OVPHYSX_TENSOR_ARTICULATION_SHAPE_FRICTION_AND_RESTITUTION_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eShapeVec3,
      { OVPHYSX_ATTR_STATIC_FRICTION, OVPHYSX_ATTR_DYNAMIC_FRICTION, OVPHYSX_ATTR_RESTITUTION, nullptr },
      3 },
    { OVPHYSX_TENSOR_ARTICULATION_CONTACT_OFFSET_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eShapeScalar,
      { OVPHYSX_ATTR_CONTACT_OFFSET, nullptr, nullptr, nullptr },
      1 },
    { OVPHYSX_TENSOR_ARTICULATION_REST_OFFSET_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eShapeScalar,
      { OVPHYSX_ATTR_REST_OFFSET, nullptr, nullptr, nullptr },
      1 },

    { OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_STIFFNESS_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_TENDON_STIFFNESS, nullptr, nullptr, nullptr },
      1,
      Cohort::eTendon,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_FIXED_TENDON_COUNT,
      OVPHYSX_QUERY_TARGET_FIXED_TENDON },
    { OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_DAMPING_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_TENDON_DAMPING, nullptr, nullptr, nullptr },
      1,
      Cohort::eTendon,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_FIXED_TENDON_COUNT,
      OVPHYSX_QUERY_TARGET_FIXED_TENDON },
    { OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_LIMIT_STIFFNESS_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_TENDON_LIMIT_STIFFNESS, nullptr, nullptr, nullptr },
      1,
      Cohort::eTendon,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_FIXED_TENDON_COUNT,
      OVPHYSX_QUERY_TARGET_FIXED_TENDON },
    { OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_LIMIT_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_TENDON_LIMIT, nullptr, nullptr, nullptr },
      1,
      Cohort::eTendon,
      2,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_FIXED_TENDON_COUNT,
      OVPHYSX_QUERY_TARGET_FIXED_TENDON },
    { OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_REST_LENGTH_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_TENDON_REST_LENGTH, nullptr, nullptr, nullptr },
      1,
      Cohort::eTendon,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_FIXED_TENDON_COUNT,
      OVPHYSX_QUERY_TARGET_FIXED_TENDON },
    { OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_OFFSET_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_TENDON_OFFSET, nullptr, nullptr, nullptr },
      1,
      Cohort::eTendon,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_FIXED_TENDON_COUNT,
      OVPHYSX_QUERY_TARGET_FIXED_TENDON },
    { OVPHYSX_TENSOR_ARTICULATION_SPATIAL_TENDON_STIFFNESS_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_TENDON_STIFFNESS, nullptr, nullptr, nullptr },
      1,
      Cohort::eTendon,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_SPATIAL_TENDON_COUNT,
      OVPHYSX_QUERY_TARGET_SPATIAL_TENDON },
    { OVPHYSX_TENSOR_ARTICULATION_SPATIAL_TENDON_DAMPING_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_TENDON_DAMPING, nullptr, nullptr, nullptr },
      1,
      Cohort::eTendon,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_SPATIAL_TENDON_COUNT,
      OVPHYSX_QUERY_TARGET_SPATIAL_TENDON },
    { OVPHYSX_TENSOR_ARTICULATION_SPATIAL_TENDON_LIMIT_STIFFNESS_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_TENDON_LIMIT_STIFFNESS, nullptr, nullptr, nullptr },
      1,
      Cohort::eTendon,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_SPATIAL_TENDON_COUNT,
      OVPHYSX_QUERY_TARGET_SPATIAL_TENDON },
    { OVPHYSX_TENSOR_ARTICULATION_SPATIAL_TENDON_OFFSET_F32,
      OVPHYSX_QUERY_TARGET_ARTICULATION,
      Pack::eScalar,
      { OVPHYSX_ATTR_TENDON_OFFSET, nullptr, nullptr, nullptr },
      1,
      Cohort::eTendon,
      0,
      false,
      false,
      { 0, 0, 0 },
      OVPHYSX_ATTR_SPATIAL_TENDON_COUNT,
      OVPHYSX_QUERY_TARGET_SPATIAL_TENDON },

    { OVPHYSX_TENSOR_DEFORMABLE_SIM_NODAL_POSITION_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME,
      Pack::eVec3,
      { OVPHYSX_ATTR_POINTS, nullptr, nullptr, nullptr },
      1,
      Cohort::eMesh,
      3,
      false,
      false,
      { 0, 0, 0 },
      nullptr,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME },
    { OVPHYSX_TENSOR_DEFORMABLE_SIM_NODAL_VELOCITY_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME,
      Pack::eVec3,
      { OVPHYSX_ATTR_VELOCITIES, nullptr, nullptr, nullptr },
      1,
      Cohort::eMesh,
      3,
      false,
      false,
      { 0, 0, 0 },
      nullptr,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME },
    { OVPHYSX_TENSOR_DEFORMABLE_SIM_KINEMATIC_TARGET_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME,
      Pack::eVec3,
      { OVPHYSX_ATTR_KINEMATIC_TARGET, nullptr, nullptr, nullptr },
      1,
      Cohort::eMesh,
      4,
      false,
      false,
      { 0, 0, 0 },
      nullptr,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME },
    { OVPHYSX_TENSOR_DEFORMABLE_REST_NODAL_POSITION_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME,
      Pack::eVec3,
      { OVPHYSX_ATTR_REST_POINTS, nullptr, nullptr, nullptr },
      1,
      Cohort::eMesh,
      3,
      false,
      false,
      { 0, 0, 0 },
      nullptr,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME },
    { OVPHYSX_TENSOR_DEFORMABLE_SIM_ELEMENT_INDICES_S32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME,
      Pack::eScalar,
      { OVPHYSX_ATTR_SIM_ELEMENT_INDICES, nullptr, nullptr, nullptr },
      1,
      Cohort::eMesh,
      4,
      false,
      true,
      { 0, 0, 0 },
      nullptr,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME },
    { OVPHYSX_TENSOR_DEFORMABLE_COLLISION_ELEMENT_INDICES_S32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME,
      Pack::eScalar,
      { OVPHYSX_ATTR_COLLISION_ELEMENT_INDICES, nullptr, nullptr, nullptr },
      1,
      Cohort::eMesh,
      4,
      false,
      true,
      { 0, 0, 0 },
      nullptr,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME },
    { OVPHYSX_TENSOR_SURFACE_DEFORMABLE_SIM_POSITION_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_SURFACE,
      Pack::eVec3,
      { OVPHYSX_ATTR_POINTS, nullptr, nullptr, nullptr },
      1,
      Cohort::eMesh,
      3,
      false,
      false,
      { 0, 0, 0 },
      nullptr,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_SURFACE },
    { OVPHYSX_TENSOR_SURFACE_DEFORMABLE_SIM_VELOCITY_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_SURFACE,
      Pack::eVec3,
      { OVPHYSX_ATTR_VELOCITIES, nullptr, nullptr, nullptr },
      1,
      Cohort::eMesh,
      3,
      false,
      false,
      { 0, 0, 0 },
      nullptr,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_SURFACE },
    { OVPHYSX_TENSOR_SURFACE_DEFORMABLE_REST_POSITION_F32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_SURFACE,
      Pack::eVec3,
      { OVPHYSX_ATTR_REST_POINTS, nullptr, nullptr, nullptr },
      1,
      Cohort::eMesh,
      3,
      false,
      false,
      { 0, 0, 0 },
      nullptr,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_SURFACE },
    { OVPHYSX_TENSOR_SURFACE_DEFORMABLE_SIM_ELEMENT_INDICES_S32,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_SURFACE,
      Pack::eScalar,
      { OVPHYSX_ATTR_SIM_ELEMENT_INDICES, nullptr, nullptr, nullptr },
      1,
      Cohort::eMesh,
      3,
      false,
      true,
      { 0, 0, 0 },
      nullptr,
      OVPHYSX_QUERY_TARGET_DEFORMABLE_SURFACE },
};

const Descriptor* findDescriptor(ovphysx_tensor_type_t type)
{
    for (const Descriptor& descriptor : g_kKDescriptors)
    {
        if (descriptor.type == type)
        {
            return &descriptor;
        }
    }
    return nullptr;
}

[[noreturn]] void fail(const std::string& message)
{
    const ovphysx_string_t error = ovphysx_get_last_error();
    const std::string detail(error.ptr ? error.ptr : "", error.ptr ? error.length : 0);
    throw std::runtime_error(detail.empty() ? message : message + ": " + detail);
}

void check(ovphysx_instance_handle_t handle, ovphysx_enqueue_result_t task, const char* what)
{
    const TaskResult result = completeTask(handle, task);
    if (result.status != OVPHYSX_API_SUCCESS)
    {
        throw std::runtime_error(result.error.empty() ? std::string(what) : what + (": " + result.error));
    }
}

std::mutex g_stageMutex;
std::atomic<uint64_t> g_sessionEpoch{ 1 };
std::atomic<uint64_t> g_sceneEpoch{ 1 };
struct AttachedStage
{
    ovstage_instance_t* stage{ nullptr };
    // Taken at attach, so a detach never reaches into the borrowed stage.
    path_dictionary_instance_t* dictionary{ nullptr };
    bool directGpu{ false };
    bool sleepBlocked{ false };
};

std::unordered_map<ovphysx_instance_handle_t, AttachedStage> g_stages;
// One flag per attached instance, so a warmup blocks only callers of that instance.
std::unordered_map<ovphysx_instance_handle_t, std::shared_ptr<std::once_flag>> g_warmed;

ovstage_instance_t* stageFor(ovphysx_instance_handle_t handle)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto found = g_stages.find(handle);
    if (found == g_stages.end() || found->second.stage == nullptr)
    {
        throw std::runtime_error("ovphysx session query requires an attached stage");
    }
    return found->second.stage;
}

bool directGpuFor(ovphysx_instance_handle_t handle)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto found = g_stages.find(handle);
    return found != g_stages.end() && found->second.directGpu;
}

bool sleepBlockedFor(ovphysx_instance_handle_t handle)
{
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto found = g_stages.find(handle);
    return found != g_stages.end() && found->second.sleepBlocked;
}

int selectionTargetCount(ovphysx_query_target_t target)
{
    // A rigid-body tensor binding included articulation links. The 0.7 rigid-body
    // query does not, so those rows come from the link target.
    return target == OVPHYSX_QUERY_TARGET_RIGID_BODY ? 2 : 1;
}

ovphysx_query_target_t selectionTargetAt(ovphysx_query_target_t target, int index)
{
    if (index == 1)
    {
        return OVPHYSX_QUERY_TARGET_ARTICULATION_LINK;
    }
    return target;
}

void warmupOnce(ovphysx_instance_handle_t handle)
{
    std::shared_ptr<std::once_flag> warmed;
    {
        std::lock_guard<std::mutex> lock(g_stageMutex);
        std::shared_ptr<std::once_flag>& slot = g_warmed[handle];
        if (!slot)
        {
            slot = std::make_shared<std::once_flag>();
        }
        warmed = slot;
    }
    // The warmup is a full simulate+fetch, so it runs outside the stage lock.
    // Idempotent. A scene that has already stepped may report success as well;
    // a failure here is left for the read that actually needs the column.
    std::call_once(*warmed, [handle]() { warmupSession(handle); });
}

// Device copies, clears, and synchronization go through the CUDA driver, which the display driver
// installs, so a host-only session never loads CUDA and needs no CUDA Toolkit library.
const common::cuda::CudaRuntime& cudaDriver(const char* operation)
{
    const auto& driver = common::cuda::CudaRuntime::getInstance(/*throwIfInvalid=*/false);
    if (!driver.isLoaded())
    {
        throw std::runtime_error(std::string("ovphysx session ") + operation + " needs the CUDA driver");
    }
    return driver;
}

bool isDevice(DLDevice device)
{
    return device.device_type == kDLCUDA;
}

void copyBytes(void* destination, DLDevice destinationDevice, const void* source, DLDevice sourceDevice, size_t bytes)
{
    if (bytes == 0)
    {
        return;
    }
    if (!isDevice(destinationDevice) && !isDevice(sourceDevice))
    {
        std::memcpy(destination, source, bytes);
        return;
    }
    // Unified addressing lets the driver infer each side's memory. The copy stays on the current
    // context, whose legacy stream ReadGuard::finishDefaultStreamCopies() drains.
    if (!cudaDriver("copy").copy(destination, source, bytes, /*throwIfInvalid=*/false))
    {
        throw std::runtime_error("ovphysx session copy failed");
    }
}

void syncBeforeRead(ovstage_cuda_sync_t sync)
{
    if (sync.stream == 0 && sync.wait_event == 0)
    {
        return;
    }
    const auto& driver = cudaDriver("sync");
    if (sync.wait_event != 0 &&
        !driver.synchronizeEvent(reinterpret_cast<common::cuda::Event>(sync.wait_event), /*throwIfInvalid=*/false))
    {
        throw std::runtime_error("ovphysx session event sync failed");
    }
    // The driver takes the runtime's special handles, such as 1 for the legacy default stream, as they are.
    if (sync.stream != 0 &&
        !driver.synchronizeStream(reinterpret_cast<common::cuda::Stream>(sync.stream), /*throwIfInvalid=*/false))
    {
        throw std::runtime_error("ovphysx session stream sync failed");
    }
}

size_t denseBytes(const DLTensor& tensor, int firstDimension)
{
    size_t count = 1;
    for (int dimension = firstDimension; dimension < tensor.ndim; ++dimension)
    {
        const int64_t extent = tensor.shape != nullptr ? tensor.shape[dimension] : 0;
        count *= static_cast<size_t>(extent > 0 ? extent : 0);
    }
    const size_t lanes = tensor.dtype.lanes != 0 ? tensor.dtype.lanes : 1;
    const size_t bits = tensor.dtype.bits != 0 ? tensor.dtype.bits : 8;
    return count * lanes * (bits / 8);
}

std::string primPathString(path_dictionary_instance_t* dictionary, ovx_primpath_t primPath)
{
    std::vector<ovx_token_t> tokenBuffer(64);
    ovx_token_t* tokens = nullptr;
    size_t tokenCount = 0;
    size_t processed = 0;
    if (path_dictionary_get_tokens_from_paths(
            dictionary, &primPath, 1, tokenBuffer.data(), tokenBuffer.size(), &tokens, &tokenCount, &processed)
                .status != OVX_API_SUCCESS ||
        processed != 1)
    {
        return {};
    }
    std::string path;
    for (size_t index = 0; index < tokenCount; ++index)
    {
        ovx_string_t name{};
        if (path_dictionary_get_strings_from_tokens(dictionary, &tokens[index], 1, &name).status == OVX_API_SUCCESS &&
            name.ptr != nullptr)
        {
            path += '/';
            path.append(name.ptr, name.length);
        }
    }
    return path;
}

std::string tokenString(path_dictionary_instance_t* dictionary, ovx_token_t token)
{
    ovx_string_t name{};
    if (dictionary == nullptr ||
        path_dictionary_get_strings_from_tokens(dictionary, &token, 1, &name).status != OVX_API_SUCCESS ||
        name.ptr == nullptr)
    {
        return {};
    }
    return std::string(name.ptr, name.length);
}

bool naturalPathLess(const std::string& left, const std::string& right)
{
    size_t leftIndex = 0;
    size_t rightIndex = 0;
    while (leftIndex < left.size() && rightIndex < right.size())
    {
        const unsigned char leftCharacter = static_cast<unsigned char>(left[leftIndex]);
        const unsigned char rightCharacter = static_cast<unsigned char>(right[rightIndex]);
        if (std::isdigit(leftCharacter) && std::isdigit(rightCharacter))
        {
            const size_t leftRun = leftIndex;
            const size_t rightRun = rightIndex;
            while (leftIndex < left.size() && std::isdigit(static_cast<unsigned char>(left[leftIndex])))
            {
                ++leftIndex;
            }
            while (rightIndex < right.size() && std::isdigit(static_cast<unsigned char>(right[rightIndex])))
            {
                ++rightIndex;
            }
            size_t leftSignificant = leftRun;
            size_t rightSignificant = rightRun;
            while (leftSignificant < leftIndex && left[leftSignificant] == '0')
            {
                ++leftSignificant;
            }
            while (rightSignificant < rightIndex && right[rightSignificant] == '0')
            {
                ++rightSignificant;
            }
            const size_t leftDigits = leftIndex - leftSignificant;
            const size_t rightDigits = rightIndex - rightSignificant;
            if (leftDigits != rightDigits)
            {
                return leftDigits < rightDigits;
            }
            const int comparison = left.compare(leftSignificant, leftDigits, right, rightSignificant, rightDigits);
            if (comparison != 0)
            {
                return comparison < 0;
            }
            const size_t leftLength = leftIndex - leftRun;
            const size_t rightLength = rightIndex - rightRun;
            if (leftLength != rightLength)
            {
                return leftLength < rightLength;
            }
            continue;
        }
        if (leftCharacter != rightCharacter)
        {
            return leftCharacter < rightCharacter;
        }
        ++leftIndex;
        ++rightIndex;
    }
    return left.size() < right.size();
}

std::vector<ovx_primpath_t> internPaths(ovstage_instance_t* stage, const std::vector<std::string>& paths)
{
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stage);
    if (dictionary == nullptr)
    {
        throw std::runtime_error("ovphysx session query has no path dictionary");
    }
    std::vector<ovx_string_t> strings(paths.size());
    for (size_t index = 0; index < paths.size(); ++index)
    {
        strings[index] = { paths[index].data(), paths[index].size() };
    }
    std::vector<ovx_primpath_t> handles(paths.size());
    if (path_dictionary_create_paths_from_strings(dictionary, strings.data(), strings.size(), handles.data()).status !=
        OVX_API_SUCCESS)
    {
        throw std::runtime_error("ovphysx session query could not intern prim paths");
    }
    return handles;
}

struct QueryGuard
{
    ovphysx_instance_handle_t handle{ 0 };
    ovphysx_query_handle_t query{ 0 };
    ~QueryGuard()
    {
        if (query != 0)
        {
            completeTask(handle, ovphysx_release_query(handle, query));
        }
    }
};

// Releasing the read releases every group it fetched, so reads skip ovphysx_release_group
// and keep each group until the whole read is consumed.
struct ReadGuard
{
    ovphysx_instance_handle_t handle{ 0 };
    ovphysx_read_handle_t read{ 0 };
    bool defaultStreamCopiesPending{ false };

    void finishDefaultStreamCopies()
    {
        if (defaultStreamCopiesPending)
        {
            // The consumer's default CUDA stream need not belong to the SDK's context.
            // Finish the copies before returning the SDK's borrowed column storage.
            syncBeforeRead({ 1, 0 });
            defaultStreamCopiesPending = false;
        }
    }

    ~ReadGuard()
    {
        if (read != 0)
        {
            try
            {
                finishDefaultStreamCopies();
            }
            catch (const std::exception& error)
            {
                const isaacsim::common::logging::Logger logger("isaacsim.physics_engines.physx");
                ISAACSIM_LOG_ERROR(logger, "Keeping an OVPhysX read alive until teardown: {}", error.what());
                return;
            }
            completeTask(handle, ovphysx_release_read(handle, read));
        }
    }
};

struct WriteGuard
{
    ovphysx_instance_handle_t handle{ 0 };
    ovphysx_write_handle_t write{ 0 };
    ~WriteGuard()
    {
        if (write != 0)
        {
            completeTask(handle, ovphysx_release_write(handle, write));
        }
    }
};

ovphysx_query_handle_t openSelection(ovphysx_instance_handle_t handle,
                                     ovphysx_query_target_t target,
                                     const std::vector<std::string>& paths,
                                     const std::string& pattern,
                                     ovstage_query_result_t* summary)
{
    std::vector<ovx_primpath_t> handles;
    ovphysx_query_selection_t selection{};
    if (!paths.empty())
    {
        handles = internPaths(stageFor(handle), paths);
        selection.prim_paths = handles.data();
        selection.prim_paths_count = static_cast<uint32_t>(handles.size());
    }
    else
    {
        selection.pattern = ovphysx_cstr(pattern.c_str());
    }
    ovphysx_query_handle_t query = 0;
    check(handle, ovphysx_query_selection(handle, target, &selection, &query, summary), "ovphysx_query_selection");
    if (query == 0)
    {
        fail("ovphysx_query_selection returned no query");
    }
    return query;
}

struct ColumnRow
{
    std::string path;
    std::vector<std::byte> bytes;
    // Trailing tensor axes for a fixed column such as jacobian, whose shape is
    // [objects, rows, columns]. Zero when the column has no such axes.
    int matrixRows = 0;
    int matrixColumns = 0;
};

struct Column
{
    std::string name;
    std::vector<ColumnRow> rows;
    // Row indices by path, built on the first lookup. A cohort read looks up every
    // DOF, link or tendon of every articulation, so a scan per lookup is quadratic.
    // Keys view the rows' own paths, so the index is rebuilt whenever the row
    // storage moves or grows, including in a copied Column.
    mutable std::unordered_map<std::string_view, std::vector<size_t>> rowsByPath;
    mutable const ColumnRow* indexedData = nullptr;
    mutable size_t indexedRows = 0;
};

// Indices of `column`'s rows on `path`, in column order.
const std::vector<size_t>& rowsOn(const Column& column, const std::string& path)
{
    if (column.indexedData != column.rows.data() || column.indexedRows != column.rows.size())
    {
        column.rowsByPath.clear();
        for (size_t index = 0; index < column.rows.size(); ++index)
        {
            column.rowsByPath[column.rows[index].path].push_back(index);
        }
        column.indexedData = column.rows.data();
        column.indexedRows = column.rows.size();
    }
    static const std::vector<size_t> s_kNone;
    const auto found = column.rowsByPath.find(path);
    return found != column.rowsByPath.end() ? found->second : s_kNone;
}

uint64_t primPathKey(ovx_primpath_t path)
{
    static_assert(sizeof(ovx_primpath_t) <= sizeof(uint64_t), "ovx_primpath_t no longer fits the cache key");
    uint64_t key = 0;
    std::memcpy(&key, &path, sizeof(path));
    return key;
}

bool rowSelected(const ovstage_data_t& data, uint32_t row)
{
    if (data.mask == nullptr)
    {
        return true;
    }
    const uint64_t word = data.mask[row / 64];
    return (word & (uint64_t{ 1 } << (row % 64))) != 0;
}

// Path strings by path handle for each dictionary. A handle names the same path for
// the dictionary's lifetime, and building the string token by token dominates
// a cohort read, so each one is built once. Cleared when a stage attaches or detaches.
std::mutex g_pathStringMutex;
std::unordered_map<path_dictionary_instance_t*, std::unordered_map<uint64_t, std::string>> g_pathStrings;

// Attribute name tokens for one dictionary. The session read and write calls take a
// token, so a repeated call does not look the name up again. Cleared with the path strings.
std::mutex g_attributeTokenMutex;
std::unordered_map<path_dictionary_instance_t*, std::unordered_map<std::string, ovx_token_t>> g_attributeTokens;

void forgetAttributeTokens(path_dictionary_instance_t* dictionary)
{
    std::lock_guard<std::mutex> lock(g_attributeTokenMutex);
    g_attributeTokens.erase(dictionary);
}

ovx_token_t cachedAttributeToken(path_dictionary_instance_t* dictionary, const char* name)
{
    if (dictionary == nullptr || name == nullptr)
    {
        return OVX_INVALID_TOKEN;
    }
    const std::string key(name);
    {
        std::lock_guard<std::mutex> lock(g_attributeTokenMutex);
        const auto dictionaryTokens = g_attributeTokens.find(dictionary);
        if (dictionaryTokens != g_attributeTokens.end())
        {
            const auto found = dictionaryTokens->second.find(key);
            if (found != dictionaryTokens->second.end())
            {
                return found->second;
            }
        }
    }
    const ovx_string_t text{ name, std::strlen(name) };
    ovx_token_t token = OVX_INVALID_TOKEN;
    if (path_dictionary_create_tokens_from_strings(dictionary, &text, 1, &token).status != OVX_API_SUCCESS ||
        token == OVX_INVALID_TOKEN)
    {
        return OVX_INVALID_TOKEN;
    }
    std::lock_guard<std::mutex> lock(g_attributeTokenMutex);
    g_attributeTokens[dictionary].emplace(key, token);
    return token;
}

// Fills one request per name. A token leaves the string empty so ovphysx uses the token.
void fillAttributeRequests(path_dictionary_instance_t* dictionary,
                           const char* const* names,
                           int nameCount,
                           std::vector<ovx_token_or_string_t>& attributes)
{
    attributes.resize(static_cast<size_t>(std::max(nameCount, 0)));
    for (int index = 0; index < nameCount; ++index)
    {
        ovx_token_or_string_t attribute{};
        attribute.token = cachedAttributeToken(dictionary, names[index]);
        if (attribute.token == OVX_INVALID_TOKEN)
        {
            attribute.string = { names[index], names[index] != nullptr ? std::strlen(names[index]) : 0 };
        }
        attributes[static_cast<size_t>(index)] = attribute;
    }
}

void forgetPathStrings(path_dictionary_instance_t* dictionary)
{
    forgetAttributeTokens(dictionary);
    std::lock_guard<std::mutex> lock(g_pathStringMutex);
    g_pathStrings.erase(dictionary);
}

// Path string of one path key, through the same cache as groupPaths.
std::string cachedPathString(path_dictionary_instance_t* dictionary, uint64_t key)
{
    std::lock_guard<std::mutex> lock(g_pathStringMutex);
    const auto [cached, inserted] = g_pathStrings[dictionary].try_emplace(key);
    if (inserted)
    {
        ovx_primpath_t path{};
        std::memcpy(&path, &key, sizeof(path));
        cached->second = primPathString(dictionary, path);
    }
    return cached->second;
}

std::vector<std::string> groupPaths(path_dictionary_instance_t* dictionary, const ovstage_prim_group_t& prims)
{
    std::vector<std::string> paths(prims.count);
    if (prims.count == 0 || prims.list.raw_id == 0)
    {
        return paths;
    }
    uint32_t highest = prims.offset;
    for (uint32_t row = 0; row < prims.count; ++row)
    {
        const uint32_t index = prims.index_map != nullptr ? prims.index_map[row] : prims.offset + row;
        highest = std::max(highest, index);
    }
    std::vector<ovx_primpath_t> handles(static_cast<size_t>(highest) + 1);
    size_t retrieved = 0;
    if (path_dictionary_get_paths_from_path_list(dictionary, prims.list, 0, handles.size(), handles.data(), &retrieved)
            .status != OVX_API_SUCCESS)
    {
        return paths;
    }
    std::lock_guard<std::mutex> lock(g_pathStringMutex);
    std::unordered_map<uint64_t, std::string>& strings = g_pathStrings[dictionary];
    for (uint32_t row = 0; row < prims.count; ++row)
    {
        const uint32_t index = prims.index_map != nullptr ? prims.index_map[row] : prims.offset + row;
        if (index < retrieved)
        {
            const auto [cached, inserted] = strings.try_emplace(primPathKey(handles[index]));
            if (inserted)
            {
                cached->second = primPathString(dictionary, handles[index]);
            }
            paths[row] = cached->second;
        }
    }
    return paths;
}

bool getGroupPathHandles(path_dictionary_instance_t* dictionary,
                         const ovstage_prim_group_t& prims,
                         std::vector<ovx_primpath_t>& handles)
{
    if (prims.count == 0 || prims.list.raw_id == 0)
    {
        handles.clear();
        return false;
    }
    uint32_t highest = prims.offset;
    for (uint32_t row = 0; row < prims.count; ++row)
    {
        const uint32_t index = prims.index_map != nullptr ? prims.index_map[row] : prims.offset + row;
        highest = std::max(highest, index);
    }
    handles.resize(static_cast<size_t>(highest) + 1);
    size_t retrieved = 0;
    if (path_dictionary_get_paths_from_path_list(dictionary, prims.list, 0, handles.size(), handles.data(), &retrieved)
            .status != OVX_API_SUCCESS)
    {
        handles.clear();
        return false;
    }
    handles.resize(retrieved);
    return retrieved > highest;
}

std::vector<ovx_primpath_t> groupPathHandles(path_dictionary_instance_t* dictionary, const ovstage_prim_group_t& prims)
{
    std::vector<ovx_primpath_t> handles;
    getGroupPathHandles(dictionary, prims, handles);
    return handles;
}


// Where one row of a read column lives, before any copy.
struct GroupRowSource
{
    const std::byte* data{ nullptr };
    size_t bytes{ 0 };
    DLDevice device{ kDLCPU, 0 };
};

GroupRowSource groupRowSource(const ovstage_read_column_t& column, const ovstage_prim_group_t& prims, uint32_t row)
{
    const uint32_t dataIndex = column.data.index_map != nullptr ? column.data.index_map[row] : row;
    // Array columns store one element buffer per prim. A single tensor is that
    // prim's whole buffer, except a packed tensor shared by several prims,
    // which is split evenly. A fixed column stacks prims on the leading axis.
    const bool packedArray = column.is_array && column.data.tensor_count == 1 && prims.count > 1;
    const bool perRow = (column.is_array && !packedArray) || column.data.tensor_count > 1;
    const DLTensor& tensor = perRow ? column.data.tensors[dataIndex] : column.data.tensors[0];
    const uint32_t innerRow = perRow ? 0 : dataIndex;
    size_t rowBytes = denseBytes(tensor, perRow ? 0 : 1);
    const auto* source = static_cast<const std::byte*>(tensor.data);
    if (packedArray && prims.count > 0 && denseBytes(tensor, 0) % prims.count == 0)
    {
        rowBytes = denseBytes(tensor, 0) / prims.count;
        if (source != nullptr)
        {
            source += static_cast<size_t>(row) * rowBytes;
        }
    }
    else if (source != nullptr)
    {
        source += static_cast<size_t>(innerRow) * rowBytes;
    }
    return GroupRowSource{ source, rowBytes, tensor.device };
}

std::vector<std::byte> copyGroupRow(const ovstage_read_column_t& column, const ovstage_prim_group_t& prims, uint32_t row)
{
    syncBeforeRead(column.data.cuda_sync);
    const GroupRowSource source = groupRowSource(column, prims, row);
    std::vector<std::byte> bytes(source.bytes);
    if (source.data != nullptr && source.bytes > 0)
    {
        copyBytes(bytes.data(), DLDevice{ kDLCPU, 0 }, source.data, source.device, source.bytes);
    }
    return bytes;
}

std::vector<Column> readColumns(ovphysx_instance_handle_t handle,
                                ovphysx_query_handle_t query,
                                const char* const* names,
                                int nameCount,
                                bool keepArrays)
{
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stageFor(handle));
    std::vector<ovx_token_or_string_t> attributes;
    fillAttributeRequests(dictionary, names, nameCount, attributes);
    ReadGuard guard;
    guard.handle = handle;
    const ovstage_cuda_sync_t ready{};
    check(handle,
          ovphysx_read(handle, query, attributes.data(), static_cast<size_t>(nameCount), ready, &guard.read, nullptr),
          "ovphysx_read");
    std::vector<Column> columns(static_cast<size_t>(nameCount));
    for (int index = 0; index < nameCount; ++index)
    {
        columns[static_cast<size_t>(index)].name = names[index];
    }
    for (;;)
    {
        const ovstage_read_group_t* group = nullptr;
        check(handle, ovphysx_fetch_read_next(handle, guard.read, &group), "ovphysx_fetch_read_next");
        if (group == nullptr)
        {
            break;
        }
        if (group->prims.count == 0 || group->columns == nullptr)
        {
            continue;
        }
        const std::vector<std::string> paths = groupPaths(dictionary, group->prims);
        for (size_t columnIndex = 0; columnIndex < group->column_count; ++columnIndex)
        {
            const ovstage_read_column_t& readColumn = group->columns[columnIndex];
            if (readColumn.is_delete || readColumn.data.tensors == nullptr || readColumn.data.tensor_count == 0)
            {
                continue;
            }
            if (readColumn.is_array && !keepArrays)
            {
                continue;
            }
            Column* column = nullptr;
            for (int index = 0; index < nameCount; ++index)
            {
                const ovx_token_or_string_t& attribute = attributes[static_cast<size_t>(index)];
                const bool matches = attribute.string.ptr == nullptr ? attribute.token == readColumn.attribute :
                                                                       columns[static_cast<size_t>(index)].name ==
                                                                           tokenString(dictionary, readColumn.attribute);
                if (matches)
                {
                    column = &columns[static_cast<size_t>(index)];
                    break;
                }
            }
            if (column == nullptr)
            {
                continue;
            }
            const uint32_t rows = readColumn.is_array ? readColumn.data.tensor_count : group->prims.count;
            for (uint32_t row = 0; row < rows && row < paths.size(); ++row)
            {
                if (!rowSelected(readColumn.data, row) || paths[row].empty())
                {
                    continue;
                }
                ColumnRow copied{ paths[row], copyGroupRow(readColumn, group->prims, row) };
                const bool packedArray =
                    readColumn.is_array && readColumn.data.tensor_count == 1 && group->prims.count > 1;
                const bool perRow = (readColumn.is_array && !packedArray) || readColumn.data.tensor_count > 1;
                const uint32_t dataIndex = readColumn.data.index_map != nullptr ? readColumn.data.index_map[row] : row;
                const DLTensor& tensor = perRow ? readColumn.data.tensors[dataIndex] : readColumn.data.tensors[0];
                if (!perRow && tensor.ndim >= 3 && tensor.shape != nullptr)
                {
                    copied.matrixRows = static_cast<int>(tensor.shape[1]);
                    copied.matrixColumns = static_cast<int>(tensor.shape[2]);
                }
                column->rows.push_back(std::move(copied));
            }
        }
    }
    return columns;
}

const Column* findColumn(const std::vector<Column>& columns, const char* name)
{
    for (const Column& column : columns)
    {
        if (column.name == name)
        {
            return &column;
        }
    }
    return nullptr;
}

const ColumnRow* findRow(const Column& column, const std::string& path)
{
    const std::vector<size_t>& rows = rowsOn(column, path);
    return rows.empty() ? nullptr : &column.rows[rows.front()];
}

// One unlocked axis is its own row on the joint, in PhysX axis order. A single
// row still packs every axis, and the axis id selects that row's lanes.
struct DofLocation
{
    const ColumnRow* row = nullptr;
    size_t inRowOffset = 0;
    size_t blobOffset = 0;
};

DofLocation locateDof(const Column& column, const std::string& path, int ordinal, int axis, int lanes, size_t laneBytes)
{
    DofLocation location;
    const std::vector<size_t>& rows = rowsOn(column, path);
    const int count = static_cast<int>(rows.size());
    if (ordinal >= 0 && ordinal < count)
    {
        size_t cursor = 0;
        for (int index = 0; index < ordinal; ++index)
        {
            cursor += column.rows[rows[static_cast<size_t>(index)]].bytes.size();
        }
        location.row = &column.rows[rows[static_cast<size_t>(ordinal)]];
        location.blobOffset = cursor;
    }
    if (count <= 1)
    {
        location.row = findRow(column, path);
        location.inRowOffset = static_cast<size_t>(std::max(axis, 0)) * static_cast<size_t>(lanes) * laneBytes;
        location.blobOffset = location.inRowOffset;
    }
    else if (ordinal < 0 || ordinal >= count)
    {
        location.row = nullptr;
    }
    return location;
}

std::vector<std::string> orderedPaths(const std::vector<Column>& columns)
{
    std::vector<std::string> paths;
    std::unordered_set<std::string> seen;
    for (const Column& column : columns)
    {
        for (const ColumnRow& row : column.rows)
        {
            if (seen.insert(row.path).second)
            {
                paths.push_back(row.path);
            }
        }
    }
    std::sort(paths.begin(), paths.end(), naturalPathLess);
    return paths;
}

int32_t scalarInt(const ColumnRow& row)
{
    int32_t value = 0;
    if (row.bytes.size() >= sizeof(int32_t))
    {
        std::memcpy(&value, row.bytes.data(), sizeof(int32_t));
    }
    return value;
}

void placeFloats(std::byte* destination, size_t destinationBytes, const std::byte* source, size_t sourceBytes)
{
    const size_t bytes = std::min(destinationBytes, sourceBytes);
    if (bytes > 0)
    {
        std::memcpy(destination, source, bytes);
    }
}

void placeBlock(float* destination,
                int destinationRows,
                int destinationColumns,
                const float* source,
                int sourceRows,
                int sourceColumns)
{
    const int rows = std::min(sourceRows, destinationRows);
    const int columns = std::min(sourceColumns, destinationColumns);
    for (int row = 0; row < rows; ++row)
    {
        std::memcpy(destination + static_cast<size_t>(row) * static_cast<size_t>(destinationColumns),
                    source + static_cast<size_t>(row) * static_cast<size_t>(sourceColumns),
                    static_cast<size_t>(columns) * sizeof(float));
    }
}

size_t rowFloats(const std::vector<int64_t>& shape)
{
    size_t count = 1;
    for (size_t dimension = 1; dimension < shape.size(); ++dimension)
    {
        count *= static_cast<size_t>(shape[dimension] > 0 ? shape[dimension] : 0);
    }
    return count;
}

SessionLayout layoutFromShape(std::vector<int64_t> shape, bool uint8, bool hasUniformRows = false)
{
    SessionLayout layout;
    layout.present = !shape.empty() && shape[0] > 0;
    layout.hasUniformRows = hasUniformRows;
    layout.uint8 = uint8;
    layout.shape = std::move(shape);
    return layout;
}

struct Topology
{
    int rows{ 0 };
    int columns{ 0 };
    int coordinates{ 0 };
    int centroidalColumns{ 1 };
};

Topology readTopology(const std::vector<std::string>& paths, const std::vector<Column>& columns)
{
    const Column* dofs = findColumn(columns, OVPHYSX_ATTR_DOF_COUNT);
    const Column* links = findColumn(columns, OVPHYSX_ATTR_LINK_COUNT);
    const Column* fixed = findColumn(columns, OVPHYSX_ATTR_IS_FIXED_BASE);
    Topology topology;
    for (const std::string& path : paths)
    {
        const int dofCount = (dofs != nullptr && findRow(*dofs, path) != nullptr) ? scalarInt(*findRow(*dofs, path)) : 0;
        const int linkCount =
            (links != nullptr && findRow(*links, path) != nullptr) ? scalarInt(*findRow(*links, path)) : 1;
        const bool isFixed =
            fixed != nullptr && findRow(*fixed, path) != nullptr && scalarInt(*findRow(*fixed, path)) != 0;
        const int linkRows = std::max(linkCount - 1, 0) * 6;
        const int jacobianRows = linkRows + (isFixed ? 0 : 6);
        const int jacobianColumns = dofCount + (isFixed ? 0 : 6);
        topology.rows = std::max(topology.rows, jacobianRows);
        topology.columns = std::max(topology.columns, jacobianColumns);
        topology.coordinates = std::max(topology.coordinates, jacobianColumns);
        if (!isFixed)
        {
            topology.centroidalColumns = std::max(topology.centroidalColumns, dofCount + 7);
        }
    }
    return topology;
}

int maxShapeCount(const std::vector<Column>& columns)
{
    const Column* counts = findColumn(columns, OVPHYSX_ATTR_SHAPE_COUNT);
    int widest = 0;
    if (counts == nullptr)
    {
        return 0;
    }
    for (const ColumnRow& row : counts->rows)
    {
        widest = std::max(widest, scalarInt(row));
    }
    return widest;
}

const char* orderProbeAttribute(const Descriptor& descriptor)
{
    if (descriptor.cohort == Cohort::eMesh)
    {
        return std::strcmp(descriptor.attributes[0], OVPHYSX_ATTR_KINEMATIC_TARGET) == 0 ? OVPHYSX_ATTR_POINTS :
                                                                                           descriptor.attributes[0];
    }
    if (descriptor.target == OVPHYSX_QUERY_TARGET_ARTICULATION)
    {
        return OVPHYSX_ATTR_DOF_COUNT;
    }
    return descriptor.target == OVPHYSX_QUERY_TARGET_DEFORMABLE_MATERIAL ? descriptor.attributes[0] : OVPHYSX_ATTR_MASS;
}

std::vector<std::string> resolveOrder(ovphysx_instance_handle_t handle,
                                      const Descriptor& descriptor,
                                      const std::string& pattern,
                                      const std::optional<std::vector<std::string>>& resolvedPaths,
                                      std::vector<std::string>& rowPaths,
                                      std::vector<Column>* probeColumns,
                                      uint64_t* matchedPrims = nullptr)
{
    if (!rowPaths.empty())
    {
        return rowPaths;
    }
    if (resolvedPaths.has_value() && !resolvedPaths->empty())
    {
        rowPaths = *resolvedPaths;
        return rowPaths;
    }
    const bool mesh = descriptor.cohort == Cohort::eMesh;
    if (mesh)
    {
        warmupOnce(handle);
    }
    // position is scene_device and needs DirectGPU warmup, which this probe does
    // not force: a view warms up before it discovers its bindings, so the order
    // probe stays on host columns (counts and the fixed-base flag).
    const char* names[] = { orderProbeAttribute(descriptor), OVPHYSX_ATTR_SHAPE_COUNT, OVPHYSX_ATTR_LINK_COUNT,
                            OVPHYSX_ATTR_IS_FIXED_BASE };
    const int nameCount = mesh ? 1 : (descriptor.target == OVPHYSX_QUERY_TARGET_ARTICULATION ? 4 : 2);
    std::vector<Column> columns;
    uint64_t totalPrims = 0;
    const int targets = selectionTargetCount(descriptor.target);
    for (int index = 0; index < targets; ++index)
    {
        try
        {
            ovstage_query_result_t summary{};
            QueryGuard guard;
            guard.handle = handle;
            guard.query = openSelection(handle, selectionTargetAt(descriptor.target, index), {}, pattern, &summary);
            totalPrims += summary.total_prim_count;
            std::vector<Column> part = readColumns(handle, guard.query, names, nameCount, mesh);
            if (columns.empty())
            {
                columns = std::move(part);
            }
            else
            {
                const size_t count = std::min(columns.size(), part.size());
                for (size_t column = 0; column < count; ++column)
                {
                    columns[column].rows.insert(columns[column].rows.end(),
                                                std::make_move_iterator(part[column].rows.begin()),
                                                std::make_move_iterator(part[column].rows.end()));
                }
            }
        }
        catch (const std::runtime_error&)
        {
            if (targets == 1)
            {
                throw;
            }
        }
    }
    if (probeColumns != nullptr)
    {
        *probeColumns = columns;
    }
    if (matchedPrims != nullptr)
    {
        *matchedPrims = totalPrims;
    }
    rowPaths = orderedPaths(columns);
    if (rowPaths.empty() && totalPrims == 0)
    {
        return {};
    }
    return rowPaths;
}

void copyTensor(const DLTensor& destination, const std::vector<std::byte>& host)
{
    const size_t bytes = std::min(host.size(), denseBytes(destination, 0));
    copyBytes(destination.data, destination.device, host.data(), DLDevice{ kDLCPU, 0 }, bytes);
}

std::vector<std::byte> hostTensor(const DLTensor& tensor)
{
    std::vector<std::byte> host(denseBytes(tensor, 0));
    copyBytes(host.data(), DLDevice{ kDLCPU, 0 }, tensor.data, tensor.device, host.size());
    return host;
}

size_t sourceRowBytes(const DLTensor& source)
{
    if (source.ndim <= 0)
    {
        return denseBytes(source, 0);
    }
    return denseBytes(source, 1);
}

void placePacked(const Descriptor& descriptor,
                 const std::vector<std::string>& rowPaths,
                 const std::vector<Column>& columns,
                 const std::vector<int64_t>& shape,
                 std::vector<std::byte>& host)
{
    const size_t rowBytes =
        shape.size() <= 1 ? (descriptor.pack == Pack::eFlag ? 1 : sizeof(float)) : rowFloats(shape) * sizeof(float);
    for (size_t index = 0; index < rowPaths.size(); ++index)
    {
        const std::string& path = rowPaths[index];
        std::byte* destination = host.data() + index * rowBytes;
        if (descriptor.pack == Pack::ePose7 || descriptor.pack == Pack::eTwist6)
        {
            const size_t firstFloats = 3;
            const size_t secondFloats = descriptor.pack == Pack::ePose7 ? 4 : 3;
            const Column* first = findColumn(columns, descriptor.attributes[0]);
            const Column* second = findColumn(columns, descriptor.attributes[1]);
            if (first != nullptr && findRow(*first, path) != nullptr)
            {
                placeFloats(destination, firstFloats * sizeof(float), findRow(*first, path)->bytes.data(),
                            findRow(*first, path)->bytes.size());
            }
            if (second != nullptr && findRow(*second, path) != nullptr)
            {
                placeFloats(destination + firstFloats * sizeof(float), secondFloats * sizeof(float),
                            findRow(*second, path)->bytes.data(), findRow(*second, path)->bytes.size());
            }
        }
        else if (descriptor.pack == Pack::eShapeVec3)
        {
            const int shapes = shape.size() >= 2 ? static_cast<int>(shape[1]) : 0;
            float* values = reinterpret_cast<float*>(destination);
            for (int component = 0; component < descriptor.attributeCount; ++component)
            {
                const Column* column = findColumn(columns, descriptor.attributes[component]);
                const ColumnRow* row = column != nullptr ? findRow(*column, path) : nullptr;
                if (row == nullptr)
                {
                    continue;
                }
                const int available = static_cast<int>(row->bytes.size() / sizeof(float));
                for (int shapeIndex = 0; shapeIndex < shapes && shapeIndex < available; ++shapeIndex)
                {
                    float value = 0.0f;
                    std::memcpy(
                        &value, row->bytes.data() + static_cast<size_t>(shapeIndex) * sizeof(float), sizeof(float));
                    values[static_cast<size_t>(shapeIndex) * 3 + static_cast<size_t>(component)] = value;
                }
            }
        }
        else if (descriptor.pack == Pack::eJacobian || descriptor.pack == Pack::eMassMatrix ||
                 descriptor.pack == Pack::eCentroidal)
        {
            const Column* column = findColumn(columns, descriptor.attributes[0]);
            const ColumnRow* row = column != nullptr ? findRow(*column, path) : nullptr;
            if (row == nullptr || row->bytes.size() < sizeof(float))
            {
                continue;
            }
            const float* source = reinterpret_cast<const float*>(row->bytes.data());
            const int sourceFloats = static_cast<int>(row->bytes.size() / sizeof(float));
            float* values = reinterpret_cast<float*>(destination);
            if (descriptor.pack == Pack::eJacobian && shape.size() == 3)
            {
                int sourceRows = static_cast<int>(shape[1]);
                int sourceColumns = static_cast<int>(shape[2]);
                // The jacobian column's own tensor axes are the matrix shape. A
                // separate jacobian-shape attribute is not part of this SDK.
                if (row->matrixRows > 0 && row->matrixColumns > 0 && row->matrixRows * row->matrixColumns <= sourceFloats)
                {
                    sourceRows = row->matrixRows;
                    sourceColumns = row->matrixColumns;
                }
                else if (sourceFloats != sourceRows * sourceColumns && sourceColumns > 0 &&
                         sourceFloats % sourceColumns == 0)
                {
                    sourceRows = sourceFloats / sourceColumns;
                }
                placeBlock(
                    values, static_cast<int>(shape[1]), static_cast<int>(shape[2]), source, sourceRows, sourceColumns);
            }
            else if (descriptor.pack == Pack::eMassMatrix && shape.size() == 3)
            {
                const int width = static_cast<int>(shape[2]);
                int sourceWidth = static_cast<int>(std::lround(std::sqrt(static_cast<double>(sourceFloats))));
                if (sourceWidth * sourceWidth != sourceFloats)
                {
                    sourceWidth = width;
                }
                placeBlock(values, width, width, source, sourceWidth, sourceWidth);
            }
            else if (shape.size() == 3)
            {
                const int columns = static_cast<int>(shape[2]);
                const int sourceColumns = columns > 0 && sourceFloats % 6 == 0 ? sourceFloats / 6 : columns;
                placeBlock(values, 6, columns, source, 6, sourceColumns);
            }
        }
        else if (descriptor.pack == Pack::eFlag)
        {
            const Column* column = findColumn(columns, descriptor.attributes[0]);
            const ColumnRow* row = column != nullptr ? findRow(*column, path) : nullptr;
            if (row != nullptr && !row->bytes.empty())
            {
                // The read column is one uint8. A float 0/1 column still has to
                // become that byte; the low byte of 1.0f is 0.
                if (row->bytes.size() >= sizeof(float))
                {
                    float value = 0.0f;
                    std::memcpy(&value, row->bytes.data(), sizeof(float));
                    destination[0] = std::byte{ static_cast<unsigned char>(value != 0.0f ? 1 : 0) };
                }
                else
                {
                    destination[0] = row->bytes[0];
                }
            }
        }
        else
        {
            const Column* column = findColumn(columns, descriptor.attributes[0]);
            const ColumnRow* row = column != nullptr ? findRow(*column, path) : nullptr;
            if (row != nullptr)
            {
                placeFloats(destination, rowBytes, row->bytes.data(), row->bytes.size());
            }
        }
    }
}

std::vector<std::string> selectedPaths(const std::vector<std::string>& rowPaths, const int32_t* indices, int64_t indexCount)
{
    if (indices == nullptr)
    {
        return rowPaths;
    }
    std::vector<std::string> selected;
    selected.reserve(static_cast<size_t>(indexCount));
    for (int64_t index = 0; index < indexCount; ++index)
    {
        const int32_t row = indices[index];
        if (row >= 0 && static_cast<size_t>(row) < rowPaths.size())
        {
            selected.push_back(rowPaths[static_cast<size_t>(row)]);
        }
    }
    return selected;
}

void writeAttributeRows(const ovstage_map_group_t& group,
                        path_dictionary_instance_t* dictionary,
                        const std::unordered_map<std::string, size_t>& indexOf,
                        const std::vector<std::byte>& source,
                        size_t sourceRowBytes,
                        int component,
                        int componentCount,
                        size_t componentFloats)
{
    if (group.data.tensors == nullptr || group.data.tensor_count == 0 || group.prims.count == 0)
    {
        return;
    }
    syncBeforeRead(group.data.cuda_sync);
    const bool perRow = group.data.tensor_count > 1;
    const std::vector<std::string> paths = groupPaths(dictionary, group.prims);
    const uint32_t rows = perRow ? group.data.tensor_count : group.prims.count;
    for (uint32_t row = 0; row < rows && row < paths.size(); ++row)
    {
        const auto found = indexOf.find(paths[row]);
        if (found == indexOf.end())
        {
            continue;
        }
        const uint32_t dataIndex = group.data.index_map != nullptr ? group.data.index_map[row] : row;
        DLTensor& tensor = const_cast<DLTensor&>(perRow ? group.data.tensors[dataIndex] : group.data.tensors[0]);
        const uint32_t innerRow = perRow ? 0 : dataIndex;
        const size_t destinationRowBytes = denseBytes(tensor, perRow ? 0 : 1);
        if (tensor.data == nullptr || destinationRowBytes == 0)
        {
            continue;
        }
        const std::byte* sourceRow = source.data() + found->second * sourceRowBytes;
        std::vector<std::byte> image(destinationRowBytes);
        if (componentCount > 1 && componentFloats > 0)
        {
            const size_t floats = image.size() / sizeof(float);
            auto* destinationFloats = reinterpret_cast<float*>(image.data());
            const auto* sourceFloats = reinterpret_cast<const float*>(sourceRow);
            for (size_t lane = 0; lane < floats && lane < componentFloats; ++lane)
            {
                destinationFloats[lane] =
                    sourceFloats[lane * static_cast<size_t>(componentCount) + static_cast<size_t>(component)];
            }
        }
        else
        {
            const size_t offset = static_cast<size_t>(component) * componentFloats * sizeof(float);
            if (offset < sourceRowBytes)
            {
                placeFloats(image.data(), image.size(), sourceRow + offset, sourceRowBytes - offset);
            }
        }
        auto* destination = static_cast<std::byte*>(tensor.data) + static_cast<size_t>(innerRow) * destinationRowBytes;
        copyBytes(destination, tensor.device, image.data(), DLDevice{ kDLCPU, 0 }, image.size());
    }
}

// A disable-gravity column is one uint8 per body. Treating that byte as a float
// writes nothing, because the row is narrower than one float, and the read then
// reports the flag as clear.
void writeFlagRows(const ovstage_map_group_t& group,
                   path_dictionary_instance_t* dictionary,
                   const std::unordered_map<std::string, size_t>& indexOf,
                   const std::vector<std::byte>& source,
                   size_t sourceRowBytes)
{
    if (group.data.tensors == nullptr || group.data.tensor_count == 0 || group.prims.count == 0 || sourceRowBytes == 0)
    {
        return;
    }
    syncBeforeRead(group.data.cuda_sync);
    const bool perRow = group.data.tensor_count > 1;
    const std::vector<std::string> paths = groupPaths(dictionary, group.prims);
    const uint32_t rows = perRow ? group.data.tensor_count : group.prims.count;
    for (uint32_t row = 0; row < rows && row < paths.size(); ++row)
    {
        const auto found = indexOf.find(paths[row]);
        if (found == indexOf.end())
        {
            continue;
        }
        const uint32_t dataIndex = group.data.index_map != nullptr ? group.data.index_map[row] : row;
        DLTensor& tensor = const_cast<DLTensor&>(perRow ? group.data.tensors[dataIndex] : group.data.tensors[0]);
        const uint32_t innerRow = perRow ? 0 : dataIndex;
        const size_t destinationRowBytes = denseBytes(tensor, perRow ? 0 : 1);
        if (tensor.data == nullptr || destinationRowBytes == 0)
        {
            continue;
        }
        const std::byte* sourceRow = source.data() + found->second * sourceRowBytes;
        auto* destination = static_cast<std::byte*>(tensor.data) + static_cast<size_t>(innerRow) * destinationRowBytes;
        const bool floatColumn = tensor.dtype.code == static_cast<uint8_t>(kDLFloat) && tensor.dtype.bits >= 32;
        if (floatColumn)
        {
            float value = 0.0f;
            if (sourceRowBytes >= sizeof(float))
            {
                std::memcpy(&value, sourceRow, sizeof(float));
            }
            else if (sourceRowBytes > 0 && sourceRow[0] != std::byte{ 0 })
            {
                value = 1.0f;
            }
            copyBytes(destination, tensor.device, &value, DLDevice{ kDLCPU, 0 }, sizeof(float));
        }
        else
        {
            std::byte value{ 0 };
            if (sourceRowBytes >= sizeof(float))
            {
                float decoded = 0.0f;
                std::memcpy(&decoded, sourceRow, sizeof(float));
                value = std::byte{ static_cast<unsigned char>(decoded != 0.0f ? 1 : 0) };
            }
            else if (sourceRowBytes > 0)
            {
                value = sourceRow[0];
            }
            copyBytes(destination, tensor.device, &value, DLDevice{ kDLCPU, 0 }, 1);
        }
    }
}

void commitWrite(ovphysx_instance_handle_t handle,
                 ovphysx_query_target_t target,
                 const std::vector<std::string>& paths,
                 const char* const* names,
                 int nameCount,
                 const std::function<void(const ovstage_map_group_t&, size_t)>& fill,
                 ovphysx_query_handle_t reusedQuery = 0)
{
    if (paths.empty())
    {
        return;
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.commitWrite");
    QueryGuard query;
    ovphysx_query_handle_t active = reusedQuery;
    if (active == 0)
    {
        query.handle = handle;
        query.query = openSelection(handle, target, paths, {}, nullptr);
        active = query.query;
    }
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stageFor(handle));
    std::vector<ovx_token_or_string_t> attributes;
    fillAttributeRequests(dictionary, names, nameCount, attributes);
    WriteGuard writer;
    writer.handle = handle;
    check(handle,
          ovphysx_write(handle, active, attributes.data(), static_cast<size_t>(nameCount), &writer.write, nullptr),
          "ovphysx_write");
    for (;;)
    {
        ovphysx_fetched_write_group_t fetched{};
        check(handle, ovphysx_fetch_write_next(handle, writer.write, &fetched), "ovphysx_fetch_write_next");
        if (fetched.group == nullptr)
        {
            break;
        }
        if (fetched.attribute_index < static_cast<size_t>(nameCount))
        {
            fill(*fetched.group, fetched.attribute_index);
        }
        ovstage_cuda_sync_t ready{};
        check(handle, ovphysx_commit_group(handle, writer.write, fetched.group, ready), "ovphysx_commit_group");
    }
}

ovphysx_query_handle_t openContacts(ovphysx_instance_handle_t handle,
                                    const ContactSelection& selection,
                                    ovstage_query_result_t* summary)
{
    std::vector<ovphysx_query_selection_t> sensors(selection.sensorPatterns.size());
    std::vector<ovphysx_query_selection_t> filters(static_cast<size_t>(selection.filtersPerSensor));
    std::vector<ovphysx_contact_sensor_selection_t> combined(selection.sensorPatterns.size());
    for (size_t index = 0; index < selection.sensorPatterns.size(); ++index)
    {
        sensors[index].pattern = ovphysx_cstr(selection.sensorPatterns[index].c_str());
    }
    for (uint32_t index = 0; index < selection.filtersPerSensor && index < selection.filterPatterns.size(); ++index)
    {
        filters[index].pattern = ovphysx_cstr(selection.filterPatterns[index].c_str());
    }
    for (size_t index = 0; index < combined.size(); ++index)
    {
        combined[index].sensors = sensors[index];
        combined[index].filters = filters.empty() ? nullptr : filters.data();
    }
    ovphysx_query_handle_t query = 0;
    check(handle,
          ovphysx_query_contacts(handle, combined.data(), static_cast<uint32_t>(combined.size()),
                                 selection.filtersPerSensor, &query, summary),
          "ovphysx_query_contacts");
    if (query == 0)
    {
        fail("ovphysx_query_contacts returned no query");
    }
    return query;
}

struct FlatContacts
{
    int sensors{ 0 };
    int filters{ 1 };
    int capacity{ 0 };
    int components{ 1 };
    std::vector<float> values;
    std::vector<int32_t> counts;
    std::vector<int32_t> starts;
    std::vector<int64_t> actors;
    int required{ 0 };
};

FlatContacts packArrays(const std::vector<std::string>& sensorPaths,
                        const Column* values,
                        const Column* counts,
                        const Column* actors,
                        int filters,
                        int components,
                        int capacity)
{
    FlatContacts packed;
    packed.sensors = static_cast<int>(sensorPaths.size());
    packed.filters = std::max(filters, 1);
    packed.capacity = capacity;
    packed.components = components;
    packed.values.assign(static_cast<size_t>(capacity) * static_cast<size_t>(components), 0.0f);
    packed.counts.assign(static_cast<size_t>(packed.sensors) * static_cast<size_t>(packed.filters), 0);
    packed.starts.assign(packed.counts.size(), 0);
    packed.actors.assign(static_cast<size_t>(capacity), 0);
    int cursor = 0;
    for (int sensor = 0; sensor < packed.sensors; ++sensor)
    {
        const std::string& path = sensorPaths[static_cast<size_t>(sensor)];
        const ColumnRow* countRow = counts != nullptr ? findRow(*counts, path) : nullptr;
        const ColumnRow* valueRow = values != nullptr ? findRow(*values, path) : nullptr;
        const int arrayCount =
            (valueRow != nullptr && components > 0) ?
                static_cast<int>(valueRow->bytes.size() / (sizeof(float) * static_cast<size_t>(components))) :
                0;
        if (countRow == nullptr && packed.filters > 1 && arrayCount > 0)
        {
            throw std::runtime_error("contact data for '" + path + "' has no per-filter counts");
        }
        int sensorTotal = 0;
        for (int filter = 0; filter < packed.filters; ++filter)
        {
            int count = 0;
            // A raw sensor without a force row has no count row; its single filter owns the whole array.
            if (countRow == nullptr && packed.filters == 1)
            {
                count = arrayCount;
            }
            else if (countRow != nullptr && countRow->bytes.size() >= (static_cast<size_t>(filter) + 1) * sizeof(int32_t))
            {
                std::memcpy(
                    &count, countRow->bytes.data() + static_cast<size_t>(filter) * sizeof(int32_t), sizeof(int32_t));
            }
            packed.starts[static_cast<size_t>(sensor) * static_cast<size_t>(packed.filters) + static_cast<size_t>(filter)] =
                cursor;
            const int room = std::max(capacity - cursor, 0);
            const int written = std::min(std::max(count, 0), room);
            packed.counts[static_cast<size_t>(sensor) * static_cast<size_t>(packed.filters) + static_cast<size_t>(filter)] =
                written;
            cursor += written;
            sensorTotal += std::max(count, 0);
        }
        if (valueRow != nullptr)
        {
            const int start = packed.starts[static_cast<size_t>(sensor) * static_cast<size_t>(packed.filters)];
            const int written = packed.filters == 1 ? packed.counts[static_cast<size_t>(sensor)] :
                                                      [&]()
            {
                int sum = 0;
                for (int filter = 0; filter < packed.filters; ++filter)
                {
                    sum += packed.counts[static_cast<size_t>(sensor) * static_cast<size_t>(packed.filters) +
                                         static_cast<size_t>(filter)];
                }
                return sum;
            }();
            const size_t bytes = static_cast<size_t>(written) * static_cast<size_t>(components) * sizeof(float);
            if (start >= 0 && bytes > 0 && start * components < static_cast<int>(packed.values.size()))
            {
                placeFloats(reinterpret_cast<std::byte*>(packed.values.data() + static_cast<size_t>(start) * components),
                            bytes, valueRow->bytes.data(), valueRow->bytes.size());
            }
        }
        if (actors != nullptr)
        {
            const ColumnRow* actorRow = findRow(*actors, path);
            if (actorRow != nullptr)
            {
                const int start = packed.starts[static_cast<size_t>(sensor) * static_cast<size_t>(packed.filters)];
                const size_t available = actorRow->bytes.size() / sizeof(uint64_t);
                for (size_t contact = 0; contact < available && start + static_cast<int>(contact) < capacity; ++contact)
                {
                    uint64_t handle = 0;
                    std::memcpy(&handle, actorRow->bytes.data() + contact * sizeof(uint64_t), sizeof(uint64_t));
                    packed.actors[static_cast<size_t>(start) + contact] = static_cast<int64_t>(handle);
                }
            }
        }
        packed.required += sensorTotal;
        (void)sensorTotal;
    }
    return packed;
}

void publishFloatTensor(DLTensor* destination, const std::vector<float>& values)
{
    if (destination == nullptr || destination->data == nullptr)
    {
        return;
    }
    copyBytes(destination->data, destination->device, values.data(), DLDevice{ kDLCPU, 0 },
              std::min(denseBytes(*destination, 0), values.size() * sizeof(float)));
}

void publishIntTensor(DLTensor* destination, const std::vector<int32_t>& values)
{
    if (destination == nullptr || destination->data == nullptr)
    {
        return;
    }
    copyBytes(destination->data, destination->device, values.data(), DLDevice{ kDLCPU, 0 },
              std::min(denseBytes(*destination, 0), values.size() * sizeof(int32_t)));
}

int tensorLeading(const DLTensor* tensor)
{
    if (tensor == nullptr || tensor->ndim < 1 || tensor->shape == nullptr)
    {
        return 0;
    }
    return static_cast<int>(tensor->shape[0]);
}

// A rigid-body pose or velocity write, which PhysX routes to the owning articulation's
// root for a root link. Centers of mass share the pose layout but are mass properties.
bool isRigidBodyMotion(const Descriptor& descriptor)
{
    return descriptor.type == OVPHYSX_TENSOR_RIGID_BODY_POSE_F32 ||
           descriptor.type == OVPHYSX_TENSOR_RIGID_BODY_VELOCITY_F32;
}

bool linkWriteAllowed(const Descriptor& descriptor)
{
    // PhysX will not write a link's pose, velocity, or simulation flag. Those rows stay
    // on the tensor binding. Mass, inertia, centers of mass, gravity, forces, and shape
    // properties will.
    if (descriptor.target != OVPHYSX_QUERY_TARGET_RIGID_BODY)
    {
        return true;
    }
    if (isRigidBodyMotion(descriptor))
    {
        return false;
    }
    return descriptor.pack != Pack::eFlag || descriptor.attributes[0] == nullptr ||
           std::strcmp(descriptor.attributes[0], OVPHYSX_ATTR_DISABLE_SIMULATION) != 0;
}

bool containsTarget(ovphysx_instance_handle_t handle, ovphysx_query_target_t target, const std::vector<std::string>& paths)
{
    if (paths.empty())
    {
        return false;
    }
    try
    {
        ovstage_query_result_t summary{};
        QueryGuard guard;
        guard.handle = handle;
        guard.query = openSelection(handle, target, paths, {}, &summary);
        return summary.total_prim_count > 0;
    }
    catch (const std::runtime_error&)
    {
        return false;
    }
}

isaacsim::common::logging::Logger& sessionLogger()
{
    static isaacsim::common::logging::Logger s_logger("isaacsim.physics_engines.ovphysx");
    return s_logger;
}

std::string leafOf(const std::string& path)
{
    const size_t slash = path.rfind('/');
    return slash == std::string::npos ? path : path.substr(slash + 1);
}

// Repeated leaves stay in source order. The first keeps its name; each later
// copy takes the lowest free "_<k>" suffix, matching the topology metadata
// contract (two TipLink prims become TipLink and TipLink_0).
std::vector<std::string> uniquifyRepeatedNames(std::vector<std::string> names)
{
    std::unordered_set<std::string> seen;
    for (std::string& name : names)
    {
        std::string candidate = name;
        int suffix = 0;
        while (!seen.insert(candidate).second)
        {
            candidate = name + "_" + std::to_string(suffix);
            ++suffix;
        }
        name = std::move(candidate);
    }
    return names;
}

std::string pathFromHandle(path_dictionary_instance_t* dictionary, uint64_t bits)
{
    static_assert(sizeof(ovx_primpath_t) == sizeof(uint64_t), "an interned prim handle is a u64");
    if (dictionary == nullptr || bits == 0)
    {
        return {};
    }
    ovx_primpath_t prim{};
    std::memcpy(&prim, &bits, sizeof(prim));
    return primPathString(dictionary, prim);
}

std::vector<uint64_t> readU64(const ColumnRow& row)
{
    std::vector<uint64_t> values(row.bytes.size() / sizeof(uint64_t));
    if (!values.empty())
    {
        std::memcpy(values.data(), row.bytes.data(), values.size() * sizeof(uint64_t));
    }
    return values;
}

std::vector<int32_t> readI32(const ColumnRow& row)
{
    std::vector<int32_t> values(row.bytes.size() / sizeof(int32_t));
    if (!values.empty())
    {
        std::memcpy(values.data(), row.bytes.data(), values.size() * sizeof(int32_t));
    }
    return values;
}

constexpr float g_kKDegreesToRadians = 0.017453292519943295f;
constexpr float g_kKRadiansToDegrees = 57.29577951308232f;
constexpr int g_kKSphericalJointType = 4;

float fromEngine(float value, int unit, int kind)
{
    if (unit == 0 || kind > 2)
    {
        return value;
    }
    return unit == 1 ? value * g_kKDegreesToRadians : value * g_kKRadiansToDegrees;
}

// PhysX reports a free axis's limits as the largest float in degrees. fromEngine rounds that to this float in radians,
// which converts back to just below the largest float: PhysX takes that as a bound, and refuses to limit a free axis
// while its articulation is in a scene. A value at or beyond it therefore converts back to the largest float. The
// check covers unit 1 (degrees in the engine) only; unit 2 passes through as before.
constexpr float g_kKUnboundedRadians = std::numeric_limits<float>::max() * g_kKDegreesToRadians;

float toEngine(float value, int unit, int kind)
{
    if (unit == 0 || kind > 2)
    {
        return value;
    }
    if (unit == 1 && std::isfinite(value) && std::abs(value) >= g_kKUnboundedRadians)
    {
        return std::copysign(std::numeric_limits<float>::max(), value);
    }
    return unit == 1 ? value * g_kKRadiansToDegrees : value * g_kKDegreesToRadians;
}

std::vector<Column> queryColumns(ovphysx_instance_handle_t handle,
                                 ovphysx_query_target_t target,
                                 const std::vector<std::string>& paths,
                                 const std::string& pattern,
                                 const char* const* names,
                                 int nameCount,
                                 bool keepArrays)
{
    auto readOnce = [&]()
    {
        QueryGuard guard;
        guard.handle = handle;
        guard.query = openSelection(handle, target, paths, pattern, nullptr);
        return readColumns(handle, guard.query, names, nameCount, keepArrays);
    };
    std::vector<Column> columns = readOnce();
    const bool deformable =
        target == OVPHYSX_QUERY_TARGET_DEFORMABLE_VOLUME || target == OVPHYSX_QUERY_TARGET_DEFORMABLE_SURFACE;
    bool any = false;
    for (const Column& column : columns)
    {
        any = any || !column.rows.empty();
    }
    if (!any && deformable)
    {
        warmupOnce(handle);
        columns = readOnce();
    }
    return columns;
}

bool readAttachmentSleepRestriction(ovphysx_instance_handle_t handle)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "physx.readAttachmentSleepRestriction");
    // The readback setting requests DirectGPU but CPU scenes ignore it. Check the native scene flags once per
    // attachment. OVPhysX 0.8.1 can reject a CPU-only selection when another scene in the attachment uses DirectGPU,
    // so keep the existing sleep error and wake no-op for attachments with any DirectGPU scene.
    QueryGuard guard;
    guard.handle = handle;
    ovstage_query_result_t summary{};
    check(handle, ovphysx_query(handle, OVPHYSX_QUERY_TARGET_SCENE, OVPHYSX_SCOPE_ALL, &guard.query, &summary),
          "ovphysx_query scenes for sleep and wake");
    const char* names[] = { OVPHYSX_ATTR_PHYSX_POINTER };
    const auto columns = readColumns(handle, guard.query, names, 1, false);
    const auto& rows = columns.front().rows;
    if (rows.empty() || rows.size() != summary.total_prim_count)
    {
        return true;
    }
    for (const ColumnRow& row : rows)
    {
        uint64_t address = 0;
        if (row.bytes.size() == sizeof(address))
        {
            std::memcpy(&address, row.bytes.data(), sizeof(address));
        }
        const auto* scene = reinterpret_cast<const ::physx::PxScene*>(address);
        if (!scene || scene->getFlags().isSet(::physx::PxSceneFlag::eENABLE_DIRECT_GPU_API))
        {
            return true;
        }
    }
    return false;
}

std::vector<const char*> identityAttributeNames(const Descriptor& descriptor)
{
    // A read that asks for a DOF descriptor withholds a scene's whole articulation
    // partition until every articulation in that scene is inserted. A read across
    // several scenes still returns the partitions of the scenes that are ready.
    // Link and tendon columns only need the selected articulations, so they are
    // read on their own.
    if (descriptor.cohort == Cohort::eLink)
    {
        return { OVPHYSX_ATTR_LINK_PATH, OVPHYSX_ATTR_LINK_COUNT };
    }
    if (descriptor.cohort == Cohort::eDof)
    {
        return { OVPHYSX_ATTR_DOF_JOINT_PATH, OVPHYSX_ATTR_DOF_AXIS_INDEX, OVPHYSX_ATTR_DOF_AXIS_KIND,
                 OVPHYSX_ATTR_DOF_JOINT_TYPE, OVPHYSX_ATTR_DOF_COUNT };
    }
    const bool spatial =
        descriptor.span != nullptr && std::strcmp(descriptor.span, OVPHYSX_ATTR_SPATIAL_TENDON_COUNT) == 0;
    if (spatial)
    {
        return { OVPHYSX_ATTR_SPATIAL_TENDON_ROOT, OVPHYSX_ATTR_SPATIAL_TENDON_INSTANCE,
                 OVPHYSX_ATTR_SPATIAL_TENDON_COUNT };
    }
    return { OVPHYSX_ATTR_FIXED_TENDON_ROOT, OVPHYSX_ATTR_FIXED_TENDON_INSTANCE, OVPHYSX_ATTR_FIXED_TENDON_COUNT };
}

int widestScalar(const std::vector<Column>& columns, const char* name)
{
    const Column* column = findColumn(columns, name);
    int widest = 0;
    if (column == nullptr)
    {
        return 0;
    }
    for (const ColumnRow& row : column->rows)
    {
        widest = std::max(widest, scalarInt(row));
    }
    return widest;
}

struct DofSlot
{
    std::string joint;
    int index{ 0 };
    int axis{ 0 };
    int kind{ 0 };
    // PxArticulationJointType: 1 prismatic, 2 revolute, 3 revolute unwrapped, 4 spherical.
    int jointType{ 0 };
};

std::vector<DofSlot> dofSlots(path_dictionary_instance_t* dictionary,
                              const std::vector<Column>& identity,
                              const std::string& articulation)
{
    const Column* paths = findColumn(identity, OVPHYSX_ATTR_DOF_JOINT_PATH);
    const Column* axes = findColumn(identity, OVPHYSX_ATTR_DOF_AXIS_INDEX);
    const Column* kinds = findColumn(identity, OVPHYSX_ATTR_DOF_AXIS_KIND);
    const Column* counts = findColumn(identity, OVPHYSX_ATTR_DOF_COUNT);
    const Column* types = findColumn(identity, OVPHYSX_ATTR_DOF_JOINT_TYPE);
    const ColumnRow* pathRow = paths != nullptr ? findRow(*paths, articulation) : nullptr;
    const ColumnRow* countRow = counts != nullptr ? findRow(*counts, articulation) : nullptr;
    if (pathRow == nullptr || countRow == nullptr)
    {
        return {};
    }
    const int count = std::max(0, scalarInt(*countRow));
    const std::vector<uint64_t> handles = readU64(*pathRow);
    const ColumnRow* typeRow = types != nullptr ? findRow(*types, articulation) : nullptr;
    const std::vector<int32_t> typeValues = typeRow != nullptr ? readI32(*typeRow) : std::vector<int32_t>{};
    const ColumnRow* axisRow = axes != nullptr ? findRow(*axes, articulation) : nullptr;
    const ColumnRow* kindRow = kinds != nullptr ? findRow(*kinds, articulation) : nullptr;
    const std::vector<int32_t> axisValues = axisRow != nullptr ? readI32(*axisRow) : std::vector<int32_t>{};
    const std::vector<int32_t> kindValues = kindRow != nullptr ? readI32(*kindRow) : std::vector<int32_t>{};
    std::vector<DofSlot> slots;
    slots.reserve(static_cast<size_t>(count));
    for (int index = 0; index < count && static_cast<size_t>(index) < handles.size(); ++index)
    {
        DofSlot slot;
        slot.joint = pathFromHandle(dictionary, handles[static_cast<size_t>(index)]);
        slot.index = index;
        slot.axis = static_cast<size_t>(index) < axisValues.size() ? axisValues[static_cast<size_t>(index)] : 0;
        slot.kind = static_cast<size_t>(index) < kindValues.size() ? kindValues[static_cast<size_t>(index)] : 0;
        slot.jointType = static_cast<size_t>(index) < typeValues.size() ? typeValues[static_cast<size_t>(index)] : 0;
        slots.push_back(std::move(slot));
    }
    return slots;
}

std::vector<std::string> linkPathsFor(path_dictionary_instance_t* dictionary,
                                      const std::vector<Column>& identity,
                                      const std::string& articulation)
{
    const Column* paths = findColumn(identity, OVPHYSX_ATTR_LINK_PATH);
    const Column* counts = findColumn(identity, OVPHYSX_ATTR_LINK_COUNT);
    const ColumnRow* pathRow = paths != nullptr ? findRow(*paths, articulation) : nullptr;
    const ColumnRow* countRow = counts != nullptr ? findRow(*counts, articulation) : nullptr;
    if (pathRow == nullptr || countRow == nullptr)
    {
        return {};
    }
    const int count = std::max(0, scalarInt(*countRow));
    const std::vector<uint64_t> handles = readU64(*pathRow);
    std::vector<std::string> links;
    links.reserve(static_cast<size_t>(count));
    for (int index = 0; index < count && static_cast<size_t>(index) < handles.size(); ++index)
    {
        links.push_back(pathFromHandle(dictionary, handles[static_cast<size_t>(index)]));
    }
    return links;
}

struct TendonSlot
{
    std::string root;
    uint64_t instance{ 0 };
    int index{ 0 };
};

struct TendonRecord
{
    std::string root;
    uint64_t instance{ 0 };
    std::vector<std::byte> bytes;
};

std::vector<TendonSlot> tendonSlots(path_dictionary_instance_t* dictionary,
                                    const std::vector<Column>& identity,
                                    const std::string& articulation,
                                    const char* rootName,
                                    const char* instanceName,
                                    const char* countName)
{
    const Column* roots = findColumn(identity, rootName);
    const Column* instances = findColumn(identity, instanceName);
    const Column* counts = findColumn(identity, countName);
    const ColumnRow* rootRow = roots != nullptr ? findRow(*roots, articulation) : nullptr;
    const ColumnRow* countRow = counts != nullptr ? findRow(*counts, articulation) : nullptr;
    if (rootRow == nullptr || countRow == nullptr)
    {
        return {};
    }
    const int count = std::max(0, scalarInt(*countRow));
    const std::vector<uint64_t> rootHandles = readU64(*rootRow);
    const ColumnRow* instanceRow = instances != nullptr ? findRow(*instances, articulation) : nullptr;
    const std::vector<uint64_t> instanceHandles =
        instanceRow != nullptr ? readU64(*instanceRow) : std::vector<uint64_t>{};
    std::vector<TendonSlot> slots;
    slots.reserve(static_cast<size_t>(count));
    for (int index = 0; index < count && static_cast<size_t>(index) < rootHandles.size(); ++index)
    {
        TendonSlot slot;
        slot.root = pathFromHandle(dictionary, rootHandles[static_cast<size_t>(index)]);
        if (static_cast<size_t>(index) < instanceHandles.size())
        {
            slot.instance = instanceHandles[static_cast<size_t>(index)];
        }
        slot.index = index;
        slots.push_back(std::move(slot));
    }
    return slots;
}

std::vector<TendonRecord> tendonRecords(const Column* values, const Column* instances)
{
    std::unordered_map<std::string, std::vector<uint64_t>> tokensByRoot;
    if (instances != nullptr)
    {
        for (const ColumnRow& row : instances->rows)
        {
            const std::vector<uint64_t> tokens = readU64(row);
            tokensByRoot[row.path].push_back(tokens.empty() ? 0 : tokens.front());
        }
    }
    std::unordered_map<std::string, size_t> used;
    std::vector<TendonRecord> records;
    if (values == nullptr)
    {
        return records;
    }
    records.reserve(values->rows.size());
    for (const ColumnRow& row : values->rows)
    {
        TendonRecord record;
        record.root = row.path;
        record.bytes = row.bytes;
        std::vector<uint64_t>& tokens = tokensByRoot[record.root];
        size_t& cursor = used[record.root];
        if (cursor < tokens.size())
        {
            record.instance = tokens[cursor];
            ++cursor;
        }
        records.push_back(std::move(record));
    }
    return records;
}

const TendonRecord* findTendonRecord(const std::vector<TendonRecord>& records, const TendonSlot& slot)
{
    for (const TendonRecord& record : records)
    {
        if (record.root == slot.root && record.instance == slot.instance)
        {
            return &record;
        }
    }
    return nullptr;
}

// One DOF value lane: where a read finds it and where it goes in the packed tensor.
struct DofLane
{
    int component{ 0 };
    size_t row{ 0 };
    size_t sourceOffset{ 0 };
    size_t destinationOffset{ 0 };
    int unit{ 0 };
    int kind{ 0 };
};

// The SDK may return a different grouping, order, selection mask or data index
// map for the same query. Keep owned path identities and indices, not borrowed
// SDK list handles or metadata pointers.
struct DeviceDofLayoutRow
{
    uint64_t path;
    uint32_t index;
    bool selected;

    bool operator==(const DeviceDofLayoutRow& other) const
    {
        return path == other.path && index == other.index && selected == other.selected;
    }
};

struct DeviceDofPlan
{
    std::vector<DeviceDofLayoutRow> rows;
    std::vector<size_t> packedRows;
    int64_t width{ 0 };
    size_t sourceSize{ 0 };
    size_t destinationSize{ 0 };
    std::optional<array::details::CudaIndexedCopy> copy;
    std::optional<array::Device> device;
};

// A slot for each group in the last transaction for one attribute. Slot order
// is just a lookup hint: the contents are always checked before reuse.
struct DeviceDofPlans
{
    std::vector<DeviceDofPlan> groups;
    std::vector<DeviceDofLayoutRow> rows;
    std::vector<ovx_primpath_t> pathHandles;
};

struct CohortTopology
{
    bool initialized{ false };
    // DOF lanes of the last read, reused while the value columns hold the same
    // rows with the same sizes. Matching every slot by path on each read is the
    // bulk of a cohort read's cost.
    std::vector<uint64_t> dofLayout;
    std::vector<DofLane> dofLanes;
    // Selected row count of each attribute from the read that built `dofLanes`.
    // A later read with the same counts keeps that row order and skips path lookup.
    std::vector<size_t> dofRowCounts;
    DeviceDofPlans deviceDofPlans;
    ovphysx_query_handle_t valueQuery{ 0 };
    // Shared with the DOF bundle tables, which key on it without copying the paths.
    RowSelection rowPaths;
    std::vector<std::string> valuePaths;
    std::vector<std::vector<DofSlot>> dofSlots;
    std::vector<std::vector<std::string>> linkPaths;
    std::vector<std::vector<TendonSlot>> tendonSlots;
};


// DOF values of one read, copied into one buffer per attribute. Each row
// records only its path key and where its bytes are, so a read that reuses
// the cached lanes builds no path strings and makes no per-row allocation.
struct DofValueRow
{
    uint64_t key{ 0 };
    size_t offset{ 0 };
    size_t size{ 0 };
};

struct DofValues
{
    std::vector<std::vector<DofValueRow>> rows;
    std::vector<std::vector<std::byte>> bytes;
};

DofValues readDofValues(ovphysx_instance_handle_t handle,
                        ovphysx_query_handle_t query,
                        const char* const* names,
                        int nameCount,
                        path_dictionary_instance_t* dictionary,
                        bool resolvePaths)
{
    std::vector<ovx_token_or_string_t> attributes;
    fillAttributeRequests(dictionary, names, nameCount, attributes);
    ReadGuard guard;
    guard.handle = handle;
    const ovstage_cuda_sync_t ready{};
    check(handle,
          ovphysx_read(handle, query, attributes.data(), static_cast<size_t>(nameCount), ready, &guard.read, nullptr),
          "ovphysx_read");
    DofValues values;
    values.rows.resize(static_cast<size_t>(nameCount));
    values.bytes.resize(static_cast<size_t>(nameCount));
    for (;;)
    {
        const ovstage_read_group_t* group = nullptr;
        check(handle, ovphysx_fetch_read_next(handle, guard.read, &group), "ovphysx_fetch_read_next");
        if (group == nullptr)
        {
            break;
        }
        if (group->prims.count == 0 || group->columns == nullptr)
        {
            continue;
        }
        const std::vector<ovx_primpath_t> handles =
            resolvePaths ? groupPathHandles(dictionary, group->prims) : std::vector<ovx_primpath_t>{};
        for (size_t columnIndex = 0; columnIndex < group->column_count; ++columnIndex)
        {
            const ovstage_read_column_t& readColumn = group->columns[columnIndex];
            if (readColumn.is_delete || readColumn.data.tensors == nullptr || readColumn.data.tensor_count == 0)
            {
                continue;
            }
            int component = -1;
            for (int index = 0; index < nameCount; ++index)
            {
                const ovx_token_or_string_t& attribute = attributes[static_cast<size_t>(index)];
                const bool matches = attribute.string.ptr == nullptr ?
                                         attribute.token == readColumn.attribute :
                                         tokenString(dictionary, readColumn.attribute) == names[index];
                if (matches)
                {
                    component = index;
                    break;
                }
            }
            if (component < 0)
            {
                continue;
            }
            std::vector<DofValueRow>& rows = values.rows[static_cast<size_t>(component)];
            std::vector<std::byte>& bytes = values.bytes[static_cast<size_t>(component)];
            syncBeforeRead(readColumn.data.cuda_sync);
            const uint32_t rowCount =
                std::min(readColumn.is_array ? readColumn.data.tensor_count : group->prims.count, group->prims.count);
            for (uint32_t row = 0; row < rowCount; ++row)
            {
                if (!rowSelected(readColumn.data, row))
                {
                    continue;
                }
                uint64_t key = 1;
                if (resolvePaths)
                {
                    const uint32_t index =
                        group->prims.index_map != nullptr ? group->prims.index_map[row] : group->prims.offset + row;
                    key = index < handles.size() ? primPathKey(handles[index]) : 0;
                    if (key == 0)
                    {
                        continue;
                    }
                }
                const GroupRowSource source = groupRowSource(readColumn, group->prims, row);
                const size_t offset = bytes.size();
                bytes.resize(offset + source.bytes);
                if (source.data != nullptr && source.bytes > 0)
                {
                    copyBytes(bytes.data() + offset, DLDevice{ kDLCPU, 0 }, source.data, source.device, source.bytes);
                }
                rows.push_back(DofValueRow{ key, offset, source.bytes });
            }
        }
    }
    return values;
}

bool deviceDofAttribute(const Descriptor& descriptor)
{
    return descriptor.cohort == Cohort::eDof && descriptor.attributeCount == 1 &&
           (std::strcmp(descriptor.attributes[0], OVPHYSX_ATTR_JOINT_POSITION) == 0 ||
            std::strcmp(descriptor.attributes[0], OVPHYSX_ATTR_JOINT_VELOCITY) == 0 ||
            std::strcmp(descriptor.attributes[0], OVPHYSX_ATTR_JOINT_POSITION_TARGET) == 0);
}

// Position, velocity, and position target share a query and a step. The names read
// in one epoch are fetched together on the first read of the next epoch, and the
// other names in that epoch copy the snapshot. An epoch that has not been seen
// reads only the name that was asked for. A write or a physics step advances the
// session epoch and drops the snapshot.
const char* const g_kDofBundleNames[] = { OVPHYSX_ATTR_JOINT_POSITION, OVPHYSX_ATTR_JOINT_VELOCITY,
                                          OVPHYSX_ATTR_JOINT_POSITION_TARGET };
static_assert(std::size(g_kDofBundleNames) == DofBundlePatterns::s_kBundleSize);

struct DofBundleEntry
{
    uint64_t epoch{ 0 };
    ovphysx_instance_handle_t handle{ 0 };
    RowSelection rowPaths;
    const char* name{ nullptr };
    DofValues values;
};

std::mutex g_dofBundleMutex;
std::vector<DofBundleEntry> g_dofBundles;
DofBundlePatterns g_dofBundlePatterns;

// The bundle index of a name, or -1 for a name outside the bundle.
int dofBundleIndex(const char* name)
{
    if (name == nullptr)
    {
        return -1;
    }
    for (int index = 0; index < DofBundlePatterns::s_kBundleSize; ++index)
    {
        if (std::strcmp(name, g_kDofBundleNames[index]) == 0)
        {
            return index;
        }
    }
    return -1;
}

bool sameDofBundle(const DofBundleEntry& entry,
                   ovphysx_instance_handle_t handle,
                   const RowSelection& rowPaths,
                   uint64_t epoch,
                   const char* name)
{
    return entry.epoch == epoch && entry.handle == handle && entry.rowPaths == rowPaths &&
           std::strcmp(entry.name, name) == 0;
}

// The caller holds g_dofBundleMutex.
void eraseStaleDofBundles(uint64_t epoch)
{
    g_dofBundles.erase(std::remove_if(g_dofBundles.begin(), g_dofBundles.end(),
                                      [epoch](const DofBundleEntry& entry) { return entry.epoch != epoch; }),
                       g_dofBundles.end());
}

// The caller holds g_dofBundleMutex.
bool copyDofBundle(
    ovphysx_instance_handle_t handle, const RowSelection& rowPaths, uint64_t epoch, const char* name, DofValues& values)
{
    for (const DofBundleEntry& entry : g_dofBundles)
    {
        if (sameDofBundle(entry, handle, rowPaths, epoch, name))
        {
            values = entry.values;
            return true;
        }
    }
    return false;
}

// The caller holds g_dofBundleMutex.
void storeDofBundle(
    ovphysx_instance_handle_t handle, const RowSelection& rowPaths, uint64_t epoch, const char* name, DofValues values)
{
    for (DofBundleEntry& entry : g_dofBundles)
    {
        if (sameDofBundle(entry, handle, rowPaths, epoch, name))
        {
            entry.values = std::move(values);
            return;
        }
    }
    g_dofBundles.push_back(DofBundleEntry{ epoch, handle, rowPaths, name, std::move(values) });
}

// Drops the remembered selections of one instance. They name rows of a stage that the next attach replaces.
void forgetDofBundlePatterns(ovphysx_instance_handle_t handle)
{
    std::lock_guard<std::mutex> lock(g_dofBundleMutex);
    g_dofBundlePatterns.forget(handle);
}

// Packs DOF values into `host` through the lanes cached in `topology`, and
// rebuilds the lanes when the read's rows differ from the last read.
void readDofCohort(ovphysx_instance_handle_t handle,
                   path_dictionary_instance_t* dictionary,
                   const Descriptor& descriptor,
                   int inner,
                   int tail,
                   size_t laneBytes,
                   size_t elementBytes,
                   std::vector<std::byte>& host,
                   CohortTopology& topology)
{
    const bool split = descriptor.attributeCount > 1;
    const int lanes = split ? 1 : tail;
    const int components = split ? descriptor.attributeCount : 1;
    const int requested = split ? -1 : dofBundleIndex(descriptor.attributes[0]);
    const bool bundled = requested >= 0;
    const RowSelection& rowPaths = topology.rowPaths;
    const uint64_t epoch = g_sessionEpoch.load(std::memory_order_acquire);
    DofValues values;
    bool fromBundle = false;
    if (bundled && topology.valueQuery != 0)
    {
        const char* readNames[DofBundlePatterns::s_kBundleSize] = {};
        int readCount = 0;
        {
            std::lock_guard<std::mutex> lock(g_dofBundleMutex);
            eraseStaleDofBundles(epoch);
            fromBundle = copyDofBundle(handle, rowPaths, epoch, descriptor.attributes[0], values);
            // Look up the earlier epoch before noting this read, which starts the new epoch's set.
            DofBundlePatterns::Seen previous{};
            const bool havePrevious = !fromBundle && g_dofBundlePatterns.previous(handle, rowPaths, epoch, previous);
            // Note the name the caller asked for, not the names fetched with it, so a name that is no
            // longer read leaves the set fetched next epoch.
            g_dofBundlePatterns.note(handle, rowPaths, epoch, requested);
            if (!fromBundle)
            {
                if (havePrevious && previous[static_cast<size_t>(requested)])
                {
                    for (int index = 0; index < DofBundlePatterns::s_kBundleSize; ++index)
                    {
                        if (previous[static_cast<size_t>(index)])
                        {
                            readNames[readCount++] = g_kDofBundleNames[index];
                        }
                    }
                }
                else
                {
                    readNames[readCount++] = descriptor.attributes[0];
                }
            }
        }
        if (!fromBundle)
        {
            // Resolve paths on this one read so every snapshot carries real row keys.
            // A later tensor in the step may still be building its lanes.
            DofValues all = readDofValues(handle, topology.valueQuery, readNames, readCount, dictionary, true);
            std::lock_guard<std::mutex> lock(g_dofBundleMutex);
            for (int index = 0; index < readCount; ++index)
            {
                DofValues one;
                one.rows.push_back(std::move(all.rows[static_cast<size_t>(index)]));
                one.bytes.push_back(std::move(all.bytes[static_cast<size_t>(index)]));
                if (std::strcmp(readNames[index], descriptor.attributes[0]) == 0)
                {
                    values = one;
                }
                storeDofBundle(handle, rowPaths, epoch, readNames[index], std::move(one));
            }
            fromBundle = true;
        }
    }
    // The lanes hold destination offsets, so they replay only into a buffer of the shape they were built for.
    bool replay = !topology.dofLanes.empty() && topology.dofRowCounts.size() == static_cast<size_t>(components) &&
                  topology.dofLayout.size() >= 2 && topology.dofLayout[0] == static_cast<uint64_t>(inner) &&
                  topology.dofLayout[1] == host.size();
    if (!fromBundle)
    {
        values = readDofValues(
            handle, topology.valueQuery, descriptor.attributes, descriptor.attributeCount, dictionary, !replay);
    }
    else if (topology.dofRowCounts.size() != 1 || values.rows.empty() ||
             values.rows[0].size() != topology.dofRowCounts[0])
    {
        replay = false;
    }
    if (replay)
    {
        for (int component = 0; component < components; ++component)
        {
            if (values.rows[static_cast<size_t>(component)].size() !=
                topology.dofRowCounts[static_cast<size_t>(component)])
            {
                replay = false;
                break;
            }
        }
        if (!replay)
        {
            values = readDofValues(
                handle, topology.valueQuery, descriptor.attributes, descriptor.attributeCount, dictionary, true);
        }
    }
    if (!replay)
    {
        // The lanes hold destination offsets, so the packed shape is part of the layout.
        std::vector<uint64_t> layout{ static_cast<uint64_t>(inner), host.size() };
        for (int component = 0; component < components; ++component)
        {
            const std::vector<DofValueRow>& rows = values.rows[static_cast<size_t>(component)];
            layout.push_back(rows.size());
            for (const DofValueRow& row : rows)
            {
                layout.push_back(row.key);
                layout.push_back(row.size);
            }
        }
        if (layout != topology.dofLayout)
        {
            // Match slots to rows by path, as Columns, only when the rows changed.
            std::vector<Column> columns(static_cast<size_t>(components));
            for (int component = 0; component < components; ++component)
            {
                Column& column = columns[static_cast<size_t>(component)];
                column.name = descriptor.attributes[component];
                const std::vector<std::byte>& bytes = values.bytes[static_cast<size_t>(component)];
                for (const DofValueRow& row : values.rows[static_cast<size_t>(component)])
                {
                    column.rows.push_back(ColumnRow{
                        cachedPathString(dictionary, row.key),
                        std::vector<std::byte>(bytes.begin() + static_cast<std::ptrdiff_t>(row.offset),
                                               bytes.begin() + static_cast<std::ptrdiff_t>(row.offset + row.size)) });
                }
            }
            topology.dofLanes.clear();
            for (size_t row = 0; row < topology.dofSlots.size(); ++row)
            {
                std::unordered_map<std::string, int> axisOrdinal;
                for (const DofSlot& slot : topology.dofSlots[row])
                {
                    if (slot.joint.empty())
                    {
                        continue;
                    }
                    const int ordinal = axisOrdinal[slot.joint]++;
                    if (slot.index < 0 || slot.index >= inner)
                    {
                        continue;
                    }
                    const size_t element =
                        (row * static_cast<size_t>(inner) + static_cast<size_t>(slot.index)) * elementBytes;
                    // The layout includes the buffer size, so a lane kept for later reads stays in bounds.
                    if (element + elementBytes > host.size())
                    {
                        continue;
                    }
                    for (int component = 0; component < components; ++component)
                    {
                        const Column& column = columns[static_cast<size_t>(component)];
                        const DofLocation location = locateDof(column, slot.joint, ordinal, slot.axis, lanes, laneBytes);
                        const ColumnRow* source = location.row;
                        if (source == nullptr || location.inRowOffset >= source->bytes.size())
                        {
                            continue;
                        }
                        DofLane lane;
                        lane.component = component;
                        lane.row = static_cast<size_t>(source - column.rows.data());
                        lane.kind = slot.kind;
                        if (descriptor.asBytes)
                        {
                            lane.sourceOffset = location.inRowOffset;
                            lane.destinationOffset = element;
                            topology.dofLanes.push_back(lane);
                            continue;
                        }
                        const int count = split ? 1 : lanes;
                        for (int index = 0; index < count; ++index)
                        {
                            lane.sourceOffset = location.inRowOffset + static_cast<size_t>(index) * laneBytes;
                            if (lane.sourceOffset + sizeof(float) > source->bytes.size())
                            {
                                break;
                            }
                            lane.destinationOffset =
                                element + static_cast<size_t>(split ? component : index) * sizeof(float);
                            lane.unit = split ? descriptor.units[component] : descriptor.units[std::min(index, 2)];
                            topology.dofLanes.push_back(lane);
                        }
                    }
                }
            }
            topology.dofLayout = std::move(layout);
        }
        topology.dofRowCounts.resize(static_cast<size_t>(components));
        for (int component = 0; component < components; ++component)
        {
            topology.dofRowCounts[static_cast<size_t>(component)] = values.rows[static_cast<size_t>(component)].size();
        }
    }
    for (const DofLane& lane : topology.dofLanes)
    {
        const DofValueRow& row = values.rows[static_cast<size_t>(lane.component)][lane.row];
        const std::byte* source =
            values.bytes[static_cast<size_t>(lane.component)].data() + row.offset + lane.sourceOffset;
        if (descriptor.asBytes)
        {
            host[lane.destinationOffset] = *source;
            continue;
        }
        float value = 0.0f;
        std::memcpy(&value, source, sizeof(float));
        value = fromEngine(value, lane.unit, lane.kind);
        std::memcpy(host.data() + lane.destinationOffset, &value, sizeof(float));
    }
}

// A fixed joint column has one row per unlocked axis, in PhysX order for
// each joint. Only the mapping and unit coefficients are built on the host.
struct DofGroupLanes
{
    std::vector<int64_t> groupIndices;
    std::vector<int64_t> packedIndices;
    std::vector<float> scales;
};

DofGroupLanes dofGroupLanes(path_dictionary_instance_t* dictionary,
                            const ovstage_prim_group_t& prims,
                            const ovstage_data_t& data,
                            const std::vector<std::vector<DofSlot>>& slotRows,
                            const std::vector<size_t>& packedRows,
                            int64_t width,
                            int unit,
                            bool writing)
{
    struct PackedLane
    {
        int64_t index;
        int kind;
    };
    std::unordered_map<std::string, std::vector<PackedLane>> byJoint;
    for (size_t row = 0; row < slotRows.size(); ++row)
    {
        const size_t packedRow = packedRows.empty() ? row : packedRows[row];
        for (const DofSlot& slot : slotRows[row])
        {
            if (!slot.joint.empty())
            {
                const int64_t index =
                    slot.index >= 0 && slot.index < width ? static_cast<int64_t>(packedRow) * width + slot.index : -1;
                byJoint[slot.joint].push_back({ index, slot.kind });
            }
        }
    }

    const std::vector<std::string> paths = groupPaths(dictionary, prims);
    std::unordered_map<std::string, size_t> nextAxis;
    DofGroupLanes lanes;
    for (uint32_t row = 0; row < prims.count; ++row)
    {
        const auto found = byJoint.find(paths[row]);
        if (found == byJoint.end())
        {
            continue;
        }
        const size_t ordinal = nextAxis[paths[row]]++;
        if (ordinal >= found->second.size() || !rowSelected(data, row))
        {
            continue;
        }
        const PackedLane& lane = found->second[ordinal];
        if (lane.index < 0)
        {
            continue;
        }
        lanes.groupIndices.push_back(data.index_map != nullptr ? data.index_map[row] : row);
        lanes.packedIndices.push_back(lane.index);
        lanes.scales.push_back(writing ? toEngine(1.0f, unit, lane.kind) : fromEngine(1.0f, unit, lane.kind));
    }
    return lanes;
}

void copyDeviceDofGroup(DeviceDofPlans& plans,
                        size_t groupIndex,
                        path_dictionary_instance_t* dictionary,
                        const ovstage_prim_group_t& prims,
                        const ovstage_data_t& data,
                        const std::vector<std::vector<DofSlot>>& slots,
                        const std::vector<size_t>& packedRows,
                        int64_t width,
                        int unit,
                        bool writing,
                        const array::Array& source,
                        array::Array& destination)
{
    const bool compatible = source.device().isCuda() && source.device() == destination.device() &&
                            source.isContiguous() && destination.isContiguous();
    const bool cacheable = compatible && getGroupPathHandles(dictionary, prims, plans.pathHandles);
    if (cacheable)
    {
        plans.rows.resize(prims.count);
        for (uint32_t row = 0; row < prims.count; ++row)
        {
            const uint32_t pathIndex = prims.index_map != nullptr ? prims.index_map[row] : prims.offset + row;
            plans.rows[row] = { primPathKey(plans.pathHandles[pathIndex]),
                                data.index_map != nullptr ? data.index_map[row] : row, rowSelected(data, row) };
        }
        if (groupIndex >= plans.groups.size())
        {
            plans.groups.resize(groupIndex + 1);
        }
        DeviceDofPlan& plan = plans.groups[groupIndex];
        if (plan.copy && plan.device == source.device() && plan.width == width && plan.sourceSize == source.size() &&
            plan.destinationSize == destination.size() && plan.packedRows == packedRows && plan.rows == plans.rows)
        {
            plan.copy->copy(source, destination);
            return;
        }
    }

    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.buildDeviceDofCopyPlan");
    const DofGroupLanes lanes = dofGroupLanes(dictionary, prims, data, slots, packedRows, width, unit, writing);
    if (writing && lanes.groupIndices.size() != destination.size())
    {
        throw std::runtime_error("ovphysx joint write could not map every queried DOF");
    }
    const auto& sourceIndices = writing ? lanes.packedIndices : lanes.groupIndices;
    const auto& destinationIndices = writing ? lanes.groupIndices : lanes.packedIndices;
    if (cacheable)
    {
        // Retain the previous scatter behavior for an SDK layout with aliased
        // destination rows. The parallel indexed copy needs unique destinations.
        std::unordered_set<int64_t> destinations(destinationIndices.begin(), destinationIndices.end());
        if (destinations.size() == destinationIndices.size())
        {
            DeviceDofPlan replacement;
            replacement.packedRows = packedRows;
            replacement.width = width;
            replacement.sourceSize = source.size();
            replacement.destinationSize = destination.size();
            replacement.device = source.device();
            replacement.copy.emplace(
                sourceIndices, destinationIndices, lanes.scales, source.size(), destination.size(), source.device());
            replacement.rows.swap(plans.rows);
            DeviceDofPlan& plan = plans.groups[groupIndex];
            std::swap(plan, replacement);
            plans.rows.swap(replacement.rows);
            plan.copy->copy(source, destination);
            return;
        }
    }
    const array::Array gathered = array::take(source, sourceIndices);
    const array::Array scales = array::Array(lanes.scales).toDevice(gathered.device());
    destination.set({ destinationIndices }, array::multiply(gathered, scales));
}

bool isFixedDofColumn(const ovstage_data_t& data)
{
    if (data.tensors == nullptr || data.tensor_count != 1)
    {
        return false;
    }
    const DLTensor& tensor = data.tensors[0];
    return tensor.ndim == 1 && tensor.dtype.code == kDLFloat && tensor.dtype.bits == 32 && tensor.dtype.lanes == 1;
}

// The Array borrows storage whose owner cannot observe its CUDA events. Drain
// accesses before returning it to the SDK or the caller, including on error.
template <typename Operation>
void useBorrowedDofBuffer(const DLTensor& tensor, Operation&& operation)
{
    array::Array borrowed = array::fromDLPackBorrowed(tensor);
    const auto finish = [&]()
    {
        if (borrowed.device().isCuda())
        {
            array::acquireWrite(borrowed).synchronize();
        }
    };
    try
    {
        operation(borrowed);
    }
    catch (...)
    {
        finish();
        throw;
    }
    finish();
}

void readDeviceDofCohort(ovphysx_instance_handle_t handle,
                         path_dictionary_instance_t* dictionary,
                         const Descriptor& descriptor,
                         CohortTopology& topology,
                         DLTensor& destination)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.readDeviceDofCohort");
    // Do not touch the output before the SDK has produced all groups. In
    // particular a failed fetch must not publish pending CUDA writes to it.
    const array::Shape shape({ static_cast<int64_t>(denseBytes(destination, 0) / sizeof(float)) });
    array::Array packed = array::zeros(shape, array::Dtype::Float32(), array::Device::Cuda(destination.device.device_id));
    if (topology.valueQuery != 0)
    {
        std::vector<ovx_token_or_string_t> attributes;
        fillAttributeRequests(dictionary, descriptor.attributes, 1, attributes);
        ReadGuard guard;
        guard.handle = handle;
        check(handle, ovphysx_read(handle, topology.valueQuery, attributes.data(), 1, {}, &guard.read, nullptr),
              "ovphysx_read");
        size_t groupIndex = 0;
        for (;;)
        {
            const ovstage_read_group_t* group = nullptr;
            check(handle, ovphysx_fetch_read_next(handle, guard.read, &group), "ovphysx_fetch_read_next");
            if (group == nullptr)
            {
                break;
            }
            for (size_t columnIndex = 0; columnIndex < group->column_count; ++columnIndex)
            {
                const auto& column = group->columns[columnIndex];
                if (column.is_delete || group->prims.count == 0)
                {
                    continue;
                }
                if (column.is_array || !isFixedDofColumn(column.data))
                {
                    throw std::runtime_error("ovphysx joint read expected a fixed float column");
                }
                syncBeforeRead(column.data.cuda_sync);
                useBorrowedDofBuffer(column.data.tensors[0],
                                     [&](const array::Array& values)
                                     {
                                         copyDeviceDofGroup(topology.deviceDofPlans, groupIndex++, dictionary,
                                                            group->prims, column.data, topology.dofSlots, {},
                                                            destination.shape[1], descriptor.units[0], false, values,
                                                            packed);
                                     });
            }
        }
    }
    useBorrowedDofBuffer(destination, [&](array::Array& output) { output.reshape(shape).set(packed); });
}

void prepareCohortTopology(ovphysx_instance_handle_t handle,
                           path_dictionary_instance_t* dictionary,
                           const Descriptor& descriptor,
                           const std::vector<std::string>& rowPaths,
                           CohortTopology& topology)
{
    if (!topology.initialized || topology.rowPaths.getPaths() != rowPaths)
    {
        if (topology.valueQuery != 0)
        {
            completeTask(handle, ovphysx_release_query(handle, topology.valueQuery));
        }
        topology = {};
        topology.rowPaths = RowSelection(rowPaths);
        const std::vector<const char*> identityNames = identityAttributeNames(descriptor);
        const std::vector<Column> identity =
            queryColumns(handle, OVPHYSX_QUERY_TARGET_ARTICULATION, rowPaths, {}, identityNames.data(),
                         static_cast<int>(identityNames.size()), false);
        if (descriptor.cohort == Cohort::eDof)
        {
            topology.dofSlots.reserve(rowPaths.size());
            for (const std::string& articulation : rowPaths)
            {
                std::vector<DofSlot> slots = dofSlots(dictionary, identity, articulation);
                for (const DofSlot& slot : slots)
                {
                    if (!slot.joint.empty())
                    {
                        topology.valuePaths.push_back(slot.joint);
                    }
                }
                topology.dofSlots.push_back(std::move(slots));
            }
        }
        else if (descriptor.cohort == Cohort::eLink)
        {
            topology.linkPaths.reserve(rowPaths.size());
            for (const std::string& articulation : rowPaths)
            {
                std::vector<std::string> links = linkPathsFor(dictionary, identity, articulation);
                for (const std::string& link : links)
                {
                    if (!link.empty())
                    {
                        topology.valuePaths.push_back(link);
                    }
                }
                topology.linkPaths.push_back(std::move(links));
            }
        }
        else
        {
            const bool spatial =
                descriptor.span != nullptr && std::strcmp(descriptor.span, OVPHYSX_ATTR_SPATIAL_TENDON_COUNT) == 0;
            const char* rootName = spatial ? OVPHYSX_ATTR_SPATIAL_TENDON_ROOT : OVPHYSX_ATTR_FIXED_TENDON_ROOT;
            const char* instanceName =
                spatial ? OVPHYSX_ATTR_SPATIAL_TENDON_INSTANCE : OVPHYSX_ATTR_FIXED_TENDON_INSTANCE;
            topology.tendonSlots.reserve(rowPaths.size());
            for (const std::string& articulation : rowPaths)
            {
                std::vector<TendonSlot> slots =
                    tendonSlots(dictionary, identity, articulation, rootName, instanceName, descriptor.span);
                for (const TendonSlot& slot : slots)
                {
                    if (!slot.root.empty())
                    {
                        topology.valuePaths.push_back(slot.root);
                    }
                }
                topology.tendonSlots.push_back(std::move(slots));
            }
        }
        std::sort(topology.valuePaths.begin(), topology.valuePaths.end());
        topology.valuePaths.erase(
            std::unique(topology.valuePaths.begin(), topology.valuePaths.end()), topology.valuePaths.end());
        if (!topology.valuePaths.empty())
        {
            topology.valueQuery = openSelection(handle, descriptor.valueTarget, topology.valuePaths, {}, nullptr);
        }
        topology.initialized = true;
    }
}

void readCohort(ovphysx_instance_handle_t handle,
                const Descriptor& descriptor,
                const std::vector<std::string>& rowPaths,
                const std::vector<int64_t>& shape,
                std::vector<std::byte>& host,
                CohortTopology& topology)
{
    if (rowPaths.empty() || shape.empty())
    {
        return;
    }
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stageFor(handle));
    const int inner = shape.size() >= 2 ? static_cast<int>(shape[1]) : 0;
    const int tail = descriptor.tail == 0 ? 1 : descriptor.tail;
    const size_t laneBytes = descriptor.asBytes ? 1 : (descriptor.asIndices ? sizeof(int32_t) : sizeof(float));
    // tail is the tensor element width. Link pose is two attributes and seven
    // floats; sizing the pack by the attribute count writes past a two-float buffer.
    const size_t elementBytes = laneBytes * static_cast<size_t>(tail);
    if (descriptor.cohort == Cohort::eMesh)
    {
        const char* names[] = { descriptor.attributes[0] };
        const std::vector<Column> columns = queryColumns(handle, descriptor.valueTarget, rowPaths, {}, names, 1, true);
        const Column* column = findColumn(columns, descriptor.attributes[0]);
        if (column == nullptr)
        {
            return;
        }
        for (size_t row = 0; row < rowPaths.size(); ++row)
        {
            const ColumnRow* source = findRow(*column, rowPaths[row]);
            if (source == nullptr)
            {
                continue;
            }
            placeFloats(host.data() + row * static_cast<size_t>(inner) * elementBytes,
                        static_cast<size_t>(inner) * elementBytes, source->bytes.data(), source->bytes.size());
        }
        return;
    }
    prepareCohortTopology(handle, dictionary, descriptor, rowPaths, topology);
    const std::vector<std::string>& valuePaths = topology.valuePaths;
    std::vector<const char*> valueNames;
    for (int index = 0; index < descriptor.attributeCount; ++index)
    {
        valueNames.push_back(descriptor.attributes[index]);
    }
    if (descriptor.cohort == Cohort::eTendon)
    {
        valueNames.push_back(OVPHYSX_ATTR_TENDON_INSTANCE);
    }
    if (descriptor.cohort == Cohort::eDof)
    {
        if (!valuePaths.empty())
        {
            readDofCohort(handle, dictionary, descriptor, inner, tail, laneBytes, elementBytes, host, topology);
        }
        return;
    }
    const std::vector<Column> values = valuePaths.empty() ? std::vector<Column>{} :
                                                            readColumns(handle, topology.valueQuery, valueNames.data(),
                                                                        static_cast<int>(valueNames.size()), false);
    auto writeElement = [&](size_t row, int slot, const std::byte* bytes, size_t bytesCount)
    {
        if (slot < 0 || slot >= inner)
        {
            return;
        }
        std::byte* destination =
            host.data() + (row * static_cast<size_t>(inner) + static_cast<size_t>(slot)) * elementBytes;
        placeFloats(destination, elementBytes, bytes, bytesCount);
    };
    if (descriptor.cohort == Cohort::eLink)
    {
        for (size_t row = 0; row < rowPaths.size(); ++row)
        {
            const std::vector<std::string>& links = topology.linkPaths[row];
            for (int slot = 0; slot < static_cast<int>(links.size()); ++slot)
            {
                if (links[static_cast<size_t>(slot)].empty())
                {
                    continue;
                }
                if (descriptor.attributeCount > 1)
                {
                    std::vector<std::byte> packed(elementBytes);
                    const int firstFloats = 3;
                    const Column* first = findColumn(values, descriptor.attributes[0]);
                    const Column* second = findColumn(values, descriptor.attributes[1]);
                    const ColumnRow* firstRow =
                        first != nullptr ? findRow(*first, links[static_cast<size_t>(slot)]) : nullptr;
                    const ColumnRow* secondRow =
                        second != nullptr ? findRow(*second, links[static_cast<size_t>(slot)]) : nullptr;
                    if (firstRow != nullptr)
                    {
                        placeFloats(
                            packed.data(), sizeof(float) * firstFloats, firstRow->bytes.data(), firstRow->bytes.size());
                    }
                    if (secondRow != nullptr)
                    {
                        placeFloats(packed.data() + sizeof(float) * firstFloats,
                                    elementBytes - sizeof(float) * firstFloats, secondRow->bytes.data(),
                                    secondRow->bytes.size());
                    }
                    writeElement(row, slot, packed.data(), packed.size());
                }
                else
                {
                    const Column* column = findColumn(values, descriptor.attributes[0]);
                    const ColumnRow* source =
                        column != nullptr ? findRow(*column, links[static_cast<size_t>(slot)]) : nullptr;
                    if (source != nullptr)
                    {
                        writeElement(row, slot, source->bytes.data(), source->bytes.size());
                    }
                }
            }
        }
        return;
    }
    const std::vector<TendonRecord> records =
        tendonRecords(findColumn(values, descriptor.attributes[0]), findColumn(values, OVPHYSX_ATTR_TENDON_INSTANCE));
    for (size_t row = 0; row < rowPaths.size(); ++row)
    {
        for (const TendonSlot& slot : topology.tendonSlots[row])
        {
            const TendonRecord* source = findTendonRecord(records, slot);
            if (source != nullptr)
            {
                writeElement(row, slot.index, source->bytes.data(), source->bytes.size());
            }
        }
    }
}

void storeEdited(ovphysx_instance_handle_t handle,
                 ovphysx_query_target_t target,
                 const std::vector<std::string>& paths,
                 const char* const* names,
                 int nameCount,
                 const std::unordered_map<std::string, std::vector<std::vector<std::byte>>>& edited,
                 bool arrayColumn = false,
                 bool sequentialRows = false,
                 ovphysx_query_handle_t reusedQuery = 0)
{
    if (paths.empty())
    {
        return;
    }
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stageFor(handle));
    std::vector<std::unordered_map<std::string, size_t>> cursors(static_cast<size_t>(std::max(nameCount, 0)));
    commitWrite(
        handle, target, paths, names, nameCount,
        [&](const ovstage_map_group_t& group, size_t attributeIndex)
        {
            if (group.data.tensors == nullptr || group.data.tensor_count == 0 || group.prims.count == 0)
            {
                return;
            }
            const std::vector<std::string> groupPathList = groupPaths(dictionary, group.prims);
            const bool packedArray = arrayColumn && group.data.tensor_count == 1 && group.prims.count > 1;
            const bool perRow = (arrayColumn && !packedArray) || group.data.tensor_count > 1;
            const uint32_t rows = perRow ? group.data.tensor_count : group.prims.count;
            for (uint32_t row = 0; row < rows && row < groupPathList.size(); ++row)
            {
                const auto found = edited.find(groupPathList[row]);
                if (found == edited.end() || attributeIndex >= found->second.size() ||
                    found->second[attributeIndex].empty())
                {
                    continue;
                }
                const std::vector<std::byte>& bytes = found->second[attributeIndex];
                const uint32_t dataIndex = group.data.index_map != nullptr ? group.data.index_map[row] : row;
                DLTensor& tensor = const_cast<DLTensor&>(perRow ? group.data.tensors[dataIndex] : group.data.tensors[0]);
                const uint32_t inner = perRow ? 0 : dataIndex;
                size_t destinationRowBytes = denseBytes(tensor, perRow ? 0 : 1);
                size_t destinationOffset = static_cast<size_t>(inner) * destinationRowBytes;
                if (packedArray && group.prims.count > 0 && denseBytes(tensor, 0) % group.prims.count == 0)
                {
                    destinationRowBytes = denseBytes(tensor, 0) / group.prims.count;
                    destinationOffset = static_cast<size_t>(row) * destinationRowBytes;
                }
                if (tensor.data == nullptr || destinationRowBytes == 0)
                {
                    continue;
                }
                size_t sourceOffset = 0;
                size_t sourceBytes = bytes.size();
                if (sequentialRows)
                {
                    size_t& used = cursors[attributeIndex][groupPathList[row]];
                    if (used >= bytes.size())
                    {
                        continue;
                    }
                    sourceOffset = used;
                    sourceBytes = std::min(destinationRowBytes, bytes.size() - used);
                    used += destinationRowBytes;
                }
                auto* destination = static_cast<std::byte*>(tensor.data) + destinationOffset;
                copyBytes(destination, tensor.device, bytes.data() + sourceOffset, DLDevice{ kDLCPU, 0 },
                          std::min(sourceBytes, destinationRowBytes));
            }
        },
        reusedQuery);
}

void storeTendonEdits(ovphysx_instance_handle_t handle,
                      ovphysx_query_target_t target,
                      const std::vector<std::string>& paths,
                      const char* name,
                      const std::unordered_map<std::string, std::vector<std::vector<std::byte>>>& queued)
{
    std::unordered_map<std::string, size_t> cursor;
    const char* names[] = { name };
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stageFor(handle));
    commitWrite(handle, target, paths, names, 1,
                [&](const ovstage_map_group_t& group, size_t)
                {
                    if (group.data.tensors == nullptr || group.data.tensor_count == 0 || group.prims.count == 0)
                    {
                        return;
                    }
                    const std::vector<std::string> groupPathList = groupPaths(dictionary, group.prims);
                    const bool perRow = group.data.tensor_count > 1;
                    const uint32_t rows = perRow ? group.data.tensor_count : group.prims.count;
                    for (uint32_t row = 0; row < rows && row < groupPathList.size(); ++row)
                    {
                        const auto found = queued.find(groupPathList[row]);
                        if (found == queued.end())
                        {
                            continue;
                        }
                        size_t& used = cursor[groupPathList[row]];
                        if (used >= found->second.size())
                        {
                            continue;
                        }
                        const std::vector<std::byte>& bytes = found->second[used];
                        ++used;
                        const uint32_t dataIndex = group.data.index_map != nullptr ? group.data.index_map[row] : row;
                        DLTensor& tensor =
                            const_cast<DLTensor&>(perRow ? group.data.tensors[dataIndex] : group.data.tensors[0]);
                        const uint32_t inner = perRow ? 0 : dataIndex;
                        const size_t destinationRowBytes = denseBytes(tensor, perRow ? 0 : 1);
                        if (tensor.data == nullptr || destinationRowBytes == 0 || bytes.empty())
                        {
                            continue;
                        }
                        auto* destination =
                            static_cast<std::byte*>(tensor.data) + static_cast<size_t>(inner) * destinationRowBytes;
                        copyBytes(destination, tensor.device, bytes.data(), DLDevice{ kDLCPU, 0 },
                                  std::min(bytes.size(), destinationRowBytes));
                    }
                });
}

void writePrefix(std::vector<std::byte>& destination, const std::byte* source, size_t bytes)
{
    if (source == nullptr || bytes == 0)
    {
        return;
    }
    if (destination.size() < bytes)
    {
        destination.resize(bytes);
    }
    std::memcpy(destination.data(), source, bytes);
}

// One float (or flag byte) of a full DOF write: where its source value sits in the
// source row, and where it lands in the cached joint bytes.
struct DofPatch
{
    size_t articulation{ 0 };
    size_t sourceByte{ 0 };
    std::vector<std::byte>* destination{ nullptr };
    size_t destinationByte{ 0 };
    int unit{ 0 };
    int kind{ 0 };
    bool asByte{ false };
};

// One written DOF of a write whose values PhysX checks: where its values sit in the joint bytes the write commits, and
// what the checks depend on.
struct DofCheck
{
    // Index of the articulation in the write's paths, and the DOF column the caller indexed.
    size_t articulation{ 0 };
    int dof{ 0 };
    // PhysX axis id (0-2 angular, 3-5 linear) and PxArticulationJointType.
    int kind{ 0 };
    int jointType{ 0 };
    // PxArticulationMotion of the axis, or -1 when the write does not depend on it.
    int motion{ -1 };
    const std::string* joint{ nullptr };
    // The joint's committed bytes, one vector per attribute, and the DOF's byte offset in each.
    std::vector<std::vector<std::byte>>* bytes{ nullptr };
    size_t offsets[3]{ 0, 0, 0 };
    // Friction only: the static and dynamic friction before the write.
    float previous[2]{ 0.0f, 0.0f };
};

// A degree-of-freedom write repeats the same joint selection until the stage is
// attached again or the row paths change. The scene epoch also moves on every
// physics step, and that step does not change this selection, so the cache does
// not follow it. A full write (every slot covered by the source) patches the cached
// joint bytes in place from a precomputed patch list, so it reads no current values.
// A shorter tensor still reads the live values for the joints it leaves out.
// A selection is cached only once its identity lists every articulation.
struct DofWriteCache
{
    struct Layout
    {
        ovphysx_instance_handle_t handle{ 0 };
        std::vector<std::string> valuePaths;
        size_t rowBytes{ 0 };
        // Joint bytes for one attribute. Each full write patches them in place; the
        // pointers in `patches` refer to these vectors, which stay put while the map
        // is moved or kept.
        std::unordered_map<std::string, std::vector<std::vector<std::byte>>> edited;
        std::vector<DofPatch> patches;
        // The written DOFs whose values PhysX checks, in DOF order; they point into `edited`.
        std::vector<DofCheck> checks;
    };

    std::mutex mutex;
    bool ready{ false };
    ovphysx_instance_handle_t handle{ 0 };
    std::vector<std::string> paths;
    std::vector<std::string> valuePaths;
    std::vector<std::vector<DofSlot>> slots;
    ovphysx_query_handle_t query{ 0 };
    std::unordered_map<const char*, Layout> layouts;
    std::unordered_map<const char*, DeviceDofPlans> deviceDofPlans;

    void release()
    {
        if (query != 0)
        {
            completeTask(handle, ovphysx_release_query(handle, query));
            query = 0;
        }
        ready = false;
        paths.clear();
        valuePaths.clear();
        slots.clear();
        layouts.clear();
        deviceDofPlans.clear();
    }
};

DofWriteCache& dofWriteCache()
{
    static DofWriteCache s_cache;
    return s_cache;
}

void releaseDofWriteCache()
{
    DofWriteCache& cache = dofWriteCache();
    std::lock_guard<std::mutex> lock(cache.mutex);
    cache.release();
}

// Writes one full DOF write's source values into the cached joint bytes. A path
// absent from the source's rows keeps its cached bytes, as the miss path does.
void applyDofPatches(const std::vector<DofPatch>& patches,
                     const std::byte* sourceHost,
                     size_t rowBytes,
                     const std::unordered_map<std::string, size_t>& indexOf,
                     const std::vector<std::string>& paths)
{
    constexpr size_t kNoRow = std::numeric_limits<size_t>::max();
    std::vector<size_t> rows(paths.size(), kNoRow);
    for (size_t index = 0; index < paths.size(); ++index)
    {
        const auto found = indexOf.find(paths[index]);
        if (found != indexOf.end())
        {
            rows[index] = found->second;
        }
    }
    for (const DofPatch& patch : patches)
    {
        const size_t row = rows[patch.articulation];
        if (row == kNoRow)
        {
            continue;
        }
        const std::byte* source = sourceHost + row * rowBytes + patch.sourceByte;
        if (patch.asByte)
        {
            (*patch.destination)[patch.destinationByte] = *source;
            continue;
        }
        float value = 0.0f;
        std::memcpy(&value, source, sizeof(float));
        value = toEngine(value, patch.unit, patch.kind);
        std::memcpy(patch.destination->data() + patch.destinationByte, &value, sizeof(float));
    }
}

bool sourceCoversEveryDof(const std::vector<std::vector<DofSlot>>& slotRows, int inner)
{
    bool sawSlot = false;
    for (const std::vector<DofSlot>& slots : slotRows)
    {
        for (const DofSlot& slot : slots)
        {
            if (slot.joint.empty())
            {
                continue;
            }
            sawSlot = true;
            if (inner <= 0 || slot.index < 0 || slot.index >= inner)
            {
                return false;
            }
        }
    }
    return sawSlot;
}

void writeDeviceDofCohort(ovphysx_instance_handle_t handle,
                          path_dictionary_instance_t* dictionary,
                          const Descriptor& descriptor,
                          const std::vector<std::string>& valuePaths,
                          ovphysx_query_handle_t reusedQuery,
                          const std::vector<std::vector<DofSlot>>& slotRows,
                          const std::vector<size_t>& packedRows,
                          DeviceDofPlans& plans,
                          const DLTensor& source)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.writeDeviceDofCohort");
    useBorrowedDofBuffer(source,
                         [&](const array::Array& packed)
                         {
                             const array::Array flat = packed.flatten();
                             size_t groupIndex = 0;
                             commitWrite(
                                 handle, descriptor.valueTarget, valuePaths, descriptor.attributes, 1,
                                 [&](const ovstage_map_group_t& group, size_t)
                                 {
                                     if (group.prims.count == 0)
                                     {
                                         return;
                                     }
                                     if (!isFixedDofColumn(group.data))
                                     {
                                         throw std::runtime_error("ovphysx joint write expected a fixed float column");
                                     }
                                     syncBeforeRead(group.data.cuda_sync);
                                     useBorrowedDofBuffer(group.data.tensors[0],
                                                          [&](array::Array& values)
                                                          {
                                                              copyDeviceDofGroup(
                                                                  plans, groupIndex++, dictionary, group.prims,
                                                                  group.data, slotRows, packedRows, source.shape[1],
                                                                  descriptor.units[0], true, flat, values);
                                                          });
                                 },
                                 reusedQuery);
                         });
}

using JointBytes = std::unordered_map<std::string, std::vector<std::vector<std::byte>>>;

constexpr float g_kKLargestFloat = std::numeric_limits<float>::max();

bool isCheckedDofWrite(ovphysx_tensor_type_t type)
{
    return type == OVPHYSX_TENSOR_ARTICULATION_DOF_LIMIT_F32 || type == OVPHYSX_TENSOR_ARTICULATION_DOF_MAX_FORCE_F32 ||
           type == OVPHYSX_TENSOR_ARTICULATION_DOF_DRIVE_MODEL_F32 ||
           type == OVPHYSX_TENSOR_ARTICULATION_DOF_FRICTION_PROPERTIES_F32;
}

float dofValue(const DofCheck& check, size_t attribute, size_t lane = 0)
{
    float value = 0.0f;
    const std::vector<std::byte>& bytes = (*check.bytes)[attribute];
    const size_t offset = check.offsets[attribute] + lane * sizeof(float);
    if (offset + sizeof(float) <= bytes.size())
    {
        std::memcpy(&value, bytes.data() + offset, sizeof(float));
    }
    return value;
}

// The largest limit angle, in radians, that PhysX takes for this joint type, or 0 for none
// (NpArticulationJointReducedCoordinate.cpp:234-235, setLimitParams).
float angleBound(int jointType)
{
    if (jointType == static_cast<int>(::physx::PxArticulationJointType::eSPHERICAL))
    {
        return ::physx::PxPi;
    }
    return jointType == static_cast<int>(::physx::PxArticulationJointType::eREVOLUTE) ? 2.0f * ::physx::PxPi : 0.0f;
}

// Whether PhysX takes this engine-unit angle against the bound. ovphysx 0.9.0 turns degrees into radians by one float
// multiply with the DOF record's invAngScale (BaseArticulationView.cpp:1047, ArticulationDofOvStageRecord.h:120),
// which is degToRad(1.0f) (OvxPhysicsShared.cpp:285), the same float as g_kKDegreesToRadians. PhysX compares the
// magnitude with `<=`, so the same float arithmetic gives the same answer at the bound.
bool withinAngle(float degrees, float bound)
{
    return std::abs(degrees * g_kKDegreesToRadians) <= bound;
}

[[noreturn]] void refuseDofValue(const std::string& field,
                                 const DofCheck& check,
                                 const std::vector<std::string>& paths,
                                 const std::string& rule)
{
    throw std::invalid_argument(field + " of DOF " + std::to_string(check.dof) + " of '" + paths[check.articulation] +
                                "', on joint '" + *check.joint + "', " + rule);
}

// Refuses, in DOF order, the engine-unit values that PhysX refuses while it simulates the articulation. PhysX refuses
// them only as it commits them, after it may have applied the other rows of the write, and gives no reason with the
// failure, so they are checked before anything is committed. The rules are those of
// PxArticulationJointReducedCoordinate::setLimitParams, setDriveParams and setFrictionParams, and of ovphysx's refusal
// to limit a free axis. Position targets are not checked: a DirectGPU scene writes them without setDriveTarget's range
// check. Joint positions and velocities do not go through these setters.
void checkDofValues(ovphysx_tensor_type_t type, const std::vector<DofCheck>& checks, const std::vector<std::string>& paths)
{
    static const char* const s_kDriveModelFields[] = { "The speed-effort gradient", "The max actuator velocity",
                                                       "The velocity-dependent resistance" };
    for (const DofCheck& check : checks)
    {
        if (type == OVPHYSX_TENSOR_ARTICULATION_DOF_LIMIT_F32)
        {
            const float lower = dofValue(check, 0, 0);
            const float upper = dofValue(check, 0, 1);
            if (check.motion == static_cast<int>(::physx::PxArticulationMotion::eFREE) &&
                !(lower <= -g_kKLargestFloat && upper >= g_kKLargestFloat))
            {
                refuseDofValue("The limits", check, paths,
                               "cannot be bounded: the axis is free, and PhysX cannot limit a free axis while it "
                               "simulates the articulation. Author the limits on the joint before the simulation starts");
            }
            if (check.motion == static_cast<int>(::physx::PxArticulationMotion::eLIMITED))
            {
                if (!(std::isfinite(lower) && std::isfinite(upper) && lower <= upper))
                {
                    refuseDofValue("The limits", check, paths,
                                   "must be finite, with the lower limit at most the upper one: the axis is limited");
                }
                const float bound = check.kind <= 2 ? angleBound(check.jointType) : 0.0f;
                if (bound > 0.0f && !(withinAngle(lower, bound) && withinAngle(upper, bound)))
                {
                    refuseDofValue("The limits", check, paths,
                                   std::string("must be within ") + (bound > 4.0f ? "[-2 pi, 2 pi]" : "[-pi, pi]") +
                                       " radians for this joint");
                }
            }
        }
        else if (type == OVPHYSX_TENSOR_ARTICULATION_DOF_MAX_FORCE_F32 ||
                 type == OVPHYSX_TENSOR_ARTICULATION_DOF_DRIVE_MODEL_F32)
        {
            const bool maxForce = type == OVPHYSX_TENSOR_ARTICULATION_DOF_MAX_FORCE_F32;
            for (size_t attribute = 0; attribute < (maxForce ? 1u : 3u) && attribute < check.bytes->size(); ++attribute)
            {
                if (!(dofValue(check, attribute) >= 0.0f))
                {
                    refuseDofValue(maxForce ? "The max force" : s_kDriveModelFields[attribute], check, paths,
                                   "must be a number of at least zero");
                }
            }
        }
        else if (type == OVPHYSX_TENSOR_ARTICULATION_DOF_FRICTION_PROPERTIES_F32 && check.bytes->size() >= 2)
        {
            if (!(dofValue(check, 0) >= dofValue(check, 1)))
            {
                refuseDofValue("The static friction", check, paths, "must be at least the dynamic friction");
            }
        }
    }
}

// Reads the PhysX motion of each checked axis through the joint's borrowed native pointer, as ovphysx's own limit
// write does (BaseArticulationView.cpp:995). The pointer is safe to use here because the engine takes one data call at
// a time, serialized with its steps (EngineAccess, context/physics/src/PhysicsContext.cpp). The motion cannot change
// while the stage is attached: PhysX refuses setMotion in a scene, and ovphysx refuses runtime motion changes
// (PhysXJointsPropertiesUpdate.cpp). So it is kept with the cached layout, which an attach releases.
void readAxisMotions(ovphysx_instance_handle_t handle, const std::vector<std::string>& joints, std::vector<DofCheck>& checks)
{
    const char* names[] = { OVPHYSX_ATTR_PHYSX_POINTER };
    const std::vector<Column> pointers =
        queryColumns(handle, OVPHYSX_QUERY_TARGET_ARTICULATION_JOINT, joints, {}, names, 1, false);
    const Column* column = findColumn(pointers, OVPHYSX_ATTR_PHYSX_POINTER);
    for (DofCheck& check : checks)
    {
        const ColumnRow* row = column != nullptr ? findRow(*column, *check.joint) : nullptr;
        uint64_t address = 0;
        if (row != nullptr && row->bytes.size() >= sizeof(address))
        {
            std::memcpy(&address, row->bytes.data(), sizeof(address));
        }
        const auto* joint = reinterpret_cast<const ::physx::PxArticulationJointReducedCoordinate*>(address);
        // ovphysx reports a pointer for every articulation joint, so a missing one is an engine failure; checking
        // nothing would let PhysX refuse the write after applying part of it.
        if (joint == nullptr || check.kind < 0 || check.kind >= ::physx::PxArticulationAxis::eCOUNT)
        {
            throw std::runtime_error("Cannot read the PhysX motion of DOF " + std::to_string(check.dof) +
                                     " of joint '" + *check.joint + "' to check its limits");
        }
        check.motion = static_cast<int>(joint->getMotion(static_cast<::physx::PxArticulationAxis::Enum>(check.kind)));
    }
}

// Commits a DOF write. PhysX checks that static friction is at least dynamic friction as it commits each of them,
// static first. If a new static friction is below a current dynamic one, this commits static friction raised to the
// larger of its current and new values first, then dynamic friction before static friction, so every commit holds the
// rule.
void commitDofWrite(ovphysx_instance_handle_t handle,
                    const Descriptor& descriptor,
                    const std::vector<std::string>& valuePaths,
                    const char* const* names,
                    JointBytes& edited,
                    const std::vector<DofCheck>& checks,
                    ovphysx_query_handle_t reusedQuery)
{
    const bool lowered = descriptor.type == OVPHYSX_TENSOR_ARTICULATION_DOF_FRICTION_PROPERTIES_F32 &&
                         std::any_of(checks.begin(), checks.end(),
                                     [](const DofCheck& check) { return dofValue(check, 0) < check.previous[1]; });
    if (!lowered)
    {
        storeEdited(handle, descriptor.valueTarget, valuePaths, names, descriptor.attributeCount, edited, false, true,
                    reusedQuery);
        return;
    }
    JointBytes raised;
    for (const DofCheck& check : checks)
    {
        std::vector<std::vector<std::byte>>& statics = raised[*check.joint];
        if (statics.empty())
        {
            statics.push_back((*check.bytes)[0]);
        }
        const float value = std::max(dofValue(check, 0), check.previous[0]);
        std::memcpy(statics[0].data() + check.offsets[0], &value, sizeof(float));
    }
    const char* staticName[] = { names[0] };
    storeEdited(handle, descriptor.valueTarget, valuePaths, staticName, 1, raised, false, true, reusedQuery);
    const char* order[] = { names[1], names[0], names[2] };
    const auto swapColumns = [&edited]()
    {
        for (auto& entry : edited)
        {
            if (entry.second.size() >= 2)
            {
                std::swap(entry.second[0], entry.second[1]);
            }
        }
    };
    // On a throw, every caller discards `edited`, so only a successful commit swaps the columns back.
    swapColumns();
    storeEdited(
        handle, descriptor.valueTarget, valuePaths, order, descriptor.attributeCount, edited, false, true, reusedQuery);
    swapColumns();
}

void writeCohort(ovphysx_instance_handle_t handle,
                 const Descriptor& descriptor,
                 const std::vector<std::string>& rowPaths,
                 const DLTensor& source,
                 const int32_t* indices,
                 int64_t indexCount)
{
    const std::vector<std::string> paths = selectedPaths(rowPaths, indices, indexCount);
    if (paths.empty())
    {
        return;
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.writeCohort");
    const size_t rowBytes = sourceRowBytes(source);
    std::unordered_map<std::string, size_t> indexOf;
    for (size_t index = 0; index < rowPaths.size(); ++index)
    {
        indexOf.emplace(rowPaths[index], index);
    }
    const char* names[4] = { descriptor.attributes[0], descriptor.attributes[1], descriptor.attributes[2],
                             descriptor.attributes[3] };
    if (descriptor.cohort == Cohort::eMesh)
    {
        const std::vector<std::byte> sourceHost = hostTensor(source);
        storeEdited(
            handle, descriptor.valueTarget, paths, names, 1,
            [&]()
            {
                std::unordered_map<std::string, std::vector<std::vector<std::byte>>> edited;
                for (const std::string& path : paths)
                {
                    const auto found = indexOf.find(path);
                    if (found == indexOf.end() || rowBytes == 0)
                    {
                        continue;
                    }
                    edited[path].resize(1);
                    edited[path][0].assign(
                        sourceHost.begin() + static_cast<std::ptrdiff_t>(found->second * rowBytes),
                        sourceHost.begin() + static_cast<std::ptrdiff_t>((found->second + 1) * rowBytes));
                }
                return edited;
            }(),
            /*arrayColumn=*/true);
        return;
    }
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stageFor(handle));
    const bool cacheDegreesOfFreedom = descriptor.cohort == Cohort::eDof;
    std::vector<Column> identity;
    std::vector<std::string> valuePaths;
    std::vector<std::vector<DofSlot>> slotRows;
    ovphysx_query_handle_t reusedQuery = 0;
    bool cacheHit = false;
    bool identityComplete = false;
    DofWriteCache& cache = dofWriteCache();
    // A DOF write holds the cache until its commit ends: the commit uses the cached query, which another write
    // with different paths, or an attach, would otherwise release meanwhile.
    std::unique_lock<std::mutex> cacheLock(cache.mutex, std::defer_lock);
    if (cacheDegreesOfFreedom)
    {
        cacheLock.lock();
        if (cache.ready && cache.handle == handle && cache.paths == paths && cache.query != 0)
        {
            cacheHit = true;
            valuePaths = cache.valuePaths;
            slotRows = cache.slots;
            reusedQuery = cache.query;
        }
    }
    if (!cacheHit)
    {
        const std::vector<const char*> identityNames = identityAttributeNames(descriptor);
        identity = queryColumns(handle, OVPHYSX_QUERY_TARGET_ARTICULATION, paths, {}, identityNames.data(),
                                static_cast<int>(identityNames.size()), false);
        if (descriptor.cohort == Cohort::eDof)
        {
            // A multi-scene read omits the partition of a scene that is still inserting its articulations, so an
            // articulation without an identity row may gain slots later. Cache only an identity that lists every
            // articulation; one without DOFs still has a row.
            const Column* counts = findColumn(identity, OVPHYSX_ATTR_DOF_COUNT);
            identityComplete = counts != nullptr;
            slotRows.resize(paths.size());
            for (size_t index = 0; index < paths.size(); ++index)
            {
                identityComplete = identityComplete && findRow(*counts, paths[index]) != nullptr;
                slotRows[index] = dofSlots(dictionary, identity, paths[index]);
                for (const DofSlot& slot : slotRows[index])
                {
                    if (!slot.joint.empty())
                    {
                        valuePaths.push_back(slot.joint);
                    }
                }
            }
        }
        else if (descriptor.cohort == Cohort::eLink)
        {
            for (const std::string& articulation : paths)
            {
                for (const std::string& link : linkPathsFor(dictionary, identity, articulation))
                {
                    if (!link.empty())
                    {
                        valuePaths.push_back(link);
                    }
                }
            }
        }
        else
        {
            const bool spatial =
                descriptor.span != nullptr && std::strcmp(descriptor.span, OVPHYSX_ATTR_SPATIAL_TENDON_COUNT) == 0;
            const char* rootName = spatial ? OVPHYSX_ATTR_SPATIAL_TENDON_ROOT : OVPHYSX_ATTR_FIXED_TENDON_ROOT;
            const char* instanceName =
                spatial ? OVPHYSX_ATTR_SPATIAL_TENDON_INSTANCE : OVPHYSX_ATTR_FIXED_TENDON_INSTANCE;
            for (const std::string& articulation : paths)
            {
                for (const TendonSlot& slot :
                     tendonSlots(dictionary, identity, articulation, rootName, instanceName, descriptor.span))
                {
                    if (!slot.root.empty())
                    {
                        valuePaths.push_back(slot.root);
                    }
                }
            }
        }
    }
    std::sort(valuePaths.begin(), valuePaths.end());
    valuePaths.erase(std::unique(valuePaths.begin(), valuePaths.end()), valuePaths.end());
    const bool cacheable = cacheDegreesOfFreedom && (cacheHit || (identityComplete && !valuePaths.empty()));
    if (cacheable && !cacheHit)
    {
        cache.release();
        const ovphysx_query_handle_t opened = openSelection(handle, descriptor.valueTarget, valuePaths, {}, nullptr);
        cache.ready = true;
        cache.handle = handle;
        cache.paths = paths;
        cache.valuePaths = valuePaths;
        cache.slots = slotRows;
        cache.query = opened;
        reusedQuery = opened;
    }
    if (valuePaths.empty())
    {
        return;
    }
    const int inner = source.ndim >= 2 && source.shape != nullptr ? static_cast<int>(source.shape[1]) : 0;
    if (isDevice(source.device) && deviceDofAttribute(descriptor) && directGpuFor(handle) &&
        sourceCoversEveryDof(slotRows, inner))
    {
        std::vector<size_t> packedRows;
        packedRows.reserve(paths.size());
        for (const std::string& path : paths)
        {
            packedRows.push_back(indexOf.at(path));
        }
        DeviceDofPlans transientPlans;
        DeviceDofPlans& plans = cacheable ? cache.deviceDofPlans[descriptor.attributes[0]] : transientPlans;
        writeDeviceDofCohort(
            handle, dictionary, descriptor, valuePaths, reusedQuery, slotRows, packedRows, plans, source);
        return;
    }
    const std::vector<std::byte> sourceHost = hostTensor(source);
    if (descriptor.cohort == Cohort::eTendon)
    {
        const bool spatial =
            descriptor.span != nullptr && std::strcmp(descriptor.span, OVPHYSX_ATTR_SPATIAL_TENDON_COUNT) == 0;
        const char* rootName = spatial ? OVPHYSX_ATTR_SPATIAL_TENDON_ROOT : OVPHYSX_ATTR_FIXED_TENDON_ROOT;
        const char* instanceName = spatial ? OVPHYSX_ATTR_SPATIAL_TENDON_INSTANCE : OVPHYSX_ATTR_FIXED_TENDON_INSTANCE;
        const char* tendonNames[] = { descriptor.attributes[0], OVPHYSX_ATTR_TENDON_INSTANCE };
        const std::vector<Column> current =
            queryColumns(handle, descriptor.valueTarget, valuePaths, {}, tendonNames, 2, false);
        std::vector<TendonRecord> records = tendonRecords(
            findColumn(current, descriptor.attributes[0]), findColumn(current, OVPHYSX_ATTR_TENDON_INSTANCE));
        const int tendonTail = descriptor.tail == 0 ? 1 : descriptor.tail;
        const size_t tendonElement = sizeof(float) * static_cast<size_t>(tendonTail);
        const int tendonInner = source.ndim >= 2 && source.shape != nullptr ? static_cast<int>(source.shape[1]) : 0;
        for (const std::string& articulation : paths)
        {
            const auto found = indexOf.find(articulation);
            if (found == indexOf.end())
            {
                continue;
            }
            const std::byte* row = sourceHost.data() + found->second * rowBytes;
            for (const TendonSlot& slot :
                 tendonSlots(dictionary, identity, articulation, rootName, instanceName, descriptor.span))
            {
                if (slot.root.empty() || slot.instance == 0 || slot.index >= tendonInner)
                {
                    continue;
                }
                for (TendonRecord& record : records)
                {
                    if (record.root == slot.root && record.instance == slot.instance)
                    {
                        writePrefix(record.bytes, row + static_cast<size_t>(slot.index) * tendonElement, tendonElement);
                        break;
                    }
                }
            }
        }
        std::unordered_map<std::string, std::vector<std::vector<std::byte>>> queued;
        for (const TendonRecord& record : records)
        {
            queued[record.root].push_back(record.bytes);
        }
        storeTendonEdits(handle, descriptor.valueTarget, valuePaths, descriptor.attributes[0], queued);
        return;
    }
    const bool arrays = descriptor.cohort == Cohort::eDof;
    // A full write overwrites every committed slot, so the cached joint bytes can be
    // patched in place without reading the current values. A partial write reads them.
    // Every write commits now, in its own ovphysx_write, on the cached query.
    const bool friction = descriptor.type == OVPHYSX_TENSOR_ARTICULATION_DOF_FRICTION_PROPERTIES_F32;
    const bool coverLayout = cacheable && sourceCoversEveryDof(slotRows, inner) && descriptor.attributes[0] != nullptr;
    if (coverLayout)
    {
        const auto found = cache.layouts.find(descriptor.attributes[0]);
        if (found != cache.layouts.end() && found->second.handle == handle && found->second.valuePaths == valuePaths &&
            found->second.rowBytes == rowBytes)
        {
            DofWriteCache::Layout& layout = found->second;
            // The cached bytes are the committed values, so they hold the friction before the write.
            for (DofCheck& check : layout.checks)
            {
                if (friction)
                {
                    check.previous[0] = dofValue(check, 0);
                    check.previous[1] = dofValue(check, 1);
                }
            }
            applyDofPatches(layout.patches, sourceHost.data(), rowBytes, indexOf, paths);
            try
            {
                checkDofValues(descriptor.type, layout.checks, paths);
                commitDofWrite(handle, descriptor, valuePaths, names, layout.edited, layout.checks, reusedQuery);
            }
            catch (...)
            {
                // The layout now holds values that were not committed.
                cache.layouts.erase(found);
                throw;
            }
            return;
        }
    }
    const std::vector<Column> current =
        queryColumns(handle, descriptor.valueTarget, valuePaths, {}, names, descriptor.attributeCount, arrays);
    std::unordered_map<std::string, std::vector<std::vector<std::byte>>> edited;
    std::vector<DofPatch> patches;
    for (int attribute = 0; attribute < descriptor.attributeCount; ++attribute)
    {
        const Column* column = findColumn(current, descriptor.attributes[attribute]);
        if (column == nullptr)
        {
            continue;
        }
        for (const ColumnRow& row : column->rows)
        {
            std::vector<std::vector<std::byte>>& slots = edited[row.path];
            if (static_cast<int>(slots.size()) < descriptor.attributeCount)
            {
                slots.resize(static_cast<size_t>(descriptor.attributeCount));
            }
            std::vector<std::byte>& blob = slots[static_cast<size_t>(attribute)];
            blob.insert(blob.end(), row.bytes.begin(), row.bytes.end());
        }
    }
    const bool checked = isCheckedDofWrite(descriptor.type);
    std::vector<DofCheck> checks;
    const int tail = descriptor.tail == 0 ? 1 : descriptor.tail;
    const size_t laneBytes = descriptor.asBytes ? 1 : sizeof(float);
    const bool split = descriptor.attributeCount > 1 && descriptor.cohort == Cohort::eDof;
    const int lanes = split ? 1 : tail;
    for (size_t articulationIndex = 0; articulationIndex < paths.size(); ++articulationIndex)
    {
        const std::string& articulation = paths[articulationIndex];
        const auto found = indexOf.find(articulation);
        if (found == indexOf.end())
        {
            continue;
        }
        const std::byte* row = sourceHost.data() + found->second * rowBytes;
        if (descriptor.cohort == Cohort::eDof)
        {
            std::unordered_map<std::string, int> axisOrdinal;
            for (const DofSlot& slot : slotRows[articulationIndex])
            {
                if (slot.joint.empty() || slot.index >= inner)
                {
                    continue;
                }
                const int ordinal = axisOrdinal[slot.joint]++;
                auto editedRow = edited.find(slot.joint);
                if (editedRow == edited.end())
                {
                    continue;
                }
                const size_t element = laneBytes * static_cast<size_t>(split ? descriptor.attributeCount : lanes);
                const std::byte* packed = row + static_cast<size_t>(slot.index) * element;
                DofCheck check{ articulationIndex, slot.index,        slot.kind, slot.jointType, -1,
                                &editedRow->first, &editedRow->second };
                bool located = false;
                for (int component = 0; component < (split ? descriptor.attributeCount : 1); ++component)
                {
                    if (component >= static_cast<int>(editedRow->second.size()))
                    {
                        continue;
                    }
                    const Column* column = findColumn(current, descriptor.attributes[component]);
                    const DofLocation location =
                        column == nullptr ? DofLocation{} :
                                            locateDof(*column, slot.joint, ordinal, slot.axis, lanes, laneBytes);
                    if (column != nullptr && location.row == nullptr)
                    {
                        continue;
                    }
                    std::vector<std::byte>& bytes = editedRow->second[static_cast<size_t>(component)];
                    const size_t offset = column == nullptr ?
                                              static_cast<size_t>(slot.axis) * static_cast<size_t>(lanes) * laneBytes :
                                              location.blobOffset;
                    if (descriptor.asBytes)
                    {
                        if (bytes.size() <= offset)
                        {
                            bytes.resize(offset + 1);
                        }
                        bytes[offset] = packed[0];
                        patches.push_back(DofPatch{ articulationIndex, static_cast<size_t>(slot.index) * element,
                                                    &bytes, offset, 0, 0, true });
                        continue;
                    }
                    const int count = split ? 1 : lanes;
                    if (bytes.size() < offset + static_cast<size_t>(count) * sizeof(float))
                    {
                        bytes.resize(offset + static_cast<size_t>(count) * sizeof(float));
                    }
                    if (component < 3)
                    {
                        check.offsets[component] = offset;
                        located = true;
                    }
                    if (friction && component < 2)
                    {
                        check.previous[component] = dofValue(check, static_cast<size_t>(component));
                    }
                    for (int lane = 0; lane < count; ++lane)
                    {
                        const int unit = split ? descriptor.units[component] : descriptor.units[std::min(lane, 2)];
                        patches.push_back(DofPatch{ articulationIndex,
                                                    static_cast<size_t>(slot.index) * element +
                                                        static_cast<size_t>(split ? component : lane) * sizeof(float),
                                                    &bytes, offset + static_cast<size_t>(lane) * sizeof(float), unit,
                                                    slot.kind, false });
                        float value = 0.0f;
                        std::memcpy(&value, packed + (split ? component : lane) * sizeof(float), sizeof(float));
                        value = toEngine(value, unit, slot.kind);
                        std::memcpy(
                            bytes.data() + offset + static_cast<size_t>(lane) * sizeof(float), &value, sizeof(float));
                    }
                }
                if (checked && located)
                {
                    checks.push_back(check);
                }
            }
        }
        else if (descriptor.cohort == Cohort::eLink)
        {
            const std::vector<std::string> links = linkPathsFor(dictionary, identity, articulation);
            const size_t element =
                laneBytes * static_cast<size_t>(descriptor.attributeCount > 1 ? descriptor.tail : tail);
            for (int slot = 0; slot < static_cast<int>(links.size()) && slot < inner; ++slot)
            {
                if (links[static_cast<size_t>(slot)].empty())
                {
                    continue;
                }
                // wrench is write-only, so a read does not return a row to patch.
                // Create the slot from the source instead of dropping the write.
                const int slotCount = std::max(descriptor.attributeCount, 1);
                std::vector<std::vector<std::byte>>& slots = edited[links[static_cast<size_t>(slot)]];
                if (static_cast<int>(slots.size()) < slotCount)
                {
                    slots.resize(static_cast<size_t>(slotCount));
                }
                const std::byte* packed = row + static_cast<size_t>(slot) * element;
                if (descriptor.attributeCount > 1)
                {
                    writePrefix(slots[0], packed, sizeof(float) * 3);
                    if (slots.size() > 1)
                    {
                        writePrefix(slots[1], packed + sizeof(float) * 3,
                                    sizeof(float) * static_cast<size_t>(std::max(descriptor.tail - 3, 0)));
                    }
                }
                else
                {
                    writePrefix(slots[0], packed, element);
                }
            }
        }
    }
    if (descriptor.type == OVPHYSX_TENSOR_ARTICULATION_DOF_LIMIT_F32)
    {
        readAxisMotions(handle, valuePaths, checks);
    }
    checkDofValues(descriptor.type, checks, paths);
    if (friction && cacheDegreesOfFreedom)
    {
        // A cached friction layout holds the values it committed, which its next write takes as the current ones. A
        // write that leaves some DOFs out, such as an articulation view's set_data with fewer DOF columns, does not
        // update it, so it is dropped.
        cache.layouts.erase(descriptor.attributes[0]);
    }
    if (coverLayout)
    {
        DofWriteCache::Layout& layout = cache.layouts[descriptor.attributes[0]];
        layout.handle = handle;
        layout.valuePaths = valuePaths;
        layout.rowBytes = rowBytes;
        layout.edited = std::move(edited);
        layout.patches = std::move(patches);
        layout.checks = std::move(checks);
        try
        {
            commitDofWrite(handle, descriptor, valuePaths, names, layout.edited, layout.checks, reusedQuery);
        }
        catch (...)
        {
            cache.layouts.erase(descriptor.attributes[0]);
            throw;
        }
        return;
    }
    if (descriptor.cohort == Cohort::eDof)
    {
        commitDofWrite(handle, descriptor, valuePaths, names, edited, checks, reusedQuery);
        return;
    }
    storeEdited(handle, descriptor.valueTarget, valuePaths, names, descriptor.attributeCount, edited, false, false,
                reusedQuery);
}

void writeArticulationShapes(ovphysx_instance_handle_t handle,
                             const Descriptor& descriptor,
                             const std::vector<std::string>& rowPaths,
                             const DLTensor& source,
                             const int32_t* indices,
                             int64_t indexCount)
{
    const std::vector<std::string> paths = selectedPaths(rowPaths, indices, indexCount);
    if (paths.empty() || source.shape == nullptr || source.ndim < 2)
    {
        return;
    }
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stageFor(handle));
    const char* identityNames[] = { OVPHYSX_ATTR_LINK_PATH, OVPHYSX_ATTR_LINK_COUNT };
    const std::vector<Column> identity =
        queryColumns(handle, OVPHYSX_QUERY_TARGET_ARTICULATION, paths, {}, identityNames, 2, false);
    std::vector<std::string> links;
    for (const std::string& articulation : paths)
    {
        for (const std::string& link : linkPathsFor(dictionary, identity, articulation))
        {
            if (!link.empty())
            {
                links.push_back(link);
            }
        }
    }
    const char* countName[] = { OVPHYSX_ATTR_SHAPE_COUNT };
    const std::vector<Column> counts =
        links.empty() ? std::vector<Column>{} :
                        queryColumns(handle, OVPHYSX_QUERY_TARGET_ARTICULATION_LINK, links, {}, countName, 1, false);
    const Column* countColumn = findColumn(counts, OVPHYSX_ATTR_SHAPE_COUNT);
    const std::vector<std::byte> sourceHost = hostTensor(source);
    const int shapes = static_cast<int>(source.shape[1]);
    const int components = std::max(descriptor.attributeCount, 1);
    std::unordered_map<std::string, size_t> indexOf;
    for (size_t index = 0; index < rowPaths.size(); ++index)
    {
        indexOf.emplace(rowPaths[index], index);
    }
    std::unordered_map<std::string, std::vector<std::vector<std::byte>>> edited;
    for (const std::string& articulation : paths)
    {
        const auto found = indexOf.find(articulation);
        if (found == indexOf.end())
        {
            continue;
        }
        const std::vector<std::string> order = linkPathsFor(dictionary, identity, articulation);
        int cursor = 0;
        for (const std::string& link : order)
        {
            const ColumnRow* countRow = countColumn != nullptr ? findRow(*countColumn, link) : nullptr;
            const int count = countRow != nullptr ? std::max(0, scalarInt(*countRow)) : 0;
            if (link.empty() || count == 0)
            {
                cursor += count;
                continue;
            }
            std::vector<std::vector<std::byte>>& slots = edited[link];
            slots.resize(static_cast<size_t>(components));
            for (int component = 0; component < components; ++component)
            {
                slots[static_cast<size_t>(component)].resize(static_cast<size_t>(count) * sizeof(float));
                for (int shape = 0; shape < count && cursor + shape < shapes; ++shape)
                {
                    const size_t sourceIndex =
                        (found->second * static_cast<size_t>(shapes) + static_cast<size_t>(cursor + shape)) *
                            static_cast<size_t>(components) +
                        static_cast<size_t>(component);
                    if ((sourceIndex + 1) * sizeof(float) > sourceHost.size())
                    {
                        break;
                    }
                    std::memcpy(slots[static_cast<size_t>(component)].data() + static_cast<size_t>(shape) * sizeof(float),
                                sourceHost.data() + sourceIndex * sizeof(float), sizeof(float));
                }
            }
            cursor += count;
        }
    }
    storeEdited(handle, OVPHYSX_QUERY_TARGET_ARTICULATION_LINK, links, descriptor.attributes, descriptor.attributeCount,
                edited);
}

std::vector<std::string> applyRootLinkWrites(ovphysx_instance_handle_t handle,
                                             const Descriptor& descriptor,
                                             const std::vector<std::string>& rowPaths,
                                             const std::vector<std::string>& paths,
                                             const DLTensor& source)
{
    if (!isRigidBodyMotion(descriptor) || !containsTarget(handle, OVPHYSX_QUERY_TARGET_ARTICULATION_LINK, paths))
    {
        return paths;
    }
    const bool isPose = descriptor.type == OVPHYSX_TENSOR_RIGID_BODY_POSE_F32;
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stageFor(handle));
    const char* identityNames[] = { OVPHYSX_ATTR_LINK_PATH, OVPHYSX_ATTR_LINK_COUNT };
    const std::vector<Column> identity =
        queryColumns(handle, OVPHYSX_QUERY_TARGET_ARTICULATION, {}, "/**", identityNames, 2, false);
    std::unordered_map<std::string, std::string> rootToArticulation;
    const Column* linkPaths = findColumn(identity, OVPHYSX_ATTR_LINK_PATH);
    const Column* linkCounts = findColumn(identity, OVPHYSX_ATTR_LINK_COUNT);
    if (linkPaths != nullptr)
    {
        for (const ColumnRow& row : linkPaths->rows)
        {
            const ColumnRow* countRow = linkCounts != nullptr ? findRow(*linkCounts, row.path) : nullptr;
            const int count = countRow != nullptr ? scalarInt(*countRow) : 0;
            const std::vector<uint64_t> handles = readU64(row);
            if (count > 0 && !handles.empty())
            {
                const std::string root = pathFromHandle(dictionary, handles[0]);
                if (!root.empty())
                {
                    rootToArticulation.emplace(root, row.path);
                }
            }
        }
    }
    const char* massName[] = { OVPHYSX_ATTR_MASS };
    const std::vector<Column> linkRows =
        queryColumns(handle, OVPHYSX_QUERY_TARGET_ARTICULATION_LINK, paths, {}, massName, 1, false);
    std::unordered_set<std::string> links;
    if (const Column* mass = findColumn(linkRows, OVPHYSX_ATTR_MASS))
    {
        for (const ColumnRow& row : mass->rows)
        {
            links.insert(row.path);
        }
    }
    std::unordered_map<std::string, size_t> sourceIndex;
    for (size_t index = 0; index < rowPaths.size(); ++index)
    {
        sourceIndex.emplace(rowPaths[index], index);
    }
    std::vector<std::string> rigid;
    std::vector<std::string> articulations;
    std::unordered_map<std::string, size_t> articulationRow;
    for (const std::string& path : paths)
    {
        if (links.find(path) == links.end())
        {
            rigid.push_back(path);
            continue;
        }
        const auto root = rootToArticulation.find(path);
        const auto sourceRow = sourceIndex.find(path);
        if (root == rootToArticulation.end() || sourceRow == sourceIndex.end())
        {
            // Separate call sites: each warn-once latch would otherwise silence the other message.
            if (isPose)
            {
                ISAACSIM_LOG_WARN_ONCE(sessionLogger(), "Cannot assign transform to non-root articulation link");
            }
            else
            {
                ISAACSIM_LOG_WARN_ONCE(sessionLogger(), "Cannot assign velocity to non-root articulation link");
            }
            continue;
        }
        articulations.push_back(root->second);
        articulationRow.emplace(root->second, sourceRow->second);
    }
    const char* poseNames[] = { OVPHYSX_ATTR_ROOT_POSITION, OVPHYSX_ATTR_ROOT_ORIENTATION };
    const char* velocityNames[] = { OVPHYSX_ATTR_ROOT_LINEAR_VELOCITY, OVPHYSX_ATTR_ROOT_ANGULAR_VELOCITY };
    const std::vector<std::byte> sourceHost = hostTensor(source);
    const size_t rowBytes = sourceRowBytes(source);
    commitWrite(handle, OVPHYSX_QUERY_TARGET_ARTICULATION, articulations, isPose ? poseNames : velocityNames, 2,
                [&](const ovstage_map_group_t& group, size_t attributeIndex) {
                    writeAttributeRows(
                        group, dictionary, articulationRow, sourceHost, rowBytes, attributeIndex == 0 ? 0 : 1, 1, 3);
                });
    return rigid;
}

ArticulationIdentity gatherIdentity(ovphysx_instance_handle_t handle,
                                    const std::string& pattern,
                                    const std::optional<std::vector<std::string>>& resolvedPaths)
{
    ArticulationIdentity identity;
    const Descriptor* descriptor = findDescriptor(OVPHYSX_TENSOR_ARTICULATION_DOF_POSITION_F32);
    if (descriptor == nullptr)
    {
        return identity;
    }
    std::vector<std::string> order;
    // A GPU scene inserts its articulations in its first warmup. warmupOnce is
    // idempotent; views also run it while they are constructed.
    if (directGpuFor(handle))
    {
        warmupOnce(handle);
    }
    uint64_t matchedPrims = 0;
    resolveOrder(handle, *descriptor, pattern, resolvedPaths, order, nullptr, &matchedPrims);
    if (order.empty() && matchedPrims > 0)
    {
        // The pattern selected articulations but the columns were omitted.
        // One completed ovphysx_warmup makes the scene timestamp greater than
        // 1. A second step would change simulation state for every consumer.
        settleDirectGpuColumns(handle);
        order.clear();
        resolveOrder(handle, *descriptor, pattern, resolvedPaths, order, nullptr);
    }
    identity.primPaths = order;
    if (order.empty())
    {
        return identity;
    }
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stageFor(handle));
    const char* linkAttributeNames[] = { OVPHYSX_ATTR_LINK_PATH, OVPHYSX_ATTR_LINK_COUNT, OVPHYSX_ATTR_IS_FIXED_BASE };
    const std::vector<Column> linkColumns =
        queryColumns(handle, OVPHYSX_QUERY_TARGET_ARTICULATION, order, {}, linkAttributeNames, 3, false);
    const char* dofAttributeNames[] = { OVPHYSX_ATTR_DOF_JOINT_PATH, OVPHYSX_ATTR_DOF_AXIS_INDEX,
                                        OVPHYSX_ATTR_DOF_AXIS_KIND, OVPHYSX_ATTR_DOF_JOINT_TYPE, OVPHYSX_ATTR_DOF_COUNT };
    const std::vector<Column> dofColumns =
        queryColumns(handle, OVPHYSX_QUERY_TARGET_ARTICULATION, order, {}, dofAttributeNames, 5, false);
    const Column* dofCounts = findColumn(dofColumns, OVPHYSX_ATTR_DOF_COUNT);
    const Column* fixed = findColumn(linkColumns, OVPHYSX_ATTR_IS_FIXED_BASE);
    identity.maxDofs = widestScalar(dofColumns, OVPHYSX_ATTR_DOF_COUNT);
    identity.maxLinks = widestScalar(linkColumns, OVPHYSX_ATTR_LINK_COUNT);
    size_t widest = 0;
    int widestDofs = -1;
    for (size_t index = 0; index < order.size(); ++index)
    {
        const ColumnRow* count = dofCounts != nullptr ? findRow(*dofCounts, order[index]) : nullptr;
        const int dofs = count != nullptr ? scalarInt(*count) : 0;
        if (dofs > widestDofs)
        {
            widestDofs = dofs;
            widest = index;
        }
    }
    const ColumnRow* fixedRow = fixed != nullptr ? findRow(*fixed, order.front()) : nullptr;
    identity.fixedBase = fixedRow != nullptr && scalarInt(*fixedRow) != 0;
    const Column* jointTypes = findColumn(dofColumns, OVPHYSX_ATTR_DOF_JOINT_TYPE);
    const ColumnRow* typeRow = jointTypes != nullptr ? findRow(*jointTypes, order[widest]) : nullptr;
    const std::vector<int32_t> typeValues = typeRow != nullptr ? readI32(*typeRow) : std::vector<int32_t>{};
    const std::vector<DofSlot> slots = dofSlots(dictionary, dofColumns, order[widest]);
    for (size_t index = 0; index < slots.size(); ++index)
    {
        std::string name = leafOf(slots[index].joint);
        const int type = index < typeValues.size() ? typeValues[index] : 0;
        if (type == g_kKSphericalJointType)
        {
            name += ":" + std::to_string(slots[index].kind);
        }
        identity.dofNames.push_back(std::move(name));
    }
    identity.dofNames = uniquifyRepeatedNames(std::move(identity.dofNames));
    for (const std::string& link : linkPathsFor(dictionary, linkColumns, order[widest]))
    {
        identity.linkNames.push_back(leafOf(link));
    }
    identity.linkNames = uniquifyRepeatedNames(std::move(identity.linkNames));
    std::vector<ovphysx_string_t> pathStrings;
    ovphysx_tensor_binding_desc_t bindingDescriptor{};
    bindingDescriptor.tensor_type = OVPHYSX_TENSOR_ARTICULATION_DOF_POSITION_F32;
    if (resolvedPaths.has_value() && !resolvedPaths->empty())
    {
        pathStrings.reserve(resolvedPaths->size());
        for (const std::string& path : *resolvedPaths)
        {
            pathStrings.push_back(ovphysx_cstr(path.c_str()));
        }
        bindingDescriptor.prim_paths = pathStrings.data();
        bindingDescriptor.prim_paths_count = static_cast<uint32_t>(pathStrings.size());
    }
    else
    {
        bindingDescriptor.pattern = ovphysx_cstr(pattern.c_str());
    }
    ovphysx_tensor_binding_handle_t binding = 0;
    const ovphysx_result_t created = ovphysx_create_tensor_binding(handle, &bindingDescriptor, &binding);
    if (created.status == OVPHYSX_API_SUCCESS && binding != 0)
    {
        struct Guard
        {
            ovphysx_instance_handle_t handle{ 0 };
            ovphysx_tensor_binding_handle_t binding{ 0 };
            ~Guard()
            {
                if (binding != 0)
                {
                    ovphysx_destroy_tensor_binding(handle, binding);
                }
            }
        } guard;
        guard.handle = handle;
        guard.binding = binding;
        ovphysx_articulation_metadata_t metadata{};
        ovphysx_get_articulation_metadata(handle, binding, &metadata);
        const int32_t jointCount = std::max(0, metadata.joint_count);
        if (jointCount > 0)
        {
            std::vector<ovphysx_string_t> jointNames(static_cast<size_t>(jointCount));
            uint32_t returned = 0;
            ovphysx_articulation_get_joint_names(
                handle, binding, jointNames.data(), static_cast<uint32_t>(jointCount), &returned);
            for (uint32_t index = 0; index < returned; ++index)
            {
                identity.jointNames.emplace_back(jointNames[index].ptr, jointNames[index].length);
            }
        }
    }
    return identity;
}


} // namespace

class SessionReadCache
{
public:
    SessionReadCache(ovphysx_instance_handle_t handle, ovphysx_tensor_type_t type) : m_handle(handle), m_type(type)
    {
    }

    ~SessionReadCache()
    {
        _releaseQueries();
        if (m_cohortTopology.valueQuery != 0)
        {
            completeTask(m_handle, ovphysx_release_query(m_handle, m_cohortTopology.valueQuery));
        }
    }

    SessionReadCache(const SessionReadCache&) = delete;
    SessionReadCache& operator=(const SessionReadCache&) = delete;

    ovphysx_instance_handle_t getHandle() const
    {
        return m_handle;
    }

    ovphysx_tensor_type_t getType() const
    {
        return m_type;
    }

    CohortTopology& getCohortTopology()
    {
        return m_cohortTopology;
    }

    const std::vector<ovphysx_query_handle_t>& getQueries(const Descriptor& descriptor,
                                                          const std::vector<std::string>& rowPaths)
    {
        if (m_initialized && m_rowPaths == rowPaths)
        {
            return m_queries;
        }
        _releaseQueries();
        m_rowPaths = rowPaths;
        const std::vector<ovx_primpath_t> rowHandles = internPaths(stageFor(m_handle), rowPaths);
        m_rowIndices.reserve(rowHandles.size());
        for (size_t index = 0; index < rowHandles.size(); ++index)
        {
            m_rowIndices.emplace(primPathKey(rowHandles[index]), index);
        }
        const int count = selectionTargetCount(descriptor.target);
        try
        {
            for (int index = 0; index < count; ++index)
            {
                ovstage_query_result_t summary{};
                const ovphysx_query_handle_t query =
                    openSelection(m_handle, selectionTargetAt(descriptor.target, index), rowPaths, {}, &summary);
                if (summary.total_prim_count == 0)
                {
                    completeTask(m_handle, ovphysx_release_query(m_handle, query));
                    continue;
                }
                m_queries.push_back(query);
            }
        }
        catch (...)
        {
            _releaseQueries();
            throw;
        }
        m_initialized = true;
        return m_queries;
    }

    const std::unordered_map<uint64_t, size_t>& getRowIndices() const
    {
        return m_rowIndices;
    }

    // Destination index of each prim in one fetched group, or -1 when that prim is not packed.
    // A later fetch of the same held query, requested attributes, attribute, and prim count reuses
    // this order. The group ordinal counts every group of the read, so reads that request other
    // attributes on the same query need not number their groups alike and keep their own orders.
    // This assumes the same request returns its groups in the same order, which ovphysx does not
    // promise. The caller's selection-mask check rebuilds the order only when the selected rows
    // change, so it catches some reorders but not one with the same count and mask.
    bool replayFlatRows(ovphysx_query_handle_t query,
                        const std::string& request,
                        ovx_token_t attribute,
                        uint32_t ordinal,
                        uint32_t primCount,
                        std::vector<int>& destinationRows) const
    {
        for (const FlatReplay& replay : m_flatReplays)
        {
            if (replay.query == query && replay.attribute == attribute && replay.ordinal == ordinal &&
                replay.primCount == primCount && replay.destinationRows.size() == primCount && replay.request == request)
            {
                destinationRows = replay.destinationRows;
                return true;
            }
        }
        return false;
    }

    void keepFlatRows(ovphysx_query_handle_t query,
                      const std::string& request,
                      ovx_token_t attribute,
                      uint32_t ordinal,
                      uint32_t primCount,
                      std::vector<int> destinationRows)
    {
        for (FlatReplay& replay : m_flatReplays)
        {
            if (replay.query == query && replay.attribute == attribute && replay.ordinal == ordinal &&
                replay.request == request)
            {
                replay.primCount = primCount;
                replay.destinationRows = std::move(destinationRows);
                return;
            }
        }
        m_flatReplays.push_back(FlatReplay{ query, request, attribute, ordinal, primCount, std::move(destinationRows) });
    }

private:
    struct FlatReplay
    {
        ovphysx_query_handle_t query{ 0 };
        // The requested attribute names of the read, in request order.
        std::string request;
        ovx_token_t attribute{ OVX_INVALID_TOKEN };
        uint32_t ordinal{ 0 };
        uint32_t primCount{ 0 };
        std::vector<int> destinationRows;
    };
    void _releaseQueries()
    {
        for (ovphysx_query_handle_t query : m_queries)
        {
            completeTask(m_handle, ovphysx_release_query(m_handle, query));
        }
        m_queries.clear();
        m_rowIndices.clear();
        m_flatReplays.clear();
        m_initialized = false;
    }

    ovphysx_instance_handle_t m_handle{ 0 };
    ovphysx_tensor_type_t m_type{};
    bool m_initialized{ false };
    CohortTopology m_cohortTopology;
    std::vector<std::string> m_rowPaths;
    std::unordered_map<uint64_t, size_t> m_rowIndices;
    std::vector<ovphysx_query_handle_t> m_queries;
    std::vector<FlatReplay> m_flatReplays;
};

std::shared_ptr<SessionReadCache> createSessionReadCache(ovphysx_instance_handle_t handle, ovphysx_tensor_type_t type)
{
    return std::make_shared<SessionReadCache>(handle, type);
}

bool canPackFlatDirectly(const Descriptor& descriptor)
{
    return descriptor.pack != Pack::eShapeVec3 && descriptor.pack != Pack::eJacobian &&
           descriptor.pack != Pack::eMassMatrix && descriptor.pack != Pack::eCentroidal;
}

void clearDestination(DLTensor& destination, size_t bytes)
{
    if (bytes == 0 || destination.data == nullptr)
    {
        return;
    }
    if (!isDevice(destination.device))
    {
        std::memset(destination.data, 0, bytes);
        return;
    }
    if (!cudaDriver("clear").fill(destination.data, 0, bytes, /*throwIfInvalid=*/false))
    {
        throw std::runtime_error("ovphysx session clear failed");
    }
}

void copyDirectRow(std::byte* destination,
                   DLDevice destinationDevice,
                   size_t destinationBytes,
                   const std::byte* source,
                   DLDevice sourceDevice,
                   size_t sourceBytes)
{
    copyBytes(destination, destinationDevice, source, sourceDevice, std::min(destinationBytes, sourceBytes));
}

void packFlatRow(const Descriptor& descriptor,
                 int attributeIndex,
                 std::byte* destination,
                 DLDevice destinationDevice,
                 size_t rowBytes,
                 const std::byte* source,
                 DLDevice sourceDevice,
                 size_t sourceBytes)
{
    if (descriptor.pack == Pack::ePose7 || descriptor.pack == Pack::eTwist6)
    {
        const size_t firstFloats = 3;
        const size_t secondFloats = descriptor.pack == Pack::ePose7 ? 4 : 3;
        if (attributeIndex == 0)
        {
            copyDirectRow(destination, destinationDevice, firstFloats * sizeof(float), source, sourceDevice, sourceBytes);
        }
        else if (attributeIndex == 1)
        {
            copyDirectRow(destination + firstFloats * sizeof(float), destinationDevice, secondFloats * sizeof(float),
                          source, sourceDevice, sourceBytes);
        }
        return;
    }
    if (descriptor.pack == Pack::eFlag)
    {
        std::byte flag{ 0 };
        if (sourceBytes >= sizeof(float))
        {
            float value = 0.0f;
            copyBytes(&value, DLDevice{ kDLCPU, 0 }, source, sourceDevice, sizeof(value));
            flag = std::byte{ static_cast<unsigned char>(value != 0.0f ? 1 : 0) };
        }
        else if (sourceBytes > 0)
        {
            copyBytes(&flag, DLDevice{ kDLCPU, 0 }, source, sourceDevice, 1);
        }
        copyBytes(destination, destinationDevice, &flag, DLDevice{ kDLCPU, 0 }, 1);
        return;
    }
    if (attributeIndex == 0)
    {
        copyDirectRow(destination, destinationDevice, rowBytes, source, sourceDevice, sourceBytes);
    }
}

struct FlatDestination
{
    const Descriptor* descriptor;
    DLTensor* destination;
};

void readFlatDestinations(SessionReadCache& cache,
                          const Descriptor& queryDescriptor,
                          const std::vector<std::string>& rowPaths,
                          const FlatDestination* destinations,
                          int destinationCount)
{
    const std::vector<ovphysx_query_handle_t>& queries = cache.getQueries(queryDescriptor, rowPaths);
    const std::unordered_map<uint64_t, size_t>& rowIndices = cache.getRowIndices();
    std::vector<size_t> rowBytes(static_cast<size_t>(destinationCount));
    std::vector<ovx_token_or_string_t> attributes;
    std::vector<std::pair<int, int>> owners;
    std::string request;
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stageFor(cache.getHandle()));
    for (int index = 0; index < destinationCount; ++index)
    {
        DLTensor& destination = *destinations[index].destination;
        clearDestination(destination, denseBytes(destination, 0));
        const Descriptor& descriptor = *destinations[index].descriptor;
        rowBytes[static_cast<size_t>(index)] =
            destination.ndim <= 1 ? (descriptor.pack == Pack::eFlag ? 1 : sizeof(float)) : denseBytes(destination, 1);
        for (int attributeIndex = 0; attributeIndex < descriptor.attributeCount; ++attributeIndex)
        {
            ovx_token_or_string_t attribute{};
            attribute.token = cachedAttributeToken(dictionary, descriptor.attributes[attributeIndex]);
            if (attribute.token == OVX_INVALID_TOKEN)
            {
                attribute.string = { descriptor.attributes[attributeIndex],
                                     std::strlen(descriptor.attributes[attributeIndex]) };
            }
            attributes.push_back(attribute);
            owners.emplace_back(index, attributeIndex);
            request.append(descriptor.attributes[attributeIndex]).push_back('\n');
        }
    }

    for (ovphysx_query_handle_t query : queries)
    {
        ReadGuard guard;
        guard.handle = cache.getHandle();
        const ovstage_cuda_sync_t ready{};
        check(cache.getHandle(),
              ovphysx_read(cache.getHandle(), query, attributes.data(), attributes.size(), ready, &guard.read, nullptr),
              "ovphysx_read");

        uint32_t groupOrdinal = 0;
        for (;;)
        {
            const ovstage_read_group_t* group = nullptr;
            check(cache.getHandle(), ovphysx_fetch_read_next(cache.getHandle(), guard.read, &group),
                  "ovphysx_fetch_read_next");
            if (group == nullptr)
            {
                break;
            }
            if (group->prims.count == 0 || group->columns == nullptr)
            {
                ++groupOrdinal;
                continue;
            }
            for (size_t columnIndex = 0; columnIndex < group->column_count; ++columnIndex)
            {
                const ovstage_read_column_t& readColumn = group->columns[columnIndex];
                if (readColumn.is_delete || readColumn.is_array || readColumn.data.tensors == nullptr ||
                    readColumn.data.tensor_count == 0)
                {
                    continue;
                }
                int destinationIndex = -1;
                int attributeIndex = -1;
                for (size_t index = 0; index < attributes.size(); ++index)
                {
                    const ovx_token_or_string_t& attribute = attributes[index];
                    const bool matches = attribute.string.ptr == nullptr ?
                                             attribute.token == readColumn.attribute :
                                             tokenString(dictionary, readColumn.attribute) ==
                                                 destinations[static_cast<size_t>(owners[index].first)]
                                                     .descriptor->attributes[owners[index].second];
                    if (matches)
                    {
                        destinationIndex = owners[index].first;
                        attributeIndex = owners[index].second;
                        break;
                    }
                }
                if (destinationIndex < 0)
                {
                    continue;
                }
                DLTensor& destination = *destinations[destinationIndex].destination;
                const size_t destinationRowBytes = rowBytes[static_cast<size_t>(destinationIndex)];
                syncBeforeRead(readColumn.data.cuda_sync);
                const auto packRow = [&](uint32_t row, size_t destinationRow)
                {
                    const uint32_t dataIndex =
                        readColumn.data.index_map != nullptr ? readColumn.data.index_map[row] : row;
                    const bool perRow = readColumn.data.tensor_count > 1;
                    const DLTensor& tensor = perRow ? readColumn.data.tensors[dataIndex] : readColumn.data.tensors[0];
                    const uint32_t innerRow = perRow ? 0 : dataIndex;
                    const size_t sourceBytes = denseBytes(tensor, perRow ? 0 : 1);
                    const auto* source = static_cast<const std::byte*>(tensor.data);
                    if (source == nullptr)
                    {
                        return;
                    }
                    source += static_cast<size_t>(innerRow) * sourceBytes;
                    guard.defaultStreamCopiesPending |= isDevice(destination.device);
                    packFlatRow(*destinations[destinationIndex].descriptor, attributeIndex,
                                static_cast<std::byte*>(destination.data) + destinationRow * destinationRowBytes,
                                destination.device, destinationRowBytes, source, tensor.device, sourceBytes);
                };
                std::vector<int> replayRows;
                const bool replay =
                    attributeIndex >= 0 && cache.replayFlatRows(query, request, readColumn.attribute, groupOrdinal,
                                                                group->prims.count, replayRows);
                bool replayFits = replay;
                if (replayFits)
                {
                    for (uint32_t row = 0; row < group->prims.count; ++row)
                    {
                        const bool selected = rowSelected(readColumn.data, row);
                        if (selected != (replayRows[row] >= 0))
                        {
                            replayFits = false;
                            break;
                        }
                    }
                }
                if (replayFits)
                {
                    for (uint32_t row = 0; row < group->prims.count; ++row)
                    {
                        if (replayRows[row] >= 0)
                        {
                            packRow(row, static_cast<size_t>(replayRows[row]));
                        }
                    }
                    continue;
                }
                const std::vector<ovx_primpath_t> handles = groupPathHandles(dictionary, group->prims);
                std::vector<int> recorded(group->prims.count, -1);
                for (uint32_t row = 0; row < group->prims.count; ++row)
                {
                    if (!rowSelected(readColumn.data, row))
                    {
                        continue;
                    }
                    const uint32_t pathIndex =
                        group->prims.index_map != nullptr ? group->prims.index_map[row] : group->prims.offset + row;
                    if (pathIndex >= handles.size())
                    {
                        continue;
                    }
                    const auto rowIndex = rowIndices.find(primPathKey(handles[pathIndex]));
                    if (rowIndex == rowIndices.end())
                    {
                        continue;
                    }
                    recorded[row] = static_cast<int>(rowIndex->second);
                    packRow(row, rowIndex->second);
                }
                cache.keepFlatRows(
                    query, request, readColumn.attribute, groupOrdinal, group->prims.count, std::move(recorded));
            }
            ++groupOrdinal;
        }
        guard.finishDefaultStreamCopies();
    }
}

void readFlatSessionTensor(SessionReadCache& cache,
                           const Descriptor& descriptor,
                           const std::vector<std::string>& rowPaths,
                           DLTensor& destination)
{
    const FlatDestination packed{ &descriptor, &destination };
    readFlatDestinations(cache, descriptor, rowPaths, &packed, 1);
}

std::vector<int32_t> hostIndices(const void* data, DLDevice device, int64_t count)
{
    std::vector<int32_t> host(static_cast<size_t>(std::max<int64_t>(count, 0)));
    if (!host.empty() && data != nullptr)
    {
        copyBytes(host.data(), DLDevice{ kDLCPU, 0 }, data, device, host.size() * sizeof(int32_t));
    }
    return host;
}

void settleDirectGpuColumns(ovphysx_instance_handle_t handle)
{
    // ovphysx_warmup is the one completed simulate+fetch that makes DirectGPU
    // columns readable. It is idempotent. Do not take another step here.
    warmupOnce(handle);
}

bool sessionUsesDirectGpu(ovphysx_instance_handle_t handle)
{
    return directGpuFor(handle);
}

void registerAttachedStage(ovphysx_instance_handle_t handle, ovstage_instance_t* stage, bool directGpu)
{
    releaseDofWriteCache();
    forgetDofBundlePatterns(handle);
    path_dictionary_instance_t* dictionary = stage != nullptr ? ovstage_get_path_dictionary(stage) : nullptr;
    {
        std::lock_guard<std::mutex> lock(g_stageMutex);
        // A handle registered again without a detach drops the strings of the stage it replaces.
        if (const auto previous = g_stages.find(handle); previous != g_stages.end())
        {
            forgetPathStrings(previous->second.dictionary);
        }
        g_stages[handle] = AttachedStage{ stage, dictionary, directGpu, directGpu };
        g_warmed.erase(handle);
        forgetPathStrings(dictionary);
        advanceSceneEpoch();
    }
    if (directGpu)
    {
        // The adapter serializes registration with detach, keeping the native scenes alive for this read.
        try
        {
            const bool sleepBlocked = readAttachmentSleepRestriction(handle);
            std::lock_guard<std::mutex> lock(g_stageMutex);
            if (const auto found = g_stages.find(handle); found != g_stages.end())
            {
                found->second.sleepBlocked = sleepBlocked;
            }
        }
        // Sleep stays blocked, and the attach stays registered, whatever the read throws.
        catch (const std::exception& error)
        {
            ISAACSIM_LOG_WARN(
                sessionLogger(), "Could not determine whether the attachment supports sleeping: {}", error.what());
        }
    }
}

void unregisterAttachedStage(ovphysx_instance_handle_t handle)
{
    releaseDofWriteCache();
    forgetDofBundlePatterns(handle);
    std::lock_guard<std::mutex> lock(g_stageMutex);
    const auto found = g_stages.find(handle);
    if (found != g_stages.end())
    {
        forgetPathStrings(found->second.dictionary);
        g_stages.erase(found);
    }
    g_warmed.erase(handle);
    advanceSceneEpoch();
}

bool isSessionTensor(ovphysx_tensor_type_t type)
{
    return findDescriptor(type) != nullptr;
}

ArticulationIdentity readArticulationIdentity(ovphysx_instance_handle_t handle,
                                              const std::string& pattern,
                                              const std::optional<std::vector<std::string>>& resolvedPaths)
{
    return gatherIdentity(handle, pattern, resolvedPaths);
}

std::vector<std::string> resolveSessionPatterns(ovphysx_instance_handle_t handle,
                                                ovphysx_tensor_type_t type,
                                                const std::vector<std::string>& patterns)
{
    std::vector<std::string> paths;
    std::unordered_set<std::string> seen;
    for (const std::string& pattern : patterns)
    {
        std::vector<std::string> rows;
        try
        {
            discoverSessionTensor(handle, type, pattern, std::nullopt, rows);
        }
        catch (const std::runtime_error&)
        {
            continue;
        }
        for (std::string& path : rows)
        {
            if (seen.insert(path).second)
            {
                paths.push_back(std::move(path));
            }
        }
    }
    return paths;
}

SessionLayout discoverSessionTensor(ovphysx_instance_handle_t handle,
                                    ovphysx_tensor_type_t type,
                                    const std::string& pattern,
                                    const std::optional<std::vector<std::string>>& resolvedPaths,
                                    std::vector<std::string>& rowPaths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.discoverSessionTensor");

    const Descriptor* descriptor = findDescriptor(type);
    if (descriptor == nullptr)
    {
        return {};
    }
    std::vector<Column> probe;
    uint64_t matchedPrims = 0;
    const bool needProbe = rowPaths.empty() && !(resolvedPaths.has_value() && !resolvedPaths->empty());
    const std::vector<std::string> order =
        resolveOrder(handle, *descriptor, pattern, resolvedPaths, rowPaths, needProbe ? &probe : nullptr, &matchedPrims);
    if (order.empty())
    {
        SessionLayout layout;
        layout.uint8 = descriptor->asBytes;
        layout.int32 = descriptor->asIndices;
        // A GPU articulation that the scene has not inserted, before its warmup or
        // never, comes back with empty host columns. The prim count is known; the
        // other extents are not. An empty resolved-path list still has the
        // pattern, so count from that.
        if (matchedPrims == 0)
        {
            return layout;
        }
        layout.present = true;
        layout.deferred = true;
        const int64_t count = static_cast<int64_t>(matchedPrims);
        // The trailing zero makes a GPU output allocation skip this placeholder.
        layout.shape = { count, 0 };
        return layout;
    }
    const bool needsTopology = descriptor->pack == Pack::eJacobian || descriptor->pack == Pack::eMassMatrix ||
                               descriptor->pack == Pack::eGeneralized || descriptor->pack == Pack::eCentroidal;
    const bool needsShapes = descriptor->pack == Pack::eShapeScalar || descriptor->pack == Pack::eShapeVec3;
    if ((needsTopology || needsShapes) && probe.empty())
    {
        QueryGuard guard;
        guard.handle = handle;
        guard.query = openSelection(handle, descriptor->target, order, pattern, nullptr);
        const char* names[] = { OVPHYSX_ATTR_DOF_COUNT, OVPHYSX_ATTR_LINK_COUNT, OVPHYSX_ATTR_IS_FIXED_BASE,
                                OVPHYSX_ATTR_SHAPE_COUNT };
        probe = readColumns(handle, guard.query, names, 4, false);
    }
    const int64_t count = static_cast<int64_t>(order.size());
    const auto uniformSpan = [&](const char* name, int width)
    {
        const Column* column = findColumn(probe, name);
        return column && std::all_of(order.begin(), order.end(),
                                     [&](const std::string& path)
                                     {
                                         const ColumnRow* row = findRow(*column, path);
                                         return row && scalarInt(*row) == width;
                                     });
    };
    if (descriptor->cohort != Cohort::eFlat)
    {
        if (descriptor->cohort == Cohort::eMesh)
        {
            const bool kinematic = std::strcmp(descriptor->attributes[0], OVPHYSX_ATTR_KINEMATIC_TARGET) == 0;
            const char* measure = kinematic ? OVPHYSX_ATTR_POINTS : descriptor->attributes[0];
            const int measureTail = kinematic ? 3 : std::max(descriptor->tail, 1);
            const char* names[] = { measure };
            const std::vector<Column> columns = queryColumns(handle, descriptor->valueTarget, order, {}, names, 1, true);
            const size_t element = sizeof(float) * static_cast<size_t>(measureTail);
            int inner = 0;
            if (const Column* column = findColumn(columns, measure))
            {
                for (const ColumnRow& row : column->rows)
                {
                    if (element > 0)
                    {
                        inner = std::max(inner, static_cast<int>(row.bytes.size() / element));
                    }
                }
            }
            SessionLayout layout = layoutFromShape({ count, inner, descriptor->tail }, false);
            layout.int32 = descriptor->asIndices;
            return layout;
        }
        if (descriptor->span != nullptr && findColumn(probe, descriptor->span) == nullptr)
        {
            const char* names[] = { descriptor->span };
            std::vector<Column> spanColumns = queryColumns(handle, descriptor->target, order, {}, names, 1, false);
            probe.insert(
                probe.end(), std::make_move_iterator(spanColumns.begin()), std::make_move_iterator(spanColumns.end()));
        }
        const int inner = widestScalar(probe, descriptor->span);
        SessionLayout layout = descriptor->tail == 0 ?
                                   layoutFromShape({ count, std::max(inner, 0) }, descriptor->asBytes) :
                                   layoutFromShape({ count, std::max(inner, 0), descriptor->tail }, descriptor->asBytes);
        layout.hasUniformRows = uniformSpan(descriptor->span, inner);
        layout.int32 = descriptor->asIndices;
        return layout;
    }
    if (descriptor->pack == Pack::eFlag)
    {
        return layoutFromShape({ count }, true, true);
    }
    if (descriptor->pack == Pack::eScalar)
    {
        return layoutFromShape({ count }, false, true);
    }
    if (descriptor->pack == Pack::eVec3)
    {
        return layoutFromShape({ count, 3 }, false, true);
    }
    if (descriptor->pack == Pack::eTwist6)
    {
        return layoutFromShape({ count, 6 }, false, true);
    }
    if (descriptor->pack == Pack::ePose7)
    {
        return layoutFromShape({ count, 7 }, false, true);
    }
    if (descriptor->pack == Pack::eMat9 || descriptor->pack == Pack::eWrench9)
    {
        return layoutFromShape({ count, 9 }, false, true);
    }
    if (needsShapes)
    {
        const int shapes = std::max(maxShapeCount(probe), 0);
        if (descriptor->pack == Pack::eShapeVec3)
        {
            return layoutFromShape({ count, shapes, 3 }, false, uniformSpan(OVPHYSX_ATTR_SHAPE_COUNT, shapes));
        }
        return layoutFromShape({ count, shapes }, false, uniformSpan(OVPHYSX_ATTR_SHAPE_COUNT, shapes));
    }
    const Topology topology = readTopology(order, probe);
    if (descriptor->pack == Pack::eJacobian)
    {
        return layoutFromShape({ count, std::max(topology.rows, 0), std::max(topology.columns, 0) }, false);
    }
    if (descriptor->pack == Pack::eMassMatrix)
    {
        const int width = std::max(topology.coordinates, 0);
        return layoutFromShape({ count, width, width }, false);
    }
    if (descriptor->pack == Pack::eGeneralized)
    {
        return layoutFromShape({ count, std::max(topology.coordinates, 0) }, false);
    }
    return layoutFromShape({ count, 6, std::max(topology.centroidalColumns, 1) }, false);
}

SessionTensorDiscovery::SessionTensorDiscovery(ovphysx_instance_handle_t handle,
                                               const std::string& pattern,
                                               const std::optional<std::vector<std::string>>& resolvedPaths,
                                               std::vector<std::string>& rowPaths)
    : m_handle(handle), m_pattern(pattern), m_resolvedPaths(resolvedPaths), m_rowPaths(rowPaths)
{
}

SessionLayout SessionTensorDiscovery::discover(ovphysx_tensor_type_t type)
{
    const Descriptor* descriptor = findDescriptor(type);
    if (descriptor == nullptr)
    {
        return {};
    }
    const uint64_t epoch = sceneEpoch();
    if (m_sceneEpoch != epoch)
    {
        m_deferredCounts.clear();
        m_sceneEpoch = epoch;
    }
    const auto key = std::make_pair(descriptor->target, std::string(orderProbeAttribute(*descriptor)));
    const auto found = m_deferredCounts.find(key);
    if (found != m_deferredCounts.end())
    {
        SessionLayout layout;
        layout.present = true;
        layout.deferred = true;
        layout.uint8 = descriptor->asBytes;
        layout.int32 = descriptor->asIndices;
        layout.shape = { found->second, 0 };
        return layout;
    }
    SessionLayout layout = discoverSessionTensor(m_handle, type, m_pattern, m_resolvedPaths, m_rowPaths);
    if (layout.deferred)
    {
        m_deferredCounts.emplace(key, layout.shape[0]);
    }
    return layout;
}

bool sessionDofAcceptsDevice(ovphysx_tensor_type_t type)
{
    const Descriptor* descriptor = findDescriptor(type);
    return descriptor != nullptr && deviceDofAttribute(*descriptor);
}

bool sessionFlatReadAcceptsDevice(ovphysx_tensor_type_t type)
{
    const Descriptor* descriptor = findDescriptor(type);
    return descriptor != nullptr && descriptor->cohort == Cohort::eFlat && canPackFlatDirectly(*descriptor);
}

uint64_t sessionEpoch()
{
    return g_sessionEpoch.load(std::memory_order_acquire);
}

void advanceSessionEpoch()
{
    g_sessionEpoch.fetch_add(1, std::memory_order_release);
}

uint64_t sceneEpoch()
{
    return g_sceneEpoch.load(std::memory_order_acquire);
}

void advanceSceneEpoch()
{
    g_sceneEpoch.fetch_add(1, std::memory_order_release);
    advanceSessionEpoch();
}

ovphysx_result_t warmupSession(ovphysx_instance_handle_t handle)
{
    const ovphysx_result_t result = ovphysx_warmup(handle);
    advanceSceneEpoch();
    return result;
}

void copySessionBytes(void* destination, DLDevice destinationDevice, const void* source, DLDevice sourceDevice, size_t bytes)
{
    copyBytes(destination, destinationDevice, source, sourceDevice, bytes);
}

void readRigidBodyPoseAndVelocity(SessionReadCache& cache,
                                  const std::vector<std::string>& rowPaths,
                                  DLTensor& pose,
                                  DLTensor& velocity)
{
    const Descriptor* poseDescriptor = findDescriptor(OVPHYSX_TENSOR_RIGID_BODY_POSE_F32);
    const Descriptor* velocityDescriptor = findDescriptor(OVPHYSX_TENSOR_RIGID_BODY_VELOCITY_F32);
    if (poseDescriptor == nullptr || velocityDescriptor == nullptr)
    {
        throw std::runtime_error("ovphysx rigid-body pose and velocity read has no attribute mapping");
    }
    // Warm up before reading, as every other session read does.
    warmupOnce(cache.getHandle());
    const FlatDestination destinations[] = { { poseDescriptor, &pose }, { velocityDescriptor, &velocity } };
    readFlatDestinations(cache, *poseDescriptor, rowPaths, destinations, 2);
}

void readSessionTensor(SessionReadCache& cache, const std::vector<std::string>& rowPaths, DLTensor& destination)
{
    const ovphysx_instance_handle_t handle = cache.getHandle();
    const ovphysx_tensor_type_t type = cache.getType();
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.readSessionTensor");
    const Descriptor* descriptor = findDescriptor(type);
    if (descriptor == nullptr)
    {
        throw std::runtime_error("ovphysx session read has no attribute mapping");
    }
    if (destination.data == nullptr)
    {
        // A (N, 0) element is a real read with nothing to gather. The buffer is empty.
        if (denseBytes(destination, 0) == 0)
        {
            return;
        }
        throw std::runtime_error("ovphysx session read has no destination");
    }
    // The first legacy tensor read warmed the scene. Do it here, on the caller's
    // read, rather than while the view is being built.
    warmupOnce(handle);
    if (descriptor->cohort != Cohort::eFlat)
    {
        std::vector<int64_t> shape;
        if (destination.ndim > 0 && destination.shape != nullptr)
        {
            shape.assign(destination.shape, destination.shape + destination.ndim);
        }
        if (isDevice(destination.device) && deviceDofAttribute(*descriptor) && directGpuFor(handle))
        {
            path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stageFor(handle));
            CohortTopology& topology = cache.getCohortTopology();
            prepareCohortTopology(handle, dictionary, *descriptor, rowPaths, topology);
            readDeviceDofCohort(handle, dictionary, *descriptor, topology, destination);
            return;
        }
        std::vector<std::byte> host(denseBytes(destination, 0));
        readCohort(handle, *descriptor, rowPaths, shape, host, cache.getCohortTopology());
        copyTensor(destination, host);
        return;
    }
    if (canPackFlatDirectly(*descriptor))
    {
        readFlatSessionTensor(cache, *descriptor, rowPaths, destination);
        return;
    }
    std::vector<Column> columns;
    const std::vector<ovphysx_query_handle_t>& queries = cache.getQueries(*descriptor, rowPaths);
    for (ovphysx_query_handle_t query : queries)
    {
        try
        {
            std::vector<Column> part =
                readColumns(handle, query, descriptor->attributes, descriptor->attributeCount, false);
            if (columns.empty())
            {
                columns = std::move(part);
            }
            else
            {
                const size_t count = std::min(columns.size(), part.size());
                for (size_t column = 0; column < count; ++column)
                {
                    columns[column].rows.insert(columns[column].rows.end(),
                                                std::make_move_iterator(part[column].rows.begin()),
                                                std::make_move_iterator(part[column].rows.end()));
                }
            }
        }
        catch (const std::runtime_error&)
        {
            if (queries.size() == 1)
            {
                throw;
            }
        }
    }
    std::vector<int64_t> shape;
    if (destination.ndim > 0 && destination.shape != nullptr)
    {
        shape.assign(destination.shape, destination.shape + destination.ndim);
    }
    std::vector<std::byte> host(denseBytes(destination, 0));
    placePacked(*descriptor, rowPaths, columns, shape, host);
    copyTensor(destination, host);
}

void writeSessionTensor(ovphysx_instance_handle_t handle,
                        ovphysx_tensor_type_t type,
                        const std::vector<std::string>& rowPaths,
                        const DLTensor& source,
                        const int32_t* indices,
                        int64_t indexCount)
{
    const Descriptor* descriptor = findDescriptor(type);
    if (descriptor == nullptr)
    {
        throw std::runtime_error("ovphysx session write has no attribute mapping");
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "physx.writeSessionTensor");
    warmupOnce(handle);
    advanceSessionEpoch();
    if (descriptor->cohort != Cohort::eFlat)
    {
        writeCohort(handle, *descriptor, rowPaths, source, indices, indexCount);
        return;
    }
    if (type == OVPHYSX_TENSOR_ARTICULATION_SHAPE_FRICTION_AND_RESTITUTION_F32 ||
        type == OVPHYSX_TENSOR_ARTICULATION_CONTACT_OFFSET_F32 || type == OVPHYSX_TENSOR_ARTICULATION_REST_OFFSET_F32)
    {
        writeArticulationShapes(handle, *descriptor, rowPaths, source, indices, indexCount);
        return;
    }
    const std::vector<std::string> paths = selectedPaths(rowPaths, indices, indexCount);
    if (type == OVPHYSX_TENSOR_RIGID_BODY_DISABLE_SIMULATION_BOOL &&
        containsTarget(handle, OVPHYSX_QUERY_TARGET_ARTICULATION_LINK, paths))
    {
        throw std::runtime_error(
            "disable-simulations cannot include an articulation link; a link stays with its articulation");
    }
    const std::vector<std::string> writePaths = applyRootLinkWrites(handle, *descriptor, rowPaths, paths, source);
    const std::vector<std::byte> sourceHost = hostTensor(source);
    const size_t rowBytes = sourceRowBytes(source);
    std::unordered_map<std::string, size_t> indexOf;
    for (size_t index = 0; index < rowPaths.size(); ++index)
    {
        indexOf.emplace(rowPaths[index], index);
    }
    const int componentCount = descriptor->pack == Pack::eShapeVec3 ? descriptor->attributeCount : 1;
    size_t componentFloats = 0;
    if (descriptor->pack == Pack::ePose7)
    {
        componentFloats = 3;
    }
    else if (descriptor->pack == Pack::eTwist6)
    {
        componentFloats = 3;
    }
    else if (descriptor->pack == Pack::eShapeVec3 && rowBytes >= sizeof(float) * 3)
    {
        componentFloats = rowBytes / (sizeof(float) * static_cast<size_t>(componentCount));
    }
    const int targets = selectionTargetCount(descriptor->target);
    for (int index = 0; index < targets; ++index)
    {
        if (index == 1 && !linkWriteAllowed(*descriptor))
        {
            continue;
        }
        commitWrite(
            handle, selectionTargetAt(descriptor->target, index), writePaths, descriptor->attributes,
            descriptor->attributeCount,
            [&](const ovstage_map_group_t& group, size_t attributeIndex)
            {
                if (descriptor->pack == Pack::eFlag)
                {
                    writeFlagRows(group, ovstage_get_path_dictionary(stageFor(handle)), indexOf, sourceHost, rowBytes);
                    return;
                }
                int component = static_cast<int>(attributeIndex);
                size_t floats = componentFloats;
                if (descriptor->pack == Pack::ePose7 && attributeIndex == 1)
                {
                    // Offset is one component of 3 floats; the group row itself is the 4-wide quaternion.
                    writeAttributeRows(
                        group, ovstage_get_path_dictionary(stageFor(handle)), indexOf, sourceHost, rowBytes, 1, 1, 3);
                    return;
                }
                if (descriptor->pack == Pack::eTwist6 && attributeIndex == 1)
                {
                    writeAttributeRows(
                        group, ovstage_get_path_dictionary(stageFor(handle)), indexOf, sourceHost, rowBytes, 1, 1, 3);
                    return;
                }
                if (descriptor->pack != Pack::eShapeVec3)
                {
                    component = 0;
                    floats = rowBytes / sizeof(float);
                }
                writeAttributeRows(group, ovstage_get_path_dictionary(stageFor(handle)), indexOf, sourceHost, rowBytes,
                                   component, componentCount, floats);
            });
    }
}

void writeWake(ovphysx_instance_handle_t handle,
               const std::vector<std::string>& rowPaths,
               const int32_t* indices,
               int64_t indexCount,
               bool wake)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.physx");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "physx.writeWake");
    if (sleepBlockedFor(handle))
    {
        if (!wake)
        {
            throw std::runtime_error("put-to-sleep: DirectGPU disables sleeping");
        }
        return;
    }
    warmupOnce(handle);
    advanceSessionEpoch();
    std::vector<std::string> paths = selectedPaths(rowPaths, indices, indexCount);
    if (containsTarget(handle, OVPHYSX_QUERY_TARGET_ARTICULATION_LINK, paths))
    {
        const char* massName[] = { OVPHYSX_ATTR_MASS };
        const std::vector<Column> linkRows =
            queryColumns(handle, OVPHYSX_QUERY_TARGET_ARTICULATION_LINK, paths, {}, massName, 1, false);
        std::unordered_set<std::string> links;
        if (const Column* mass = findColumn(linkRows, OVPHYSX_ATTR_MASS))
        {
            for (const ColumnRow& row : mass->rows)
            {
                links.insert(row.path);
            }
        }
        std::vector<std::string> rigid;
        for (const std::string& path : paths)
        {
            if (links.find(path) == links.end())
            {
                rigid.push_back(path);
            }
        }
        paths = std::move(rigid);
    }
    const char* names[] = { OVPHYSX_ATTR_WAKE };
    const uint8_t value = wake ? 1 : 0;
    commitWrite(handle, OVPHYSX_QUERY_TARGET_RIGID_BODY, paths, names, 1,
                [&](const ovstage_map_group_t& group, size_t)
                {
                    if (group.data.tensors == nullptr)
                    {
                        return;
                    }
                    const uint32_t rows = group.data.tensor_count > 1 ? group.data.tensor_count : group.prims.count;
                    for (uint32_t row = 0; row < rows; ++row)
                    {
                        const bool perRow = group.data.tensor_count > 1;
                        const uint32_t dataIndex = group.data.index_map != nullptr ? group.data.index_map[row] : row;
                        DLTensor& tensor =
                            const_cast<DLTensor&>(perRow ? group.data.tensors[dataIndex] : group.data.tensors[0]);
                        const uint32_t inner = perRow ? 0 : dataIndex;
                        if (tensor.data == nullptr)
                        {
                            continue;
                        }
                        auto* destination = static_cast<std::byte*>(tensor.data) + inner;
                        copyBytes(destination, tensor.device, &value, DLDevice{ kDLCPU, 0 }, 1);
                    }
                });
}

ContactDiscovery discoverContacts(ovphysx_instance_handle_t handle, const ContactSelection& selection)
{
    ContactDiscovery discovery;
    if (selection.sensorPatterns.empty())
    {
        return discovery;
    }
    // A cold contact read can omit every group until the scene has been warmed.
    // Warm only when that happens, so a view built before the first step still
    // learns its sensor paths without warming scenes that already have them.
    for (int attempt = 0; attempt < 2 && discovery.sensorPaths.empty(); ++attempt)
    {
        if (attempt == 1)
        {
            warmupOnce(handle);
        }
        QueryGuard guard;
        guard.handle = handle;
        ovstage_query_result_t summary{};
        try
        {
            guard.query = openContacts(handle, selection, &summary);
        }
        catch (const std::runtime_error&)
        {
            return discovery;
        }
        const char* names[] = { OVPHYSX_ATTR_NET_NORMAL_CONTACT_FORCE, OVPHYSX_ATTR_FILTERED_CONTACT_COUNT };
        const std::vector<Column> columns =
            readColumns(handle, guard.query, names, selection.filtersPerSensor > 0 ? 2 : 1, true);
        discovery.sensorPaths = orderedPaths(columns);
        discovery.sensorCount = discovery.sensorPaths.empty() ? static_cast<int32_t>(summary.total_prim_count) :
                                                                static_cast<int32_t>(discovery.sensorPaths.size());
        discovery.filterCount = static_cast<int32_t>(selection.filtersPerSensor);
        const Column* counts = findColumn(columns, OVPHYSX_ATTR_FILTERED_CONTACT_COUNT);
        if (counts != nullptr && !counts->rows.empty() && counts->rows.front().bytes.size() >= sizeof(int32_t))
        {
            discovery.filterCount = std::max(
                discovery.filterCount, static_cast<int32_t>(counts->rows.front().bytes.size() / sizeof(int32_t)));
        }
    }
    discovery.present = discovery.sensorCount > 0;
    return discovery;
}

void readContactForces(ovphysx_instance_handle_t handle,
                       const ContactSelection& selection,
                       const std::vector<std::string>& sensorPaths,
                       bool normalMatrix,
                       DLTensor& destination)
{
    warmupOnce(handle);
    QueryGuard guard;
    guard.handle = handle;
    guard.query = openContacts(handle, selection, nullptr);
    const char* name = normalMatrix ? OVPHYSX_ATTR_NORMAL_CONTACT_FORCE_MATRIX : OVPHYSX_ATTR_NET_NORMAL_CONTACT_FORCE;
    const std::vector<Column> columns = readColumns(handle, guard.query, &name, 1, false);
    std::vector<int64_t> shape;
    if (destination.ndim > 0 && destination.shape != nullptr)
    {
        shape.assign(destination.shape, destination.shape + destination.ndim);
    }
    Descriptor descriptor{};
    descriptor.pack = normalMatrix ? Pack::eShapeVec3 : Pack::eVec3;
    descriptor.attributes[0] = name;
    descriptor.attributeCount = 1;
    if (normalMatrix)
    {
        // The matrix column is F*3 lanes, one row. Publish it as [S, F, 3]
        // by splitting the lanes into the trailing component.
        descriptor.pack = Pack::eVec3;
    }
    std::vector<std::byte> host(denseBytes(destination, 0));
    if (!normalMatrix)
    {
        placePacked(descriptor, sensorPaths, columns, shape, host);
    }
    else
    {
        const size_t rowBytes = shape.size() <= 1 ? 0 : rowFloats(shape) * sizeof(float);
        const Column* column = findColumn(columns, name);
        for (size_t index = 0; index < sensorPaths.size(); ++index)
        {
            const ColumnRow* row = column != nullptr ? findRow(*column, sensorPaths[index]) : nullptr;
            if (row == nullptr)
            {
                continue;
            }
            placeFloats(host.data() + index * rowBytes, rowBytes, row->bytes.data(), row->bytes.size());
        }
    }
    copyTensor(destination, host);
}

void readFilteredContacts(ovphysx_instance_handle_t handle,
                          const ContactSelection& selection,
                          const std::vector<std::string>& sensorPaths,
                          bool friction,
                          DLTensor* force,
                          DLTensor* point,
                          DLTensor* normal,
                          DLTensor* separation,
                          DLTensor* counts,
                          DLTensor* starts)
{
    warmupOnce(handle);
    QueryGuard guard;
    guard.handle = handle;
    guard.query = openContacts(handle, selection, nullptr);
    const char* forceName = friction ? OVPHYSX_ATTR_FILTERED_FRICTION_FORCE : OVPHYSX_ATTR_FILTERED_CONTACT_FORCE;
    const char* pointName = friction ? OVPHYSX_ATTR_FILTERED_FRICTION_POINT : OVPHYSX_ATTR_FILTERED_CONTACT_POINT;
    const char* countName = friction ? OVPHYSX_ATTR_FILTERED_FRICTION_COUNT : OVPHYSX_ATTR_FILTERED_CONTACT_COUNT;
    // Friction has no normal or separation columns.
    std::vector<const char*> names{ forceName, pointName, countName };
    if (!friction)
    {
        names.push_back(OVPHYSX_ATTR_FILTERED_CONTACT_NORMAL);
        names.push_back(OVPHYSX_ATTR_FILTERED_CONTACT_SEPARATION);
    }
    const std::vector<Column> columns =
        readColumns(handle, guard.query, names.data(), static_cast<int>(names.size()), true);
    const int filters = std::max(static_cast<int>(selection.filtersPerSensor), 1);
    const int capacity = tensorLeading(force);
    FlatContacts packedForces = packArrays(sensorPaths, findColumn(columns, forceName), findColumn(columns, countName),
                                           nullptr, filters, friction ? 3 : 1, capacity);
    FlatContacts packedPoints = packArrays(sensorPaths, findColumn(columns, pointName), findColumn(columns, countName),
                                           nullptr, filters, 3, tensorLeading(point));
    publishFloatTensor(force, packedForces.values);
    publishFloatTensor(point, packedPoints.values);
    publishIntTensor(counts, packedForces.counts);
    publishIntTensor(starts, packedForces.starts);
    if (!friction)
    {
        FlatContacts packedNormals =
            packArrays(sensorPaths, findColumn(columns, OVPHYSX_ATTR_FILTERED_CONTACT_NORMAL),
                       findColumn(columns, countName), nullptr, filters, 3, tensorLeading(normal));
        FlatContacts packedSeparations =
            packArrays(sensorPaths, findColumn(columns, OVPHYSX_ATTR_FILTERED_CONTACT_SEPARATION),
                       findColumn(columns, countName), nullptr, filters, 1, tensorLeading(separation));
        publishFloatTensor(normal, packedNormals.values);
        publishFloatTensor(separation, packedSeparations.values);
    }
    if (packedForces.required > capacity)
    {
        throw std::runtime_error("contact data exceeds the view capacity");
    }
}

namespace
{

// The raw contacts of the selection, packed into the flat per-contact buffers of the view. The four float tensors are
// published here; the per-sensor layout and the actor identifiers are left to the caller, which publishes them in the
// layout it was asked for.
struct PackedRawContacts
{
    FlatContacts packed;
    int capacity{ 0 };
};

PackedRawContacts packRawContacts(ovphysx_instance_handle_t handle,
                                  const ContactSelection& selection,
                                  const std::vector<std::string>& sensorPaths,
                                  DLTensor& force,
                                  DLTensor& point,
                                  DLTensor& normal,
                                  DLTensor& separation)
{
    warmupOnce(handle);
    QueryGuard guard;
    guard.handle = handle;
    guard.query = openContacts(handle, selection, nullptr);
    const char* names[] = { OVPHYSX_ATTR_RAW_CONTACT_FORCE, OVPHYSX_ATTR_RAW_CONTACT_POINT,
                            OVPHYSX_ATTR_RAW_CONTACT_NORMAL, OVPHYSX_ATTR_RAW_CONTACT_SEPARATION,
                            OVPHYSX_ATTR_RAW_CONTACT_OTHER_BODY };
    const std::vector<Column> columns = readColumns(handle, guard.query, names, 5, true);
    PackedRawContacts result;
    result.capacity = tensorLeading(&force);
    // Raw contacts have no filter columns. Synthesize a count of the array length
    // so the flat layout matches the binding's per-sensor prefix.
    Column synthesized;
    synthesized.name = "raw-count";
    const Column* forceColumn = findColumn(columns, OVPHYSX_ATTR_RAW_CONTACT_FORCE);
    if (forceColumn != nullptr)
    {
        for (const ColumnRow& row : forceColumn->rows)
        {
            const int count = static_cast<int>(row.bytes.size() / sizeof(float));
            ColumnRow countRow;
            countRow.path = row.path;
            countRow.bytes.resize(sizeof(int32_t));
            std::memcpy(countRow.bytes.data(), &count, sizeof(int32_t));
            synthesized.rows.push_back(std::move(countRow));
        }
    }
    result.packed = packArrays(sensorPaths, forceColumn, &synthesized,
                               findColumn(columns, OVPHYSX_ATTR_RAW_CONTACT_OTHER_BODY), 1, 1, result.capacity);
    FlatContacts points = packArrays(sensorPaths, findColumn(columns, OVPHYSX_ATTR_RAW_CONTACT_POINT), &synthesized,
                                     nullptr, 1, 3, tensorLeading(&point));
    FlatContacts normals = packArrays(sensorPaths, findColumn(columns, OVPHYSX_ATTR_RAW_CONTACT_NORMAL), &synthesized,
                                      nullptr, 1, 3, tensorLeading(&normal));
    FlatContacts separations = packArrays(sensorPaths, findColumn(columns, OVPHYSX_ATTR_RAW_CONTACT_SEPARATION),
                                          &synthesized, nullptr, 1, 1, tensorLeading(&separation));
    // ovphysx reports a signed force and one normal for both bodies of a contact: the sign says which side the body
    // is, including -0. Report an unsigned force and a normal along the force on the body, as the other engines do.
    std::vector<float>& forces = result.packed.values;
    for (size_t record = 0; record < forces.size() && 3 * record + 2 < normals.values.size(); ++record)
    {
        if (std::signbit(forces[record]))
        {
            forces[record] = -forces[record];
            for (size_t axis = 0; axis < 3; ++axis)
            {
                normals.values[3 * record + axis] = -normals.values[3 * record + axis];
            }
        }
    }
    publishFloatTensor(&force, result.packed.values);
    publishFloatTensor(&point, points.values);
    publishFloatTensor(&normal, normals.values);
    publishFloatTensor(&separation, separations.values);
    return result;
}

} // namespace

void readRawContactsSeparately(ovphysx_instance_handle_t handle,
                               const ContactSelection& selection,
                               const std::vector<std::string>& sensorPaths,
                               DLTensor& force,
                               DLTensor& point,
                               DLTensor& normal,
                               DLTensor& separation,
                               DLTensor& counts,
                               DLTensor& starts,
                               DLTensor& actors)
{
    const PackedRawContacts result = packRawContacts(handle, selection, sensorPaths, force, point, normal, separation);
    const FlatContacts& packed = result.packed;
    publishIntTensor(&counts, packed.counts);
    publishIntTensor(&starts, packed.starts);
    if (actors.data != nullptr)
    {
        std::vector<int64_t> identifiers(static_cast<size_t>(result.capacity), 0);
        for (int contact = 0; contact < result.capacity && contact < static_cast<int>(packed.actors.size()); ++contact)
        {
            identifiers[static_cast<size_t>(contact)] = packed.actors[static_cast<size_t>(contact)];
        }
        copyBytes(actors.data, actors.device, identifiers.data(), DLDevice{ kDLCPU, 0 },
                  std::min(denseBytes(actors, 0), identifiers.size() * sizeof(int64_t)));
    }
}

std::optional<int32_t> discoverSdfShapeCount(ovphysx_instance_handle_t handle, const std::string& pattern)
{
    // Evaluation is a DirectGPU call. A CPU or readback scene keeps the view unsupported.
    // directGpuFor follows the suppress-readback setting latched at attach, not only
    // the adapter configuration flag.
    if (!directGpuFor(handle))
    {
        return std::nullopt;
    }
    try
    {
        ovstage_query_result_t summary{};
        QueryGuard guard;
        guard.handle = handle;
        guard.query = openSelection(handle, OVPHYSX_QUERY_TARGET_SDF_SHAPE, {}, pattern, &summary);
        return static_cast<int32_t>(summary.total_prim_count);
    }
    catch (const std::runtime_error&)
    {
        return std::nullopt;
    }
}

void evaluateSdf(ovphysx_instance_handle_t handle, const std::string& pattern, const DLTensor& points, DLTensor& out)
{
    warmupOnce(handle);
    QueryGuard guard;
    guard.handle = handle;
    guard.query = openSelection(handle, OVPHYSX_QUERY_TARGET_SDF_SHAPE, {}, pattern, nullptr);
    ovstage_cuda_sync_t pointsReady{};
    pointsReady.stream = 1;
    check(handle, ovphysx_evaluate_sdf_shapes(handle, guard.query, &points, &out, pointsReady),
          "ovphysx_evaluate_sdf_shapes");
}

} // namespace details
} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
