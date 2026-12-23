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

#include "OvPhysxEntityViews.hpp"

#include "OvPhysxSession.hpp"
#include "OvPhysxTensorHelpers.hpp"

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/ManagedAccess.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/logging/details/LogMacros.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/registration/Metadata.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/TensorTypes.hpp>
#include <isaacsim/physics_engines/physx/Backend.hpp>
#include <ovphysx/ovphysx_export.h>
#include <ovphysx/ovphysx_legacy.h>
#include <ovphysx/ovphysx_legacy_types.h>
#include <ovphysx/ovphysx_types.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <iterator>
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

// Tensor views read and write through the session API. Contact and SDF views still
// use legacy bindings, whose successors need a separate API change. Limit legacy
// diagnostics to this implementation, leaving other SDK uses checked.
// TODO: Migrate contact and SDF views to their SDK successors, then remove this scope.
OVPHYSX_DEPRECATED_CALL_BEGIN

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{

using namespace isaacsim::physics::manager;
using namespace isaacsim::physics::registration;

// ----------------------------------------------------------------------------
// OvPhysxEntityViewBase
// ----------------------------------------------------------------------------

namespace
{

const isaacsim::common::logging::Logger g_kLogger("isaacsim.physics_engines.physx");
constexpr int g_kInvalidReadByte = 0xFF;

struct PairedVelocity
{
    uint64_t epoch{ 0 };
    array::Array value;
};

std::mutex g_pairedVelocityMutex;
std::unordered_map<const OvPhysxEntityViewBase*, PairedVelocity> g_pairedVelocity;

bool reusableVelocity(const array::Array& value, const array::Device& device, int64_t rows)
{
    return value.device() == device && value.dtype() == array::Dtype::Float32() && value.ndim() == 2 &&
           value.shape()[0] == rows && value.shape()[1] == 6;
}

std::optional<array::Array> takeReusableVelocity(const OvPhysxEntityViewBase* view,
                                                 const array::Device& device,
                                                 int64_t rows)
{
    std::lock_guard<std::mutex> lock(g_pairedVelocityMutex);
    const auto found = g_pairedVelocity.find(view);
    if (found == g_pairedVelocity.end() || !reusableVelocity(found->second.value, device, rows))
    {
        return std::nullopt;
    }
    array::Array value = std::move(found->second.value);
    g_pairedVelocity.erase(found);
    return value;
}

void storePairedVelocity(const OvPhysxEntityViewBase* view, array::Array value)
{
    std::lock_guard<std::mutex> lock(g_pairedVelocityMutex);
    g_pairedVelocity.insert_or_assign(view, PairedVelocity{ details::sessionEpoch(), std::move(value) });
}

bool takePairedVelocity(const OvPhysxEntityViewBase* view, DLTensor& destination)
{
    std::lock_guard<std::mutex> lock(g_pairedVelocityMutex);
    const auto found = g_pairedVelocity.find(view);
    if (found == g_pairedVelocity.end() || found->second.epoch == 0 || found->second.epoch != details::sessionEpoch())
    {
        return false;
    }
    // The velocity read resolves its extent separately from the pose read, so
    // reuse the snapshot only when it fills the destination exactly.
    int64_t destinationElements = 1;
    for (int32_t dimension = 0; dimension < destination.ndim; ++dimension)
    {
        destinationElements *= destination.shape[dimension];
    }
    const bool float32 = destination.dtype.code == static_cast<uint8_t>(kDLFloat) && destination.dtype.bits == 32;
    if (!float32 || destinationElements != static_cast<int64_t>(found->second.value.size()))
    {
        return false;
    }
    array::ArrayReadAccess access = array::acquireRead(found->second.value);
    const DLTensor source = convertToDLTensor(found->second.value, access);
    const size_t bytes = static_cast<size_t>(found->second.value.size()) * sizeof(float);
    details::copySessionBytes(destination.data, destination.device, source.data, source.device, bytes);
    found->second.epoch = 0;
    return true;
}

void releasePairedVelocity(const OvPhysxEntityViewBase* view)
{
    std::lock_guard<std::mutex> lock(g_pairedVelocityMutex);
    g_pairedVelocity.erase(view);
}

} // namespace

OvPhysxEntityViewBase::OvPhysxEntityViewBase(ovphysx_instance_handle_t handle, const std::vector<std::string>& paths)
    : EntityView(paths), m_handle(handle)
{
}

OvPhysxEntityViewBase::~OvPhysxEntityViewBase()
{
    releasePairedVelocity(this);
}

namespace
{

// Acquires write access to a view-lifetime staging buffer, replacing it when the previous contents
// are still retained by an external consumer. A published Array keeps scoped read access for as long
// as its holder lives -- a warp array derived from an exported DLPack tensor holds one until Python
// drops it -- and only the calling thread can drop that reference, so waiting here could never
// succeed. Re-staging also keeps the values that consumer already received valid, instead of
// overwriting the buffer out from under it.
array::ArrayWriteAccess acquireStagingWrite(array::Array& staging)
{
    if (std::optional<array::ArrayWriteAccess> access = array::tryAcquireWrite(staging))
    {
        return std::move(*access);
    }
    // Read the layout out before the assignment, so nothing depends on references into the buffer
    // being replaced. The replacement matches how the original was allocated, zero-filled included.
    const array::Shape shape = staging.shape();
    const array::Dtype dtype = staging.dtype();
    const array::Device device = staging.device();
    staging = array::zeros(shape, dtype, device);
    // A buffer allocated right here cannot be contended, so this cannot block.
    return array::acquireWrite(staging);
}

// Keeps one result buffer per device read alive across reads, so a read without caller buffers on a CUDA
// simulation allocates (and zero-fills) it once instead of on every call. The buffer is replaced when its
// layout no longer matches or an external consumer still retains the previous contents, because waiting for
// that consumer could never succeed on the calling thread.
array::Array& reusableDeviceBuffer(std::optional<array::Array>& slot,
                                   const array::Shape& shape,
                                   array::Dtype dtype,
                                   const array::Device& device)
{
    const bool matches = slot.has_value() && slot->shape().shape() == shape.shape() && slot->dtype() == dtype &&
                         slot->device() == device;
    // The probe access is released as soon as it goes out of scope.
    if (!matches || !array::tryAcquireWrite(*slot))
    {
        slot = array::zeros(shape, dtype, device);
    }
    return *slot;
}

bool isWriteOnlyType(ovphysx_tensor_type_t tensorType)
{
    switch (tensorType)
    {
    case OVPHYSX_TENSOR_RIGID_BODY_FORCE_F32:
    case OVPHYSX_TENSOR_RIGID_BODY_WRENCH_F32:
    case OVPHYSX_TENSOR_ARTICULATION_LINK_WRENCH_F32:
        return true;
    default:
        return false;
    }
}

// Which uint8 bindings are flags. Their documented contract is "nonzero disables",
// so the byte for true is not promised to be 1 and gets normalized on read. A uint8
// binding that is enumerated rather than boolean keeps its value.
bool isFlagType(ovphysx_tensor_type_t tensorType)
{
    switch (tensorType)
    {
    case OVPHYSX_TENSOR_RIGID_BODY_DISABLE_SIMULATION_BOOL:
    case OVPHYSX_TENSOR_RIGID_BODY_DISABLE_GRAVITY_BOOL:
    case OVPHYSX_TENSOR_ARTICULATION_BODY_DISABLE_GRAVITY_BOOL:
        return true;
    default:
        return false;
    }
}

bool isReadOnlyType(ovphysx_tensor_type_t tensorType)
{
    switch (tensorType)
    {
    case OVPHYSX_TENSOR_RIGID_BODY_ACCELERATION_F32:
    case OVPHYSX_TENSOR_RIGID_BODY_INV_MASS_F32:
    case OVPHYSX_TENSOR_RIGID_BODY_INV_INERTIA_F32:
    case OVPHYSX_TENSOR_ARTICULATION_LINK_POSE_F32:
    case OVPHYSX_TENSOR_ARTICULATION_LINK_VELOCITY_F32:
    case OVPHYSX_TENSOR_ARTICULATION_LINK_ACCELERATION_F32:
    case OVPHYSX_TENSOR_ARTICULATION_BODY_INV_MASS_F32:
    case OVPHYSX_TENSOR_ARTICULATION_BODY_INV_INERTIA_F32:
    case OVPHYSX_TENSOR_ARTICULATION_JACOBIAN_F32:
    case OVPHYSX_TENSOR_ARTICULATION_MASS_MATRIX_F32:
    case OVPHYSX_TENSOR_ARTICULATION_CORIOLIS_AND_CENTRIFUGAL_FORCE_F32:
    case OVPHYSX_TENSOR_ARTICULATION_GRAVITY_FORCE_F32:
    case OVPHYSX_TENSOR_ARTICULATION_DOF_DRIVE_TYPE_U8:
    case OVPHYSX_TENSOR_ARTICULATION_DOF_PROJECTED_JOINT_FORCE_F32:
    case OVPHYSX_TENSOR_ARTICULATION_LINK_INCOMING_JOINT_FORCE_F32:
    case OVPHYSX_TENSOR_ARTICULATION_MASS_CENTER_WORLD_F32:
    case OVPHYSX_TENSOR_ARTICULATION_MASS_CENTER_LOCAL_F32:
    case OVPHYSX_TENSOR_ARTICULATION_CENTROIDAL_MOMENTUM_F32:
    // Volume deformable body -- topology and rest state are read-only.
    case OVPHYSX_TENSOR_DEFORMABLE_REST_NODAL_POSITION_F32:
    case OVPHYSX_TENSOR_DEFORMABLE_SIM_ELEMENT_INDICES_S32:
    case OVPHYSX_TENSOR_DEFORMABLE_COLLISION_ELEMENT_INDICES_S32:
    // Surface deformable body -- topology and rest state are read-only.
    case OVPHYSX_TENSOR_SURFACE_DEFORMABLE_REST_POSITION_F32:
    case OVPHYSX_TENSOR_SURFACE_DEFORMABLE_SIM_ELEMENT_INDICES_S32:
        return true;
    default:
        return false;
    }
}

} // namespace

class ScopedContactBinding
{
public:
    ScopedContactBinding(ovphysx_instance_handle_t handle, ovphysx_contact_binding_handle_t binding)
        : m_handle(handle), m_binding(binding)
    {
    }
    ~ScopedContactBinding()
    {
        if (m_binding)
        {
            ovphysx_destroy_contact_binding(m_handle, m_binding);
        }
    }
    ScopedContactBinding(const ScopedContactBinding&) = delete;
    ScopedContactBinding& operator=(const ScopedContactBinding&) = delete;

    ovphysx_contact_binding_handle_t release() noexcept
    {
        const ovphysx_contact_binding_handle_t binding = m_binding;
        m_binding = 0;
        return binding;
    }

private:
    ovphysx_instance_handle_t m_handle;
    ovphysx_contact_binding_handle_t m_binding;
};

class ScopedSdfView
{
public:
    ScopedSdfView(ovphysx_instance_handle_t handle, ovphysx_sdf_view_handle_t view) : m_handle(handle), m_view(view)
    {
    }
    ~ScopedSdfView()
    {
        if (m_view)
        {
            ovphysx_destroy_sdf_view(m_handle, m_view);
        }
    }
    ScopedSdfView(const ScopedSdfView&) = delete;
    ScopedSdfView& operator=(const ScopedSdfView&) = delete;

    ovphysx_sdf_view_handle_t release() noexcept
    {
        const ovphysx_sdf_view_handle_t view = m_view;
        m_view = 0;
        return view;
    }

private:
    ovphysx_instance_handle_t m_handle;
    ovphysx_sdf_view_handle_t m_view;
};

std::vector<std::string> OvPhysxEntityViewBase::getResolvedPrimPaths() const
{
    return m_sessionRowPaths;
}

array::Device resolveOvPhysxDevice(const isaacsim::physics::manager::EntityView& view)
{
    // A device assigned to this view wins; `EntityView` holds the CPU until someone assigns one, which is
    // also the value for host memory, so an unassigned view simply follows the backend declaration.
    const array::Device assigned = view.isaacsim::physics::manager::EntityView::getDevice();
    if (assigned.isCuda())
    {
        return assigned;
    }
    // The backend still reports a bare ordinal; `-1` there means host memory.
    const int backendOrdinal = getTensorDeviceOrdinal();
    return backendOrdinal >= 0 ? array::Device::Cuda(backendOrdinal) : array::Device::Cpu();
}

array::Device OvPhysxEntityViewBase::getDevice() const noexcept
{
    return resolveOvPhysxDevice(*this);
}

void OvPhysxEntityViewBase::_initializeBindings(
    const std::vector<std::pair<std::string, ovphysx_tensor_type_t>>& implementationMap,
    const std::string& pattern,
    const std::optional<std::vector<std::string>>& resolvedPaths)
{
    // DirectGPU columns are readable only after one warmup. Warm up while the view is built, before anyone else can
    // use it, so its layout is complete from the start and never changes afterwards.
    if (details::sessionUsesDirectGpu(m_handle))
    {
        details::settleDirectGpuColumns(m_handle);
    }
    bool deferred = false;
    details::SessionTensorDiscovery discovery(m_handle, pattern, resolvedPaths, m_sessionRowPaths);
    for (const auto& implementation : implementationMap)
    {
        const std::string& implementationName = implementation.first;
        const ovphysx_tensor_type_t tensorType = implementation.second;
        // Every tensor goes through the session API, so a type without an
        // attribute mapping is a programming error rather than an unsupported entity.
        if (!details::isSessionTensor(tensorType))
        {
            throw std::logic_error(implementationName + ": no ovphysx session mapping for this tensor type");
        }
        details::SessionLayout sessionLayout;
        try
        {
            sessionLayout = discovery.discover(tensorType);
        }
        catch (const std::runtime_error&)
        {
            continue; // query unavailable for this pattern -- skip
        }
        if (!sessionLayout.present)
        {
            continue;
        }
        // A binding whose prims the warmup did not insert knows only its row count. Internally its placeholder
        // extents are zero, so a GPU output allocation skips it; its specifications publish them as -1, unresolved.
        std::vector<int64_t> publishedShape = sessionLayout.shape;
        if (sessionLayout.deferred)
        {
            std::fill(std::next(publishedShape.begin()), publishedShape.end(), int64_t{ -1 });
            deferred = true;
        }
        if (getEntityCount() == 0 && !sessionLayout.shape.empty())
        {
            setEntityCount(sessionLayout.shape[0]);
        }

        // Expose the per-entity dimension count as metadata for the impls whose
        // count has no other metadata source, so consumers read it through the
        // uniform string-keyed API (num-shapes / num-fixed-tendons /
        // num-spatial-tendons, like num-dofs / num-links).
        const char* dimensionMetadataKey = nullptr;
        if (implementationName == "material-properties")
        {
            dimensionMetadataKey = "num-shapes";
        }
        else if (implementationName == "fixed-tendon-stiffnesses")
        {
            dimensionMetadataKey = "num-fixed-tendons";
        }
        else if (implementationName == "spatial-tendon-stiffnesses")
        {
            dimensionMetadataKey = "num-spatial-tendons";
        }
        if (dimensionMetadataKey)
        {
            const int64_t dimensionCount = sessionLayout.shape.size() >= 2 ? sessionLayout.shape[1] : 0;
            registerMetadata(dimensionMetadataKey, [dimensionCount]() -> Metadata { return dimensionCount; });
        }

        const bool writeOnly = isWriteOnlyType(tensorType);
        const bool readOnly = isReadOnlyType(tensorType);

        if (!writeOnly) // register Get implementation for non-write-only tensors
        {
            TensorSpecification getSpecification;
            getSpecification.supports = true;
            getSpecification.dtype = sessionLayout.int32 ?
                                         array::Dtype::Int32() :
                                         (sessionLayout.uint8 ? array::Dtype::UInt8() : array::Dtype::Float32());
            getSpecification.shapeHint = publishedShape;
            getSpecification.hasUniformRows = sessionLayout.hasUniformRows;
            const bool deviceDof = details::sessionDofAcceptsDevice(tensorType);
            const bool deviceState = details::sessionUsesDirectGpu(m_handle) &&
                                     (deviceDof || tensorType == OVPHYSX_TENSOR_ARTICULATION_ROOT_POSE_F32 ||
                                      tensorType == OVPHYSX_TENSOR_ARTICULATION_ROOT_VELOCITY_F32);
            // Only supported flat columns and live DirectGPU DOFs can bypass host staging.
            getSpecification.requiresHostData =
                sessionLayout.uint8 || (!deviceState && !details::sessionFlatReadAcceptsDevice(tensorType));
            getSpecification.supportsIndexedRead = true;

            // The read buffers are sized from the binding's internal shape.
            const array::Shape fullShape(sessionLayout.shape);
            const array::Dtype dataType = getSpecification.dtype;

            auto handle = m_handle;

            // uint8 tensors need conversion to float32 because warp's from_dlpack()
            // doesn't handle kDLUInt:8.
            const bool isUint8 = dataType == array::Dtype::UInt8();
            const bool isFlag = isFlagType(tensorType);
            // Converted result buffer for a uint8 binding, shared by the full read and the indexed
            // gather so both source from the same conversion.
            auto float32Staging =
                isUint8 ? std::optional<array::Array>(array::zeros(fullShape, array::Dtype::Float32())) : std::nullopt;
            // Match the registered specification to what the implementation actually returns; the lambda below captures
            // it as the result dtype.
            getSpecification.dtype = isUint8 ? array::Dtype::Float32() : getSpecification.dtype;

            std::shared_ptr<details::SessionReadCache> sessionReadCache =
                details::createSessionReadCache(handle, tensorType);
            registerImplementation(
                implementationName,
                GetImplementationFunction{
                    [this, handle, tensorType, staging = std::optional<array::Array>{}, fullShape, dataType, isUint8,
                     isFlag, float32Staging, resultDataType = getSpecification.dtype, implementationName,
                     sessionReadCache, deviceState](const std::optional<array::Array>& indices,
                                                    const std::optional<array::Array>& output) mutable -> array::Array
                    {
                        // A supplied selection is an indexed read even when it holds no rows: the manager maps
                        // "no selection" to std::nullopt, so K == 0 stays distinguishable from a full read.
                        const bool indexed = indices.has_value();
                        // Read straight into a caller-supplied `out` (honoring its device -- a GPU
                        // `out` triggers a DirectGPU read) only for a plain full, non-bool read.
                        // An indexed read gathers from a staged buffer, and a bool binding needs
                        // CPU conversion, so both stage through the lazily-allocated internal buffer.
                        const bool hasOutput = !indexed && !isUint8 && output.has_value() && output->data();
                        if (hasOutput)
                        {
                            requireMatchingOutput(*output, fullShape, resultDataType, implementationName.c_str());
                        }
                        const array::Device stagingDevice = deviceState ? getDevice() : array::Device::Cpu();
                        if (!hasOutput && (!staging || staging->device() != stagingDevice))
                        {
                            // Allocated lazily on the first read that gets no caller-supplied `out`, so an
                            // all-external consumer (e.g. the GPU lane, which always passes an `out`) never
                            // allocates it. It is captured, so a non-indexed result stays valid for the view's
                            // lifetime (overwritten each getData, single-writer); an indexed result instead
                            // gets fresh per-call storage owned by the result.
                            staging = array::zeros(fullShape, dataType, stagingDevice);
                        }

                        // The engine reads under the binding's own shape. An `out` is validated by element
                        // count, so it may legitimately carry a different one (masses [N] against an [N, 1]
                        // buffer); reshaping shares its storage rather than copying, so the engine still
                        // writes into the caller's memory.
                        array::ArrayWriteAccess readTargetAccess;
                        if (hasOutput)
                        {
                            array::Array callerTarget = output->reshape(fullShape);
                            // A caller-supplied buffer cannot be swapped for a fresh one without
                            // silently writing somewhere the caller is not looking, so report the
                            // conflict rather than re-staging it.
                            std::optional<array::ArrayWriteAccess> access = array::tryAcquireWrite(callerTarget);
                            if (!access)
                            {
                                throw std::runtime_error(implementationName +
                                                         ": the supplied out array is still retained by another consumer");
                            }
                            readTargetAccess = std::move(*access);
                        }
                        else
                        {
                            readTargetAccess = acquireStagingWrite(*staging);
                        }
                        // Re-read after acquisition: acquireStagingWrite() may have replaced the buffer.
                        array::Array readTarget = hasOutput ? output->reshape(fullShape) : *staging;
                        DLTensor destination = convertToDLTensor(readTarget, readTargetAccess);
                        const bool pairedVelocity = !indexed && tensorType == OVPHYSX_TENSOR_RIGID_BODY_VELOCITY_F32 &&
                                                    takePairedVelocity(this, destination);
                        const bool pairedPose =
                            !pairedVelocity && !indexed && tensorType == OVPHYSX_TENSOR_RIGID_BODY_POSE_F32 &&
                            readTarget.ndim() == 2 && readTarget.shape()[0] > 0 && readTarget.shape()[1] == 7;
                        if (pairedPose)
                        {
                            const int64_t rows = readTarget.shape()[0];
                            std::optional<array::Array> velocity = takeReusableVelocity(this, readTarget.device(), rows);
                            if (!velocity.has_value())
                            {
                                velocity = array::zeros(
                                    array::Shape({ rows, int64_t{ 6 } }), array::Dtype::Float32(), readTarget.device());
                            }
                            array::ArrayWriteAccess velocityAccess = array::acquireWrite(*velocity);
                            DLTensor velocityTensor = convertToDLTensor(*velocity, velocityAccess);
                            details::readRigidBodyPoseAndVelocity(
                                *sessionReadCache, m_sessionRowPaths, destination, velocityTensor);
                            velocityAccess.release();
                            storePairedVelocity(this, std::move(*velocity));
                        }
                        else if (!pairedVelocity)
                        {
                            details::readSessionTensor(*sessionReadCache, m_sessionRowPaths, destination);
                        }
                        readTargetAccess.release();

                        // uint8 bindings are read as bytes and converted to float32 once (warp's
                        // from_dlpack can't consume kDLUInt:8); both the full read and the indexed
                        // gather below then source from the converted buffer. Both buffers are sized
                        // from `fullShape`, so a single element count covers them.
                        if (isUint8)
                        {
                            array::ArrayReadAccess sourceAccess = array::acquireRead(*staging);
                            // The converted buffer is what a uint8 binding publishes, so a consumer
                            // can be holding it just like `staging` above.
                            array::ArrayWriteAccess destinationAccess = acquireStagingWrite(*float32Staging);
                            const uint8_t* sourceBytes = static_cast<const uint8_t*>(sourceAccess.data());
                            float* destinationValues = static_cast<float*>(destinationAccess.data());
                            const size_t elementCount = fullShape.size();
                            // A flag binding promises only "nonzero", so normalize it and keep
                            // handing consumers something they can compare against 1.
                            for (size_t i = 0; i < elementCount; ++i)
                            {
                                destinationValues[i] =
                                    isFlag ? (sourceBytes[i] ? 1.0f : 0.0f) : static_cast<float>(sourceBytes[i]);
                            }
                        }

                        if (!indexed)
                        {
                            // Full-size result (no indices -> full-size). The result shares its storage's
                            // ownership: the view-lifetime buffers are genuinely shared, so a result over them
                            // cannot dangle, while a caller-supplied `out` propagates whatever ownership the
                            // caller gave it. Either way the storage is reused by the next read, so the values
                            // are valid only until then; callers that need to retain them must copy.
                            return isUint8 ? *float32Staging : readTarget;
                        }

                        // Indexed gather. A bool binding gathers from the float32-converted buffer
                        // above, so the index-size result carries float32 like the full read.
                        if (!deviceState && !indices->device().isCpu())
                        {
                            throw std::runtime_error(implementationName +
                                                     ": indexed get requires CPU indices, received GPU indices");
                        }
                        requireInt32Indices(*indices, implementationName.c_str());

                        // Indexed: gather requested rows -> index-size. The
                        // read above went into the staging buffer; copy rows into the caller's CPU
                        // `out` if given, else a fresh result-owned buffer.
                        const std::vector<int64_t> dimensions = fullShape.shape();
                        const int64_t selectedRowCount = static_cast<int64_t>(indices->size());
                        const int64_t availableRowCount = dimensions.empty() ? 0 : dimensions.front();
                        // A bool result is float32 (converted above), so its rows are wider than the uint8
                        // read; the result dtype carries that width.
                        const array::Shape rowShape(std::vector<int64_t>(
                            dimensions.begin() + std::min<size_t>(1, dimensions.size()), dimensions.end()));
                        const size_t rowBytes = rowShape.size() * resultDataType.size();

                        // Index-size result shape [K, *shape[1:]].
                        std::vector<int64_t> indexedDimensions = dimensions;
                        if (!indexedDimensions.empty())
                        {
                            indexedDimensions.front() = selectedRowCount;
                        }
                        const array::Shape indexedShape(indexedDimensions);

                        if (deviceState)
                        {
                            if (output)
                            {
                                requireMatchingOutput(*output, indexedShape, resultDataType, implementationName.c_str());
                            }
                            // Selections are metadata. Keep the full tensor and its compact rows on the GPU.
                            array::ArrayReadAccess indexAccess = array::acquireRead(*indices);
                            const DLTensor indexTensor = convertToDLTensor(*indices, indexAccess);
                            const std::vector<int32_t> host =
                                details::hostIndices(indexTensor.data, indexTensor.device, selectedRowCount);
                            std::vector<int64_t> rows;
                            std::vector<int64_t> outputRows;
                            for (int64_t index = 0; index < selectedRowCount; ++index)
                            {
                                const int32_t row = host[static_cast<size_t>(index)];
                                if (row >= 0 && row < availableRowCount)
                                {
                                    rows.push_back(row);
                                    outputRows.push_back(index);
                                }
                            }

                            const array::Array selected = array::take(readTarget, rows, 0);
                            array::Array buffer = selected;
                            if (rows.size() != host.size())
                            {
                                buffer = array::empty(indexedShape, resultDataType, stagingDevice);
                                // Match the byte pattern used by the host gather for a dropped row.
                                float invalidValue;
                                std::memset(&invalidValue, g_kInvalidReadByte, sizeof(invalidValue));
                                buffer.set(invalidValue);
                                buffer.set({ outputRows }, selected);
                            }
                            if (!output || !output->data())
                            {
                                return buffer;
                            }
                            array::Array result = output->reshape(indexedShape);
                            result.set(buffer);
                            return result;
                        }

                        if (output.has_value())
                        {
                            // The gather is host-side (memcpy from the CPU staging buffer), so it can
                            // only fill a CPU out. Reject a wrong-device out loudly rather than
                            // silently returning a different CPU buffer.
                            if (!output->device().isCpu())
                            {
                                throw std::runtime_error(implementationName + ": indexed get requires a CPU out buffer");
                            }
                            // Validate the caller buffer against the index-size result
                            // (K rows) before writing, mirroring the non-indexed path --
                            // a wrong-K or wrong-dtype `out` would otherwise overflow.
                            requireMatchingOutput(*output, indexedShape, resultDataType, implementationName.c_str());
                        }
                        // Gather into the caller's buffer when it has storage (K > 0); its ownership rides
                        // along with the reshaped view, so the caller stays responsible for it. Otherwise --
                        // no out, or a validated zero-row out whose null data can't back a result -- allocate
                        // per-call storage owned by the result, NOT a reused view-lifetime buffer, so a later
                        // larger-K read can't realloc it out from under an earlier result. K may exceed N with
                        // duplicate indices, and a zero-element allocation still yields a non-null pointer.
                        array::Array result = output.has_value() && output->data() ?
                                                  output->reshape(indexedShape) :
                                                  array::empty(indexedShape, resultDataType);
                        array::ArrayReadAccess indexAccess = array::acquireRead(*indices);
                        array::ArrayReadAccess sourceAccess =
                            isUint8 ? array::acquireRead(*float32Staging) : array::acquireRead(*staging);
                        array::ArrayWriteAccess resultAccess = array::acquireWrite(result);
                        // Out-of-range indices are dropped rather than rejected -- rejecting them
                        // would require reading the index values back from the device. Seed the K
                        // rows with the all-bits-set marker so a dropped row cannot be mistaken
                        // for data: NaN for float, -1 for signed, max for unsigned. The GPU
                        // gather seeds the same pattern via invalid_fill_value().
                        if (selectedRowCount > 0)
                        {
                            std::memset(resultAccess.data(), g_kInvalidReadByte, result.nbytes());
                        }
                        const int32_t* indexData = static_cast<const int32_t*>(indexAccess.data());
                        const std::byte* source = static_cast<const std::byte*>(sourceAccess.data());
                        std::byte* resultData = static_cast<std::byte*>(resultAccess.data());
                        for (int64_t j = 0; j < selectedRowCount; ++j)
                        {
                            const int64_t bodyIndex = indexData[j];
                            if (bodyIndex < 0 || bodyIndex >= availableRowCount)
                            {
                                continue; // drop out-of-range -> leaves the seeded marker row
                            }
                            std::memcpy(resultData + static_cast<size_t>(j) * rowBytes,
                                        source + static_cast<size_t>(bodyIndex) * rowBytes, rowBytes);
                        }

                        return result;
                    } },
                getSpecification);
        }

        if (!readOnly) // register Set implementation for non-read-only tensors
        {
            TensorSpecification setSpecification;
            setSpecification.supports = true;
            setSpecification.dtype = sessionLayout.int32 ?
                                         array::Dtype::Int32() :
                                         (sessionLayout.uint8 ? array::Dtype::UInt8() : array::Dtype::Float32());
            setSpecification.shapeHint = publishedShape;
            // Entity selections still resolve on the host; DirectGPU DOF payloads need not.
            setSpecification.requiresHostData =
                !details::sessionUsesDirectGpu(m_handle) || !details::sessionDofAcceptsDevice(tensorType);
            const auto bindingDimensionCount = static_cast<int32_t>(sessionLayout.shape.size());
            const int64_t bindingRowCount = sessionLayout.shape.empty() ? 0 : sessionLayout.shape[0];
            const bool isBooleanBinding = sessionLayout.uint8;
            setSpecification.supportsIndexedWrite = true;
            auto handle = m_handle;
            registerImplementation(
                implementationName,
                SetImplementationFunction{
                    [this, handle, tensorType, bindingDimensionCount, bindingRowCount, isBooleanBinding,
                     implementationName](const array::Array& data, const std::optional<array::Array>& indices) mutable
                    {
                        // ovphysx reads the source as a dense block and the boolean conversion below walks it
                        // element by element, so compact a strided or broadcast input first. This is a view
                        // when the input is already contiguous, and it must outlive `source`, which borrows
                        // its shape and stride storage.
                        const array::Array contiguousData = data.contiguous();
                        array::ArrayReadAccess sourceAccess = array::acquireRead(contiguousData);
                        DLTensor source = convertToDLTensor(contiguousData, sourceAccess);
                        std::vector<uint8_t> convertedBooleanData;
                        if (isBooleanBinding && contiguousData.dtype() == array::Dtype::Float32())
                        {
                            if (!contiguousData.device().isCpu())
                            {
                                throw std::runtime_error(implementationName +
                                                         ": float32 boolean data must be CPU-resident");
                            }
                            const size_t elementCount = contiguousData.size();
                            convertedBooleanData.resize(elementCount);
                            const float* sourceValues = static_cast<const float*>(sourceAccess.data());
                            for (size_t i = 0; i < elementCount; ++i)
                            {
                                convertedBooleanData[i] = sourceValues[i] != 0.0f;
                            }
                            source.data = convertedBooleanData.data();
                            source.device = { kDLCPU, 0 };
                            source.dtype = { static_cast<uint8_t>(kDLUInt), 8, 1 };
                            source.strides = nullptr;
                        }
                        else if (isBooleanBinding && contiguousData.dtype() != array::Dtype::UInt8() &&
                                 contiguousData.dtype() != array::Dtype::Bool())
                        {
                            throw std::runtime_error(implementationName +
                                                     ": boolean data must be uint8, bool, or float32");
                        }
                        // Squeeze a trailing singleton ONLY when the data carries more
                        // dims than the binding (canonical (N,1) scalar/mass vs a 1-D
                        // [N] binding). A legitimately 2-D binding such as DOF [N,1]
                        // when D==1 must NOT be squeezed.
                        if (source.ndim > bindingDimensionCount && source.ndim >= 2 && source.shape[source.ndim - 1] == 1)
                        {
                            source.ndim -= 1;
                        }
                        // An omitted selection writes every entity. A supplied but zero-length one does the same
                        // here, preserving the contract this implementation was written against.
                        if (!indices.has_value() || indices->size() == 0)
                        {
                            details::writeSessionTensor(handle, tensorType, m_sessionRowPaths, source, nullptr, 0);
                            return;
                        }
                        // ovphysx requires int32[K] indices (the umbrella convention);
                        // reject other dtypes loudly rather than let ovphysx misread them.
                        requireInt32Indices(*indices, implementationName.c_str());
                        // Indexed writes take the FULL [N, ...] source; ovphysx scatters rows by
                        // index into the full set. A compact [K, ...] source (K == index count)
                        // is not supported here yet -- reject clearly rather than let ovphysx
                        // misread the row count. Compact-to-full adaptation is a follow-up.
                        const int64_t sourceRowCount = contiguousData.ndim() == 0 ? 0 : contiguousData.shape()[0];
                        if (bindingRowCount > 0 && sourceRowCount != bindingRowCount)
                        {
                            throw std::runtime_error(implementationName +
                                                     ": indexed write needs full [N, ...] rows "
                                                     "plus indices; compact [K, ...] unsupported");
                        }
                        array::ArrayReadAccess indexAccess = array::acquireRead(*indices);
                        DLTensor indexTensor = convertToDLTensor(*indices, indexAccess);
                        const std::vector<int32_t> hostIndexBuffer =
                            details::hostIndices(indexTensor.data, indexTensor.device, indices->size());
                        details::writeSessionTensor(handle, tensorType, m_sessionRowPaths, source,
                                                    hostIndexBuffer.empty() ? nullptr : hostIndexBuffer.data(),
                                                    indices->size());
                    } },
                setSpecification);
        }
    }
    if (deferred)
    {
        // A safety net: the query matched prims that the construction warmup did not insert. Prims added after
        // OVPhysX attached match nothing, so a selection of only such prims gets the placeholder view; in a mixed
        // selection they are simply missing.
        ISAACSIM_LOG_WARN(g_kLogger,
                          "PhysX view of '{}' selects prims that the simulation has not inserted; its tensor extents "
                          "stay unresolved. Create views after the simulation that holds those prims is initialized",
                          pattern);
    }
}


// ----------------------------------------------------------------------------
// Implementation tables
// ----------------------------------------------------------------------------

static const std::vector<std::pair<std::string, ovphysx_tensor_type_t>> g_kArticulationImplementations = {
    { "dof-positions", OVPHYSX_TENSOR_ARTICULATION_DOF_POSITION_F32 },
    { "dof-velocities", OVPHYSX_TENSOR_ARTICULATION_DOF_VELOCITY_F32 },
    { "dof-position-targets", OVPHYSX_TENSOR_ARTICULATION_DOF_POSITION_TARGET_F32 },
    { "dof-velocity-targets", OVPHYSX_TENSOR_ARTICULATION_DOF_VELOCITY_TARGET_F32 },
    { "dof-actuation-forces", OVPHYSX_TENSOR_ARTICULATION_DOF_ACTUATION_FORCE_F32 },
    { "dof-limits", OVPHYSX_TENSOR_ARTICULATION_DOF_LIMIT_F32 },
    { "dof-stiffnesses", OVPHYSX_TENSOR_ARTICULATION_DOF_STIFFNESS_F32 },
    { "dof-dampings", OVPHYSX_TENSOR_ARTICULATION_DOF_DAMPING_F32 },
    { "dof-armatures", OVPHYSX_TENSOR_ARTICULATION_DOF_ARMATURE_F32 },
    { "dof-max-forces", OVPHYSX_TENSOR_ARTICULATION_DOF_MAX_FORCE_F32 },
    { "dof-max-velocities", OVPHYSX_TENSOR_ARTICULATION_DOF_MAX_VELOCITY_F32 },
    { "dof-friction-properties", OVPHYSX_TENSOR_ARTICULATION_DOF_FRICTION_PROPERTIES_F32 },
    { "dof-drive-model-properties", OVPHYSX_TENSOR_ARTICULATION_DOF_DRIVE_MODEL_F32 },
    { "drive-types", OVPHYSX_TENSOR_ARTICULATION_DOF_DRIVE_TYPE_U8 },
    { "root-transforms", OVPHYSX_TENSOR_ARTICULATION_ROOT_POSE_F32 },
    { "root-velocities", OVPHYSX_TENSOR_ARTICULATION_ROOT_VELOCITY_F32 },
    { "link-transforms", OVPHYSX_TENSOR_ARTICULATION_LINK_POSE_F32 },
    { "link-velocities", OVPHYSX_TENSOR_ARTICULATION_LINK_VELOCITY_F32 },
    { "link-accelerations", OVPHYSX_TENSOR_ARTICULATION_LINK_ACCELERATION_F32 },
    { "masses", OVPHYSX_TENSOR_ARTICULATION_BODY_MASS_F32 },
    { "inv-masses", OVPHYSX_TENSOR_ARTICULATION_BODY_INV_MASS_F32 },
    { "coms", OVPHYSX_TENSOR_ARTICULATION_BODY_COM_POSE_F32 },
    { "inertias", OVPHYSX_TENSOR_ARTICULATION_BODY_INERTIA_F32 },
    { "inv-inertias", OVPHYSX_TENSOR_ARTICULATION_BODY_INV_INERTIA_F32 },
    { "disable-gravities", OVPHYSX_TENSOR_ARTICULATION_BODY_DISABLE_GRAVITY_BOOL },
    { "jacobians", OVPHYSX_TENSOR_ARTICULATION_JACOBIAN_F32 },
    { "generalized-mass-matrices", OVPHYSX_TENSOR_ARTICULATION_MASS_MATRIX_F32 },
    { "coriolis-and-centrifugal-compensation-forces", OVPHYSX_TENSOR_ARTICULATION_CORIOLIS_AND_CENTRIFUGAL_FORCE_F32 },
    { "gravity-compensation-forces", OVPHYSX_TENSOR_ARTICULATION_GRAVITY_FORCE_F32 },
    { "dof-projected-joint-forces", OVPHYSX_TENSOR_ARTICULATION_DOF_PROJECTED_JOINT_FORCE_F32 },
    { "link-incoming-joint-force", OVPHYSX_TENSOR_ARTICULATION_LINK_INCOMING_JOINT_FORCE_F32 },
    { "material-properties", OVPHYSX_TENSOR_ARTICULATION_SHAPE_FRICTION_AND_RESTITUTION_F32 },
    { "contact-offsets", OVPHYSX_TENSOR_ARTICULATION_CONTACT_OFFSET_F32 },
    { "rest-offsets", OVPHYSX_TENSOR_ARTICULATION_REST_OFFSET_F32 },
    { "apply-forces-and-torques-at-position", OVPHYSX_TENSOR_ARTICULATION_LINK_WRENCH_F32 },
    { "fixed-tendon-stiffnesses", OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_STIFFNESS_F32 },
    { "fixed-tendon-dampings", OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_DAMPING_F32 },
    { "fixed-tendon-limit-stiffnesses", OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_LIMIT_STIFFNESS_F32 },
    { "fixed-tendon-limits", OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_LIMIT_F32 },
    { "fixed-tendon-rest-lengths", OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_REST_LENGTH_F32 },
    { "fixed-tendon-offsets", OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_OFFSET_F32 },
    { "spatial-tendon-stiffnesses", OVPHYSX_TENSOR_ARTICULATION_SPATIAL_TENDON_STIFFNESS_F32 },
    { "spatial-tendon-dampings", OVPHYSX_TENSOR_ARTICULATION_SPATIAL_TENDON_DAMPING_F32 },
    { "spatial-tendon-limit-stiffnesses", OVPHYSX_TENSOR_ARTICULATION_SPATIAL_TENDON_LIMIT_STIFFNESS_F32 },
    { "spatial-tendon-offsets", OVPHYSX_TENSOR_ARTICULATION_SPATIAL_TENDON_OFFSET_F32 },
    // World-frame and local-frame mass centers are separate registered operations.
    { "articulation-mass-center", OVPHYSX_TENSOR_ARTICULATION_MASS_CENTER_WORLD_F32 },
    { "articulation-mass-center-local", OVPHYSX_TENSOR_ARTICULATION_MASS_CENTER_LOCAL_F32 },
    { "articulation-centroidal-momentum", OVPHYSX_TENSOR_ARTICULATION_CENTROIDAL_MOMENTUM_F32 },
};

static const std::vector<std::pair<std::string, ovphysx_tensor_type_t>> g_kRigidBodyImplementations = {
    { "transforms", OVPHYSX_TENSOR_RIGID_BODY_POSE_F32 },
    { "velocities", OVPHYSX_TENSOR_RIGID_BODY_VELOCITY_F32 },
    { "accelerations", OVPHYSX_TENSOR_RIGID_BODY_ACCELERATION_F32 },
    { "masses", OVPHYSX_TENSOR_RIGID_BODY_MASS_F32 },
    { "inv-masses", OVPHYSX_TENSOR_RIGID_BODY_INV_MASS_F32 },
    { "inertias", OVPHYSX_TENSOR_RIGID_BODY_INERTIA_F32 },
    { "inv-inertias", OVPHYSX_TENSOR_RIGID_BODY_INV_INERTIA_F32 },
    { "coms", OVPHYSX_TENSOR_RIGID_BODY_COM_POSE_F32 },
    { "forces", OVPHYSX_TENSOR_RIGID_BODY_FORCE_F32 },
    { "apply-forces", OVPHYSX_TENSOR_RIGID_BODY_FORCE_F32 }, // legacy alias
    { "wrenches", OVPHYSX_TENSOR_RIGID_BODY_WRENCH_F32 },
    { "apply-forces-and-torques-at-position", OVPHYSX_TENSOR_RIGID_BODY_WRENCH_F32 },
    { "disable-simulations", OVPHYSX_TENSOR_RIGID_BODY_DISABLE_SIMULATION_BOOL },
    { "disable-gravities", OVPHYSX_TENSOR_RIGID_BODY_DISABLE_GRAVITY_BOOL },
    { "material-properties", OVPHYSX_TENSOR_RIGID_BODY_SHAPE_FRICTION_AND_RESTITUTION_F32 },
    { "contact-offsets", OVPHYSX_TENSOR_RIGID_BODY_CONTACT_OFFSET_F32 },
    { "rest-offsets", OVPHYSX_TENSOR_RIGID_BODY_REST_OFFSET_F32 },
};

// ----------------------------------------------------------------------------
// Articulation EntityView
// ----------------------------------------------------------------------------

OvPhysxArticulationEntityView::OvPhysxArticulationEntityView(ovphysx_instance_handle_t handle, const std::string& pattern)
    : OvPhysxArticulationEntityView(handle, { pattern }, pattern, std::nullopt)
{
}

OvPhysxArticulationEntityView::OvPhysxArticulationEntityView(ovphysx_instance_handle_t handle,
                                                             const std::vector<std::string>& patterns)
    : OvPhysxArticulationEntityView(
          handle,
          patterns,
          // Representative fallback pattern for the all-miss case (every pattern
          // matched nothing -> pattern mode with a non-matching pattern yields a
          // valid 0-prim binding). Ignored when the resolved list is non-empty.
          patterns.empty() ? std::string() : patterns.front(),
          details::resolveSessionPatterns(handle, OVPHYSX_TENSOR_ARTICULATION_DOF_POSITION_F32, patterns))
{
}

OvPhysxArticulationEntityView::OvPhysxArticulationEntityView(ovphysx_instance_handle_t handle,
                                                             std::vector<std::string> constructionPaths,
                                                             std::string pattern,
                                                             std::optional<std::vector<std::string>> resolvedPaths)
    : OvPhysxEntityViewBase(handle, constructionPaths),
      m_pattern(std::move(pattern)),
      m_resolvedPaths(std::move(resolvedPaths))
{
    // As for rigid bodies: before the first DirectGPU warmup, a path list resolves to nothing and the view would
    // fall back to its first entry. Warm up once and resolve every entry.
    if (details::sessionUsesDirectGpu(handle) && constructionPaths.size() > 1 &&
        (!m_resolvedPaths.has_value() || m_resolvedPaths->empty()))
    {
        details::settleDirectGpuColumns(handle);
        const std::vector<std::string> resolved =
            details::resolveSessionPatterns(handle, OVPHYSX_TENSOR_ARTICULATION_DOF_POSITION_F32, constructionPaths);
        if (!resolved.empty())
        {
            m_resolvedPaths = resolved;
        }
    }
    _initializeBindings(g_kArticulationImplementations, m_pattern, m_resolvedPaths);

    // dofJointPath and linkPath are filled once the scene has stepped. Reading them
    // while the view is constructed, before that step, reports an empty name list.
    // Metadata is consulted from the step, so resolve it on first use and try again
    // if that first look was still early.
    const auto viewHandle = m_handle;
    const auto viewPattern = m_pattern;
    const auto resolved = m_resolvedPaths;
    const auto identity = std::make_shared<std::optional<details::ArticulationIdentity>>();
    const auto load = [viewHandle, viewPattern, resolved, identity]() -> const details::ArticulationIdentity&
    {
        const bool unresolved =
            !identity->has_value() || (identity->value().maxLinks == 0 && identity->value().maxDofs == 0 &&
                                       identity->value().linkNames.empty() && identity->value().dofNames.empty());
        if (unresolved)
        {
            *identity = details::readArticulationIdentity(viewHandle, viewPattern, resolved);
        }
        return identity->value();
    };
    if (getEntityCount() == 0)
    {
        const details::ArticulationIdentity& current = load();
        if (!current.primPaths.empty())
        {
            setEntityCount(static_cast<int>(current.primPaths.size()));
        }
    }
    registerMetadata("is-fixed-base", [load]() -> Metadata { return load().fixedBase; });
    registerMetadata("dof-names", [load]() -> Metadata { return load().dofNames; });
    registerMetadata("link-names", [load]() -> Metadata { return load().linkNames; });
    registerMetadata("joint-names", [load]() -> Metadata { return load().jointNames; });
    registerMetadata("prim-paths", [load]() -> Metadata { return load().primPaths; });
    registerMetadata(
        "num-dofs",
        [load]() -> Metadata
        {
            const details::ArticulationIdentity& current = load();
            return static_cast<int64_t>(std::max(current.maxDofs, static_cast<int>(current.dofNames.size())));
        });
    registerMetadata(
        "num-links",
        [load]() -> Metadata
        {
            const details::ArticulationIdentity& current = load();
            return static_cast<int64_t>(std::max(current.maxLinks, static_cast<int>(current.linkNames.size())));
        });
    registerMetadata("num-joints", [load]() -> Metadata { return static_cast<int64_t>(load().jointNames.size()); });

    // These counts are the real column widths, read on the caller's first metadata read. Metadata never changes a
    // binding's published layout.
    const auto extentOf = [viewHandle, viewPattern, resolved](ovphysx_tensor_type_t type) -> int64_t
    {
        std::vector<std::string> rows;
        details::SessionLayout layout = details::discoverSessionTensor(viewHandle, type, viewPattern, resolved, rows);
        if (layout.deferred)
        {
            details::settleDirectGpuColumns(viewHandle);
            rows.clear();
            layout = details::discoverSessionTensor(viewHandle, type, viewPattern, resolved, rows);
        }
        return layout.shape.size() >= 2 ? layout.shape[1] : int64_t{ 0 };
    };
    const auto shapeCount = std::make_shared<int64_t>(-1);
    const auto fixedTendonCount = std::make_shared<int64_t>(-1);
    const auto spatialTendonCount = std::make_shared<int64_t>(-1);
    registerMetadata("num-shapes",
                     [extentOf, shapeCount]() mutable -> Metadata
                     {
                         if (*shapeCount < 0)
                         {
                             *shapeCount = extentOf(OVPHYSX_TENSOR_ARTICULATION_SHAPE_FRICTION_AND_RESTITUTION_F32);
                         }
                         return *shapeCount;
                     });
    registerMetadata("num-fixed-tendons",
                     [extentOf, fixedTendonCount]() mutable -> Metadata
                     {
                         if (*fixedTendonCount < 0)
                         {
                             *fixedTendonCount = extentOf(OVPHYSX_TENSOR_ARTICULATION_FIXED_TENDON_STIFFNESS_F32);
                         }
                         return *fixedTendonCount;
                     });
    registerMetadata("num-spatial-tendons",
                     [extentOf, spatialTendonCount]() mutable -> Metadata
                     {
                         if (*spatialTendonCount < 0)
                         {
                             *spatialTendonCount = extentOf(OVPHYSX_TENSOR_ARTICULATION_SPATIAL_TENDON_STIFFNESS_F32);
                         }
                         return *spatialTendonCount;
                     });
}

// ----------------------------------------------------------------------------
// Rigid body EntityView
// ----------------------------------------------------------------------------

// Defined below; used by the ctor for the legacy `prim_paths` metadata.
OvPhysxRigidBodyEntityView::OvPhysxRigidBodyEntityView(ovphysx_instance_handle_t handle, const std::string& pattern)
    : OvPhysxRigidBodyEntityView(handle, { pattern }, pattern, std::nullopt)
{
}

OvPhysxRigidBodyEntityView::OvPhysxRigidBodyEntityView(ovphysx_instance_handle_t handle,
                                                       const std::vector<std::string>& patterns)
    // Representative fallback pattern for the all-miss case (see the articulation ctor).
    : OvPhysxRigidBodyEntityView(handle,
                                 patterns,
                                 patterns.empty() ? std::string() : patterns.front(),
                                 details::resolveSessionPatterns(handle, OVPHYSX_TENSOR_RIGID_BODY_POSE_F32, patterns))
{
}

OvPhysxRigidBodyEntityView::OvPhysxRigidBodyEntityView(ovphysx_instance_handle_t handle,
                                                       std::vector<std::string> constructionPaths,
                                                       std::string pattern,
                                                       std::optional<std::vector<std::string>> resolvedPaths)
    : OvPhysxEntityViewBase(handle, constructionPaths),
      m_pattern(std::move(pattern)),
      m_resolvedPaths(std::move(resolvedPaths))
{
    // A DirectGPU query before the first warmup misses articulation links, and an
    // explicit path list then collapsed to its first entry. Warm up once and
    // resolve every pattern. Paths that still miss stay unresolved, so a list of
    // names that match nothing keeps a zero count.
    const bool unresolved = !m_resolvedPaths.has_value() || m_resolvedPaths->empty();
    const bool glob = std::any_of(constructionPaths.begin(), constructionPaths.end(),
                                  [](const std::string& path) { return path.find('*') != std::string::npos; });
    if (details::sessionUsesDirectGpu(handle) && !constructionPaths.empty() &&
        (unresolved || (glob && constructionPaths.size() > 1)))
    {
        details::settleDirectGpuColumns(handle);
        const std::vector<std::string> resolved =
            details::resolveSessionPatterns(handle, OVPHYSX_TENSOR_RIGID_BODY_POSE_F32, constructionPaths);
        if (!resolved.empty())
        {
            m_resolvedPaths = resolved;
        }
    }
    _initializeBindings(g_kRigidBodyImplementations, m_pattern, m_resolvedPaths);

    // "prim-paths" metadata: resolved prim path per body, read via get_metadata("prim-paths").
    {
        const std::vector<std::string> primPaths = m_sessionRowPaths;
        registerMetadata("prim-paths", [primPaths]() -> Metadata { return primPaths; });
    }

    // "wake-up" SET implementation: wakes the bodies named by its index buffer (passed as
    // `data` so consumers call view.set_data("wake-up", indices)). A GPU index buffer is
    // refused: the write addresses rows by path, which is resolved on the host.
    if (!m_sessionRowPaths.empty())
    {
        TensorSpecification wakeUpSpecification;
        wakeUpSpecification.supports = true;
        wakeUpSpecification.supportsIndexedWrite = true;
        // The data slot carries int32 indices, not float tensor values, which select rows on the host.
        wakeUpSpecification.dtype = array::Dtype::Int32();
        wakeUpSpecification.requiresHostData = true;
        registerImplementation(
            "wake-up",
            SetImplementationFunction{
                [this](const array::Array& data, const std::optional<array::Array>& indices)
                {
                    // Callers put the selection in either slot: `indices` when it actually carries
                    // rows, otherwise `data` (rigid_body.py calls set_data("wake-up", all_indices)
                    // with no indices). An empty `indices` must fall through to `data` rather than
                    // win, or a selection passed in the data slot would be silently ignored.
                    const array::Array& indexSelection = (indices.has_value() && indices->size() > 0) ? *indices : data;
                    // A zero-length selection means "every entity", which is how the Python wrapper
                    // spells an unfiltered wake-up (set_data("wake-up", wp.zeros(0, dtype=int32))).
                    if (indexSelection.size() == 0)
                    {
                        details::writeWake(m_handle, m_sessionRowPaths, nullptr, 0, true);
                        return;
                    }
                    if (!indexSelection.device().isCpu())
                    {
                        throw std::runtime_error("wake-up: GPU index buffer not supported; pass a CPU index array");
                    }
                    requireInt32Indices(indexSelection, "wake-up");
                    array::ArrayReadAccess indexAccess = array::acquireRead(indexSelection);
                    details::writeWake(m_handle, m_sessionRowPaths, static_cast<const int32_t*>(indexAccess.data()),
                                       indexSelection.size(), true);
                } },
            wakeUpSpecification);
        registerImplementation(
            "put-to-sleep",
            SetImplementationFunction{
                [this](const array::Array& /*data*/, const std::optional<array::Array>& indices)
                {
                    // An omitted selection means "every entity". A supplied but zero-length
                    // one means the same here, preserving the descriptor contract this implementation
                    // was written against.
                    if (!indices.has_value() || indices->size() == 0)
                    {
                        details::writeWake(m_handle, m_sessionRowPaths, nullptr, 0, false);
                        return;
                    }
                    if (!indices->device().isCpu())
                    {
                        throw std::runtime_error("put-to-sleep: GPU index buffer not supported; pass a CPU index array");
                    }
                    requireInt32Indices(*indices, "put-to-sleep");
                    array::ArrayReadAccess indexAccess = array::acquireRead(*indices);
                    details::writeWake(m_handle, m_sessionRowPaths, static_cast<const int32_t*>(indexAccess.data()),
                                       indices->size(), false);
                } },
            wakeUpSpecification);
    }
}

// ----------------------------------------------------------------------------
// Volume deformable body EntityView
// ----------------------------------------------------------------------------

static const std::vector<std::pair<std::string, ovphysx_tensor_type_t>> g_kVolumeDeformableBodyImplementations = {
    { "sim-nodal-positions", OVPHYSX_TENSOR_DEFORMABLE_SIM_NODAL_POSITION_F32 },
    { "sim-nodal-velocities", OVPHYSX_TENSOR_DEFORMABLE_SIM_NODAL_VELOCITY_F32 },
    { "sim-kinematic-targets", OVPHYSX_TENSOR_DEFORMABLE_SIM_KINEMATIC_TARGET_F32 },
    { "rest-nodal-positions", OVPHYSX_TENSOR_DEFORMABLE_REST_NODAL_POSITION_F32 },
    { "sim-element-indices", OVPHYSX_TENSOR_DEFORMABLE_SIM_ELEMENT_INDICES_S32 },
    { "collision-element-indices", OVPHYSX_TENSOR_DEFORMABLE_COLLISION_ELEMENT_INDICES_S32 },
};

OvPhysxVolumeDeformableBodyEntityView::OvPhysxVolumeDeformableBodyEntityView(ovphysx_instance_handle_t handle,
                                                                             const std::string& pattern)
    : OvPhysxVolumeDeformableBodyEntityView(handle, { pattern }, pattern, std::nullopt)
{
}

OvPhysxVolumeDeformableBodyEntityView::OvPhysxVolumeDeformableBodyEntityView(ovphysx_instance_handle_t handle,
                                                                             const std::vector<std::string>& patterns)
    // Resolve the list in caller order; a representative pattern backs the all-miss case.
    : OvPhysxVolumeDeformableBodyEntityView(
          handle,
          patterns,
          patterns.empty() ? std::string() : patterns.front(),
          details::resolveSessionPatterns(handle, g_kVolumeDeformableBodyImplementations.front().second, patterns))
{
}

OvPhysxVolumeDeformableBodyEntityView::OvPhysxVolumeDeformableBodyEntityView(
    ovphysx_instance_handle_t handle,
    std::vector<std::string> constructionPaths,
    std::string pattern,
    std::optional<std::vector<std::string>> resolvedPaths)
    : OvPhysxEntityViewBase(handle, constructionPaths)
{
    _initializeBindings(g_kVolumeDeformableBodyImplementations, pattern, resolvedPaths);
}

// ----------------------------------------------------------------------------
// Surface deformable body EntityView
// ----------------------------------------------------------------------------

// Note: SURFACE_DEFORMABLE_SIM_KINEMATIC_TARGET (slot 142) is reserved but the
// backend returns "not supported" -- omit from implementation table so _initializeBindings skips it cleanly.
static const std::vector<std::pair<std::string, ovphysx_tensor_type_t>> g_kSurfaceDeformableBodyImplementations = {
    { "sim-positions", OVPHYSX_TENSOR_SURFACE_DEFORMABLE_SIM_POSITION_F32 },
    { "sim-velocities", OVPHYSX_TENSOR_SURFACE_DEFORMABLE_SIM_VELOCITY_F32 },
    { "rest-positions", OVPHYSX_TENSOR_SURFACE_DEFORMABLE_REST_POSITION_F32 },
    { "sim-element-indices", OVPHYSX_TENSOR_SURFACE_DEFORMABLE_SIM_ELEMENT_INDICES_S32 },
};

OvPhysxSurfaceDeformableBodyEntityView::OvPhysxSurfaceDeformableBodyEntityView(ovphysx_instance_handle_t handle,
                                                                               const std::string& pattern)
    : OvPhysxSurfaceDeformableBodyEntityView(handle, { pattern }, pattern, std::nullopt)
{
}

OvPhysxSurfaceDeformableBodyEntityView::OvPhysxSurfaceDeformableBodyEntityView(ovphysx_instance_handle_t handle,
                                                                               const std::vector<std::string>& patterns)
    // Resolve the list in caller order; a representative pattern backs the all-miss case.
    : OvPhysxSurfaceDeformableBodyEntityView(
          handle,
          patterns,
          patterns.empty() ? std::string() : patterns.front(),
          details::resolveSessionPatterns(handle, g_kSurfaceDeformableBodyImplementations.front().second, patterns))
{
}

OvPhysxSurfaceDeformableBodyEntityView::OvPhysxSurfaceDeformableBodyEntityView(
    ovphysx_instance_handle_t handle,
    std::vector<std::string> constructionPaths,
    std::string pattern,
    std::optional<std::vector<std::string>> resolvedPaths)
    : OvPhysxEntityViewBase(handle, constructionPaths)
{
    _initializeBindings(g_kSurfaceDeformableBodyImplementations, pattern, resolvedPaths);
}

// ----------------------------------------------------------------------------
// Deformable material EntityView
// ----------------------------------------------------------------------------

static const std::vector<std::pair<std::string, ovphysx_tensor_type_t>> g_kDeformableMaterialImplementations = {
    { "youngs-modulus", OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_YOUNGS_MODULUS_F32 },
    { "poissons-ratio", OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_POISSONS_RATIO_F32 },
    { "dynamic-friction", OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_DYNAMIC_FRICTION_F32 },
    { "elasticity-damping", OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_ELASTICITY_DAMPING_F32 },
    { "bending-stiffness", OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_BENDING_STIFFNESS_F32 },
    { "thickness", OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_THICKNESS_F32 },
    { "bending-damping", OVPHYSX_TENSOR_DEFORMABLE_MATERIAL_BENDING_DAMPING_F32 },
};

OvPhysxDeformableMaterialEntityView::OvPhysxDeformableMaterialEntityView(ovphysx_instance_handle_t handle,
                                                                         const std::string& pattern)
    : OvPhysxDeformableMaterialEntityView(handle, { pattern }, pattern, std::nullopt)
{
}

OvPhysxDeformableMaterialEntityView::OvPhysxDeformableMaterialEntityView(ovphysx_instance_handle_t handle,
                                                                         const std::vector<std::string>& patterns)
    // Resolve the list in caller order; a representative pattern backs the all-miss case.
    : OvPhysxDeformableMaterialEntityView(
          handle,
          patterns,
          patterns.empty() ? std::string() : patterns.front(),
          details::resolveSessionPatterns(handle, g_kDeformableMaterialImplementations.front().second, patterns))
{
}

OvPhysxDeformableMaterialEntityView::OvPhysxDeformableMaterialEntityView(ovphysx_instance_handle_t handle,
                                                                         std::vector<std::string> constructionPaths,
                                                                         std::string pattern,
                                                                         std::optional<std::vector<std::string>> resolvedPaths)
    : OvPhysxEntityViewBase(handle, constructionPaths)
{
    _initializeBindings(g_kDeformableMaterialImplementations, pattern, resolvedPaths);
}

std::unordered_set<std::string> getPossibleAttributeNames(const std::string& entity)
{
    // Session tables contain every discoverable tensor, including tensors unavailable on a particular selection.
    static const std::unordered_map<std::string, const std::vector<std::pair<std::string, ovphysx_tensor_type_t>>*> s_kTables{
        { "articulation", &g_kArticulationImplementations },
        { "rigid-body", &g_kRigidBodyImplementations },
        { "volume-deformable-body", &g_kVolumeDeformableBodyImplementations },
        { "surface-deformable-body", &g_kSurfaceDeformableBodyImplementations },
        { "deformable-material", &g_kDeformableMaterialImplementations },
    };
    // Include metadata and the operations implemented outside the session tables.
    std::unordered_set<std::string> names{ "prim-paths", entity + "-data" };
    if (const auto table = s_kTables.find(entity); table != s_kTables.end())
    {
        for (const auto& operation : *table->second)
        {
            names.insert(operation.first);
        }
    }
    if (entity == "articulation")
    {
        names.insert({ "is-fixed-base", "dof-names", "link-names", "joint-names", "num-dofs", "num-links", "num-joints",
                       "num-shapes", "num-fixed-tendons", "num-spatial-tendons" });
    }
    else if (entity == "rigid-body")
    {
        names.insert({ "num-shapes", "wake-up", "put-to-sleep" });
    }
    else if (entity == "rigid-contact")
    {
        names.insert({ "sensor-names", "num-filters", "num-sensors", "net-contact-forces", "contact-force-matrix",
                       "contact-data", "friction-data", "raw-contact-data" });
    }
    else if (entity == "sdf-shape")
    {
        names.insert("distances-and-gradients");
    }
    return names;
}

// ----------------------------------------------------------------------------
// SDF shape EntityView
// ----------------------------------------------------------------------------

// Forward declaration -- defined below in the "Unsupported stub view" section.
static void registerUnsupportedGet(isaacsim::physics::manager::EntityView& view, const char* implementationName);

OvPhysxSdfShapeEntityView::OvPhysxSdfShapeEntityView(ovphysx_instance_handle_t handle,
                                                     const std::string& pattern,
                                                     int maximumQueryPointCount)
    : EntityView({ pattern }), m_handle(handle), m_maximumQueryPointCount(maximumQueryPointCount)
{
    if (handle == OVPHYSX_INVALID_HANDLE)
    {
        registerUnsupportedGet(*this, "distances-and-gradients");
        return;
    }

    const std::optional<int32_t> shapeCount = details::discoverSdfShapeCount(handle, pattern);
    if (!shapeCount.has_value())
    {
        registerUnsupportedGet(*this, "distances-and-gradients");
        return;
    }

    m_shapeCount = *shapeCount;
    setEntityCount(m_shapeCount);

    m_pattern = pattern;

    const int32_t publishedShapeCount = m_shapeCount;
    const int32_t queryPointCount = m_maximumQueryPointCount;

    std::vector<int64_t> outputShape = { publishedShapeCount, queryPointCount, 4 };

    TensorSpecification specification;
    specification.supports = true;
    specification.dtype = array::Dtype::Float32();
    specification.shapeHint = outputShape;
    specification.supportsIndexedRead = true; // query points are passed via the indices slot
    specification.supportsIndexedWrite = false;

    registerImplementation(
        "distances-and-gradients",
        GetImplementationFunction{
            [this](const std::optional<array::Array>& queryPoints, const std::optional<array::Array>& output) -> array::Array
            {
                // SDF evaluation is GPU-only: ovphysx_evaluate_sdf requires BOTH the query
                // and the output on the GPU (getSdfAndGradients checks each slot's device).
                // The C++ backend has no device allocator, so there is no host-staging path
                // like the tensor GETs have -- the caller must pass a
                // preallocated GPU `out`. Refuse a CPU/absent out (or a CPU query) loudly
                // rather than let the engine fail with an opaque "SDF evaluation failed".
                const char* context = "distances-and-gradients";
                if (!queryPoints.has_value())
                {
                    throw std::runtime_error(std::string(context) +
                                             ": query points are required; pass them through the indices slot");
                }
                if (!queryPoints->device().isCuda())
                {
                    throw std::runtime_error(std::string(context) +
                                             ": SDF evaluation is GPU-only; query points must be on the GPU");
                }
                // Validate the query against its fixed [N, maxQ, 3] contract, symmetric to
                // requireMatchingOutput below: the engine reads the buffer as a flat, contiguous
                // PxVec3[N * maxQ] (ignoring dtype/shape), so a wrong dtype or a wrong element count
                // is silently misread -- reject it here with a clear message instead of the opaque
                // "SDF evaluation failed".
                if (queryPoints->dtype() != array::Dtype::Float32())
                {
                    throw std::runtime_error(std::string(context) + ": query points must be float32");
                }
                // The query states how many points per shape the caller intends to submit, so adopt that
                // extent before validating against it. Only its own axis is caller-chosen: N is the number of
                // shapes the view resolved and stays fixed.
                // Asking for zero points is a coherent request whose answer is a zero-row result: there is
                // nothing to evaluate. It holds no data, so it aliases the query's own buffer rather than
                // allocating -- the pointer is never read for an empty array.
                //
                // This must precede the null-storage guard below: an empty Array legitimately carries a null
                // data pointer (a DLPack import only rejects null for a non-empty tensor), so checking
                // storage first would reject every zero-point query instead of answering it.
                if (queryPoints->size() == 0)
                {
                    return queryPoints->reshape(
                        array::Shape(std::vector<int64_t>{ static_cast<int64_t>(m_shapeCount), 0, 4 }));
                }
                // A non-empty query must actually carry storage; a zero-size array is the only legitimate
                // source of a null data pointer and it returned above.
                if (!queryPoints->data())
                {
                    throw std::runtime_error(std::string(context) + ": query points have no storage");
                }
                // Rejected rather than compacted: silently copying would hide a per-call device allocation
                // behind what reads as a zero-copy submission.
                if (!queryPoints->isContiguous())
                {
                    throw std::runtime_error(std::string(context) + ": query points must be C-contiguous");
                }
                if (queryPoints->ndim() == 3 && queryPoints->shape()[0] == m_shapeCount)
                {
                    _ensureQueryPointCapacity(static_cast<int32_t>(queryPoints->shape()[1]));
                }
                const array::Shape outputShape(std::vector<int64_t>{ m_shapeCount, m_maximumQueryPointCount, 4 });
                const size_t expectedQueryCount =
                    array::Shape(std::vector<int64_t>{ outputShape[0], outputShape[1], 3 }).size();
                if (queryPoints->size() != expectedQueryCount)
                {
                    throw std::runtime_error(std::string(context) + ": query points must be [N, maxQ, 3]");
                }
                if (!output.has_value() || !output->data())
                {
                    throw std::runtime_error(std::string(context) +
                                             ": SDF evaluation is GPU-only; provide a preallocated GPU out buffer");
                }
                if (!output->device().isCuda())
                {
                    throw std::runtime_error(std::string(context) +
                                             ": SDF evaluation is GPU-only; out buffer must be on the GPU");
                }
                requireMatchingOutput(*output, outputShape, array::Dtype::Float32(), context);

                array::ArrayReadAccess queryAccess = array::acquireRead(*queryPoints);
                DLTensor queryTensor = convertToDLTensor(*queryPoints, queryAccess);

                // The engine writes the result into the caller's buffer, viewed under the [N, maxQ, 4]
                // contract; the reshape shares that buffer rather than copying it, and the array is not
                // rebound.
                array::Array result = output->reshape(outputShape);
                array::ArrayWriteAccess outputAccess = array::acquireWrite(result);
                DLTensor outputTensor = convertToDLTensor(result, outputAccess);

                details::evaluateSdf(m_handle, m_pattern, queryTensor, outputTensor);
                outputAccess.release();

                // The result lives in the caller's buffer and carries whatever ownership the caller gave it.
                return result;
            } },
        specification);
}

int64_t OvPhysxSdfShapeEntityView::getEntityCount() const noexcept
{
    const uint64_t epoch = details::sceneEpoch();
    if (m_shapeCountEpoch.exchange(epoch) != epoch)
    {
        // A count cannot throw, so a failed query keeps the last count.
        try
        {
            const_cast<OvPhysxSdfShapeEntityView*>(this)->_refreshShapeCount();
        }
        catch (const std::exception& error)
        {
            try
            {
                ISAACSIM_LOG_WARN(g_kLogger, "sdf-shape count query failed: {}", error.what());
            }
            catch (...)
            {
            }
        }
        catch (...)
        {
        }
    }
    return EntityView::getEntityCount();
}

void OvPhysxSdfShapeEntityView::_refreshShapeCount()
{
    if (m_handle == OVPHYSX_INVALID_HANDLE || m_pattern.empty())
    {
        return;
    }
    const std::optional<int32_t> shapeCount = details::discoverSdfShapeCount(m_handle, m_pattern);
    if (!shapeCount.has_value() || *shapeCount == m_shapeCount)
    {
        return;
    }
    m_shapeCount = *shapeCount;
    setEntityCount(m_shapeCount);
    if (hasImplementation("distances-and-gradients", ImplementationKind::eGet))
    {
        _setImplementationShapeHint(
            "distances-and-gradients", ImplementationKind::eGet, { m_shapeCount, m_maximumQueryPointCount, 4 });
    }
}

void OvPhysxSdfShapeEntityView::_ensureQueryPointCapacity(int32_t requestedQueryPointCount)
{
    // Q is read from the tensors on every evaluation, so the view only has to
    // publish the new extent.
    if (requestedQueryPointCount <= 0 || requestedQueryPointCount == m_maximumQueryPointCount ||
        m_handle == OVPHYSX_INVALID_HANDLE)
    {
        return;
    }

    m_maximumQueryPointCount = requestedQueryPointCount;

    _setImplementationShapeHint(
        "distances-and-gradients", ImplementationKind::eGet, { m_shapeCount, m_maximumQueryPointCount, 4 });
}

array::Device OvPhysxSdfShapeEntityView::getDevice() const noexcept
{
    return resolveOvPhysxDevice(*this);
}

OvPhysxSdfShapeEntityView::~OvPhysxSdfShapeEntityView() = default;

// ----------------------------------------------------------------------------
// Unsupported stub view
// ----------------------------------------------------------------------------

std::shared_ptr<isaacsim::physics::manager::EntityView> makeUnsupportedView(const std::string& pattern,
                                                                            const std::string& category)
{
    // The view has no rows, so it resolves no prim paths, whatever pattern selected it.
    auto view = std::make_shared<EntityView>(std::vector<std::string>{ pattern }, std::vector<std::string>{});
    TensorSpecification specification;
    specification.supports = false;
    std::string placeholderImplementation = category + "-data";
    view->registerImplementation(
        placeholderImplementation,
        GetImplementationFunction{
            [](const std::optional<array::Array>&, const std::optional<array::Array>&) -> array::Array
            {
                // Unreachable: the specification reports supports=false, so getData rejects the
                // call before it reaches this callback.
                throw std::logic_error("unsupported entity view: this category has no tensor implementation");
            } },
        specification);
    return view;
}

// Resolve a multi-get output slot into the array the engine writes through and hands back: when the
// framework supplied a caller `out[i]` (a GPU buffer on the DirectGPU lane, where ovphysx requires a
// device-matching destination), validate it against its per-output contract (dtype, element count, and a
// contiguous writeable layout -- same guard as the single-buffer path; a valid device ordinal comes free
// with Array) and view it under `shape`; otherwise fall back to the persistent host buffer. Shared by
// net/raw/contact/friction multi-gets so out-handling is identical everywhere.
//
// On the host-buffer path the result keeps the ContactBuffers struct alive but NOT the address, because
// the buffers are vector members that _ensureContactCapacity() resizes -- a reallocation frees the block
// a previously returned array still points at. Retaining a result across a read that grows the buffers is
// therefore a use-after-free, not merely a stale read; copy to retain across calls.
static array::Array resolveOutputSlot(const std::optional<std::vector<array::Array>>& output,
                                      size_t outputIndex,
                                      const std::shared_ptr<void>& hostOwner,
                                      void* hostBuffer,
                                      const array::Shape& shape,
                                      array::Dtype dtype,
                                      const char* label)
{
    if (output.has_value() && output->size() > outputIndex && (*output)[outputIndex].data())
    {
        const array::Array& slot = (*output)[outputIndex];
        requireMatchingOutput(slot, shape, dtype, label);
        // The engine writes through a caller-supplied slot, viewed under this output's own shape; the
        // reshape shares the caller's storage rather than copying, and the array is never rebound.
        return slot.reshape(shape);
    }
    return array::Array::fromBuffer(shareBytes(hostOwner, hostBuffer), shape.size() * dtype.size(), shape, dtype);
}

static std::vector<array::ArrayWriteAccess> acquireOutputWrites(std::vector<array::Array>& slots, const char* label)
{
    std::unordered_set<const void*> allocations;
    std::vector<array::ArrayWriteAccess> accesses;
    accesses.reserve(slots.size());
    for (array::Array& slot : slots)
    {
        const void* allocation = slot.buffer().get();
        if (allocation && !allocations.insert(allocation).second)
        {
            throw std::runtime_error(std::string(label) + ": output buffers must not alias");
        }
        accesses.push_back(array::acquireWrite(slot));
        // The engine writes through a raw pointer on its own stream, so finish whatever the array's stream
        // still has queued for this buffer (for example the fill of a freshly allocated one) before it does.
        // A no-op for host buffers.
        accesses.back().synchronize();
    }
    return accesses;
}

// The caller states the contact-record capacity through the first axis of the payload outputs, which are the
// outputs holding one row per contact record. Returns 0 when the caller supplied no `out` or the payload
// outputs disagree with each other; the per-slot validation in resolveOutputSlot then reports the mismatch
// with its own message rather than this silently adopting one of the sizes.
static int32_t getRequestedContactCapacity(const std::optional<std::vector<array::Array>>& output,
                                           const std::vector<size_t>& payloadSlots)
{
    if (!output.has_value())
    {
        return 0;
    }
    const std::vector<array::Array>& slots = *output;
    int32_t capacity = 0;
    for (const size_t payloadSlot : payloadSlots)
    {
        if (slots.size() <= payloadSlot || !slots[payloadSlot].data() || slots[payloadSlot].ndim() == 0)
        {
            return 0;
        }
        const int32_t slotCapacity = static_cast<int32_t>(slots[payloadSlot].shape()[0]);
        if (capacity != 0 && slotCapacity != capacity)
        {
            return 0;
        }
        capacity = slotCapacity;
    }
    return capacity;
}

// Per-output TensorSpecification (shape + dtype) for a multi-get registration -- lets the framework
// pre-allocate a device buffer per output on the DirectGPU lane.
static TensorSpecification makeOutputSpecification(std::vector<int64_t> shape, array::Dtype dataType)
{
    TensorSpecification specification;
    specification.supports = true;
    specification.dtype = dataType;
    specification.shapeHint = std::move(shape);
    return specification;
}

// Multi-get out-buffer contract: a caller supplies either every output or none
// (the framework passes 0 or `expected`). Reject a partial list -- wrong size or
// any null slot -- clearly rather than silently host-staging the rest, matching
// the single-buffer path's all-or-nothing `out`.
static void requireFullOrEmptyOutput(const std::optional<std::vector<array::Array>>& output,
                                     size_t expectedOutputCount,
                                     const char* label)
{
    // An absent or empty list both mean "no buffers supplied"; only a partially filled one is an error.
    if (!output.has_value() || output->empty())
    {
        return;
    }
    if (output->size() != expectedOutputCount)
    {
        throw std::runtime_error(std::string(label) + ": expected " + std::to_string(expectedOutputCount) +
                                 " output buffers (all or none), got " + std::to_string(output->size()));
    }
    for (size_t i = 0; i < expectedOutputCount; ++i)
    {
        if (!(*output)[i].data())
        {
            throw std::runtime_error(std::string(label) + ": output " + std::to_string(i) +
                                     " is null (supply all output buffers or none)");
        }
    }
}

// Register a GET implementation that reports supports=false (the "unsupported" stub).
static void registerUnsupportedGet(EntityView& view, const char* implementationName)
{
    TensorSpecification unsupportedSpecification;
    unsupportedSpecification.supports = false;
    view.registerImplementation(
        implementationName,
        GetImplementationFunction{
            [](const std::optional<array::Array>&, const std::optional<array::Array>&) -> array::Array
            {
                // Unreachable: the specification reports supports=false, so getData rejects the
                // call before it reaches this callback.
                throw std::logic_error("unsupported contact operation: not implemented by ovphysx");
            } },
        unsupportedSpecification);
}

// ----------------------------------------------------------------------------
// Rigid contact EntityView
// ----------------------------------------------------------------------------

OvPhysxRigidContactEntityView::OvPhysxRigidContactEntityView(ovphysx_instance_handle_t handle,
                                                             const std::vector<std::string>& sensorPatterns,
                                                             const std::vector<std::string>& filterPatterns,
                                                             int maximumContactDataCount)
    : EntityView(sensorPatterns), m_handle(handle)
{
    if (handle == OVPHYSX_INVALID_HANDLE)
    {
        // Degenerate: register net-contact-forces and contact-force-matrix as unsupported.
        registerUnsupportedGet(*this, "net-contact-forces");
        registerUnsupportedGet(*this, "contact-force-matrix");
        return;
    }

    // Build sensor + filter pattern arrays for the C API. Every input is one sensor pattern, so a list of paths
    // gives a view over all of them. The Python normalizer may have joined several explicit paths with '|' and a
    // "prim:" prefix: strip the prefix (ovphysx doesn't know it) then split on '|' so each path becomes a separate
    // sensor pattern.
    std::vector<std::string> sensorStrings;
    {
        static const std::string s_kPrimPrefix = "prim:";
        for (const std::string& sensorPattern : sensorPatterns)
        {
            std::string_view sensorList(sensorPattern);
            if (sensorList.substr(0, s_kPrimPrefix.size()) == s_kPrimPrefix)
            {
                sensorList = sensorList.substr(s_kPrimPrefix.size());
                size_t start = 0, delimiterPosition = 0;
                while ((delimiterPosition = sensorList.find('|', start)) != std::string_view::npos)
                {
                    sensorStrings.emplace_back(sensorList.substr(start, delimiterPosition - start));
                    start = delimiterPosition + 1;
                }
                sensorStrings.emplace_back(sensorList.substr(start));
            }
            else
            {
                sensorStrings.emplace_back(sensorList);
            }
        }
    }
    details::ContactSelection contactSelection;
    contactSelection.sensorPatterns = sensorStrings;
    contactSelection.filterPatterns = filterPatterns;
    contactSelection.filtersPerSensor = static_cast<uint32_t>(filterPatterns.size());
    const details::ContactDiscovery discovery = details::discoverContacts(m_handle, contactSelection);
    if (!discovery.present)
    {
        registerUnsupportedGet(*this, "net-contact-forces");
        registerUnsupportedGet(*this, "contact-force-matrix");
        return;
    }

    m_maximumContactDataCount = maximumContactDataCount;
    m_sensorStrings = sensorStrings;
    m_filterStrings = filterPatterns;
    m_filtersPerSensor = contactSelection.filtersPerSensor;
    // The engine reports sensors sorted by path. A path that the caller named explicitly keeps its place in the
    // request, so a row belongs to the body that was asked for at that position; paths that only a pattern selects
    // follow, in the engine's order.
    {
        const std::unordered_set<std::string> discovered(discovery.sensorPaths.begin(), discovery.sensorPaths.end());
        std::unordered_set<std::string> placed;
        m_sensorPaths.reserve(discovery.sensorPaths.size());
        for (const std::string& path : sensorStrings)
        {
            if (discovered.count(path) != 0 && placed.insert(path).second)
            {
                m_sensorPaths.push_back(path);
            }
        }
        for (const std::string& path : discovery.sensorPaths)
        {
            if (placed.insert(path).second)
            {
                m_sensorPaths.push_back(path);
            }
        }
    }
    m_sensorCount = discovery.sensorCount;
    m_filterCount = discovery.filterCount;
    m_buffers = std::make_shared<ContactBuffers>();
    setEntityCount(m_sensorCount);

    // Contact metadata: sensor prim paths (`sensor_names`) + filter count
    // (`filter_count`), exposed via get_metadata(...) for consumers.
    {
        const std::vector<std::string> sensorNames = m_sensorPaths;
        registerMetadata("sensor-names", [sensorNames]() -> Metadata { return sensorNames; });
        registerMetadata("num-filters", [value = static_cast<int64_t>(m_filterCount)]() -> Metadata { return value; });
        registerMetadata("num-sensors", [value = static_cast<int64_t>(m_sensorCount)]() -> Metadata { return value; });
    }

    int32_t registeredSensorCount = m_sensorCount;
    int32_t filterCount = m_filterCount;

    // "net-contact-forces": shape [S, 3]
    {
        TensorSpecification specification;
        specification.dtype = array::Dtype::Float32();
        specification.shapeHint = { registeredSensorCount, 3 };
        specification.supports = true;
        specification.supportsIndexedRead = false;
        specification.supportsIndexedWrite = false;

        const array::Shape netForceShape(std::vector<int64_t>{ registeredSensorCount, 3 });
        // Created on the first read without a caller buffer, on the device of the simulation, so a CUDA simulation
        // never also carries a host buffer it cannot use. A published staging buffer is re-staged when a consumer
        // still holds the previous contents, which the mutable lambda below does through its own copy.
        std::optional<array::Array> netForceStaging;
        registerImplementation(
            "net-contact-forces",
            GetImplementationFunction{
                [this, netForceStaging, netForceShape](const std::optional<array::Array>& /*indices*/,
                                                       const std::optional<array::Array>& output) mutable -> array::Array
                {
                    // Read into the caller `out` when given (the framework hands a GPU
                    // buffer on the DirectGPU/suppressReadback lane, where ovphysx
                    // requires a device-matching destination); otherwise stage on the simulation device.
                    const bool hasOutput = output.has_value() && output->data();
                    if (hasOutput)
                    {
                        requireMatchingOutput(*output, netForceShape, array::Dtype::Float32(), "net-contact-forces");
                    }
                    // The engine writes through a supplied `out` under this read's own shape; the reshape
                    // shares the caller's storage rather than copying, and the array is never rebound.
                    array::ArrayWriteAccess destinationAccess;
                    if (hasOutput)
                    {
                        array::Array callerTarget = output->reshape(netForceShape);
                        // A caller-supplied buffer cannot be swapped for a fresh one without silently
                        // writing somewhere the caller is not looking, so report the conflict instead.
                        std::optional<array::ArrayWriteAccess> access = array::tryAcquireWrite(callerTarget);
                        if (!access)
                        {
                            throw std::runtime_error(
                                "net-contact-forces: the supplied out array is still retained by another consumer");
                        }
                        destinationAccess = std::move(*access);
                    }
                    else
                    {
                        const array::Device device = getDevice();
                        if (!netForceStaging.has_value() || netForceStaging->device() != device)
                        {
                            netForceStaging = array::zeros(netForceShape, array::Dtype::Float32(), device);
                        }
                        destinationAccess = acquireStagingWrite(*netForceStaging);
                        // Finish the fill of a new buffer before the engine writes it on its own stream.
                        destinationAccess.synchronize();
                    }
                    // Re-read after acquisition: acquireStagingWrite() may have replaced the buffer.
                    array::Array result = hasOutput ? output->reshape(netForceShape) : *netForceStaging;
                    DLTensor destination = convertToDLTensor(result, destinationAccess);
                    details::ContactSelection selection;
                    selection.sensorPatterns = m_sensorStrings;
                    selection.filterPatterns = m_filterStrings;
                    selection.filtersPerSensor = m_filtersPerSensor;
                    details::readContactForces(m_handle, selection, m_sensorPaths, false, destination);
                    destinationAccess.release();

                    return result;
                } },
            specification);
    }

    // "contact-force-matrix": shape [S, F, 3] (requires filters)
    {
        TensorSpecification specification;
        specification.dtype = array::Dtype::Float32();
        specification.shapeHint = { registeredSensorCount, filterCount > 0 ? filterCount : 1, 3 };
        specification.supports = (filterCount > 0);
        specification.supportsIndexedRead = false;
        specification.supportsIndexedWrite = false;

        const array::Shape forceMatrixShape(
            std::vector<int64_t>{ registeredSensorCount, filterCount > 0 ? filterCount : 1, 3 });
        // Created on the first read without a caller buffer, on the device of the simulation (see
        // net-contact-forces); re-staged when a consumer still holds the previous contents.
        std::optional<array::Array> forceMatrixStaging;
        registerImplementation(
            "contact-force-matrix",
            GetImplementationFunction{
                [this, forceMatrixStaging, forceMatrixShape, hasFilters = (filterCount > 0)](
                    const std::optional<array::Array>& /*indices*/,
                    const std::optional<array::Array>& output) mutable -> array::Array
                {
                    if (!hasFilters)
                    {
                        // Unreachable: the specification reports supports=false without filters, so getData
                        // rejects the call before it reaches this callback.
                        throw std::logic_error("contact-force-matrix: requires filters");
                    }
                    // Honor a caller `out` device (GPU on the DirectGPU lane); else host buffer.
                    const bool hasOutput = output.has_value() && output->data();
                    if (hasOutput)
                    {
                        requireMatchingOutput(*output, forceMatrixShape, array::Dtype::Float32(), "contact-force-matrix");
                    }
                    // The engine writes through a supplied `out` under this read's own shape; the reshape
                    // shares the caller's storage rather than copying, and the array is never rebound.
                    array::ArrayWriteAccess destinationAccess;
                    if (hasOutput)
                    {
                        array::Array callerTarget = output->reshape(forceMatrixShape);
                        // A caller-supplied buffer cannot be swapped for a fresh one without silently
                        // writing somewhere the caller is not looking, so report the conflict instead.
                        std::optional<array::ArrayWriteAccess> access = array::tryAcquireWrite(callerTarget);
                        if (!access)
                        {
                            throw std::runtime_error(
                                "contact-force-matrix: the supplied out array is still retained by another consumer");
                        }
                        destinationAccess = std::move(*access);
                    }
                    else
                    {
                        const array::Device device = getDevice();
                        if (!forceMatrixStaging.has_value() || forceMatrixStaging->device() != device)
                        {
                            forceMatrixStaging = array::zeros(forceMatrixShape, array::Dtype::Float32(), device);
                        }
                        destinationAccess = acquireStagingWrite(*forceMatrixStaging);
                        destinationAccess.synchronize();
                    }
                    // Re-read after acquisition: acquireStagingWrite() may have replaced the buffer.
                    array::Array result = hasOutput ? output->reshape(forceMatrixShape) : *forceMatrixStaging;
                    DLTensor destination = convertToDLTensor(result, destinationAccess);
                    details::ContactSelection selection;
                    selection.sensorPatterns = m_sensorStrings;
                    selection.filterPatterns = m_filterStrings;
                    selection.filtersPerSensor = m_filtersPerSensor;
                    details::readContactForces(m_handle, selection, m_sensorPaths, true, destination);
                    destinationAccess.release();

                    return result;
                } },
            specification);
    }

    // "contact-data": 6 tensors -- forces [contactCapacity,1], points [contactCapacity,3], normals [contactCapacity,3],
    // separations [contactCapacity,1], counts [registeredSensorCount,filterCount], start_indices
    // [registeredSensorCount,filterCount]. "friction-data": 4 tensors -- forces [contactCapacity,3], points
    // [contactCapacity,3], counts [registeredSensorCount,filterCount], starts [registeredSensorCount,filterCount]. Only
    // meaningful when max_contact_data_count > 0 and filterCount > 0.
    if (maximumContactDataCount > 0 && filterCount > 0)
    {
        int32_t contactCapacity = maximumContactDataCount;

        // Pre-allocate all contact-data output buffers.
        const array::Shape scalarContactShape(std::vector<int64_t>{ contactCapacity, 1 });
        const array::Shape vectorContactShape(std::vector<int64_t>{ contactCapacity, 3 });
        const array::Shape sensorFilterShape(std::vector<int64_t>{ registeredSensorCount, filterCount });
        const size_t scalarContactElementCount = scalarContactShape.size();
        const size_t vectorContactElementCount = vectorContactShape.size();
        const size_t sensorFilterElementCount = sensorFilterShape.size();
        m_buffers->contactForce.assign(scalarContactElementCount, 0.0f);
        m_buffers->contactPoint.assign(vectorContactElementCount, 0.0f);
        m_buffers->contactNormal.assign(vectorContactElementCount, 0.0f);
        m_buffers->contactSeparation.assign(scalarContactElementCount, 0.0f);
        m_buffers->contactCount.assign(sensorFilterElementCount, 0);
        m_buffers->contactStartIndex.assign(sensorFilterElementCount, 0);

        std::vector<TensorSpecification> contactDataSpecifications = {
            makeOutputSpecification(scalarContactShape.shape(), array::Dtype::Float32()),
            makeOutputSpecification(vectorContactShape.shape(), array::Dtype::Float32()),
            makeOutputSpecification(vectorContactShape.shape(), array::Dtype::Float32()),
            makeOutputSpecification(scalarContactShape.shape(), array::Dtype::Float32()),
            makeOutputSpecification(sensorFilterShape.shape(), array::Dtype::Int32()),
            makeOutputSpecification(sensorFilterShape.shape(), array::Dtype::Int32())
        };
        registerImplementation(
            "contact-data",
            GetMultiImplementationFunction{
                [this, sensorFilterShape](
                    const std::optional<array::Array>&,
                    const std::optional<std::vector<array::Array>>& output) mutable -> std::vector<array::Array>
                {
                    const char* context = "contact-data";
                    requireFullOrEmptyOutput(output, 6, context);
                    // Adopt the caller's extent before validating against it, so the shapes below describe the
                    // buffers they actually passed.
                    _ensureContactCapacity(getRequestedContactCapacity(output, { 0, 1, 2, 3 }));
                    const array::Shape scalarContactShape(std::vector<int64_t>{ m_maximumContactDataCount, 1 });
                    const array::Shape vectorContactShape(std::vector<int64_t>{ m_maximumContactDataCount, 3 });
                    std::vector<array::Array> slots = {
                        resolveOutputSlot(output, 0, m_buffers, m_buffers->contactForce.data(), scalarContactShape,
                                          array::Dtype::Float32(), context),
                        resolveOutputSlot(output, 1, m_buffers, m_buffers->contactPoint.data(), vectorContactShape,
                                          array::Dtype::Float32(), context),
                        resolveOutputSlot(output, 2, m_buffers, m_buffers->contactNormal.data(), vectorContactShape,
                                          array::Dtype::Float32(), context),
                        resolveOutputSlot(output, 3, m_buffers, m_buffers->contactSeparation.data(), scalarContactShape,
                                          array::Dtype::Float32(), context),
                        resolveOutputSlot(output, 4, m_buffers, m_buffers->contactCount.data(), sensorFilterShape,
                                          array::Dtype::Int32(), context),
                        resolveOutputSlot(output, 5, m_buffers, m_buffers->contactStartIndex.data(), sensorFilterShape,
                                          array::Dtype::Int32(), context)
                    };
                    std::vector<array::ArrayWriteAccess> accesses = acquireOutputWrites(slots, context);
                    DLTensor forceTensor = convertToDLTensor(slots[0], accesses[0]);
                    DLTensor pointTensor = convertToDLTensor(slots[1], accesses[1]);
                    DLTensor normalTensor = convertToDLTensor(slots[2], accesses[2]);
                    DLTensor separationTensor = convertToDLTensor(slots[3], accesses[3]);
                    DLTensor countTensor = convertToDLTensor(slots[4], accesses[4]);
                    DLTensor startIndexTensor = convertToDLTensor(slots[5], accesses[5]);
                    details::ContactSelection selection;
                    selection.sensorPatterns = m_sensorStrings;
                    selection.filterPatterns = m_filterStrings;
                    selection.filtersPerSensor = m_filtersPerSensor;
                    details::readFilteredContacts(m_handle, selection, m_sensorPaths, false, &forceTensor, &pointTensor,
                                                  &normalTensor, &separationTensor, &countTensor, &startIndexTensor);
                    return slots;
                } },
            contactDataSpecifications);

        // Pre-allocate friction-data buffers.
        m_buffers->frictionForce.assign(vectorContactElementCount, 0.0f);
        m_buffers->frictionPoint.assign(vectorContactElementCount, 0.0f);
        m_buffers->frictionCount.assign(sensorFilterElementCount, 0);
        m_buffers->frictionStartIndex.assign(sensorFilterElementCount, 0);

        std::vector<TensorSpecification> frictionDataSpecifications = {
            makeOutputSpecification(vectorContactShape.shape(), array::Dtype::Float32()),
            makeOutputSpecification(vectorContactShape.shape(), array::Dtype::Float32()),
            makeOutputSpecification(sensorFilterShape.shape(), array::Dtype::Int32()),
            makeOutputSpecification(sensorFilterShape.shape(), array::Dtype::Int32())
        };
        registerImplementation(
            "friction-data",
            GetMultiImplementationFunction{
                [this, sensorFilterShape](
                    const std::optional<array::Array>&,
                    const std::optional<std::vector<array::Array>>& output) mutable -> std::vector<array::Array>
                {
                    const char* context = "friction-data";
                    requireFullOrEmptyOutput(output, 4, context);
                    _ensureContactCapacity(getRequestedContactCapacity(output, { 0, 1 }));
                    const array::Shape vectorContactShape(std::vector<int64_t>{ m_maximumContactDataCount, 3 });
                    std::vector<array::Array> slots = {
                        resolveOutputSlot(output, 0, m_buffers, m_buffers->frictionForce.data(), vectorContactShape,
                                          array::Dtype::Float32(), context),
                        resolveOutputSlot(output, 1, m_buffers, m_buffers->frictionPoint.data(), vectorContactShape,
                                          array::Dtype::Float32(), context),
                        resolveOutputSlot(output, 2, m_buffers, m_buffers->frictionCount.data(), sensorFilterShape,
                                          array::Dtype::Int32(), context),
                        resolveOutputSlot(output, 3, m_buffers, m_buffers->frictionStartIndex.data(), sensorFilterShape,
                                          array::Dtype::Int32(), context)
                    };
                    std::vector<array::ArrayWriteAccess> accesses = acquireOutputWrites(slots, context);
                    DLTensor frictionForceTensor = convertToDLTensor(slots[0], accesses[0]);
                    DLTensor frictionPointTensor = convertToDLTensor(slots[1], accesses[1]);
                    DLTensor frictionCountTensor = convertToDLTensor(slots[2], accesses[2]);
                    DLTensor frictionStartIndexTensor = convertToDLTensor(slots[3], accesses[3]);
                    details::ContactSelection selection;
                    selection.sensorPatterns = m_sensorStrings;
                    selection.filterPatterns = m_filterStrings;
                    selection.filtersPerSensor = m_filtersPerSensor;
                    details::readFilteredContacts(m_handle, selection, m_sensorPaths, true, &frictionForceTensor,
                                                  &frictionPointTensor, nullptr, nullptr, &frictionCountTensor,
                                                  &frictionStartIndexTensor);
                    return slots;
                } },
            frictionDataSpecifications);
    }
    else
    {
        // No max_contact_data_count or no filters: register as unsupported stubs.
        registerUnsupportedGet(*this, "contact-data");
        registerUnsupportedGet(*this, "friction-data");
    }

    // "raw-contact-data": unfiltered per-sensor contact data (7 outputs).
    // Always available when max_contact_data_count > 0 (no filters needed).
    if (maximumContactDataCount > 0)
    {
        int32_t contactCapacity = maximumContactDataCount;
        // Allocate 7 pre-allocated buffers for ovphysx_read_raw_contact_data.
        const array::Shape scalarContactShape(std::vector<int64_t>{ contactCapacity, 1 });
        const array::Shape vectorContactShape(std::vector<int64_t>{ contactCapacity, 3 });
        const array::Shape sensorShape(std::vector<int64_t>{ registeredSensorCount });
        // other_actor_ids is one entry per contact (max_contact_data_count),
        // not per sensor -- matches the legacy (max_c,) buffer shape.
        const array::Shape actorIdentifierShape(std::vector<int64_t>{ contactCapacity });
        const size_t scalarContactElementCount = scalarContactShape.size();
        const size_t vectorContactElementCount = vectorContactShape.size();
        const size_t sensorElementCount = sensorShape.size();
        m_buffers->rawForce.assign(scalarContactElementCount, 0.0f);
        m_buffers->rawPoint.assign(vectorContactElementCount, 0.0f);
        m_buffers->rawNormal.assign(vectorContactElementCount, 0.0f);
        m_buffers->rawSeparation.assign(scalarContactElementCount, 0.0f);
        m_buffers->rawCount.assign(sensorElementCount, 0);
        m_buffers->rawStartIndex.assign(sensorElementCount, 0);
        m_buffers->rawActorIdentifier.assign(scalarContactElementCount, 0);

        // Per-output specifications (shape + dtype) so the framework can pre-allocate a device buffer
        // per output on the DirectGPU lane (ovphysx requires a device-matching destination on each).
        std::vector<TensorSpecification> rawDataSpecifications = {
            makeOutputSpecification(scalarContactShape.shape(), array::Dtype::Float32()),
            makeOutputSpecification(vectorContactShape.shape(), array::Dtype::Float32()),
            makeOutputSpecification(vectorContactShape.shape(), array::Dtype::Float32()),
            makeOutputSpecification(scalarContactShape.shape(), array::Dtype::Float32()),
            makeOutputSpecification(sensorShape.shape(), array::Dtype::Int32()),
            makeOutputSpecification(sensorShape.shape(), array::Dtype::Int32()),
            makeOutputSpecification(actorIdentifierShape.shape(), array::Dtype::Int64())
        };
        registerImplementation(
            "raw-contact-data",
            GetMultiImplementationFunction{
                [this, sensorShape, deviceSlots = std::vector<std::optional<array::Array>>(7)](
                    const std::optional<array::Array>&,
                    const std::optional<std::vector<array::Array>>& output) mutable -> std::vector<array::Array>
                {
                    const char* context = "raw-contact-data";
                    // The public seven-output layout, on the host or, for a DirectGPU simulation, on the device.
                    requireFullOrEmptyOutput(output, 7, context);
                    _ensureContactCapacity(getRequestedContactCapacity(output, { 0, 1, 2, 3, 6 }));
                    const array::Device device = getDevice();
                    const bool hasOutput = output.has_value() && !output->empty();
                    const array::Shape scalarContactShape(std::vector<int64_t>{ m_maximumContactDataCount, 1 });
                    const array::Shape vectorContactShape(std::vector<int64_t>{ m_maximumContactDataCount, 3 });
                    const array::Shape actorIdentifierShape(std::vector<int64_t>{ m_maximumContactDataCount });
                    std::vector<array::Array> slots;
                    if (device.isCuda() && !hasOutput)
                    {
                        // The host staging buffers cannot hold device results, so a read without buffers of the
                        // caller's uses device ones that persist across reads rather than new ones every call.
                        slots = {
                            reusableDeviceBuffer(deviceSlots[0], scalarContactShape, array::Dtype::Float32(), device),
                            reusableDeviceBuffer(deviceSlots[1], vectorContactShape, array::Dtype::Float32(), device),
                            reusableDeviceBuffer(deviceSlots[2], vectorContactShape, array::Dtype::Float32(), device),
                            reusableDeviceBuffer(deviceSlots[3], scalarContactShape, array::Dtype::Float32(), device),
                            reusableDeviceBuffer(deviceSlots[4], sensorShape, array::Dtype::Int32(), device),
                            reusableDeviceBuffer(deviceSlots[5], sensorShape, array::Dtype::Int32(), device),
                            reusableDeviceBuffer(deviceSlots[6], actorIdentifierShape, array::Dtype::Int64(), device)
                        };
                    }
                    else
                    {
                        slots = { resolveOutputSlot(output, 0, m_buffers, m_buffers->rawForce.data(),
                                                    scalarContactShape, array::Dtype::Float32(), context),
                                  resolveOutputSlot(output, 1, m_buffers, m_buffers->rawPoint.data(),
                                                    vectorContactShape, array::Dtype::Float32(), context),
                                  resolveOutputSlot(output, 2, m_buffers, m_buffers->rawNormal.data(),
                                                    vectorContactShape, array::Dtype::Float32(), context),
                                  resolveOutputSlot(output, 3, m_buffers, m_buffers->rawSeparation.data(),
                                                    scalarContactShape, array::Dtype::Float32(), context),
                                  resolveOutputSlot(output, 4, m_buffers, m_buffers->rawCount.data(), sensorShape,
                                                    array::Dtype::Int32(), context),
                                  resolveOutputSlot(output, 5, m_buffers, m_buffers->rawStartIndex.data(), sensorShape,
                                                    array::Dtype::Int32(), context),
                                  resolveOutputSlot(output, 6, m_buffers, m_buffers->rawActorIdentifier.data(),
                                                    actorIdentifierShape, array::Dtype::Int64(), context) };
                    }
                    for (const array::Array& slot : slots)
                    {
                        if (slot.device() != device)
                        {
                            throw std::invalid_argument(
                                "raw-contact-data: output buffers must be on the device of the simulation");
                        }
                    }
                    // The engine writes the counts, start indices and actor identifiers itself, whatever the
                    // device, so no staging or splitting is needed and the checks of the outputs are the same ones.
                    std::vector<array::ArrayWriteAccess> accesses = acquireOutputWrites(slots, context);
                    DLTensor forceTensor = convertToDLTensor(slots[0], accesses[0]);
                    DLTensor pointTensor = convertToDLTensor(slots[1], accesses[1]);
                    DLTensor normalTensor = convertToDLTensor(slots[2], accesses[2]);
                    DLTensor separationTensor = convertToDLTensor(slots[3], accesses[3]);
                    DLTensor countTensor = convertToDLTensor(slots[4], accesses[4]);
                    DLTensor startTensor = convertToDLTensor(slots[5], accesses[5]);
                    DLTensor actorTensor = convertToDLTensor(slots[6], accesses[6]);
                    details::ContactSelection selection;
                    selection.sensorPatterns = m_sensorStrings;
                    selection.filterPatterns = m_filterStrings;
                    selection.filtersPerSensor = m_filtersPerSensor;
                    details::readRawContactsSeparately(m_handle, selection, m_sensorPaths, forceTensor, pointTensor,
                                                       normalTensor, separationTensor, countTensor, startTensor,
                                                       actorTensor);
                    return slots;
                } },
            rawDataSpecifications);
    }
    else
    {
        registerUnsupportedGet(*this, "raw-contact-data");
    }
}

void OvPhysxRigidContactEntityView::_ensureContactCapacity(int32_t requestedCapacity)
{
    // The contact query takes its record count from the tensors on each read, so a
    // larger caller buffer is adopted by updating the declared shapes only.
    if (requestedCapacity <= 0 || requestedCapacity == m_maximumContactDataCount || m_handle == OVPHYSX_INVALID_HANDLE)
    {
        return;
    }

    m_maximumContactDataCount = requestedCapacity;

    const size_t capacity = static_cast<size_t>(requestedCapacity);
    if (!m_buffers->contactForce.empty())
    {
        m_buffers->contactForce.resize(capacity);
        m_buffers->contactPoint.resize(capacity * 3);
        m_buffers->contactNormal.resize(capacity * 3);
        m_buffers->contactSeparation.resize(capacity);
        m_buffers->frictionForce.resize(capacity * 3);
        m_buffers->frictionPoint.resize(capacity * 3);
    }
    if (!m_buffers->rawForce.empty())
    {
        m_buffers->rawForce.resize(capacity);
        m_buffers->rawPoint.resize(capacity * 3);
        m_buffers->rawNormal.resize(capacity * 3);
        m_buffers->rawSeparation.resize(capacity);
        m_buffers->rawActorIdentifier.resize(capacity);
    }

    // The frontend sizes its own device allocations from these hints, so they have to track the binding
    // or the next read would hand back the previous capacity and undo the caller's choice.
    const std::vector<int64_t> scalarShape = { requestedCapacity, 1 };
    const std::vector<int64_t> vectorShape = { requestedCapacity, 3 };
    const std::vector<int64_t> actorIdentifierShape = { requestedCapacity };
    const std::vector<int64_t> sensorFilterShape = { m_sensorCount, m_filterCount };
    const std::vector<int64_t> sensorShape = { m_sensorCount };
    _setImplementationOutputShapeHints(
        "contact-data", ImplementationKind::eGet,
        { scalarShape, vectorShape, vectorShape, scalarShape, sensorFilterShape, sensorFilterShape });
    _setImplementationOutputShapeHints(
        "friction-data", ImplementationKind::eGet, { vectorShape, vectorShape, sensorFilterShape, sensorFilterShape });
    _setImplementationOutputShapeHints(
        "raw-contact-data", ImplementationKind::eGet,
        { scalarShape, vectorShape, vectorShape, scalarShape, sensorShape, sensorShape, actorIdentifierShape });
}

array::Device OvPhysxRigidContactEntityView::getDevice() const noexcept
{
    return resolveOvPhysxDevice(*this);
}

OvPhysxRigidContactEntityView::~OvPhysxRigidContactEntityView() = default;

} // namespace physx
} // namespace physics_engines
} // namespace isaacsim

OVPHYSX_DEPRECATED_CALL_END
