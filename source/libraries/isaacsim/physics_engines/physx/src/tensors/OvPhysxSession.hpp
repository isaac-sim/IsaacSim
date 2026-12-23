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

#pragma once

#include <dlpack/dlpack.h>
#include <ovphysx/ovphysx.h>
#include <ovphysx/ovphysx_legacy_types.h>
#include <ovstage/ovstage.h>

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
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

// The attached stage is how a view turns a group's prim handles into the path
// strings its row order is keyed by. The adapter registers the stage it borrows.
void registerAttachedStage(ovphysx_instance_handle_t handle, ovstage_instance_t* stage, bool directGpu);
void unregisterAttachedStage(ovphysx_instance_handle_t handle);

// True when g_kKDescriptors can produce this consumer tensor. Every other tensor
// type keeps its legacy binding.
bool isSessionTensor(ovphysx_tensor_type_t type);

struct SessionLayout
{
    bool present{ false };
    bool hasUniformRows{ false };
    // Columns were omitted because the selection is not scene-inserted.
    // `shape[0]` is the prim count; the remaining extents are placeholders.
    bool deferred{ false };
    bool uint8{ false };
    bool int32{ false };
    std::vector<int64_t> shape;
};

// Names and the fixed-base flag for one articulation view. DOF and link names
// follow dofJointPath and linkPath. Joint names stay on a temporary binding:
// no joint-order column is published, and get_joint_indices is part of the
// public surface.
struct ArticulationIdentity
{
    std::vector<std::string> dofNames;
    std::vector<std::string> linkNames;
    std::vector<std::string> jointNames;
    std::vector<std::string> primPaths;
    bool fixedBase{ false };
    int maxDofs{ 0 };
    int maxLinks{ 0 };
};

ArticulationIdentity readArticulationIdentity(ovphysx_instance_handle_t handle,
                                              const std::string& pattern,
                                              const std::optional<std::vector<std::string>>& resolvedPaths);

// Resolves each pattern with a session query, natural-sorts that pattern's
// matches, and concatenates them in list order. The first pattern to name a
// prim owns its row.
std::vector<std::string> resolveSessionPatterns(ovphysx_instance_handle_t handle,
                                                ovphysx_tensor_type_t type,
                                                const std::vector<std::string>& patterns);

// Opens a selection query, reads a host column when the inner dimensions are
// data-dependent, and records the row order the first time `rowPaths` is empty.
// `present` is false when the selection matches nothing.
SessionLayout discoverSessionTensor(ovphysx_instance_handle_t handle,
                                    ovphysx_tensor_type_t type,
                                    const std::string& pattern,
                                    const std::optional<std::vector<std::string>>& resolvedPaths,
                                    std::vector<std::string>& rowPaths);

// Construction-scoped discovery for one view. All implementations with the same
// query target and order probe share a deferred count until the scene epoch changes.
// The borrowed selection and row-path storage must outlive this object.
class SessionTensorDiscovery
{
public:
    SessionTensorDiscovery(ovphysx_instance_handle_t handle,
                           const std::string& pattern,
                           const std::optional<std::vector<std::string>>& resolvedPaths,
                           std::vector<std::string>& rowPaths);

    SessionLayout discover(ovphysx_tensor_type_t type);

private:
    ovphysx_instance_handle_t m_handle;
    const std::string& m_pattern;
    const std::optional<std::vector<std::string>>& m_resolvedPaths;
    std::vector<std::string>& m_rowPaths;
    uint64_t m_sceneEpoch{ 0 };
    std::map<std::pair<ovphysx_query_target_t, std::string>, int64_t> m_deferredCounts;
};

class SessionReadCache;

// Owns reusable selectors for one tensor implementation.
std::shared_ptr<SessionReadCache> createSessionReadCache(ovphysx_instance_handle_t handle, ovphysx_tensor_type_t type);

// Packs one read into `destination`, which already has the published shape.
// `rowPaths` is the consumer row order. Missing rows stay zero.
void readSessionTensor(SessionReadCache& cache, const std::vector<std::string>& rowPaths, DLTensor& destination);

// Invalidates a rigid-body velocity snapshot taken with its pose. An enqueued
// or completed step, a warmup, and every session write move the epoch, so the
// snapshot cannot outlive the state it was read from.
void advanceSessionEpoch();

// Current epoch. A paired velocity snapshot is valid while this is unchanged.
uint64_t sessionEpoch();

// Advances the scene epoch, and the session epoch with it. A step, a warmup and a
// stage attach or detach can insert prims into the scene, so an unresolved view
// retries discovery only after this moves. A tensor write does not move it.
void advanceSceneEpoch();

// Current scene epoch.
uint64_t sceneEpoch();

// Runs ovphysx_warmup, a real simulate+fetch, and advances the scene epoch.
ovphysx_result_t warmupSession(ovphysx_instance_handle_t handle);

// Copies bytes between host and device buffers, in the direction the two devices give.
void copySessionBytes(void* destination, DLDevice destinationDevice, const void* source, DLDevice sourceDevice, size_t bytes);

// Reads rigid-body pose and velocity through one `ovphysx_read`. `cache` is the
// pose tensor's cache; both tensors share its rigid-body query.
void readRigidBodyPoseAndVelocity(SessionReadCache& cache,
                                  const std::vector<std::string>& rowPaths,
                                  DLTensor& pose,
                                  DLTensor& velocity);

// Flat pose, velocity, and scalar reads can pack into a device destination.
// Other flat reads and byte-valued flags still gather on the host.
bool sessionFlatReadAcceptsDevice(ovphysx_tensor_type_t type);

// Live joint state and position targets can be packed and written on DirectGPU.
bool sessionDofAcceptsDevice(ovphysx_tensor_type_t type);

// Writes `source`, a full [N, ...] tensor in `rowPaths` order. A non-null
// `indices` array (int32, length `indexCount`) writes only those rows; the
// query contains only those prims, so other rows are left alone.
void writeSessionTensor(ovphysx_instance_handle_t handle,
                        ovphysx_tensor_type_t type,
                        const std::vector<std::string>& rowPaths,
                        const DLTensor& source,
                        const int32_t* indices,
                        int64_t indexCount);

// Copies an int32 index buffer to the host. A GPU selection is walked by path
// on the host, so the device pointer cannot be read in place.
std::vector<int32_t> hostIndices(const void* data, DLDevice device, int64_t count);

// DirectGPU omits articulation columns until one simulate+fetch has completed.
// ovphysx_warmup is that step. Every GPU view runs it once while it is constructed,
// and a caller read that still sees an empty selection runs it before querying again.
void settleDirectGpuColumns(ovphysx_instance_handle_t handle);

// True when the attached stage was created with DirectGPU readback suppressed.
bool sessionUsesDirectGpu(ovphysx_instance_handle_t handle);

// `indices == nullptr` addresses every row. Nonzero `wake` wakes; zero sleeps.
// DirectGPU disables sleeping: a wake does nothing and a sleep throws.
void writeWake(ovphysx_instance_handle_t handle,
               const std::vector<std::string>& rowPaths,
               const int32_t* indices,
               int64_t indexCount,
               bool wake);

struct ContactSelection
{
    std::vector<std::string> sensorPatterns;
    std::vector<std::string> filterPatterns;
    uint32_t filtersPerSensor{ 0 };
};

struct ContactDiscovery
{
    bool present{ false };
    int32_t sensorCount{ 0 };
    int32_t filterCount{ 0 };
    std::vector<std::string> sensorPaths;
};

ContactDiscovery discoverContacts(ovphysx_instance_handle_t handle, const ContactSelection& selection);

// Fills a dense [S, 3] or [S, F, 3] float32 tensor. `normalMatrix` selects the
// per-filter normal force matrix; otherwise the net normal force.
void readContactForces(ovphysx_instance_handle_t handle,
                       const ContactSelection& selection,
                       const std::vector<std::string>& sensorPaths,
                       bool normalMatrix,
                       DLTensor& destination);

// Packs filtered normal (`friction == false`) or friction contacts into the
// flat buffers the contact view already publishes. Pointers the family does not
// use may be null. Throws when the contacts do not fit the destination capacity.
void readFilteredContacts(ovphysx_instance_handle_t handle,
                          const ContactSelection& selection,
                          const std::vector<std::string>& sensorPaths,
                          bool friction,
                          DLTensor* force,
                          DLTensor* point,
                          DLTensor* normal,
                          DLTensor* separation,
                          DLTensor* counts,
                          DLTensor* starts);

// Packs raw contacts in the layout of the public seven-output read: separate per-sensor `counts` and `starts`
// (int32 [S]) and the other body of each contact in `actors` (int64 [C]). The destinations may be host or device
// tensors, so this needs no staging or splitting by the caller. Contacts past the capacity of the tensors are dropped,
// and the counts and starts describe only the ones that were written.
void readRawContactsSeparately(ovphysx_instance_handle_t handle,
                               const ContactSelection& selection,
                               const std::vector<std::string>& sensorPaths,
                               DLTensor& force,
                               DLTensor& point,
                               DLTensor& normal,
                               DLTensor& separation,
                               DLTensor& counts,
                               DLTensor& starts,
                               DLTensor& actors);

// Number of SDF shapes the pattern resolves, or a null optional when the query
// cannot be opened.
std::optional<int32_t> discoverSdfShapeCount(ovphysx_instance_handle_t handle, const std::string& pattern);

// Evaluates an SDF query into `out` in ovphysx's (gradient x, y, z, distance)
// order. `points` is [N, Q, 3] and `out` is [N, Q, 4], both CUDA float32.
void evaluateSdf(ovphysx_instance_handle_t handle, const std::string& pattern, const DLTensor& points, DLTensor& out);

} // namespace details
} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
