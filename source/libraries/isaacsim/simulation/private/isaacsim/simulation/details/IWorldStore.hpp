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
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/details/NativeOutputAttribution.hpp>
#include <isaacsim/simulation/details/OrdinalMapping.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @class IWorldStore
 * @brief Ordinal-addressed attribute storage that a LocalExecution publishes participant output into.
 * @details Values are stored at ordinals and become readable once the write floor covers them. A store may keep
 * only the latest value of each attribute; a read at an ordinal older than a retained later value then fails with
 * StatusCode::eOutOfRange. The host serializes write(), advanceWriteFloor() and beginExclusiveUse(), and excludes
 * reads while it writes.
 */
class IWorldStore
{
public:
    /**
     * @brief Checks that a write of explicit paths would be accepted, without storing anything.
     *
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values to write, one row per path.
     *
     * @return The result of the interfaces::Query overload.
     */
    interfaces::Result<void> checkWrite(const interfaces::Paths& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& values) const
    {
        return checkWrite(interfaces::Query(paths), attribute, values);
    }
    /**
     * @brief Stores one attribute of explicit paths at an ordinal above the write floor.
     *
     * @param[in] paths Prims to write; a path may appear once.
     * @param[in] attribute Attribute name.
     * @param[in] values Values to write, one row per path.
     * @param[in] ordinal Ordinal to store at.
     *
     * @return The result of the interfaces::Query overload.
     */
    interfaces::Result<void> write(const interfaces::Paths& paths,
                                   std::string_view attribute,
                                   const interfaces::Values& values,
                                   uint64_t ordinal)
    {
        return write(interfaces::Query(paths), attribute, values, ordinal);
    }

    /**
     * @brief Reads one attribute of explicit paths as of an ordinal at or below the write floor.
     *
     * @param[in] paths Prims to read; values follow their order.
     * @param[in] attribute Attribute name.
     * @param[in] ordinal Ordinal to read at.
     *
     * @return The result of the interfaces::Query overload.
     */
    interfaces::Result<interfaces::Values> read(const interfaces::Paths& paths,
                                                std::string_view attribute,
                                                uint64_t ordinal) const
    {
        return read(interfaces::Query(paths), attribute, ordinal);
    }

    /**
     * @brief Destroys the store.
     */
    virtual ~IWorldStore() = default;

    /**
     * @brief Reads one attribute, one value per path, as of an ordinal at or below the write floor.
     *
     * @param[in] paths Prims to read; values follow their order, including repeated paths.
     * @param[in] attribute Attribute name.
     * @param[in] ordinal Ordinal to read at.
     *
     * @return The values, or the failure; StatusCode::eOutOfRange if the ordinal is above the floor or a newer
     * value is retained.
     */
    virtual interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                        std::string_view attribute,
                                                        uint64_t ordinal) const = 0;

    /**
     * @brief Reads several numeric attributes of the selected prims together, as of one ordinal at or below the floor.
     * @details Optional store capability. Each row keeps its own shape; a selected prim that lacks an attribute has no
     * value in that attribute's row. The table's time is left for the caller, which maps ordinals to times.
     *
     * @param[in] paths Prims to read: explicit paths, each once, or filters.
     * @param[in] attributes Attribute names, each once.
     * @param[in] ordinal Ordinal to read at.
     *
     * @return The table, or the failure; StatusCode::eNotSupported from the default implementation.
     */
    virtual interfaces::Result<interfaces::AttributeTable> readAttributes(const interfaces::Query& /*paths*/,
                                                                          const std::vector<std::string>& /*attributes*/,
                                                                          uint64_t /*ordinal*/) const
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eNotSupported, "Multi-attribute reads are unavailable", {} });
    }

    /**
     * @brief Checks that a write would be accepted, without storing anything.
     *
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values to write, one row per path.
     *
     * @return Success, or the failure write() would report for these arguments at a valid ordinal.
     */
    virtual interfaces::Result<void> checkWrite(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                const interfaces::Values& values) const = 0;

    /**
     * @brief Stores one attribute, one value per path, at an ordinal above the write floor.
     *
     * @param[in] paths Prims to write; a path may appear once.
     * @param[in] attribute Attribute name.
     * @param[in] values Values to write, one row per path.
     * @param[in] ordinal Ordinal to store at.
     *
     * @return Success, or the failure.
     */
    virtual interfaces::Result<void> write(const interfaces::Query& paths,
                                           std::string_view attribute,
                                           const interfaces::Values& values,
                                           uint64_t ordinal) = 0;

    /**
     * @brief Get the identity used to check for conflicting writes.
     * @param[in] attribute Attribute requested by the caller.
     * @return A view of the storage name, or @p attribute if it already names the storage.
     */
    virtual std::string_view getWriteAttributeName(std::string_view attribute) const noexcept
    {
        return attribute;
    }

    /**
     * @brief Checks all columns of an atomic write without storing any.
     * @param[in] writes Attribute values to check, each with an explicit path list.
     * @return Success, the validation failure, or StatusCode::eNotSupported if batching is unavailable.
     */
    virtual interfaces::Result<void> checkWriteBatch(const std::vector<interfaces::AttributeWrite>& /*writes*/) const
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eNotSupported, "Atomic attribute writes are unavailable", {} });
    }

    /**
     * @brief Stores all columns of a write at one unsealed ordinal.
     * @details A validation failure stores nothing. If a storage failure occurs during mutation, the caller must
     * keep the failed ordinal and later ordinals unsealed.
     * @param[in] writes Attribute values to store, each with an explicit path list.
     * @param[in] ordinal Ordinal above the write floor.
     * @return Success, the failure, or StatusCode::eNotSupported if batching is unavailable.
     */
    virtual interfaces::Result<void> writeBatch(const std::vector<interfaces::AttributeWrite>& /*writes*/,
                                                uint64_t /*ordinal*/)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eNotSupported, "Atomic attribute writes are unavailable", {} });
    }

    /**
     * @brief Clones a runtime prim subtree to each target path at an unsealed ordinal.
     * @details Optional store capability. The default implementation always fails.
     *
     * @param[in] source Path of the subtree root to clone.
     * @param[in] targets Paths of the new subtree roots.
     * @param[in] ordinal Ordinal to publish the clones at.
     *
     * @return Success, or the failure; StatusCode::eNotSupported from the default implementation.
     */
    virtual interfaces::Result<void> clone(const std::string& /*source*/,
                                           const std::vector<std::string>& /*targets*/,
                                           uint64_t /*ordinal*/)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eNotSupported, "Runtime cloning is unavailable", {} });
    }

    /**
     * @brief Removes the listed runtime prims at an unsealed ordinal.
     * @details Optional store capability. The default implementation always fails.
     *
     * @param[in] paths Prims to remove.
     * @param[in] ordinal Ordinal to publish the removal at.
     *
     * @return Success, or the failure; StatusCode::eNotSupported from the default implementation.
     */
    virtual interfaces::Result<void> removePrims(const std::vector<std::string>& /*paths*/, uint64_t /*ordinal*/)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eNotSupported, "Runtime prim removal is unavailable", {} });
    }

    /**
     * @brief Gets the write floor, the ordinal through which values are sealed.
     *
     * @return The write floor, or the failure.
     */
    virtual interfaces::Result<uint64_t> getWriteFloor() const = 0;

    /**
     * @brief Seals every value stored at or below an ordinal.
     *
     * @param[in] ordinal New write floor; an ordinal at or below the floor leaves it unchanged.
     *
     * @return Success, or the failure.
     */
    virtual interfaces::Result<void> advanceWriteFloor(uint64_t ordinal) = 0;

    /**
     * @brief Seals every value stored at or below an ordinal, where only writes through the store, and the native
     * outputs recorded with recordNativeOutput(), lie in the ordinals the seal covers.
     * @details So a store that reports publication ordinals can tell them without reading. Nothing else may write the
     * stage during exclusive use: no view, Python participant or holder of a borrowed stage writes it directly, only
     * native participants inside their activations. The default implementation calls advanceWriteFloor().
     *
     * @param[in] ordinal New write floor; an ordinal at or below the floor leaves it unchanged.
     *
     * @return Success, or the failure.
     */
    virtual interfaces::Result<void> sealStoreWrites(uint64_t ordinal)
    {
        return advanceWriteFloor(ordinal);
    }

    /**
     * @brief Records that a native participant wrote, or may have written, its output at an ordinal, before any seal
     * covers it.
     * @details The default implementation does nothing.
     *
     * @param[in] ordinal Output ordinal.
     * @param[in] facts What the output may have written.
     */
    virtual void recordNativeOutput(uint64_t /*ordinal*/,
                                    ::isaacsim::common::ovstage::details::NativeOutputFacts /*facts*/)
    {
    }

    /**
     * @brief Reports whether a write that may have removed prims or attribute values, such as a removal, lies at or
     * after an ordinal, sealed or not.
     * @details Before it records a native output that writes to existing prims, the host asks it from the input start
     * of the participant's first activation after its previous output that wrote scene input. Outputs recorded as
     * ::isaacsim::common::ovstage::ForeignWriteKind::eRecreatedValues remove nothing and do not count. The default
     * implementation always reports true.
     *
     * @param[in] ordinal Oldest ordinal to consider.
     *
     * @return True if such a write may lie at or after @p ordinal, or the store cannot tell.
     */
    virtual bool hasPresenceChangeSince(uint64_t /*ordinal*/) const
    {
        return true;
    }

    /**
     * @brief Takes exclusive use of the underlying storage, so other writers cannot consume ordinals.
     * @details Called once, before the host first advances the floor. Exclusive use lasts until
     * endExclusiveUse() or the store is destroyed.
     *
     * @return Success, or the failure.
     */
    virtual interfaces::Result<void> beginExclusiveUse() = 0;

    /**
     * @brief Ends exclusive use taken by beginExclusiveUse(), so other writers may author the storage again.
     * @details Called by the host once it will no longer write; has no effect without exclusive use.
     */
    virtual void endExclusiveUse() = 0;

    /**
     * @brief Withdraws the access through which code outside the simulation reaches its run over the storage.
     * @details Called by the host when it closes, together with endExclusiveUse(), so another simulation may take the
     * storage. A store without such access does nothing.
     */
    virtual void releaseRunAccess()
    {
    }

    /**
     * @brief Gets the access through which code outside the simulation reaches its run over the storage, for
     * comparison only.
     * @return The access registered for the storage, at the address of its ::isaacsim::usd::ovstage::IRunAccess, which
     * the store keeps alive, also after releaseRunAccess(); null for a store without such access.
     */
    virtual std::shared_ptr<const void> getRunAccess() const
    {
        return nullptr;
    }

    /**
     * @brief Records the run's mapping from simulation time to ordinals, for code outside the simulation that reads
     * what it published.
     * @details Called by the host under its lock when it fixes the mapping at the first start and each time the
     * mapping grows, before any ordinal that only the new mapping covers is sealed. A store without such readers does
     * nothing.
     * @param[in] mapping The run's mapping.
     */
    virtual void recordTimeMapping(const OrdinalMapping& /*mapping*/) noexcept
    {
    }

    /**
     * @brief Gets the native OVStage stage, if the store is one.
     * @details A host passes it to participants that implement isaacsim::common::ovstage::IOrdinalParticipant.
     *
     * @return The native stage, or no value if the store is not backed by OVStage.
     */
    virtual std::optional<::isaacsim::common::ovstage::NativeStage> getNativeStage() const
    {
        return std::nullopt;
    }

    /**
     * @brief Populates the stage with the population a native participant names, sealing what it writes.
     * @details Called before the host reserves initialization ordinals, for each native participant that names a
     * population.
     * A store that exposes a native stage implements it; the default fails such a start. Applying a population that is
     * already applied, or to a store that was not populated from USD, succeeds without writing.
     *
     * @param[in] name Name the population is registered under; see
     * isaacsim::common::ovstage::IOrdinalParticipant::getStagePopulation().
     *
     * @return Success, or the failure; StatusCode::eNotSupported from the default implementation.
     */
    virtual interfaces::Result<void> applyPopulation(const std::string& /*name*/)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eNotSupported, "Stage population is unavailable", {} });
    }
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
