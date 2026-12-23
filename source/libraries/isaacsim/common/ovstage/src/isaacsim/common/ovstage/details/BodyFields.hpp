// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/common/ovstage/details/TransformAccess.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <algorithm>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim::common::ovstage::details
{
namespace interfaces = isaacsim::common::interfaces;
namespace arrays = isaacsim::common::array;

inline bool isBodyField(std::string_view name)
{
    return interfaces::details::isPackedWorldPose(name) || !interfaces::details::authoredMassField(name).empty();
}

/**
 * @brief Derives the packed world poses and mass properties of rigid bodies from the data that a reader returns, such
 * as a simulation's published state at one time or a participant's activation.
 * @details A field the reader stores is returned as it is; otherwise poses come from the prims' transform columns and
 * masses from their authored mass properties. A generated pose edit records the one local matrix update to submit
 * through the same provider.
 */
class BodyFieldData final : public interfaces::IData
{
public:
    using Time = std::optional<interfaces::Timestamp>;
    using Read = std::function<interfaces::Result<interfaces::Values>(const interfaces::Query&, std::string_view, Time)>;

    BodyFieldData(const interfaces::IData& source, Read read, Time time)
        : m_source(source), m_read(std::move(read)), m_time(time)
    {
    }

    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view name,
                                                Time = std::nullopt) const override
    {
        return m_read(paths, name, m_time);
    }

    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view name,
                                   interfaces::Values values,
                                   Time = std::nullopt) override
    {
        edit.emplace(interfaces::AttributeWrite{ paths, std::string(name), std::move(values) });
        return {};
    }

    interfaces::Result<interfaces::Values> readField(const interfaces::Query& paths, std::string_view name) const
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Simulation.readBodyField");
        auto stored = read(paths, name);
        if (stored || interfaces::details::getAbsence(stored.getError()) != interfaces::details::Absence::eAttribute)
        {
            return stored;
        }
        auto selection = read(paths, "usd-path");
        if (!selection)
        {
            return interfaces::Unexpected(selection.getError());
        }
        const auto& selected = std::get<interfaces::Values::StringList>(selection.getValue().getStorage());
        auto mixed = _hasPublishedRows(selected, name);
        if (!mixed)
        {
            return interfaces::Unexpected(mixed.getError());
        }
        if (mixed.getValue())
        {
            const bool pose = interfaces::details::isPackedWorldPose(name);
            const int64_t width = pose ? 7 : 1;
            auto rows =
                arrays::empty(arrays::Shape({ static_cast<int64_t>(selected.size()), width }), arrays::Dtype::Float32());
            for (size_t index = 0; index < selected.size(); ++index)
            {
                auto row = readField(interfaces::Query(selected[index]), name);
                if (!row)
                {
                    return interfaces::Unexpected(row.getError());
                }
                const auto* numbers = std::get_if<arrays::Array>(&row.getValue().getStorage());
                if (!numbers || numbers->size() != static_cast<size_t>(width))
                {
                    return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                                                      "Incompatible published body field shape" });
                }
                rows.set(static_cast<int64_t>(index),
                         numbers->reshape(arrays::Shape({ width })).toDtype(arrays::Dtype::Float32()));
            }
            return interfaces::Values(std::move(rows));
        }
        if (interfaces::details::isPackedWorldPose(name))
        {
            return readPackedWorldPoses(*this, selected);
        }
        auto values = interfaces::details::readAuthoredMasses(*this, paths, interfaces::details::authoredMassField(name));
        if (!values)
        {
            return interfaces::Unexpected(std::move(values.getError()));
        }
        return interfaces::Values(name == "rigid-body:inv-masses" ? interfaces::details::inverseMass(values.getValue()) :
                                                                    std::move(values.getValue()));
    }

    interfaces::Result<void> planWrite(const interfaces::Query& paths, std::string_view name, interfaces::Values values)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Simulation.writeBodyField");
        auto stored = read(paths, name);
        if (!stored && interfaces::details::getAbsence(stored.getError()) != interfaces::details::Absence::eAttribute)
        {
            return interfaces::Unexpected(stored.getError());
        }
        if (!stored)
        {
            auto selection = read(paths, "usd-path");
            if (!selection)
            {
                return interfaces::Unexpected(selection.getError());
            }
            const auto& selected = std::get<interfaces::Values::StringList>(selection.getValue().getStorage());
            auto mixed = _hasPublishedRows(selected, name);
            if (!mixed)
            {
                return interfaces::Unexpected(mixed.getError());
            }
            if (mixed.getValue())
            {
                return interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eNotSupported,
                                        "A body edit must select either published fields or stage-backed fields" });
            }
            if (interfaces::details::isPackedWorldPose(name))
            {
                const auto* supplied = std::get_if<arrays::Array>(&values.getStorage());
                if (!supplied)
                {
                    return interfaces::Unexpected(
                        interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Expected numeric poses" });
                }
                return writePackedWorldPoses(*this, selected, *supplied);
            }
        }
        if (!interfaces::details::isPackedWorldPose(name))
        {
            if (!stored && name == "rigid-body:inv-masses")
            {
                return interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eNotSupported, "Derived inverse mass is read-only" });
            }
            if (!stored)
            {
                name = interfaces::details::authoredMassField(name);
                const auto* supplied = std::get_if<arrays::Array>(&values.getStorage());
                if (!supplied)
                {
                    return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                                                      "Expected numeric masses or densities" });
                }
                values = interfaces::Values(supplied->toDtype(arrays::Dtype::Float32()));
                values.setTypeName("float");
            }
            return write(paths, name, std::move(values));
        }
        const auto* supplied = std::get_if<arrays::Array>(&values.getStorage());
        if (!supplied || supplied->ndim() != 2 ||
            (supplied->shape()[1] != 3 && supplied->shape()[1] != 4 && supplied->shape()[1] != 7))
        {
            return interfaces::Unexpected(interfaces::Status{
                interfaces::StatusCode::eInvalidArgument, "Expected rows of positions, quaternions, or full poses" });
        }
        const auto* numeric = std::get_if<arrays::Array>(&stored.getValue().getStorage());
        if (!numeric || numeric->ndim() != 2 || numeric->shape()[1] != 7 ||
            (supplied->shape()[0] != 1 && supplied->shape()[0] != numeric->shape()[0]))
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                                              "Expected the published pose shape (N, 7)" });
        }
        auto merged = numeric->copy();
        const auto width = supplied->shape()[1];
        merged.set({ arrays::slice(), width == 4 ? arrays::slice(3, 7) : arrays::slice(0, width) }, *supplied);
        interfaces::Values result(std::move(merged));
        result.setTypeName(stored.getValue().getTypeName());
        return write(paths, name, std::move(result));
    }

    std::optional<interfaces::AttributeWrite> edit;

private:
    // A failed scalar read can hide published rows in an otherwise stage-backed selection.
    interfaces::Result<bool> _hasPublishedRows(const std::vector<std::string>& paths, std::string_view name) const
    {
        if (paths.size() < 2)
        {
            return false;
        }
        const std::unordered_set<std::string> unique(paths.begin(), paths.end());
        if (unique.size() == 1)
        {
            return false;
        }
        const auto table = m_source.readAttributes(
            interfaces::Query(std::vector<std::string>(unique.begin(), unique.end())), { std::string(name) }, m_time);
        if (!table)
        {
            return interfaces::Unexpected(table.getError());
        }
        const auto* column = table.getValue().find(name);
        if (!column)
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError,
                                                              "Missing column in the published body data" });
        }
        return std::any_of(column->rows.begin(), column->rows.end(), [](const auto& row) { return row.has_value(); });
    }

    const interfaces::IData& m_source;
    Read m_read;
    Time m_time;
};
} // namespace isaacsim::common::ovstage::details
