// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "details/SchemaRegistration.hpp"

#include <isaacsim/usd/openusd/Usd.hpp>
#include <pxr/base/tf/token.h>
#include <pxr/base/tf/type.h>
#include <pxr/pxr.h>
#include <pxr/usd/usd/schemaRegistry.h>
#include <pxr/usd/usd/typed.h>

#include <string>
#include <unordered_set>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace openusd
{
namespace
{

// Hierarchy expansion uses the existing USD schema registry.
// Only registered USD schema names enter the columns; C++ type names and the
// TfType root are not schema membership. No order of this set is a public promise.
void appendHierarchy(const PXR_NS::TfType& type, const PXR_NS::TfToken& instanceName, std::unordered_set<std::string>& names)
{
    std::vector<PXR_NS::TfType> ancestors;
    type.GetAllAncestorTypes(&ancestors);
    for (const auto& ancestor : ancestors)
    {
        const auto name = PXR_NS::UsdSchemaRegistry::GetSchemaTypeName(ancestor);
        if (name.IsEmpty())
        {
            continue;
        }
        names.insert(name.GetString());
        if (!instanceName.IsEmpty() && PXR_NS::UsdSchemaRegistry::IsMultipleApplyAPISchema(ancestor))
        {
            names.insert(name.GetString() + ":" + instanceName.GetString());
        }
    }
}

} // namespace

std::vector<std::string> getPrimTypeHierarchy(const std::string& typeName)
{
    details::ensureSchemasRegistered();
    const auto type = PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken(typeName));
    if (type.IsUnknown() || !type.IsA(PXR_NS::TfType::Find<PXR_NS::UsdTyped>()))
    {
        return {};
    }
    std::unordered_set<std::string> names;
    appendHierarchy(type, PXR_NS::TfToken(), names);
    return { names.begin(), names.end() };
}

std::vector<std::string> getSchemaHierarchy(const std::vector<std::string>& appliedSchemas)
{
    details::ensureSchemasRegistered();
    std::unordered_set<std::string> names;
    for (const auto& schema : appliedSchemas)
    {
        // The native parser preserves the entire instance suffix, including
        // namespaces such as CollectionAPI:robot:sensors.
        const auto parsed = PXR_NS::UsdSchemaRegistry::GetTypeNameAndInstance(PXR_NS::TfToken(schema));
        const auto type = PXR_NS::UsdSchemaRegistry::GetAPITypeFromSchemaTypeName(parsed.first);
        if (type.IsUnknown())
        {
            continue;
        }
        appendHierarchy(type, parsed.second, names);
    }
    return { names.begin(), names.end() };
}

} // namespace openusd
} // namespace usd
} // namespace isaacsim
