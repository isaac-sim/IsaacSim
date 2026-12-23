// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "details/SchemaRegistration.hpp"
#include "details/UsdHelpers.hpp"

#include <isaacsim/usd/openusd/Schemas.hpp>
#include <pxr/base/tf/token.h>
#include <pxr/base/tf/type.h>
#include <pxr/base/vt/value.h>
#include <pxr/pxr.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/usd/primDefinition.h>
#include <pxr/usd/usd/schemaBase.h>
#include <pxr/usd/usd/schemaRegistry.h>
#include <pxr/usd/usd/stage.h>

#include <algorithm>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace openusd
{
bool canApplyApiSchema(const std::string& typeName, const std::string& apiSchema)
{
    details::ensureSchemasRegistered();
    const auto type = PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken(typeName));
    if (type.IsUnknown() || !PXR_NS::UsdSchemaRegistry::IsConcrete(type))
    {
        throw std::invalid_argument("Unknown concrete schema: " + typeName);
    }
    const auto separator = apiSchema.find(':');
    const auto apiType =
        PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken(apiSchema.substr(0, separator)));
    if (apiType.IsUnknown() || !PXR_NS::UsdSchemaRegistry::IsAppliedAPISchema(apiType) ||
        (PXR_NS::UsdSchemaRegistry::IsMultipleApplyAPISchema(apiType) != (separator != std::string::npos)))
    {
        throw std::invalid_argument("Invalid applied schema: " + apiSchema);
    }
    const auto stage = PXR_NS::UsdStage::CreateInMemory();
    const auto prim = stage->DefinePrim(PXR_NS::SdfPath("/Schema"), PXR_NS::TfToken(typeName));
    return separator == std::string::npos ? prim.CanApplyAPI(apiType) :
                                            prim.CanApplyAPI(apiType, PXR_NS::TfToken(apiSchema.substr(separator + 1)));
}

std::vector<SchemaAttribute> getSchemaAttributes(const std::string& typeName,
                                                 const std::vector<std::string>& appliedSchemas)
{
    details::ensureSchemasRegistered();
    const auto type = PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken(typeName));
    if (type.IsUnknown() || !PXR_NS::UsdSchemaRegistry::IsConcrete(type))
    {
        throw std::invalid_argument("Unknown concrete schema: " + typeName);
    }
    const auto stage = PXR_NS::UsdStage::CreateInMemory();
    auto prim = stage->DefinePrim(PXR_NS::SdfPath("/Schema"), PXR_NS::TfToken(typeName));
    for (const auto& schema : appliedSchemas)
    {
        const auto separator = schema.find(':');
        const auto apiType =
            PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken(schema.substr(0, separator)));
        if (apiType.IsUnknown() || !PXR_NS::UsdSchemaRegistry::IsAppliedAPISchema(apiType) ||
            (PXR_NS::UsdSchemaRegistry::IsMultipleApplyAPISchema(apiType) != (separator != std::string::npos)))
        {
            throw std::invalid_argument("Invalid applied schema: " + schema);
        }
        const bool applied = separator == std::string::npos ?
                                 prim.ApplyAPI(apiType) :
                                 prim.ApplyAPI(apiType, PXR_NS::TfToken(schema.substr(separator + 1)));
        if (!applied)
        {
            throw std::invalid_argument("Cannot apply schema: " + schema);
        }
    }
    std::vector<SchemaAttribute> result;
    for (const auto& attribute : prim.GetAttributes())
    {
        SchemaAttribute definition{ attribute.GetName().GetString(), attribute.GetTypeName().GetAsToken().GetString(),
                                    std::nullopt };
        if (attribute.HasValue())
        {
            definition.fallback = details::getAttributeValue(attribute);
        }
        result.push_back(std::move(definition));
    }
    std::sort(result.begin(), result.end(), [](const auto& left, const auto& right) { return left.name < right.name; });
    return result;
}

namespace
{

/** @brief The declared types of every attribute name of the registered schemas, built once. */
struct DeclaredTypes
{
    /** @brief A multiple-apply schema's property, around its instance name, with its declared types. */
    struct Template
    {
        std::string prefix;
        std::string suffix;
        std::set<std::string> types;
    };
    std::map<std::string, std::set<std::string>, std::less<>> named;
    std::vector<Template> templates;
};

/** @brief Spells a USD value type name as interfaces::Values names it: `float[]` as `float_array`. */
std::string toValuesSpelling(std::string typeName)
{
    constexpr std::string_view arraySuffix = "[]";
    if (typeName.size() > arraySuffix.size() &&
        std::string_view(typeName).substr(typeName.size() - arraySuffix.size()) == arraySuffix)
    {
        typeName.replace(typeName.size() - arraySuffix.size(), arraySuffix.size(), "_array");
    }
    return typeName;
}

DeclaredTypes readDeclaredTypes()
{
    details::ensureSchemasRegistered();
    DeclaredTypes declared;
    std::map<std::string, std::set<std::string>> templates;
    const auto& registry = PXR_NS::UsdSchemaRegistry::GetInstance();
    std::set<PXR_NS::TfType> schemaTypes;
    PXR_NS::TfType::Find<PXR_NS::UsdSchemaBase>().GetAllDerivedTypes(&schemaTypes);
    for (const auto& type : schemaTypes)
    {
        const auto name = PXR_NS::UsdSchemaRegistry::GetSchemaTypeName(type);
        const PXR_NS::UsdPrimDefinition* definition = nullptr;
        if (PXR_NS::UsdSchemaRegistry::IsConcrete(type))
        {
            definition = registry.FindConcretePrimDefinition(name);
        }
        else if (PXR_NS::UsdSchemaRegistry::IsAppliedAPISchema(type))
        {
            definition = registry.FindAppliedAPIPrimDefinition(name);
        }
        if (!definition)
        {
            continue;
        }
        for (const auto& property : definition->GetPropertyNames())
        {
            const auto attribute = definition->GetAttributeDefinition(property);
            PXR_NS::VtValue fallback;
            if (!attribute || !attribute.GetFallbackValue(&fallback) || fallback.IsEmpty())
            {
                continue;
            }
            auto typeName = toValuesSpelling(attribute.GetTypeName().GetAsToken().GetString());
            const auto& propertyName = property.GetString();
            if (PXR_NS::UsdSchemaRegistry::IsMultipleApplyNameTemplate(property))
            {
                templates[propertyName].insert(std::move(typeName));
            }
            else
            {
                declared.named[propertyName].insert(std::move(typeName));
            }
        }
    }
    constexpr std::string_view instance = "__INSTANCE_NAME__";
    for (auto& [name, types] : templates)
    {
        const auto at = name.find(instance);
        declared.templates.push_back({ name.substr(0, at), name.substr(at + instance.size()), std::move(types) });
    }
    return declared;
}

/** @brief Whether @p name has one or more nonempty instance segments between a template's prefix and suffix. */
bool matchesTemplate(std::string_view name, const DeclaredTypes::Template& candidate)
{
    if (name.size() <= candidate.prefix.size() + candidate.suffix.size() ||
        name.substr(0, candidate.prefix.size()) != candidate.prefix ||
        name.substr(name.size() - candidate.suffix.size()) != candidate.suffix)
    {
        return false;
    }
    const auto instance =
        name.substr(candidate.prefix.size(), name.size() - candidate.prefix.size() - candidate.suffix.size());
    return instance.front() != ':' && instance.back() != ':' && instance.find("::") == std::string_view::npos;
}

} // namespace

std::vector<std::string> getDeclaredAttributeTypes(const std::string& attribute)
{
    static const DeclaredTypes s_kDeclared = readDeclaredTypes();
    std::set<std::string> types;
    if (const auto found = s_kDeclared.named.find(attribute); found != s_kDeclared.named.end())
    {
        types = found->second;
    }
    for (const auto& candidate : s_kDeclared.templates)
    {
        if (matchesTemplate(attribute, candidate))
        {
            types.insert(candidate.types.begin(), candidate.types.end());
        }
    }
    return { types.begin(), types.end() };
}

} // namespace openusd
} // namespace usd
} // namespace isaacsim
