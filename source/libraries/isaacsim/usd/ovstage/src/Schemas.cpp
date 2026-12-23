// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/usd/ovstage/Schemas.hpp>

#include <stdexcept>
#include <string>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

bool canApplyApiSchema(const std::string& typeName, const std::string& apiSchema)
{
    (void)typeName;
    (void)apiSchema;
    throw std::logic_error("OVStage does not expose API applicability inspection");
}

std::vector<SchemaAttribute> getSchemaAttributes(const std::string& typeName,
                                                 const std::vector<std::string>& appliedSchemas)
{
    (void)typeName;
    (void)appliedSchemas;
    throw std::logic_error("OVStage does not expose schema attribute definitions");
}

std::vector<std::string> getDeclaredAttributeTypes(const std::string& attribute)
{
    (void)attribute;
    throw std::logic_error("OVStage does not expose declared attribute types");
}

std::vector<std::string> getPrimTypeHierarchy(const std::string& typeName)
{
    (void)typeName;
    throw std::logic_error("OVStage does not expose a type hierarchy registry; query ancestry on a prim with isA");
}

std::vector<std::string> getSchemaHierarchy(const std::vector<std::string>& appliedSchemas)
{
    (void)appliedSchemas;
    throw std::logic_error("OVStage does not expose API schema hierarchy inspection");
}

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
