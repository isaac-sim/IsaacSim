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

#include <isaacsim/sensors/outputs/details/OutputAttributes.hpp>

#include <cctype>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>

namespace isaacsim
{
namespace sensors
{
namespace outputs
{
namespace details
{
namespace
{

constexpr std::string_view g_kEncodedMarker = "_e_";
constexpr char g_kHexDigits[] = "0123456789abcdef";

bool isLetter(char character)
{
    return (character >= 'a' && character <= 'z') || (character >= 'A' && character <= 'Z') || character == '_';
}

/** Whether ``name`` is a valid identifier that needs no encoding. */
bool isPlain(std::string_view name)
{
    if (name.empty() || !isLetter(name.front()) || name.substr(0, g_kEncodedMarker.size()) == g_kEncodedMarker)
    {
        return false;
    }
    for (const char character : name)
    {
        if (!isLetter(character) && !std::isdigit(static_cast<unsigned char>(character)))
        {
            return false;
        }
    }
    return true;
}

/** The value of a lowercase hexadecimal digit, or no value. */
std::optional<int> hexValue(char digit)
{
    if (std::isdigit(static_cast<unsigned char>(digit)))
    {
        return digit - '0';
    }
    if (digit >= 'a' && digit <= 'f')
    {
        return digit - 'a' + 10;
    }
    return std::nullopt;
}

} // namespace

std::string encodeName(std::string_view name)
{
    if (isPlain(name))
    {
        return std::string(name);
    }
    std::string encoded(g_kEncodedMarker);
    encoded.reserve(g_kEncodedMarker.size() + 2 * name.size());
    for (const char character : name)
    {
        const auto byte = static_cast<unsigned char>(character);
        encoded.push_back(g_kHexDigits[byte >> 4]);
        encoded.push_back(g_kHexDigits[byte & 0x0F]);
    }
    return encoded;
}

std::optional<std::string> decodeName(std::string_view component)
{
    if (isPlain(component))
    {
        return std::string(component);
    }
    if (component.substr(0, g_kEncodedMarker.size()) != g_kEncodedMarker)
    {
        return std::nullopt;
    }
    const std::string_view digits = component.substr(g_kEncodedMarker.size());
    if (digits.size() % 2 != 0)
    {
        return std::nullopt;
    }
    std::string name;
    name.reserve(digits.size() / 2);
    for (size_t index = 0; index < digits.size(); index += 2)
    {
        const auto high = hexValue(digits[index]);
        const auto low = hexValue(digits[index + 1]);
        if (!high || !low)
        {
            return std::nullopt;
        }
        name.push_back(static_cast<char>((*high << 4) | *low));
    }
    // A plain name has exactly one encoding: itself.
    if (isPlain(name))
    {
        return std::nullopt;
    }
    return name;
}

std::string outputAttribute(std::string_view sourceName, std::string_view field, std::string_view suffix)
{
    std::string attribute(g_kOutputPrefix);
    attribute += encodeName(sourceName);
    attribute += ':';
    if (!field.empty())
    {
        attribute += encodeName(field);
        attribute += ':';
    }
    attribute += suffix;
    return attribute;
}

} // namespace details
} // namespace outputs
} // namespace sensors
} // namespace isaacsim
