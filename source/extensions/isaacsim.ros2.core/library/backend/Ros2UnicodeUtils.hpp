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

#include <cstddef>
#include <cstdint>
#include <string>

namespace isaacsim
{
namespace ros2
{
namespace core
{
namespace details
{

/**
 * @brief Unicode replacement character (U+FFFD) substituted for malformed input.
 */
constexpr char32_t g_kReplacementCharacter = 0xFFFD;

/**
 * @brief Checks whether a code point lies in the UTF-16 surrogate range (U+D800 to U+DFFF).
 *
 * @param[in] codePoint Code point to check.
 * @return True if the code point is a surrogate.
 */
inline bool isSurrogate(char32_t codePoint)
{
    return codePoint >= 0xD800 && codePoint <= 0xDFFF;
}

/**
 * @brief Converts a UTF-8 string to UTF-16.
 * @details
 * Each maximal ill-formed subsequence (a truncated sequence, an invalid lead byte, or a byte that cannot continue the
 * current sequence) is replaced with a single U+FFFD. Overlong encodings, encoded surrogates, and code points above
 * U+10FFFF are treated as ill-formed. This matches the Unicode recommended practice and Python's
 * `bytes.decode("utf-8", "replace")`.
 *
 * @param[in] utf8 UTF-8 encoded input. May contain malformed sequences.
 * @return UTF-16 encoded output.
 */
inline std::u16string convertUtf8ToUtf16(const std::string& utf8)
{
    std::u16string utf16;
    utf16.reserve(utf8.size());
    size_t index = 0;
    while (index < utf8.size())
    {
        const auto lead = static_cast<unsigned char>(utf8[index]);
        if (lead < 0x80)
        {
            utf16.push_back(static_cast<char16_t>(lead));
            ++index;
            continue;
        }

        // Well-formed sequences per the Unicode Standard, Table 3-7: the lead byte determines the sequence length
        // and the valid range of the second byte; later bytes are always 0x80 to 0xBF.
        size_t length = 0;
        char32_t codePoint = 0;
        unsigned char secondMinimum = 0x80;
        unsigned char secondMaximum = 0xBF;
        if (lead >= 0xC2 && lead <= 0xDF)
        {
            length = 2;
            codePoint = lead & 0x1F;
        }
        else if (lead >= 0xE0 && lead <= 0xEF)
        {
            length = 3;
            codePoint = lead & 0x0F;
            secondMinimum = lead == 0xE0 ? 0xA0 : 0x80;
            secondMaximum = lead == 0xED ? 0x9F : 0xBF;
        }
        else if (lead >= 0xF0 && lead <= 0xF4)
        {
            length = 4;
            codePoint = lead & 0x07;
            secondMinimum = lead == 0xF0 ? 0x90 : 0x80;
            secondMaximum = lead == 0xF4 ? 0x8F : 0xBF;
        }

        size_t consumed = 1;
        while (consumed < length && index + consumed < utf8.size())
        {
            const auto continuation = static_cast<unsigned char>(utf8[index + consumed]);
            const unsigned char minimum = consumed == 1 ? secondMinimum : 0x80;
            const unsigned char maximum = consumed == 1 ? secondMaximum : 0xBF;
            if (continuation < minimum || continuation > maximum)
            {
                break;
            }
            codePoint = (codePoint << 6) | (continuation & 0x3F);
            ++consumed;
        }
        index += consumed;

        if (consumed < length || length == 0)
        {
            utf16.push_back(static_cast<char16_t>(g_kReplacementCharacter));
        }
        else if (codePoint >= 0x10000)
        {
            codePoint -= 0x10000;
            utf16.push_back(static_cast<char16_t>(0xD800 + (codePoint >> 10)));
            utf16.push_back(static_cast<char16_t>(0xDC00 + (codePoint & 0x3FF)));
        }
        else
        {
            utf16.push_back(static_cast<char16_t>(codePoint));
        }
    }
    return utf16;
}

/**
 * @brief Converts UTF-16 code units to UTF-8.
 * @details
 * Each unpaired surrogate is replaced with a single U+FFFD.
 *
 * @param[in] utf16 UTF-16 code units. May be null when `size` is zero.
 * @param[in] size Number of code units.
 * @return UTF-8 encoded output.
 */
inline std::string convertUtf16ToUtf8(const uint_least16_t* utf16, size_t size)
{
    std::string utf8;
    utf8.reserve(size);
    for (size_t index = 0; index < size; ++index)
    {
        char32_t codePoint = utf16[index];
        if (codePoint >= 0xD800 && codePoint <= 0xDBFF && index + 1 < size && utf16[index + 1] >= 0xDC00 &&
            utf16[index + 1] <= 0xDFFF)
        {
            codePoint = 0x10000 + ((codePoint - 0xD800) << 10) + (utf16[index + 1] - 0xDC00);
            ++index;
        }
        else if (isSurrogate(codePoint))
        {
            codePoint = g_kReplacementCharacter;
        }

        if (codePoint < 0x80)
        {
            utf8.push_back(static_cast<char>(codePoint));
        }
        else if (codePoint < 0x800)
        {
            utf8.push_back(static_cast<char>(0xC0 | (codePoint >> 6)));
            utf8.push_back(static_cast<char>(0x80 | (codePoint & 0x3F)));
        }
        else if (codePoint < 0x10000)
        {
            utf8.push_back(static_cast<char>(0xE0 | (codePoint >> 12)));
            utf8.push_back(static_cast<char>(0x80 | ((codePoint >> 6) & 0x3F)));
            utf8.push_back(static_cast<char>(0x80 | (codePoint & 0x3F)));
        }
        else
        {
            utf8.push_back(static_cast<char>(0xF0 | (codePoint >> 18)));
            utf8.push_back(static_cast<char>(0x80 | ((codePoint >> 12) & 0x3F)));
            utf8.push_back(static_cast<char>(0x80 | ((codePoint >> 6) & 0x3F)));
            utf8.push_back(static_cast<char>(0x80 | (codePoint & 0x3F)));
        }
    }
    return utf8;
}

} // namespace details
} // namespace core
} // namespace ros2
} // namespace isaacsim
