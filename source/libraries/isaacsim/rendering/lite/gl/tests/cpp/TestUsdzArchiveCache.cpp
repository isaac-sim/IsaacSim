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

#include "UsdzArchive.hpp"

#include <doctest/doctest.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <ios>
#include <string>
#include <system_error>
#include <vector>

namespace
{

using isaacsim::rendering::lite::gl::details::UsdzArchiveCache;

void appendU16(std::vector<uint8_t>& bytes, uint16_t value)
{
    bytes.push_back(static_cast<uint8_t>(value));
    bytes.push_back(static_cast<uint8_t>(value >> 8));
}

void appendU32(std::vector<uint8_t>& bytes, uint32_t value)
{
    bytes.push_back(static_cast<uint8_t>(value));
    bytes.push_back(static_cast<uint8_t>(value >> 8));
    bytes.push_back(static_cast<uint8_t>(value >> 16));
    bytes.push_back(static_cast<uint8_t>(value >> 24));
}

void appendEntry(std::vector<uint8_t>& bytes,
                 const std::string& name,
                 const std::vector<uint8_t>& payload,
                 uint16_t method = 0,
                 uint32_t declaredUncompressedSize = 0,
                 uint16_t flags = 0,
                 uint32_t declaredCompressedSize = 0)
{
    appendU32(bytes, 0x04034b50u);
    appendU16(bytes, 20); /* version needed */
    appendU16(bytes, flags);
    appendU16(bytes, method);
    appendU16(bytes, 0); /* time */
    appendU16(bytes, 0); /* date */
    appendU32(bytes, 0); /* CRC: not consumed by the local-header reader */
    appendU32(bytes, declaredCompressedSize == 0 ? static_cast<uint32_t>(payload.size()) : declaredCompressedSize);
    appendU32(bytes, declaredUncompressedSize == 0 ? static_cast<uint32_t>(payload.size()) : declaredUncompressedSize);
    appendU16(bytes, static_cast<uint16_t>(name.size()));
    appendU16(bytes, 0); /* extra length */
    bytes.insert(bytes.end(), name.begin(), name.end());
    bytes.insert(bytes.end(), payload.begin(), payload.end());
}

bool writeFile(const std::filesystem::path& path, const std::vector<uint8_t>& bytes)
{
    std::ofstream stream(path, std::ios::binary | std::ios::trunc);
    stream.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    return stream.good();
}

//! Temporary package path that is removed when the fixture goes out of scope.
struct TempPackage
{
    std::filesystem::path path;

    TempPackage()
    {
        const int uniqueMarker = 0;
        path = std::filesystem::temp_directory_path() /
               ("lite-gl-usdz-archive-cache-test-" + std::to_string(reinterpret_cast<std::uintptr_t>(&uniqueMarker)) +
                ".usdz");
    }

    ~TempPackage()
    {
        std::error_code ignored;
        std::filesystem::remove(path, ignored);
    }
};

} // namespace

TEST_SUITE("opengl usdz archive cache")
{
    TEST_CASE("archive snapshots are reused within a build and isolated between builds")
    {
        TempPackage temp;
        const std::filesystem::path& path = temp.path;

        std::vector<uint8_t> package;
        appendEntry(package, "0/red.bin", { 255, 0, 0, 255 });
        appendEntry(package, "0/green.bin", { 0, 255, 0, 255 });
        REQUIRE_MESSAGE(writeFile(path, package), "write valid package");

        UsdzArchiveCache cache;
        std::vector<uint8_t> out;
        std::string error;
        CHECK_MESSAGE(cache.readEntry(path.string(), "0/red.bin", out, error), "read first entry");
        CHECK_MESSAGE(out == std::vector<uint8_t>({ 255, 0, 0, 255 }), "first entry payload");
        CHECK_MESSAGE(cache.getArchiveLoadCount() == 1, "first entry loads archive once");
        CHECK_MESSAGE(cache.readEntry(path.string(), "0/green.bin", out, error), "read second entry");
        CHECK_MESSAGE(out == std::vector<uint8_t>({ 0, 255, 0, 255 }), "second entry payload");
        CHECK_MESSAGE(cache.getArchiveLoadCount() == 1, "second entry reuses the build-local archive snapshot");
        CHECK_MESSAGE(!cache.readEntry(path.string(), "0/missing.bin", out, error), "missing entry is rejected");
        CHECK_MESSAGE(error.find("not found") != std::string::npos, "missing entry reports the cause");
        CHECK_MESSAGE(cache.getArchiveLoadCount() == 1, "missing entry does not reread the package");

        package.clear();
        appendEntry(package, "0/green.bin", { 0, 0, 255, 255 });
        REQUIRE_MESSAGE(writeFile(path, package), "rewrite package between builds");
        UsdzArchiveCache nextBuildCache;
        CHECK_MESSAGE(nextBuildCache.readEntry(path.string(), "0/green.bin", out, error),
                      "a later build reads its own archive snapshot");
        CHECK_MESSAGE(out == std::vector<uint8_t>({ 0, 0, 255, 255 }), "a later build sees the replaced package");
        CHECK_MESSAGE(cache.readEntry(path.string(), "0/green.bin", out, error),
                      "the first build retains its immutable snapshot");
        CHECK_MESSAGE(out == std::vector<uint8_t>({ 0, 255, 0, 255 }), "archive snapshots are isolated between builds");
    }

    TEST_CASE("compressed entries are rejected")
    {
        TempPackage temp;
        std::vector<uint8_t> package;
        appendEntry(package, "0/compressed.bin", { 1, 2, 3 }, 8);
        REQUIRE_MESSAGE(writeFile(temp.path, package), "write compressed package");
        UsdzArchiveCache compressedCache;
        std::vector<uint8_t> out;
        std::string error;
        CHECK_MESSAGE(!compressedCache.readEntry(temp.path.string(), "0/compressed.bin", out, error),
                      "compressed entry is rejected");
        CHECK_MESSAGE(error.find("compressed") != std::string::npos, "compressed entry reports the cause");
    }

    TEST_CASE("stored entries with an oversized declared size are rejected")
    {
        TempPackage temp;
        std::vector<uint8_t> package;
        appendEntry(package, "0/oversized.bin", { 1 }, 0, 4);
        REQUIRE_MESSAGE(writeFile(temp.path, package), "write malformed package");
        UsdzArchiveCache malformedCache;
        std::vector<uint8_t> out;
        std::string error;
        CHECK_MESSAGE(!malformedCache.readEntry(temp.path.string(), "0/oversized.bin", out, error),
                      "oversized stored entry is rejected");
        CHECK_MESSAGE(error.find("invalid size") != std::string::npos, "oversized entry reports the cause");
    }

    TEST_CASE("data-descriptor entries are rejected as unsupported")
    {
        TempPackage temp;
        std::vector<uint8_t> package;
        appendEntry(package, "0/descriptor.bin", { 1, 2, 3 }, 0, 3, 0x0008);
        REQUIRE_MESSAGE(writeFile(temp.path, package), "write data-descriptor package");
        UsdzArchiveCache descriptorCache;
        std::vector<uint8_t> out;
        std::string error;
        CHECK_MESSAGE(!descriptorCache.readEntry(temp.path.string(), "0/descriptor.bin", out, error),
                      "data-descriptor entry is rejected");
        CHECK_MESSAGE(
            error.find("unsupported flags") != std::string::npos, "data-descriptor entry reports unsupported flags");
    }

    TEST_CASE("stored entries with unequal compressed and uncompressed sizes are rejected")
    {
        TempPackage temp;
        std::vector<uint8_t> package;
        appendEntry(package, "0/truncated.bin", { 1, 2, 3, 4 }, 0, 2, 0, 4);
        REQUIRE_MESSAGE(writeFile(temp.path, package), "write unequal stored-size package");
        UsdzArchiveCache unequalSizeCache;
        std::vector<uint8_t> out;
        std::string error;
        CHECK_MESSAGE(!unequalSizeCache.readEntry(temp.path.string(), "0/truncated.bin", out, error),
                      "stored entry with unequal sizes is rejected");
        CHECK_MESSAGE(error.find("invalid size") != std::string::npos, "unequal stored sizes report the cause");
    }
}
