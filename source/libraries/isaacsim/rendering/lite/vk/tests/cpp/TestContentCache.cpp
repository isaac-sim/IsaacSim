// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "core/content_cache.h"

#include <doctest/doctest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iterator>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

namespace
{
class TemporaryDirectory
{
public:
    TemporaryDirectory()
    {
        const auto base = std::filesystem::temp_directory_path();
        for (std::size_t attempt = 0; attempt < 100; ++attempt)
        {
            m_path = base / ("ovrtx-content-cache-" +
                             std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "-" +
                             std::to_string(attempt));
            if (std::filesystem::create_directory(m_path))
            {
                return;
            }
        }
        throw std::runtime_error("Cannot create test directory");
    }
    ~TemporaryDirectory()
    {
        std::error_code ignored;
        std::filesystem::remove_all(m_path, ignored);
    }
    const std::filesystem::path& path() const
    {
        return m_path;
    }

private:
    std::filesystem::path m_path;
};

const std::vector<std::uint8_t> g_kOriginal{ 1, 2, 3 };
const std::vector<std::uint8_t> g_kReplacement{ 4, 5, 6, 7 };
using ovr::content::WriteResult;
}

TEST_CASE("Content cache exclusive creation preserves existing files")
{
    TemporaryDirectory directory;
    const auto path = directory.path() / "existing";
    REQUIRE(ovr::content::writeExclusive(path, g_kOriginal) == WriteResult::Written);
    CHECK(ovr::content::writeExclusive(path, g_kReplacement) == WriteResult::Exists);
    std::vector<std::uint8_t> result;
    REQUIRE(ovr::content::readFile(path, result, 1024));
    CHECK(result == g_kOriginal);
#if !defined(_WIN32)
    CHECK((std::filesystem::status(path).permissions() & std::filesystem::perms::mask) ==
          (std::filesystem::perms::owner_read | std::filesystem::perms::owner_write));
#endif
}

#if !defined(_WIN32)
TEST_CASE("Content cache exclusive creation refuses symlinks without truncating their targets")
{
    TemporaryDirectory directory;
    const auto victim = directory.path() / "victim";
    const auto link = directory.path() / "temporary";
    REQUIRE(ovr::content::writeExclusive(victim, g_kOriginal) == WriteResult::Written);
    std::filesystem::create_symlink(victim, link);
    CHECK(ovr::content::writeExclusive(link, g_kReplacement) == WriteResult::Exists);
    CHECK(std::filesystem::is_symlink(link));
    std::vector<std::uint8_t> result;
    REQUIRE(ovr::content::readFile(victim, result, 1024));
    CHECK(result == g_kOriginal);
}
#endif

TEST_CASE("Content cache exclusive creation reports other errors as failures")
{
    TemporaryDirectory directory;
    const auto path = directory.path() / "missing" / "entry";
    CHECK(ovr::content::writeExclusive(path, g_kOriginal) == WriteResult::Failed);
    CHECK_FALSE(std::filesystem::exists(path.parent_path()));
}

TEST_CASE("Content cache atomic writes publish complete files and replace existing entries")
{
    TemporaryDirectory directory;
    const auto path = directory.path() / "nested" / "entry";
    REQUIRE(ovr::content::writeAtomic(path, g_kOriginal));
    REQUIRE(ovr::content::writeAtomic(path, g_kReplacement));
    std::vector<std::uint8_t> result;
    REQUIRE(ovr::content::readFile(path, result, 1024));
    CHECK(result == g_kReplacement);
    CHECK(std::distance(
              std::filesystem::directory_iterator(path.parent_path()), std::filesystem::directory_iterator{}) == 1);
}

TEST_CASE("Content cache failed publication removes only its temporary file")
{
    TemporaryDirectory directory;
    const auto target = directory.path() / "occupied";
    std::filesystem::create_directory(target);
    REQUIRE(ovr::content::writeExclusive(target / "sentinel", g_kOriginal) == WriteResult::Written);
    CHECK_FALSE(ovr::content::writeAtomic(target, g_kReplacement));
    std::vector<std::uint8_t> result;
    REQUIRE(ovr::content::readFile(target / "sentinel", result, 1024));
    CHECK(result == g_kOriginal);
    CHECK(std::distance(std::filesystem::directory_iterator(directory.path()), std::filesystem::directory_iterator{}) ==
          1);
}

TEST_CASE("Content cache writes empty entries and payloads larger than one write chunk")
{
    TemporaryDirectory directory;
    const auto path = directory.path() / "entry";
    REQUIRE(ovr::content::writeAtomic(path, {}));
    CHECK(std::filesystem::file_size(path) == 0);
    const std::vector<std::uint8_t> payload((2u << 20) + 17, 0x5a);
    REQUIRE(ovr::content::writeAtomic(path, payload));
    std::vector<std::uint8_t> result;
    REQUIRE(ovr::content::readFile(path, result, payload.size()));
    CHECK(result == payload);
}
