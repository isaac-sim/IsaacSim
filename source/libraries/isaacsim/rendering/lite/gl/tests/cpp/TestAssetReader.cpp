// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "AssetReader.hpp"

#include <doctest/doctest.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <ios>
#include <iterator>
#include <string>
#include <system_error>

namespace asset = isaacsim::rendering::lite::gl::details;

TEST_SUITE("opengl asset reader")
{
    TEST_CASE("remote asset detection distinguishes URLs from filesystem paths")
    {
        CHECK_MESSAGE(!asset::isRemoteAsset("textures/albedo.png"), "relative filesystem path is local");
        CHECK_MESSAGE(asset::isRemoteAsset("https://example.com/albedo.png"), "HTTPS asset is remote");
        CHECK_MESSAGE(asset::isRemoteAsset("omniverse://server/asset.png"), "Omniverse asset is remote");
    }

    TEST_CASE("plain filesystem paths pass through unchanged")
    {
        asset::LocalAssetFile localPath;
        std::string error;
        CHECK_MESSAGE(localPath.open("textures/albedo.png", error), "plain filesystem path passes through");
        CHECK_MESSAGE(localPath.getPath() == "textures/albedo.png", "plain filesystem path remains unchanged");
    }

    TEST_CASE("file URLs resolve to a readable local file")
    {
        const int uniqueMarker = 0;
        const std::filesystem::path path =
            std::filesystem::temp_directory_path() /
            ("lite-gl-asset-reader-test-" + std::to_string(reinterpret_cast<std::uintptr_t>(&uniqueMarker)) + ".txt");
        struct RemoveFile
        {
            std::filesystem::path path;
            ~RemoveFile()
            {
                std::error_code ignored;
                std::filesystem::remove(path, ignored);
            }
        } cleanup{ path };

        {
            std::ofstream stream(path, std::ios::binary | std::ios::trunc);
            stream << "cached asset";
        }

        std::string error;
        asset::LocalAssetFile fileUrl;
        CHECK_MESSAGE(fileUrl.open("file://" + path.string(), error), "OmniClient resolves a file URL");
        if (!fileUrl.getPath().empty())
        {
            std::ifstream stream(fileUrl.getPath(), std::ios::binary);
            std::string contents((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
            CHECK_MESSAGE(contents == "cached asset", "resolved file remains readable while the request is alive");
        }
    }
}
