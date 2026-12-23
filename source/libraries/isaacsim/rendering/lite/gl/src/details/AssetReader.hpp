// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <OmniClient.h>
#include <string>
#include <string_view>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{
namespace details
{

/** @brief Return whether a source names an asset that OmniClient can localize.
 * @param[in] source Asset path or URL.
 * @return True for ``file://``, ``http://``, ``https://``, ``omni://`` and ``omniverse://`` URLs.
 */
bool isRemoteAsset(std::string_view source);

/** @brief Keeps an OmniClient cache entry pinned while its local file is being read. */
class LocalAssetFile final
{
public:
    LocalAssetFile() = default;
    ~LocalAssetFile();

    LocalAssetFile(const LocalAssetFile&) = delete;
    LocalAssetFile& operator=(const LocalAssetFile&) = delete;

    /** @brief Resolve a source to a readable local path, releasing any previously pinned entry.
     * @details Plain filesystem paths pass through unchanged. Blocks until OmniClient caches a remote asset.
     * @param[in] source Filesystem path or remote asset URL.
     * @param[out] error Cleared on entry; set to a message when the call fails.
     * @return True when the local path is available through getPath().
     */
    bool open(const std::string& source, std::string& error);

    /** @brief Return the path resolved by the most recent open(); empty if that call failed or none was made. */
    const std::string& getPath() const;

private:
    OmniClientRequestId m_request{ kInvalidRequestId };
    std::string m_path;
};

}
}
}
}
}
