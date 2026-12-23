// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/presentation/Export.h>
#include <isaacsim/viewports/presentation/Presentation.hpp>

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace presentation
{
/** @brief An authorized GPU image response. OS handles are transferred, never serialized as descriptor integers. */
struct TextureResponse
{
    /** @brief Bounded image metadata. */
    manager::Metadata metadata;
    /** @brief Borrowed file descriptors duplicated by the operating system during transfer. */
    std::vector<int> descriptors;
    /** @brief Keeps exported storage alive until descriptor transfer completes. */
    std::shared_ptr<void> owner;
};
/** @brief Linux same-user descriptor broker with private socket permissions and bounded I/O. */
class ISAACSIM_VIEWPORTS_PRESENTATION_API LocalTextureServer : public PresentationSession
{
public:
    /**
     * @brief Host callback validating session ownership and returning a bounded response.
     * @details Runs on the server thread. An exception, or a response over 8192 bytes of metadata or four
     * descriptors, is sent to the client as an error reply.
     */
    using Reader = std::function<TextureResponse(const manager::Metadata&)>;
    /**
     * @brief Start a broker; unsupported platforms report an error so negotiation can select another provider.
     * @details Creates a private socket below $XDG_RUNTIME_DIR, or $HOME when it is unset or empty, in an .isaacsim-gpu
     * directory, and serves requests on a background thread.
     * @param[in] read Callback that answers each request.
     * @throws std::invalid_argument If @p read is empty or the socket path is too long.
     * @throws std::runtime_error If the platform is not Linux, the runtime or home directory is not owned by the
     *         current user or is writable by group or others, the socket directory is not private and owned by the
     *         current user, or the socket cannot be created.
     */
    explicit LocalTextureServer(Reader read);
    ~LocalTextureServer() override;
    LocalTextureServer(const LocalTextureServer&) = delete;
    LocalTextureServer& operator=(const LocalTextureServer&) = delete;
    /** @brief Return the filesystem path of the private Unix socket. */
    std::string getPath() const;
    /** @brief Stop accepting work and wait at most two seconds for callbacks; retained worker state owns late cleanup.
     */
    void close() override;

private:
    class State;
    std::shared_ptr<State> m_state;
};
}
}
}
