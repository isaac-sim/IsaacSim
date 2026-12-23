// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "isaacsim/viewports/presentation/LocalTextureServer.hpp"

#include <isaacsim/viewports/manager/Frame.hpp>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#if defined(__linux__)
#    include <sys/socket.h>
#    include <sys/stat.h>
#    include <sys/un.h>

#    include <poll.h>
#    include <stdlib.h> // mkdtemp
#    include <unistd.h>
#endif

namespace isaacsim
{
namespace viewports
{
namespace presentation
{
class LocalTextureServer::State
{
public:
    Reader read;
    std::string directory;
    std::string path;
    std::atomic<bool> stopping{ false };
    std::mutex lock;
    std::condition_variable completed;
    bool finished = false;
#if defined(__linux__)
    int listener = -1;
    ~State()
    {
        if (listener >= 0)
        {
            ::close(listener);
        }
        removePath();
    }
    void removePath()
    {
        std::error_code error;
        std::filesystem::remove(path, error);
        std::filesystem::remove(directory, error);
    }
    void respond(int connection)
    {
        timeval timeout{ 0, 500000 };
        setsockopt(connection, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        setsockopt(connection, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        ucred credentials{};
        socklen_t size = sizeof(credentials);
        if (getsockopt(connection, SOL_SOCKET, SO_PEERCRED, &credentials, &size) != 0 || credentials.uid != geteuid())
        {
            return;
        }
        std::array<char, 4096> packet{};
        iovec input{ packet.data(), packet.size() };
        msghdr message{};
        message.msg_iov = &input;
        message.msg_iovlen = 1;
        auto count = recvmsg(connection, &message, 0);
        if (count <= 0 || (message.msg_flags & MSG_TRUNC))
        {
            return;
        }
        try
        {
            const auto request = manager::Metadata::parse(packet.data(), packet.data() + count);
            if (!request.is_object())
            {
                throw std::invalid_argument("Texture requests must be JSON objects, got " +
                                            std::string(request.type_name()));
            }
            auto response = read(request);
            auto payload = response.metadata.dump();
            if (payload.size() > 8192 || response.descriptors.size() > 4)
            {
                throw std::invalid_argument(
                    "Texture responses are limited to 8192 bytes of metadata and 4 descriptors, got " +
                    std::to_string(payload.size()) + " bytes and " + std::to_string(response.descriptors.size()) +
                    " descriptors");
            }
            iovec output{ payload.data(), payload.size() };
            message = {};
            message.msg_iov = &output;
            message.msg_iovlen = 1;
            alignas(cmsghdr) std::array<char, CMSG_SPACE(4 * sizeof(int))> control{};
            if (!response.descriptors.empty())
            {
                message.msg_control = control.data();
                message.msg_controllen = CMSG_SPACE(response.descriptors.size() * sizeof(int));
                auto* header = CMSG_FIRSTHDR(&message);
                header->cmsg_level = SOL_SOCKET;
                header->cmsg_type = SCM_RIGHTS;
                header->cmsg_len = CMSG_LEN(response.descriptors.size() * sizeof(int));
                std::memcpy(CMSG_DATA(header), response.descriptors.data(), response.descriptors.size() * sizeof(int));
            }
            sendmsg(connection, &message, MSG_NOSIGNAL);
        }
        catch (const std::exception& error)
        {
            auto message = manager::Metadata{ { "error", std::string(error.what()).substr(0, 1024) } }.dump();
            send(connection, message.data(), message.size(), MSG_NOSIGNAL);
        }
        catch (...)
        {
            constexpr char message[] = "{\"error\":\"Texture provider failed\"}";
            send(connection, message, sizeof(message) - 1, MSG_NOSIGNAL);
        }
    }
    void run()
    {
        while (!stopping)
        {
            pollfd event{ listener, POLLIN, 0 };
            if (poll(&event, 1, 200) <= 0)
            {
                continue;
            }
            if (stopping)
            {
                break;
            }
            int connection = accept4(listener, nullptr, nullptr, SOCK_CLOEXEC);
            if (connection < 0)
            {
                if (errno == EBADF || errno == EINVAL || errno == ENOTSOCK || errno == EOPNOTSUPP)
                {
                    break;
                }
                // Keep serving later clients. An aborted peer or interrupt consumes the event; any other failure, such
                // as descriptor exhaustion, leaves the connection pending and the listener readable, so wait first.
                if (errno != EINTR && errno != ECONNABORTED && errno != EPROTO && errno != EAGAIN)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
                continue;
            }
            respond(connection);
            ::close(connection);
        }
        read = {};
        std::lock_guard<std::mutex> guard(lock);
        finished = true;
        completed.notify_all();
    }
#endif
};
LocalTextureServer::LocalTextureServer(Reader read) : m_state(std::make_shared<State>())
{
#if defined(__linux__)
    if (!read)
    {
        throw std::invalid_argument("LocalTextureServer requires a non-empty read callback");
    }
    m_state->read = std::move(read);
    const char* base = std::getenv("XDG_RUNTIME_DIR");
    if (!base || !*base)
    {
        base = std::getenv("HOME");
    }
    struct stat info
    {
    };
    if (!base || base[0] != '/' || lstat(base, &info) != 0 || !S_ISDIR(info.st_mode) || info.st_uid != geteuid() ||
        (info.st_mode & 0022) != 0)
    {
        throw std::runtime_error(
            "Texture transport requires an owned runtime or home directory that group and others cannot write, got " +
            std::string(base ? base : "no XDG_RUNTIME_DIR or HOME"));
    }
    const auto root = (std::filesystem::path(base) / ".isaacsim-gpu").string();
    if ((mkdir(root.c_str(), 0700) != 0 && errno != EEXIST) || lstat(root.c_str(), &info) != 0 ||
        !S_ISDIR(info.st_mode) || info.st_uid != geteuid() || (info.st_mode & 0077) != 0)
    {
        throw std::runtime_error("Texture transport requires a private, owned socket directory: " + root);
    }
    // Each broker owns an atomic 0700 child below the validated per-user directory.
    auto path = (std::filesystem::path(root) / "gpu-XXXXXX").string();
    if (!mkdtemp(path.data()))
    {
        throw std::runtime_error("Could not create a private texture directory");
    }
    m_state->directory = path;
    m_state->path = m_state->directory + "/frames.sock";
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    if (m_state->path.size() >= sizeof(address.sun_path))
    {
        throw std::invalid_argument("Texture socket path exceeds the platform limit of " +
                                    std::to_string(sizeof(address.sun_path) - 1) + " bytes: " + m_state->path);
    }
    std::memcpy(address.sun_path, m_state->path.c_str(), m_state->path.size() + 1);
    m_state->listener = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    if (m_state->listener < 0 || bind(m_state->listener, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0 ||
        listen(m_state->listener, 8) != 0)
    {
        throw std::runtime_error("Could not open the texture socket");
    }
    std::thread([state = m_state] { state->run(); }).detach();
#else
    throw std::runtime_error("Local DMA-BUF descriptor transport requires Linux");
#endif
}
LocalTextureServer::~LocalTextureServer()
{
    close();
}
std::string LocalTextureServer::getPath() const
{
    return m_state->path;
}
void LocalTextureServer::close()
{
#if defined(__linux__)
    if (!m_state->stopping.exchange(true))
    {
        shutdown(m_state->listener, SHUT_RDWR);
        m_state->removePath();
    }
    std::unique_lock<std::mutex> guard(m_state->lock);
    m_state->completed.wait_for(guard, std::chrono::seconds(2), [&] { return m_state->finished; });
#endif
}
}
}
}
