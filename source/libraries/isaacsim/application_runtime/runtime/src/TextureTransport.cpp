// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/un.h>

#include <array>
#include <cstring>
#include <exception>
#include <node_api.h>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

namespace
{
/**
 * @brief Owns a file descriptor and closes it on destruction.
 */
struct Descriptor
{
    /** @brief Owned file descriptor, or a negative value when none is owned. */
    int value = -1;
    ~Descriptor()
    {
        if (value >= 0)
        {
            close(value);
        }
    }
};

/**
 * @brief Reads a JavaScript string argument as UTF-8.
 * @param[in] env Node-API environment.
 * @param[in] value JavaScript value to read.
 * @param[in] maximum Maximum accepted length in UTF-8 bytes.
 * @return The string.
 * @throws std::runtime_error If @p value is not a string or is longer than @p maximum bytes.
 */
std::string stringValue(napi_env env, napi_value value, size_t maximum)
{
    size_t length = 0;
    if (napi_get_value_string_utf8(env, value, nullptr, 0, &length) != napi_ok || length > maximum)
    {
        throw std::runtime_error("Invalid texture request string");
    }
    std::vector<char> bytes(length + 1);
    napi_get_value_string_utf8(env, value, bytes.data(), bytes.size(), &length);
    return { bytes.data(), length };
}

/**
 * @brief Implements the exported `receive(path, request)` function, which requests a shared texture from the local
 * texture server.
 * @details Connects to the Unix `SOCK_SEQPACKET` socket at `path`, checks that the server process runs as the same
 * user, sends `request`, and receives one reply message with up to four file descriptors. The send and the receive
 * each block for at most 1 s, so call this function from a worker rather than a UI thread.
 *
 * JavaScript arguments:
 * - `path`: non-empty socket path of at most 107 UTF-8 bytes.
 * - `request`: request text of at most 4096 UTF-8 bytes.
 *
 * @param[in] env Node-API environment.
 * @param[in] info Callback information holding the JavaScript arguments.
 * @return An object `{ json, fds }`: `json` is the reply text (at most 8192 bytes) and `fds` is an array of the
 * received file descriptors. The caller owns the descriptors and must close them. Returns nullptr after throwing a
 * JavaScript `Error` if the argument count or an argument is invalid, the socket cannot be created or connected, the
 * server belongs to another user, the send fails, the receive times out or the peer disconnects, or the reply or its
 * descriptors are truncated. On error, every received descriptor is closed.
 */
napi_value receive(napi_env env, napi_callback_info info)
{
    std::vector<int> descriptors;
    try
    {
        size_t count = 2;
        napi_value arguments[2];
        napi_get_cb_info(env, info, &count, arguments, nullptr, nullptr);
        if (count != 2)
        {
            throw std::runtime_error("Expected a socket path and request");
        }
        const auto path = stringValue(env, arguments[0], 107);
        const auto request = stringValue(env, arguments[1], 4096);
        if (path.empty() || path.find('\0') != std::string::npos)
        {
            throw std::runtime_error("Invalid socket path");
        }
        Descriptor connection{ socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0) };
        if (connection.value < 0)
        {
            throw std::runtime_error("Cannot create texture socket");
        }
        const timeval timeout{ 1, 0 };
        setsockopt(connection.value, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        setsockopt(connection.value, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        sockaddr_un address{};
        address.sun_family = AF_UNIX;
        std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
        if (connect(connection.value, reinterpret_cast<sockaddr*>(&address), sizeof(address)))
        {
            throw std::runtime_error("Local texture server unavailable");
        }
        ucred peer{};
        socklen_t peerSize = sizeof(peer);
        if (getsockopt(connection.value, SOL_SOCKET, SO_PEERCRED, &peer, &peerSize) || peer.uid != getuid())
        {
            throw std::runtime_error("Texture server belongs to another user");
        }
        if (send(connection.value, request.data(), request.size(), MSG_NOSIGNAL) != ssize_t(request.size()))
        {
            throw std::runtime_error("Texture request failed");
        }
        std::array<char, 8192> bytes{};
        alignas(cmsghdr) std::array<char, CMSG_SPACE(sizeof(int) * 4)> control{};
        iovec buffer{ bytes.data(), bytes.size() };
        msghdr message{};
        message.msg_iov = &buffer;
        message.msg_iovlen = 1;
        message.msg_control = control.data();
        message.msg_controllen = control.size();
        const auto received = recvmsg(connection.value, &message, MSG_CMSG_CLOEXEC);
        if (received <= 0)
        {
            throw std::runtime_error("Texture receive timed out or disconnected");
        }
        for (auto* header = CMSG_FIRSTHDR(&message); header; header = CMSG_NXTHDR(&message, header))
        {
            if (header->cmsg_level != SOL_SOCKET || header->cmsg_type != SCM_RIGHTS)
            {
                continue;
            }
            const auto* values = reinterpret_cast<const int*>(CMSG_DATA(header));
            const size_t length = (header->cmsg_len - CMSG_LEN(0)) / sizeof(int);
            descriptors.insert(descriptors.end(), values, values + length);
        }
        if (message.msg_flags & (MSG_TRUNC | MSG_CTRUNC))
        {
            throw std::runtime_error("Truncated texture reply");
        }
        napi_value result, text, handles;
        napi_create_object(env, &result);
        napi_create_string_utf8(env, bytes.data(), received, &text);
        napi_set_named_property(env, result, "json", text);
        napi_create_array_with_length(env, descriptors.size(), &handles);
        for (size_t i = 0; i < descriptors.size(); ++i)
        {
            napi_value descriptor;
            napi_create_int32(env, descriptors[i], &descriptor);
            napi_set_element(env, handles, i, descriptor);
        }
        napi_set_named_property(env, result, "fds", handles);
        return result; // The caller now owns these descriptors, even if JSON parsing fails.
    }
    catch (const std::exception& error)
    {
        for (int descriptor : descriptors)
        {
            close(descriptor);
        }
        napi_throw_error(env, nullptr, error.what());
        return nullptr;
    }
}
}

NAPI_MODULE_INIT()
{
    napi_value function;
    napi_create_function(env, "receive", NAPI_AUTO_LENGTH, receive, nullptr, &function);
    napi_set_named_property(env, exports, "receive", function);
    return exports;
}
