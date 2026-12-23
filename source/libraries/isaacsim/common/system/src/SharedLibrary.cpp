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

#include "isaacsim/common/system/SharedLibrary.hpp"

#include <filesystem>
#include <string_view>
#include <utility>
#include <vector>

#if defined(_WIN32)
#    if !defined(NOMINMAX)
#        define NOMINMAX
#    endif
#    if !defined(WIN32_LEAN_AND_MEAN)
#        define WIN32_LEAN_AND_MEAN
#    endif
#    include <windows.h>
#else
#    include <dlfcn.h>
#endif

namespace isaacsim
{
namespace common
{
namespace system
{
namespace
{

#if defined(_WIN32)
// Long-path-aware processes can exceed MAX_PATH; this is the longest path the Windows API accepts.
constexpr DWORD g_kMaximumPathLength = 32768;

std::string formatWindowsError(DWORD code)
{
    std::string message = "error " + std::to_string(code);
    LPWSTR text = nullptr;
    const DWORD length =
        ::FormatMessageW(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
                         nullptr, code, 0, reinterpret_cast<LPWSTR>(&text), 0, nullptr);
    if (length > 0 && text)
    {
        // Convert through std::filesystem::path so the message has the same UTF-8 encoding as the paths around it.
        std::string description = std::filesystem::path(std::wstring(text, length)).u8string();
        description.erase(description.find_last_not_of(" \r\n.") + 1);
        message += ": " + description;
    }
    ::LocalFree(text);
    return message;
}
#else
int getLoadMode(const LoadOptions& options)
{
    return (options.binding == SymbolBinding::eLazy ? RTLD_LAZY : RTLD_NOW) |
           (options.scope == SymbolScope::eGlobal ? RTLD_GLOBAL : RTLD_LOCAL);
}
#endif

} // namespace

SharedLibrary::~SharedLibrary()
{
    _unload();
}

SharedLibrary::SharedLibrary(SharedLibrary&& other) noexcept
    : m_handle(std::exchange(other.m_handle, nullptr)),
      m_unloadOnDestruction(std::exchange(other.m_unloadOnDestruction, true)),
      m_error(std::move(other.m_error))
{
    other.m_error.clear();
}

SharedLibrary& SharedLibrary::operator=(SharedLibrary&& other) noexcept
{
    if (this != &other)
    {
        _unload();
        m_handle = std::exchange(other.m_handle, nullptr);
        m_unloadOnDestruction = std::exchange(other.m_unloadOnDestruction, true);
        m_error = std::move(other.m_error);
        other.m_error.clear();
    }
    return *this;
}

SharedLibrary SharedLibrary::open(const std::filesystem::path& path, const LoadOptions& options)
{
    SharedLibrary library;
#if defined(_WIN32)
    DWORD flags = 0;
    if (options.search == SearchPolicy::eSystemDirectory)
    {
        flags = LOAD_LIBRARY_SEARCH_SYSTEM32;
    }
    else if (options.search == SearchPolicy::eLibraryDirectory)
    {
        flags = LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR | LOAD_LIBRARY_SEARCH_DEFAULT_DIRS;
    }
    else if (path.is_absolute())
    {
        flags = LOAD_WITH_ALTERED_SEARCH_PATH;
    }
    // The altered search order is undefined for paths with forward slashes.
    const std::filesystem::path nativePath = std::filesystem::path(path).make_preferred();
    library.m_handle = ::LoadLibraryExW(nativePath.c_str(), nullptr, flags);
    if (!library.m_handle)
    {
        library.m_error = path.u8string() + ": " + formatWindowsError(::GetLastError());
    }
#else
    library.m_handle = ::dlopen(path.c_str(), getLoadMode(options));
    if (!library.m_handle)
    {
        // dlerror() describes only the most recent failure on this thread, so capture it immediately.
        const char* error = ::dlerror();
        library.m_error = error ? error : path.u8string() + ": unknown error";
    }
#endif
    return library;
}

SharedLibrary SharedLibrary::findLoaded(const std::filesystem::path& name, [[maybe_unused]] const LoadOptions& options)
{
    SharedLibrary library;
#if defined(_WIN32)
    // Unlike GetModuleHandleW, this takes a reference, so the result owns it like a library from open().
    HMODULE module = nullptr;
    if (::GetModuleHandleExW(0, std::filesystem::path(name).make_preferred().c_str(), &module))
    {
        library.m_handle = module;
    }
#else
    library.m_handle = ::dlopen(name.c_str(), getLoadMode(options) | RTLD_NOLOAD);
    if (!library.m_handle)
    {
        // A library that is not loaded is an expected outcome here; do not leave it as the thread's pending error.
        ::dlerror();
    }
#endif
    if (!library.m_handle)
    {
        library.m_error = name.u8string() + ": not loaded in this process";
    }
    return library;
}

SharedLibrary SharedLibrary::openFirst(const std::vector<std::filesystem::path>& candidates, const LoadOptions& options)
{
    std::string errors;
    for (const auto& candidate : candidates)
    {
        SharedLibrary library = open(candidate, options);
        if (library.isLoaded())
        {
            return library;
        }
        if (!errors.empty())
        {
            errors += "; ";
        }
        errors += library.getError();
    }
    SharedLibrary library;
    library.m_error = candidates.empty() ? "no candidate libraries were given" : std::move(errors);
    return library;
}

bool SharedLibrary::isLoaded() const noexcept
{
    return m_handle != nullptr;
}

const std::string& SharedLibrary::getError() const noexcept
{
    return m_error;
}

const void* SharedLibrary::getNativeHandle() const noexcept
{
    return m_handle;
}

void* SharedLibrary::getSymbol(const char* name) const noexcept
{
    if (!m_handle || !name)
    {
        return nullptr;
    }
#if defined(_WIN32)
    return reinterpret_cast<void*>(::GetProcAddress(static_cast<HMODULE>(m_handle), name));
#else
    return ::dlsym(m_handle, name);
#endif
}

void SharedLibrary::keepLoaded() noexcept
{
    m_unloadOnDestruction = false;
}

void SharedLibrary::_unload() noexcept
{
    if (m_handle && m_unloadOnDestruction)
    {
#if defined(_WIN32)
        ::FreeLibrary(static_cast<HMODULE>(m_handle));
#else
        ::dlclose(m_handle);
#endif
    }
    m_handle = nullptr;
    m_unloadOnDestruction = true;
}

std::filesystem::path getModulePath(const void* address)
{
    if (!address)
    {
        return {};
    }
#if defined(_WIN32)
    HMODULE module = nullptr;
    if (!::GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                              static_cast<LPCWSTR>(address), &module))
    {
        return {};
    }
    // GetModuleFileNameW truncates silently and returns the buffer size when the path does not fit, so grow the
    // buffer until the returned length leaves room for the terminator.
    std::wstring path(MAX_PATH, L'\0');
    while (true)
    {
        const DWORD length = ::GetModuleFileNameW(module, path.data(), static_cast<DWORD>(path.size()));
        if (length == 0)
        {
            return {};
        }
        if (length < path.size())
        {
            path.resize(length);
            return path;
        }
        if (path.size() >= g_kMaximumPathLength)
        {
            return {};
        }
        path.resize(path.size() * 2);
    }
#else
    Dl_info info{};
    if (::dladdr(address, &info) == 0 || !info.dli_fname)
    {
        return {};
    }
    return info.dli_fname;
#endif
}

std::string getSharedLibraryFileName(std::string_view name)
{
#if defined(_WIN32)
    return std::string(name) + ".dll";
#elif defined(__APPLE__)
    return "lib" + std::string(name) + ".dylib";
#else
    return "lib" + std::string(name) + ".so";
#endif
}

} // namespace system
} // namespace common
} // namespace isaacsim
