// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "ovgl_asset_io.h"

#include <OmniClient.h>

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#include <tlhelp32.h>
#else
#include <dlfcn.h>
#ifdef __linux__
#include <link.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif
#endif

namespace ovgl::detail {
namespace {
struct FileCloser { void operator()(std::FILE* file) const { std::fclose(file); } };

bool is_uri(const std::string& path) {
    const size_t colon = path.find(':');
    if (colon == std::string::npos || colon <= 1) return false; // includes Windows drive paths
    return path.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789+.-", 0) == colon;
}

struct Client {
#ifdef _WIN32
    HMODULE module = nullptr;
    ~Client() { if (module) FreeLibrary(module); }
#else
    void* module = nullptr;
    ~Client() { if (module) dlclose(module); }
    const void* module_base = nullptr;
#endif
    decltype(&omniClientStat) stat = nullptr;
    decltype(&omniClientReadFile) read = nullptr;
    decltype(&omniClientWaitFor) wait = nullptr;
    decltype(&omniClientStop) stop = nullptr;
    decltype(&omniClientGetVersionString) version = nullptr;

    template<class T> bool bind(T& function, const char* name) {
#ifdef _WIN32
        function = reinterpret_cast<T>(GetProcAddress(module, name));
        HMODULE owner = nullptr;
        return function && GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                    GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                    reinterpret_cast<LPCSTR>(function), &owner) && owner == module;
#else
        function = reinterpret_cast<T>(dlsym(module, name));
        Dl_info owner{};
        // All function entries must come from this one service, not a dependency.
        return function && dladdr(reinterpret_cast<void*>(function), &owner) &&
               owner.dli_fbase == module_base;
#endif
    }

    bool open(std::string& error) {
#ifdef _WIN32
        HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPMODULE | TH32CS_SNAPMODULE32, GetCurrentProcessId());
        MODULEENTRY32W entry{};
        entry.dwSize = sizeof(entry);
        unsigned count = 0;
        const void* base = nullptr;
        if (snapshot != INVALID_HANDLE_VALUE) {
            if (Module32FirstW(snapshot, &entry)) do {
                if (_wcsicmp(entry.szModule, L"omniclient.dll") == 0) {
                    base = entry.modBaseAddr;
                    ++count;
                }
            } while (Module32NextW(snapshot, &entry));
            CloseHandle(snapshot);
        }
        if (count == 1)
            GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS, reinterpret_cast<LPCWSTR>(base), &module);
#elif defined(__linux__)
        struct Loaded { std::array<char, 4096> name{}; const void* base = nullptr; unsigned count = 0; } loaded;
        dl_iterate_phdr([](dl_phdr_info* info, size_t, void* context) {
            auto& result = *static_cast<Loaded*>(context);
            const char* path = info->dlpi_name;
            const char* base = std::strrchr(path, '/');
            base = base ? base + 1 : path;
            if (std::strcmp(base, "libomniclient.so") == 0) {
                ++result.count;
                if (std::strlen(path) < result.name.size()) {
                    std::memcpy(result.name.data(), path, std::strlen(path) + 1);
                    result.base = reinterpret_cast<const void*>(info->dlpi_addr);
                }
            }
            return 0;
        }, &loaded);
        if (loaded.count != 1 || !loaded.name[0]) {
            error = "asset read requires exactly one already-loaded OmniClient service";
            return false;
        }
        module = dlopen(loaded.name.data(), RTLD_NOW | RTLD_LOCAL | RTLD_NOLOAD);
        module_base = loaded.base;
#else
        error = "remote asset service binding is unsupported on this platform";
        return false;
#endif
        if (!module || !bind(version, "omniClientGetVersionString") ||
            !bind(stat, "omniClientStat") || !bind(read, "omniClientReadFile") ||
            !bind(wait, "omniClientWaitFor") || !bind(stop, "omniClientStop")) {
            error = "already-loaded OmniClient service lacks the public asset-read API";
            return false;
        }
        const std::string expected = std::to_string(OMNICLIENT_VERSION_MAJOR) + "." +
            std::to_string(OMNICLIENT_VERSION_MINOR) + "." + std::to_string(OMNICLIENT_VERSION_PATCH);
        const char* actual = version();
        if (!actual || std::strncmp(actual, expected.c_str(), expected.size()) != 0 ||
            (actual[expected.size()] && actual[expected.size()] != '-' && actual[expected.size()] != '+')) {
            error = "loaded OmniClient version differs from the selected public headers";
            return false;
        }
        return true;
    }
};

struct Completion {
    std::mutex mutex;
    size_t limit = 0;
    bool called = false;
    bool ok = false;
    std::vector<uint8_t> bytes;
    // Diagnostic snapshots only. Callback strings are borrowed; copy at most
    // 512 bytes while they are valid, without allocating or changing status.
    bool capture_identity = false, hash_present = false;
    bool version_present = false, version_truncated = false;
    std::array<char, 513> identity_version{};
    uint64_t source_bytes = 0;
    void capture_version(const char* version) noexcept {
        if (!capture_identity || !version || !version[0]) return;
        version_present = true;
        size_t n = 0;
        while (n < identity_version.size() - 1 && version[n]) {
            identity_version[n] = version[n]; ++n;
        }
        version_truncated = version[n] != '\0';
    }
};

struct AssetReadProfile {
    using Clock = std::chrono::steady_clock;
    const Completion& stat;
    const Completion& read;
    Clock::time_point started;
    bool enabled = false, stat_ok = false, read_ok = false;
    uint64_t sequence = 0, path_id = 1469598103934665603ull;
    double stat_submit_ms = 0.0, stat_complete_ms = 0.0;
    double read_submit_ms = 0.0, read_complete_ms = 0.0;
    AssetReadProfile(Completion& s, Completion& r, Clock::time_point start,
                     const std::string& path) : stat(s), read(r), started(start) {
        static const bool on = std::getenv("OVGL_PROFILE_LOAD") != nullptr;
        enabled = on;
        if (!enabled) return;
        static std::atomic<uint64_t> next{0}; sequence = ++next;
        for (unsigned char c : path) { path_id ^= c; path_id *= 1099511628211ull; }
        s.capture_identity = r.capture_identity = true;
    }
    double elapsed_ms() const {
        return enabled ? std::chrono::duration<double, std::milli>(Clock::now() - started).count() : 0.0;
    }
    ~AssetReadProfile() {
        if (!enabled) return;
        long pid = 0, tid = 0;
#ifdef __linux__
        pid = static_cast<long>(getpid()); tid = static_cast<long>(syscall(SYS_gettid));
#endif
        const bool match = stat_ok && read_ok && stat.version_present && read.version_present &&
            !stat.version_truncated && !read.version_truncated &&
            std::strcmp(stat.identity_version.data(), read.identity_version.data()) == 0;
        const double started_ms = std::chrono::duration<double, std::milli>(started.time_since_epoch()).count();
        // No URL/version/hash text is emitted. Identity flags qualify whether
        // this provider can support a future version-validated decoded memo.
        /* logging: allow printf - Carb-free public asset reader opt-in CPU diagnostics have no internal logger. */
        std::fprintf(stderr, "OVGLASSETREAD seq=%llu pid=%ld tid=%ld path-id=%016llx "
            "start-ms=%.3f total-ms=%.3f stat-submit=%.3f stat-complete=%.3f "
            "read-submit=%.3f read-complete=%.3f stat-ok=%d read-ok=%d stat-called=%d read-called=%d "
            "stat-bytes=%llu read-bytes=%llu stat-version=%d stat-hash=%d read-version=%d "
            "version-match=%d version-truncated=%d\n",
            static_cast<unsigned long long>(sequence), pid, tid,
            static_cast<unsigned long long>(path_id), started_ms, elapsed_ms(),
            stat_submit_ms, stat_complete_ms, read_submit_ms, read_complete_ms,
            stat_ok ? 1 : 0, read_ok ? 1 : 0, stat.called ? 1 : 0, read.called ? 1 : 0,
            static_cast<unsigned long long>(stat.source_bytes), static_cast<unsigned long long>(read.source_bytes),
            stat.version_present ? 1 : 0, stat.hash_present ? 1 : 0, read.version_present ? 1 : 0,
            match ? 1 : 0, stat.version_truncated || read.version_truncated ? 1 : 0);
    }
};

void OMNICLIENT_ABI on_stat(void* context, OmniClientResult result,
                           const OmniClientListEntry* entry) noexcept {
    auto& state = *static_cast<Completion*>(context);
    std::lock_guard<std::mutex> lock(state.mutex);
    state.called = true;
    if (state.capture_identity && entry) {
        state.source_bytes = entry->size;
        state.hash_present = entry->hash && entry->hash[0];
        state.capture_version(entry->version);
    }
    state.ok = result == eOmniClientResult_Ok && entry &&
        (entry->flags & fOmniClientItem_ReadableFile) && entry->size > 0 && entry->size <= state.limit;
}

void OMNICLIENT_ABI on_read(void* context, OmniClientResult result, const char* version,
                           OmniClientContent* content) noexcept {
    auto& state = *static_cast<Completion*>(context);
    std::lock_guard<std::mutex> lock(state.mutex);
    state.called = true;
    if (state.capture_identity) {
        state.capture_version(version);
        if (content) state.source_bytes = content->size;
    }
    if (result != eOmniClientResult_Ok || !content || !content->buffer ||
        !content->size || content->size > state.limit) return;
    try {
        const auto* begin = static_cast<const uint8_t*>(content->buffer);
        state.bytes.assign(begin, begin + content->size);
        state.ok = true;
    } catch (...) { state.ok = false; } // never unwind through the public C callback
}

bool complete(Client& client, OmniClientRequestId request, uint64_t timeout_ms,
              Completion& state, std::string& error) {
    if (request == kInvalidRequestId) {
        error = "OmniClient rejected the asset request";
        return false;
    }
    const bool finished = client.wait(request, timeout_ms);
    // Stop waits for in-flight callbacks. Never hold the callback mutex here;
    // it is the lifetime barrier before state and the NOLOAD pin are released.
    client.stop(request);
    std::lock_guard<std::mutex> lock(state.mutex);
    if (!finished || !state.called || !state.ok) {
        error = !finished ? "asset request timed out" : "asset read failed or exceeded the byte limit";
        return false;
    }
    return true;
}

} // namespace

bool read_asset_bytes(const std::string& path, std::vector<uint8_t>& out,
                      std::string& error, size_t max_bytes, uint64_t timeout_ms) {
    out.clear();
    error.clear();
    if (path.empty() || path.find('\0') != std::string::npos || !max_bytes || !timeout_ms) {
        error = "invalid asset read request";
        return false;
    }
    try {
        if (!is_uri(path)) {
            using File = std::unique_ptr<std::FILE, FileCloser>;
            File file(std::fopen(path.c_str(), "rb"));
            if (!file || std::fseek(file.get(), 0, SEEK_END) != 0) {
                error = "asset file cannot be opened";
                return false;
            }
            const long size = std::ftell(file.get());
            if (size <= 0 || static_cast<unsigned long long>(size) > max_bytes ||
                std::fseek(file.get(), 0, SEEK_SET) != 0) {
                error = "asset file is empty or exceeds the byte limit";
                return false;
            }
            std::vector<uint8_t> bytes(static_cast<size_t>(size));
            if (std::fread(bytes.data(), 1, bytes.size(), file.get()) != bytes.size()) {
                error = "asset file read was incomplete";
                return false;
            }
            out.swap(bytes);
            return true;
        }
        Client client;
        if (!client.open(error)) return false;
        const auto started = std::chrono::steady_clock::now();
        Completion stat_result, read_result;
        AssetReadProfile profile(stat_result, read_result, started, path);
        stat_result.limit = max_bytes;
        const auto stat_request = client.stat(path.c_str(), &stat_result, on_stat);
        profile.stat_submit_ms = profile.elapsed_ms();
        profile.stat_ok = complete(client, stat_request, timeout_ms, stat_result, error);
        profile.stat_complete_ms = profile.elapsed_ms() - profile.stat_submit_ms;
        if (!profile.stat_ok) return false;
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - started).count();
        if (static_cast<uint64_t>(elapsed) >= timeout_ms) {
            error = "asset request timed out";
            return false;
        }
        read_result.limit = max_bytes;
        const double read_started_ms = profile.elapsed_ms();
        const auto read_request = client.read(path.c_str(), &read_result, on_read);
        const double read_submitted_ms = profile.elapsed_ms();
        profile.read_submit_ms = read_submitted_ms - read_started_ms;
        profile.read_ok = complete(client, read_request,
                      timeout_ms - static_cast<uint64_t>(elapsed), read_result, error);
        profile.read_complete_ms = profile.elapsed_ms() - read_submitted_ms;
        if (!profile.read_ok) return false;
        out.swap(read_result.bytes);
        return true;
    } catch (...) {
        error = "asset read could not allocate its bounded buffer";
        return false;
    }
}

} // namespace ovgl::detail
