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

#include "isaacsim/common/system/Export.h"

#include <filesystem>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace system
{

/**
 * @brief When the loader resolves the undefined symbols of a library it loads.
 * @details Windows always resolves them at load time and ignores this setting.
 */
enum class SymbolBinding
{
    /** @brief Resolve each function on its first call (`RTLD_LAZY`). */
    eLazy,

    /** @brief Resolve every symbol before the load returns (`RTLD_NOW`). */
    eImmediate,
};

/**
 * @brief Whether a loaded library's symbols resolve references from libraries loaded after it.
 * @details Windows has no process-wide symbol namespace and ignores this setting.
 */
enum class SymbolScope
{
    /** @brief Keep the library's symbols private to explicit lookups (`RTLD_LOCAL`). */
    eLocal,

    /** @brief Make the library's symbols available to later loads (`RTLD_GLOBAL`). */
    eGlobal,
};

/**
 * @brief Where the loader looks for a library and its dependencies.
 */
enum class SearchPolicy
{
    /**
     * @brief Use the platform's default search.
     * @details On Windows, the dependencies of a library given by absolute path are also searched for in that
     * library's own directory.
     */
    eDefault,

    /**
     * @brief Search only the Windows system directory.
     * @details Use with a bare file name for driver-installed libraries such as `nvcuda.dll`, so that a copy planted
     * in the working directory or on `PATH` is never loaded. A library given by absolute path is still loaded from
     * that path; only its dependencies are restricted to the system directory. Other platforms have no equivalent and
     * use the default search.
     */
    eSystemDirectory,

    /**
     * @brief Resolve a library given by absolute path, and its dependencies, through the Windows default directories.
     * @details Searches the library's own directory, the application directory, the system directory, and
     * directories registered with `AddDllDirectory` (such as Python's `os.add_dll_directory`), but neither `PATH`
     * nor the working directory. The path must be absolute. Other platforms use the default search.
     */
    eLibraryDirectory,
};

/**
 * @brief How @ref SharedLibrary::open loads a library.
 */
struct LoadOptions
{
    /** @brief When the library's undefined symbols are resolved. */
    SymbolBinding binding = SymbolBinding::eImmediate;

    /** @brief Whether the library's symbols are visible to later loads. */
    SymbolScope scope = SymbolScope::eLocal;

    /** @brief Where the library is searched for. */
    SearchPolicy search = SearchPolicy::eDefault;
};

/**
 * @brief Owns a shared library loaded at runtime and resolves its symbols.
 * @details
 * A failed load does not throw: the returned object reports @ref isLoaded() as `false` and @ref getError()
 * describes the failure, as reported by the platform loader at the time it failed. The library is unloaded when
 * the owning object is destroyed, unless @ref keepLoaded() was called.
 *
 * @code{.cpp}
 * using isaacsim::common::system::SharedLibrary;
 * SharedLibrary driver = SharedLibrary::openFirst({ "libcuda.so.1", "libcuda.so" });
 * if (!driver.isLoaded())
 * {
 *     return driver.getError();
 * }
 * const auto initialize = driver.getFunction<int (*)(unsigned int)>("cuInit");
 * @endcode
 */
class ISAACSIM_COMMON_SYSTEM_API SharedLibrary
{
public:
    /** @brief Construct an object that holds no library. */
    SharedLibrary() noexcept = default;

    /** @brief Unload the library unless @ref keepLoaded() was called. */
    ~SharedLibrary();

    /**
     * @brief Take ownership of another object's library.
     * @param[in,out] other The object to take the library from; it holds no library afterwards.
     */
    SharedLibrary(SharedLibrary&& other) noexcept;

    /**
     * @brief Release the current library as the destructor would, then take ownership of another object's library.
     * @param[in,out] other The object to take the library from; it holds no library afterwards.
     * @return This object.
     */
    SharedLibrary& operator=(SharedLibrary&& other) noexcept;

    /** @brief Copying is disabled; an object owns its library reference exclusively. */
    SharedLibrary(const SharedLibrary&) = delete;
    /** @brief Copy assignment is disabled; an object owns its library reference exclusively. */
    SharedLibrary& operator=(const SharedLibrary&) = delete;

    /**
     * @brief Load a library.
     * @details A bare file name is searched for according to @p options; a path is loaded from that location.
     * Loading a library that the process has already loaded returns another reference to it.
     * @param[in] path File name or path of the library.
     * @param[in] options How the library is loaded.
     * @return The loaded library, or an object whose @ref getError() describes why loading failed.
     */
    [[nodiscard]] static SharedLibrary open(const std::filesystem::path& path, const LoadOptions& options = {});

    /**
     * @brief Load the first library in a list that loads successfully.
     * @param[in] candidates File names or paths to try, in order.
     * @param[in] options How each candidate is loaded.
     * @return The first library that loaded, or an object whose @ref getError() lists every candidate's failure,
     *         separated by semicolons. When @p candidates is empty, @ref getError() says that no candidates were given.
     */
    [[nodiscard]] static SharedLibrary openFirst(const std::vector<std::filesystem::path>& candidates,
                                                 const LoadOptions& options = {});

    /**
     * @brief Get another reference to a library the process has already loaded, without loading it.
     * @details Use to share a library another component loaded, such as one Python preloaded from its own
     * distribution. On Linux and macOS, the binding and scope options are passed to the loader, so
     * @ref SymbolScope::eGlobal promotes the library's symbols to global scope; the search policy is ignored. Windows
     * ignores every option.
     * @param[in] name File name or path the library was loaded under.
     * @param[in] options How the existing library is reopened.
     * @return The library, or an object whose @ref getError() says it is not loaded.
     */
    [[nodiscard]] static SharedLibrary findLoaded(const std::filesystem::path& name, const LoadOptions& options = {});

    /**
     * @brief Check whether this object holds a loaded library.
     * @return `true` if a library is loaded.
     */
    bool isLoaded() const noexcept;

    /**
     * @brief Get the reason the library failed to load.
     * @return The loader's error message, or an empty string if the library loaded or no load was attempted.
     */
    const std::string& getError() const noexcept;

    /**
     * @brief Get the platform's handle of the loaded library.
     * @details The platform returns one handle per loaded file, however its path was spelled, so equal handles mean
     * the same library. The handle stays owned by this object.
     * @return `dlopen` or `LoadLibrary` handle, or `nullptr` if no library is loaded.
     */
    const void* getNativeHandle() const noexcept;

    /**
     * @brief Look up an exported symbol.
     * @param[in] name The symbol's exported (unmangled C) name.
     * @return The symbol's address, or `nullptr` if it is not exported or no library is loaded.
     */
    void* getSymbol(const char* name) const noexcept;

    /**
     * @brief Look up an exported function that the caller requires.
     * @tparam Function Function pointer type to cast the symbol to.
     * @param[in] name The function's exported (unmangled C) name.
     * @return The function.
     * @throws std::runtime_error If the function is not exported or no library is loaded.
     */
    template <class Function>
    Function getFunction(const char* name) const
    {
        void* symbol = getSymbol(name);
        if (!symbol)
        {
            throw std::runtime_error(std::string("Shared library does not export required symbol '") + name + "'");
        }
        return reinterpret_cast<Function>(symbol);
    }

    /**
     * @brief Keep the library loaded for the rest of the process.
     * @details Use when objects created by the library, such as driver contexts, can outlive this object, including
     * during static destruction. Symbols can still be looked up afterwards.
     */
    void keepLoaded() noexcept;

private:
    void _unload() noexcept;

    void* m_handle = nullptr;
    bool m_unloadOnDestruction = true;
    std::string m_error;
};

/**
 * @brief Get the path of the executable or shared library that contains an address.
 * @details Pass the address of a function or variable defined in the calling library to locate files installed
 * beside it, independently of the library search path. The address must belong to the caller: an address inside
 * this library resolves to this library's own path. A relative shared-library result (see @return) is only valid
 * against the working directory at load time, so resolve it before anything changes the working directory.
 * @param[in] address An address inside a loaded executable or shared library.
 * @return The containing file's path as the loader recorded it, or an empty path if @p address does not belong to a
 * loaded module. On Linux and macOS a shared library's path is relative if it was loaded through a relative path;
 * for the main executable, Linux reports `argv[0]`, which need not be a usable path.
 */
ISAACSIM_COMMON_SYSTEM_API std::filesystem::path getModulePath(const void* address);

/**
 * @brief Get the platform's file name for a shared library.
 * @param[in] name Library name without platform prefix or extension, such as `isaacsim-common-system`.
 * @return `name.dll` on Windows, `libname.dylib` on macOS, and `libname.so` elsewhere.
 */
ISAACSIM_COMMON_SYSTEM_API std::string getSharedLibraryFileName(std::string_view name);

} // namespace system
} // namespace common
} // namespace isaacsim
