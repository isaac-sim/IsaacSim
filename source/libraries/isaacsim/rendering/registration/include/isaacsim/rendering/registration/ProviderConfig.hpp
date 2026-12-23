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

#include "isaacsim/rendering/registration/Export.h"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>

#include <memory>
#include <string>

namespace isaacsim
{
namespace rendering
{
namespace registration
{

/**
 * @brief The OVRTX C ABI library of one renderer, offered to a ProviderConfig while it applies its settings.
 * @details Valid only during ProviderConfig::apply(), which runs while no other call uses the renderer.
 */
class ISAACSIM_RENDERING_REGISTRATION_API ProviderExtensions
{
public:
    /** @brief Destroys the view. */
    virtual ~ProviderExtensions();

    /**
     * @brief Looks up an extension table of the renderer's library with ovrtx_query_extension().
     * @param[in] name Name of the extension.
     * @return The library's immutable table, valid until the library unloads, or nullptr if it lacks the extension.
     */
    virtual const void* queryExtension(const char* name) const = 0;

    /** @brief Returns the renderer, an ovrtx_renderer_t pointer, that extension calls take. */
    virtual void* getRenderer() const = 0;

    /** @brief Returns the calling thread's last error of the renderer's library. */
    virtual std::string getLastError() const = 0;
};

/**
 * @brief The renderer library of a renderer participant and the library-specific settings it applies.
 * @details This class names the library; libraries with settings, such as Vulkan, derive from it. Renderers of
 * different libraries render in one process. Each library is loaded once and stays loaded, however its path is
 * spelled. Every library exports the same OVRTX C ABI names, so a library opened with local symbols must bind calls to
 * its own functions (on Linux, for example, linked with -Bsymbolic-functions and with no SONAME that matches another
 * library's file name). On Windows, where modules are found by file name, each library needs its own file name.
 */
class ISAACSIM_RENDERING_REGISTRATION_API ProviderConfig
{
public:
    /**
     * @brief Names the renderer library.
     * @param[in] library Absolute path of an OVRTX C ABI library, such as a provider like Vulkan, or a file name
     *            that openLibrary() resolves. A renderer rejects an empty name.
     */
    explicit ProviderConfig(std::string library);

    /** @brief Destroys the configuration. */
    virtual ~ProviderConfig();

    /** @brief Returns the path or file name of the renderer library. */
    const std::string& getLibrary() const noexcept;

    /**
     * @brief Opens the renderer library.
     * @details Called whenever a renderer of the library attaches and when its schemas are registered; the library
     * stays loaded once opened. This class opens getLibrary() with its symbols kept local: an absolute path also
     * searches the library's own directory for its dependencies on Windows, and a file name uses the platform's default
     * search. A library that must export its symbols globally, or that another component may already have loaded,
     * overrides this.
     * @return The opened library, or an object whose SharedLibrary::getError() says why opening failed.
     */
    virtual common::system::SharedLibrary openLibrary() const;

    /**
     * @brief Applies the settings to a renderer of the library.
     * @details Called once the renderer is created and before it renders, and again for each replacement passed to
     * Renderer::setProviderConfig(). A renderer keeps the settings applied to it, and is reused or reconfigured only
     * by settings of the same dynamic type, so an implementation sets every setting it owns. When a replacement fails,
     * the renderer applies the current settings again to set back anything the failed one changed; if that also
     * fails, the settings are unspecified until a later replacement succeeds. Check values before changing any setting
     * where possible. An exception counts as a failure. This class has no settings and succeeds.
     * @param[in] extensions The renderer's library and renderer.
     * @return Success, or the failure; a failure at creation fails the participant's initialization.
     */
    virtual common::interfaces::Result<void> apply(const ProviderExtensions& extensions) const;

    /**
     * @brief Returns whether the library draws selection outlines, so a renderer can offer them before it loads it.
     * @details A library that implements the OVRTX selection functions returns true, which this class does; one whose
     * selection functions fail overrides this to return false.
     */
    virtual bool supportsSelectionOutline() const;

    /**
     * @brief Copies the configuration, including the settings of a derived one; derived configurations override it.
     * @details Language bindings keep copies, made with copy(), so that renderers never own objects of another
     * runtime, such as Python.
     * @return An independent copy.
     */
    virtual std::shared_ptr<const ProviderConfig> clone() const;

    /**
     * @brief Copies the configuration with clone(), refusing a copy that would lose the settings of a derived type.
     * @return An independent copy of the same type.
     * @throws std::invalid_argument If clone() returns null or another type, such as when a derived configuration
     * does not override it.
     */
    std::shared_ptr<const ProviderConfig> copy() const;

private:
    std::string m_library;
};

} // namespace registration
} // namespace rendering
} // namespace isaacsim
