// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

/// @cond INTERNAL_BINDINGS
// Binding support shared by the isaacsim.viewports modules' Python bindings; not a supported API for other libraries.
#include <isaacsim/viewports/manager/ViewportManager.hpp>
#include <isaacsim/viewports/manager/nanobind/FrameCaster.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <type_traits>
namespace isaacsim
{
namespace viewports
{
namespace manager
{
namespace bindings
{
/**
 * @brief Adapt an application-supplied Python provider to a native connection interface.
 * @details read_frame, picking_capabilities and pick are optional: a provider without the attribute gets the Base
 * implementation. Only AttributeError means absent (findAttribute()); an exception from a property getter
 * propagates. Derived adapters, such as a visualizer backend, bind their extra methods through m_object.
 * @tparam Base ViewportConnection or an interface derived from it.
 */
template <typename Base = ViewportConnection>
class PythonConnection : public Base
{
    static_assert(std::is_base_of_v<ViewportConnection, Base>, "PythonConnection adapts a ViewportConnection");

public:
    /** @brief Retain the Python provider; it is released under the GIL on any thread. */
    explicit PythonConnection(nanobind::handle object) : m_object(retain(object))
    {
    }
    Metadata describe() const override
    {
        return invokePython([&] { return fromPython(m_object->attr("describe")()); });
    }
    void setDemand(bool visible, uint32_t width, uint32_t height) override
    {
        invokePython(
            [&]
            {
                m_object->attr("set_demand")(nanobind::arg("visible") = visible, nanobind::arg("width") = width,
                                             nanobind::arg("height") = height);
            });
    }
    std::optional<ViewportFrame> readFrame() override
    {
        return invokePython(
            [&]() -> std::optional<ViewportFrame>
            {
                const auto method = findAttribute(*m_object, "read_frame");
                if (!method.is_valid())
                {
                    return Base::readFrame();
                }
                auto result = method();
                return result.is_none() ? std::nullopt : std::optional<ViewportFrame>(bindings::readFrame(result));
            });
    }
    Metadata pickingCapabilities() const override
    {
        return invokePython(
            [&]
            {
                const auto method = findAttribute(*m_object, "picking_capabilities");
                return method.is_valid() ? fromPython(method()) : Base::pickingCapabilities();
            });
    }
    Metadata pick(const Metadata& request) override
    {
        // Picking is synchronous; preserve provider exception types for the calling Python host.
        nanobind::gil_scoped_acquire guard;
        const auto method = findAttribute(*m_object, "pick");
        return method.is_valid() ? fromPython(method(toPython(request))) : Base::pick(request);
    }
    void close() override
    {
        invokePython([&] { m_object->attr("close")(); });
    }

protected:
    /** @brief The adapted Python provider. */
    std::shared_ptr<nanobind::object> m_object;
};
/** @brief Preserve a native connection or adapt an application-supplied Python provider. */
inline std::shared_ptr<ViewportConnection> readConnection(nanobind::handle value)
{
    if (nanobind::isinstance<ViewportConnection>(value))
    {
        return nanobind::cast<std::shared_ptr<ViewportConnection>>(value);
    }
    return std::make_shared<PythonConnection<>>(value);
}
}
}
}
}

/// @endcond
