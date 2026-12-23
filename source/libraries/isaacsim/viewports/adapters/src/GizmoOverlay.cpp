// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "isaacsim/viewports/adapters/GizmoOverlay.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/visualizers/VisualizerManager.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace isaacsim
{
namespace viewports
{
namespace adapters
{
namespace
{
using Matrix = std::array<std::array<double, 4>, 4>;
using Point = std::array<double, 3>;
using Vector = std::array<double, 4>;
namespace ca = common::array;
Vector multiply(const Matrix& matrix, const Vector& value)
{
    Vector result{};
    for (size_t row = 0; row < 4; ++row)
    {
        for (size_t column = 0; column < 4; ++column)
        {
            result[row] += matrix[row][column] * value[column];
        }
    }
    return result;
}
Matrix multiply(const Matrix& a, const Matrix& b)
{
    Matrix result{};
    for (size_t row = 0; row < 4; ++row)
    {
        for (size_t column = 0; column < 4; ++column)
        {
            for (size_t index = 0; index < 4; ++index)
            {
                result[row][column] += a[row][index] * b[index][column];
            }
        }
    }
    return result;
}
Vector solve(Matrix matrix, Vector value)
{
    for (size_t column = 0; column < 4; ++column)
    {
        size_t pivot = column;
        for (size_t row = column + 1; row < 4; ++row)
        {
            if (std::abs(matrix[row][column]) > std::abs(matrix[pivot][column]))
            {
                pivot = row;
            }
        }
        if (std::abs(matrix[pivot][column]) < 1e-12)
        {
            throw std::invalid_argument("Camera matrix is singular");
        }
        std::swap(matrix[pivot], matrix[column]);
        std::swap(value[pivot], value[column]);
        const auto scale = matrix[column][column];
        for (size_t index = column; index < 4; ++index)
        {
            matrix[column][index] /= scale;
        }
        value[column] /= scale;
        for (size_t row = 0; row < 4; ++row)
        {
            if (row == column)
            {
                continue;
            }
            const auto factor = matrix[row][column];
            for (size_t index = column; index < 4; ++index)
            {
                matrix[row][index] -= factor * matrix[column][index];
            }
            value[row] -= factor * value[column];
        }
    }
    return value;
}
std::optional<Point> project(const manager::Metadata& value, bool screen, const std::optional<Matrix>& matrix)
{
    if (!value.is_array() || value.size() != 3)
    {
        return std::nullopt;
    }
    Point position{};
    for (size_t index = 0; index < 3; ++index)
    {
        if (!value[index].is_number())
        {
            return std::nullopt;
        }
        // Scene values are finite; compose() also skips a projection that is not.
        position[index] = value[index].get<double>();
    }
    if (screen)
    {
        return position;
    }
    if (!matrix)
    {
        return std::nullopt;
    }
    const auto clip = multiply(*matrix, Vector{ position[0], position[1], position[2], 1 });
    if (!std::isfinite(clip[3]) || clip[3] <= 0)
    {
        return std::nullopt;
    }
    return Point{ (clip[0] / clip[3] + 1) / 2, (1 - clip[1] / clip[3]) / 2, clip[2] / clip[3] };
}
}
class GizmoOverlay::State
{
public:
    std::weak_ptr<visualizers::VisualizerManager> visualizers;
    std::string scene, owner;
    mutable std::recursive_mutex lock;
    manager::Metadata handles = manager::Metadata::object();
    std::optional<Matrix> matrix;
    uint32_t width = 1, height = 1;
    struct Edit
    {
        std::string object, id;
        bool screen;
        std::optional<Matrix> matrix;
        double depth;
        manager::Metadata preview;
    };
    std::optional<Edit> edit;
    std::shared_ptr<visualizers::VisualizerManager> manager() const
    {
        auto result = visualizers.lock();
        if (!result)
        {
            throw std::runtime_error("The visualizer manager has been released");
        }
        return result;
    }
};
GizmoOverlay::GizmoOverlay(std::shared_ptr<visualizers::VisualizerManager> visualizers, std::string scene, std::string owner)
    : m_state(std::make_unique<State>())
{
    if (!visualizers || scene.empty() || owner.empty())
    {
        throw std::invalid_argument("An overlay needs a manager, scene and owner");
    }
    m_state->visualizers = visualizers;
    m_state->scene = std::move(scene);
    m_state->owner = std::move(owner);
}
GizmoOverlay::~GizmoOverlay()
{
    try
    {
        cancel();
    }
    catch (...)
    {
    }
}
manager::Metadata GizmoOverlay::describe() const
{
    return { { "type", "overlay" }, { "depth_occlusion", false }, { "interaction", "translation" } };
}
void GizmoOverlay::replaceScene(const manager::Metadata&)
{
}
void GizmoOverlay::setDemand(bool, uint32_t, uint32_t)
{
}
void GizmoOverlay::close()
{
    cancel();
}
ca::Array GizmoOverlay::compose(const manager::ViewportFrame& frame, const ca::Array& pixels)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.adapters");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "GizmoOverlay.compose");

    const auto& shape = pixels.shape();
    if (!pixels.device().isCpu() || pixels.dtype() != ca::Dtype::UInt8() || shape.ndim() != 3 || shape[2] != 4 ||
        shape[0] < 1 || shape[1] < 1 || shape[0] > 16384 || shape[1] > 16384)
    {
        throw std::invalid_argument("Overlay composition requires nonempty CPU RGBA8 pixels");
    }
    manager::validateFrame(frame);
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    m_state->matrix =
        frame.camera ? std::optional<Matrix>(multiply(frame.camera->projection, frame.camera->view)) : std::nullopt;
    m_state->width = shape[1];
    m_state->height = shape[0];
    auto image = pixels.copy();
    auto* data = static_cast<uint8_t*>(image.data());
    m_state->handles = manager::Metadata::object();
    const auto objects = m_state->manager()->snapshot(m_state->scene).at("objects");
    for (auto item = objects.begin(); item != objects.end(); ++item)
    {
        const auto& object = item.value();
        const auto value = m_state->edit && m_state->edit->object == item.key() ?
                               m_state->edit->preview :
                               object.value("value", manager::Metadata());
        const auto position = project(value, object.value("space", "world") == "screen", m_state->matrix);
        if (!position ||
            !std::all_of(position->begin(), position->end(), [](double value) { return std::isfinite(value); }) ||
            (*position)[0] < 0 || (*position)[0] > 1 || (*position)[1] < 0 || (*position)[1] > 1)
        {
            continue;
        }
        m_state->handles[item.key()] = { { "position", *position }, { "object", object } };
        const int x = static_cast<int>((*position)[0] * (m_state->width - 1));
        const int y = static_cast<int>((*position)[1] * (m_state->height - 1));
        auto rectangle = [&](int dx, int dy, std::array<uint8_t, 4> color)
        {
            for (int row = std::max(0, y - dy); row <= std::min(int(m_state->height) - 1, y + dy); ++row)
            {
                for (int column = std::max(0, x - dx); column <= std::min(int(m_state->width) - 1, x + dx); ++column)
                {
                    std::copy(color.begin(), color.end(), data + (size_t(row) * m_state->width + column) * 4);
                }
            }
        };
        rectangle(9, 2, { 255, 80, 40, 255 });
        rectangle(2, 9, { 40, 255, 80, 255 });
    }
    return image;
}
bool GizmoOverlay::pointer(const std::string& event, double x, double y)
{
    if (event != "down" && event != "move" && event != "up" && event != "cancel")
    {
        throw std::invalid_argument("Pointer event '" + event + "' is not down, move, up or cancel");
    }
    if (!std::isfinite(x) || !std::isfinite(y))
    {
        throw std::invalid_argument("Pointer coordinates must be finite");
    }
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (event == "cancel")
    {
        const bool active = bool(m_state->edit);
        cancel();
        return active;
    }
    if (event == "down")
    {
        if (m_state->edit)
        {
            return true;
        }
        double distance = 12;
        std::string selected;
        for (auto item = m_state->handles.begin(); item != m_state->handles.end(); ++item)
        {
            const auto p = item.value().at("position").get<Point>();
            const auto candidate = std::hypot((p[0] - x) * m_state->width, (p[1] - y) * m_state->height);
            if (candidate <= distance)
            {
                distance = candidate;
                selected = item.key();
            }
        }
        if (selected.empty())
        {
            return false;
        }
        const auto& handle = m_state->handles.at(selected);
        auto id = m_state->manager()->beginEdit(m_state->scene, selected, m_state->owner);
        m_state->edit = State::Edit{ selected,
                                     std::move(id),
                                     handle.at("object").value("space", "world") == "screen",
                                     m_state->matrix,
                                     handle.at("position").at(2).get<double>(),
                                     handle.at("object").at("value") };
        return true;
    }
    if (!m_state->edit)
    {
        return false;
    }
    if (event == "move")
    {
        const auto& edit = *m_state->edit;
        Point value{ x, y, edit.depth };
        if (!edit.screen)
        {
            if (!edit.matrix)
            {
                throw std::invalid_argument("World dragging requires captured calibration");
            }
            const auto point = solve(*edit.matrix, Vector{ x * 2 - 1, 1 - y * 2, edit.depth, 1 });
            if (!std::isfinite(point[3]) || std::abs(point[3]) < 1e-12)
            {
                throw std::invalid_argument("Pointer cannot be unprojected to a finite position");
            }
            value = { point[0] / point[3], point[1] / point[3], point[2] / point[3] };
        }
        m_state->manager()->updateEdit(m_state->scene, edit.id, value, m_state->owner);
        m_state->edit->preview = value;
    }
    else // "up"
    {
        auto edit = std::move(*m_state->edit);
        m_state->edit.reset();
        m_state->manager()->commitEdit(m_state->scene, edit.id, m_state->owner);
    }
    return true;
}
void GizmoOverlay::cancel()
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    if (!m_state->edit)
    {
        return;
    }
    auto edit = std::move(*m_state->edit);
    m_state->edit.reset();
    if (auto manager = m_state->visualizers.lock())
    {
        manager->cancelEdit(m_state->scene, edit.id, m_state->owner);
    }
}
manager::Metadata GizmoOverlay::getHandles() const
{
    std::lock_guard<std::recursive_mutex> guard(m_state->lock);
    return m_state->handles;
}
}
}
}
