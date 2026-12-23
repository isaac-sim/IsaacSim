// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/InterfaceBindings.hpp>
#include <isaacsim/viewports/authoring/Inspection.hpp>
#include <isaacsim/viewports/authoring/Manipulation.hpp>
#include <isaacsim/viewports/manager/nanobind/MetadataCaster.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h> // IWYU pragma: keep
#include <nanobind/stl/pair.h> // IWYU pragma: keep
#include <nanobind/stl/vector.h> // IWYU pragma: keep

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>
namespace nb = nanobind;
using namespace nb::literals;
namespace va = isaacsim::viewports::authoring;
namespace bridge = isaacsim::viewports::manager::bindings;
namespace
{
using ClockCallback = nb::typed<nb::callable, nb::float_()>;
// Python exceptions from the clock propagate; a result that is a bool or not a real number is a TypeError.
double callClock(const nb::object& clock)
{
    nb::object value = clock();
    if (PyBool_Check(value.ptr()) || !nb::isinstance(value, nb::module_::import_("numbers").attr("Real")))
    {
        throw nb::type_error("The clock must return a float");
    }
    try
    {
        return nb::cast<double>(value);
    }
    catch (const nb::cast_error&)
    {
        throw nb::type_error("The clock must return a float");
    }
}
va::Pose readPose(nb::handle position, nb::handle orientation)
{
    try
    {
        return va::validatePose({ nb::cast<std::array<float, 3>>(position), nb::cast<std::array<float, 4>>(orientation) });
    }
    catch (const nb::cast_error&)
    {
        throw nb::value_error("Pose requires a finite position[3] and orientation[4] (xyzw)");
    }
}
// A missing key raises KeyError; a value that is not a string is a malformed command.
std::string readText(nb::dict body, const char* key)
{
    nb::object value = body[key];
    if (!nb::isinstance<nb::str>(value))
    {
        throw nb::value_error((std::string("The command's ") + key + " must be a string").c_str());
    }
    return nb::cast<std::string>(value);
}
nb::tuple makeArrays(const va::Pose& pose)
{
    auto numpy = nb::module_::import_("numpy");
    return nb::make_tuple(numpy.attr("array")(nb::cast(pose.position), "dtype"_a = "float32").attr("reshape")(1, 3),
                          numpy.attr("array")(nb::cast(pose.orientation), "dtype"_a = "float32").attr("reshape")(1, 4));
}
/** @brief Borrowed hold arguments: arrays over native storage that they own, rewritten in place, and the path. */
struct HeldArrays
{
    va::Pose* storage = nullptr;
    /** @brief Tuple of position array, orientation array, and path string. */
    std::shared_ptr<nb::object> arrays;
};
HeldArrays makeHeldArrays(const std::string& path)
{
    auto* storage = new va::Pose{};
    nb::capsule owner(storage, [](void* pose) noexcept { delete static_cast<va::Pose*>(pose); });
    auto position = nb::ndarray<nb::numpy, float, nb::shape<1, 3>>(storage->position.data(), { 1, 3 }, owner);
    auto orientation = nb::ndarray<nb::numpy, float, nb::shape<1, 4>>(storage->orientation.data(), { 1, 4 }, owner);
    return { storage,
             bridge::retain(nb::make_tuple(position.cast(), orientation.cast(), nb::str(path.data(), path.size()))) };
}
nb::handle readView(const va::Activation& activation)
{
    return nb::handle(static_cast<PyObject*>(const_cast<void*>(activation.context)));
}
class PythonBackend final : public va::PoseBackend
{
public:
    explicit PythonBackend(nb::handle backend) : m_backend(bridge::retain(backend))
    {
    }
    va::CapturedPose capture(const std::string& path) override
    {
        auto initial = m_backend->attr("capture")(path);
        auto position = initial[nb::int_(0)][nb::int_(0)];
        auto orientation = initial[nb::int_(1)][nb::int_(0)];
        auto retained = bridge::retain(initial);
        m_captures.erase(
            std::remove_if(m_captures.begin(), m_captures.end(), [](const auto& value) { return value.expired(); }),
            m_captures.end());
        m_captures.push_back(retained);
        return { readPose(position, orientation), std::move(retained) };
    }
    void hold(const std::string& path, const va::Pose& pose, const va::Activation& activation) override
    {
        // Reuse each held object's arrays; distinct simultaneous poses do not allocate every frame.
        auto found = m_arrays.find(path);
        if (found == m_arrays.end())
        {
            found = m_arrays.emplace(path, makeHeldArrays(path)).first;
        }
        // Rewrite the borrowed arrays every hold, so a backend that changed them cannot alter a later hold.
        *found->second.storage = pose;
        auto& arrays = *found->second.arrays;
        m_backend->attr("hold")(arrays[nb::int_(2)], arrays[nb::int_(0)], arrays[nb::int_(1)], readView(activation));
    }
    void release(const std::string& path) noexcept override
    {
        m_arrays.erase(path);
    }

    void restore(const std::string& path, const va::CapturedPose& pose, const va::Activation& activation) override
    {
        m_backend->attr("restore")(path, *std::static_pointer_cast<nb::object>(pose.state), readView(activation));
    }
    void flush(const va::Activation& activation) override
    {
        m_backend->attr("flush")(readView(activation));
    }
    nb::object getBackend() const
    {
        return *m_backend;
    }
    int traverse(visitproc visit, void* arg) const
    {
        Py_VISIT(m_backend->ptr());
        for (const auto& entry : m_arrays)
        {
            Py_VISIT(entry.second.arrays->ptr());
        }
        for (const auto& reference : m_captures)
        {
            if (auto captured = reference.lock())
            {
                Py_VISIT(captured->ptr());
            }
        }
        return 0;
    }

private:
    std::shared_ptr<nb::object> m_backend;
    std::unordered_map<std::string, HeldArrays> m_arrays;
    std::vector<std::weak_ptr<nb::object>> m_captures;
};
class PythonManipulation
{
public:
    PythonManipulation(nb::handle backend, double leaseSeconds, std::optional<ClockCallback> clock)
        : m_backend(std::make_shared<PythonBackend>(backend)), m_clock(clock ? nb::object(*clock) : nb::none())
    {
        // The controller reads the clock through this object, which owns it so that the GC can traverse and clear it.
        std::function<double()> readClock;
        if (clock)
        {
            readClock = [this] { return callClock(m_clock); };
        }
        m_core = std::make_unique<va::LiveManipulation>(m_backend, leaseSeconds, std::move(readClock));
    }
    nb::dict apply(const std::string& owner, nb::dict body, nb::handle view)
    {
        _requireActive();
        if (!body.contains("sequence") || !PyLong_CheckExact(body["sequence"].ptr()))
        {
            throw nb::value_error("A nonnegative integer sequence is required");
        }
        int overflow = 0;
        const auto sequence = PyLong_AsLongLongAndOverflow(body["sequence"].ptr(), &overflow);
        if (overflow)
        {
            throw nb::value_error("The sequence does not fit in 64 bits");
        }
        if (!body.contains("gesture") || !nb::isinstance<nb::str>(body["gesture"]))
        {
            throw nb::value_error("A gesture identifier is required");
        }
        va::GestureCommand command{ readText(body, "action"), readText(body, "path"),
                                    nb::cast<std::string>(body["gesture"]), sequence, std::nullopt };
        if (command.action == "update")
        {
            command.pose = readPose(body.get("position", nb::none()), body.get("orientation", nb::none()));
        }
        const auto pose = m_core->apply(owner, command, { nb::cast<int64_t>(view.attr("current_time")), view.ptr() });
        nb::dict result;
        result["position"] = nb::cast(pose.position);
        result["orientation"] = nb::cast(pose.orientation);
        return result;
    }
    nb::dict tick(nb::handle view)
    {
        _requireActive();
        m_core->tick({ nb::cast<int64_t>(view.attr("current_time")), view.ptr() });
        nb::dict result;
        result["held"] = nb::cast(m_core->getHeld());
        return result;
    }
    nb::dict releaseExpired()
    {
        _requireActive();
        m_core->releaseExpired();
        nb::dict result;
        result["held"] = nb::cast(m_core->getHeld());
        return result;
    }
    nb::object getBackend() const
    {
        _requireActive();
        return m_backend->getBackend();
    }
    int traverse(visitproc visit, void* arg) const
    {
        Py_VISIT(m_clock.ptr());
        return m_backend ? m_backend->traverse(visit, arg) : 0;
    }
    void clear()
    {
        m_core.reset();
        m_backend.reset();
        m_clock.reset();
    }

private:
    void _requireActive() const
    {
        if (!m_core)
        {
            throw nb::value_error("Manipulation controller has been cleared");
        }
    }
    std::shared_ptr<PythonBackend> m_backend;
    nb::object m_clock;
    std::unique_ptr<va::LiveManipulation> m_core;
};
// Python PropertyInspection: owns its clock like PythonManipulation, so the GC can traverse and clear it.
class PythonInspection
{
public:
    explicit PythonInspection(std::optional<ClockCallback> clock) : m_clock(clock ? nb::object(*clock) : nb::none())
    {
        std::function<double()> readClock;
        if (clock)
        {
            readClock = [this] { return callClock(m_clock); };
        }
        m_core = std::make_unique<va::PropertyInspection>(std::move(readClock));
    }
    va::PropertyInspection& getCore() const
    {
        if (!m_core)
        {
            throw nb::value_error("Property inspection has been cleared");
        }
        return *m_core;
    }
    int traverse(visitproc visit, void* arg) const
    {
        Py_VISIT(m_clock.ptr());
        return 0;
    }
    void clear()
    {
        m_core.reset();
        m_clock.reset();
    }

private:
    nb::object m_clock;
    std::unique_ptr<va::PropertyInspection> m_core;
};
// Type slots that report a binding object's Python references to the GC and drop them when it clears a cycle.
template <typename T>
PyType_Slot* gcSlots()
{
    static PyType_Slot s_slots[] = { { Py_tp_traverse, reinterpret_cast<void*>(
                                                           +[](PyObject* self, visitproc visit, void* arg) -> int
                                                           {
                                                               Py_VISIT(Py_TYPE(self));
                                                               return nb::inst_ready(self) ?
                                                                          nb::inst_ptr<T>(self)->traverse(visit, arg) :
                                                                          0;
                                                           }) },
                                     { Py_tp_clear, reinterpret_cast<void*>(+[](PyObject* self) -> int
                                                                            {
                                                                                if (nb::inst_ready(self))
                                                                                {
                                                                                    nb::inst_ptr<T>(self)->clear();
                                                                                }
                                                                                return 0;
                                                                            }) },
                                     { 0, nullptr } };
    return s_slots;
}
}
NB_MODULE(_bindings, module)
{
    module.doc() = "Native viewport authoring: property inspection, captured values and live pose manipulation.";
    nb::module_::import_("isaacsim.common.interfaces");
    module.def(
        "read_capture_value",
        [](const isaacsim::common::interfaces::IContext& context, const std::string& path,
           const std::string& attribute) -> nb::object
        {
            const auto& view = isaacsim::common::interfaces::bindings::requireData(context);
            auto result = [&]
            {
                nb::gil_scoped_release release;
                return view.read({ path }, attribute);
            }();
            if (!result.hasValue())
            {
                throw isaacsim::common::interfaces::StatusError(std::move(result).getError());
            }
            const auto& storage = result.getValue().getStorage();
            if (const auto* array = std::get_if<isaacsim::common::array::Array>(&storage))
            {
                return bridge::exportArray(array->toDevice(isaacsim::common::array::Device::Cpu()))[nb::int_(0)];
            }
            if (const auto* text = std::get_if<std::string>(&storage))
            {
                return nb::cast(*text);
            }
            // Multi-array values: the prim's row of each array, like a single array.
            if (const auto* arrays = std::get_if<isaacsim::common::interfaces::Values::ArrayList>(&storage))
            {
                nb::list rows;
                for (const auto& array : *arrays)
                {
                    rows.append(bridge::exportArray(array.toDevice(isaacsim::common::array::Device::Cpu()))[nb::int_(0)]);
                }
                return nb::tuple(rows);
            }
            return std::visit([](const auto& value) -> nb::object { return nb::cast(value)[nb::int_(0)]; }, storage);
        },
        "view"_a, "path"_a, "attribute"_a,
        nb::sig("def read_capture_value(view: isaacsim.common.interfaces.IContext, path: str, attribute: str) -> "
                "numpy.ndarray | str | list[str] | tuple[numpy.ndarray, ...]"),
        R"doc(Read one attribute for a captured scene prim.

Args:
    view: Context with data access for the capture's activation, such as a simulation view.
    path: Absolute prim path.
    attribute: Attribute name.

Returns:
    A read-only NumPy array for numeric data, a tuple of read-only arrays for multi-array data, a string for
    string data, or a string list for string-array data. Numeric data retains its storage; device data is
    transferred to the CPU.

Raises:
    StatusError: The prim or attribute cannot be read in this activation.

Example:
    Read a prim's vector attribute from the current participant activation's ``view``.

    .. code-block:: python

        from isaacsim.viewports.authoring import read_capture_value

        offset = read_capture_value(view, "/Object", "offset")
        print(offset.tolist())
)doc");
    nb::class_<va::InspectionDemand>(
        module, "InspectionDemand", "One deduplicated property selection shared by one or more inspectors.")
        .def_ro("paths", &va::InspectionDemand::paths, "Sorted, unique object identifiers to sample.")
        .def_ro("names", &va::InspectionDemand::names, "Sorted, unique attribute names to sample.");
    nb::class_<PythonInspection>(
        module, "PropertyInspection",
        "Bounded, thread-safe inspection demand and immutable snapshots; collect and publish on the backend participant.",
        nb::type_slots(gcSlots<PythonInspection>()))
        .def(nb::init<std::optional<ClockCallback>>(), nb::kw_only(), "clock"_a = nb::none(),
             R"doc(Create an inspection registry with no demand.

Args:
    clock: Callable returning monotonic seconds for demand leases, or None for a steady clock. Its exceptions
        propagate from ``request`` and ``collect``.
)doc")
        .def(
            "request",
            [](const PythonInspection& self, const std::string& owner, std::vector<std::string> paths,
               std::vector<std::string> names, bool refresh)
            {
                auto result = self.getCore().request(owner, std::move(paths), std::move(names), refresh);
                return nb::make_tuple(bridge::toPython(*result.snapshot), result.wake);
            },
            "owner"_a, "paths"_a, "names"_a, "refresh"_a = false,
            nb::sig("def request(self, owner: str, paths: collections.abc.Sequence[str], "
                    "names: collections.abc.Sequence[str], refresh: bool = False) -> "
                    "tuple[dict[str, typing.Any], bool]"),
            R"doc(Renew an inspector's demand for 2 seconds on the registry's clock, or release it with no paths.

Args:
    owner: Inspector identifier of 1 to 1024 characters; at most 32 inspectors are active.
    paths: At most 32 object identifiers of 1 to 1024 characters; empty releases the demand.
    names: At most 256 attribute names of 1 to 256 characters.
    refresh: Whether to request a new sample of an unchanged selection.

Returns:
    Tuple of the inspector's latest snapshot dictionary and whether a paused participant must be activated to
    sample it. The snapshot's ``state`` is ``"pending"`` until the first publication for a new selection, and
    ``"idle"`` after a release.

Raises:
    ValueError: A limit is exceeded, an identifier or name is empty or too long, or the clock returned a time that
        is not finite.
    TypeError: The clock returned a bool or a value that is not a real number.
)doc")
        .def(
            "collect", [](const PythonInspection& self) { return self.getCore().collect(); },
            R"doc(Drop expired demand and return the live selections, deduplicated across inspectors.

Returns:
    List of ``InspectionDemand`` values.

Raises:
    ValueError: The clock returned a time that is not finite.
    TypeError: The clock returned a bool or a value that is not a real number.
)doc")
        .def(
            "publish",
            [](const PythonInspection& self, const va::InspectionDemand& demand, nb::handle snapshot)
            { self.getCore().publish(demand, bridge::fromPython(snapshot)); },
            "demand"_a, "snapshot"_a,
            nb::sig("def publish(self, demand: InspectionDemand, snapshot: dict[str, typing.Any]) -> None"),
            R"doc(Publish a snapshot to the inspectors whose selection has not changed since ``collect``.

Args:
    demand: ``InspectionDemand`` returned by ``collect``.
    snapshot: JSON-compatible dictionary sampled for the demand.
)doc");
    module.def(
        "pose_values", [](nb::handle p, nb::handle q) { return makeArrays(readPose(p, q)); }, "position"_a,
        "orientation"_a,
        nb::sig("def pose_values(position: numpy.typing.ArrayLike, orientation: numpy.typing.ArrayLike) -> "
                "tuple[numpy.ndarray, numpy.ndarray]"),
        R"doc(Validate finite position[3] and unit xyzw orientation[4]; return float32 [1,3] and [1,4] arrays.

The orientation is renormalized when its length is within 0.001 of 1.

Args:
    position: Three finite coordinates.
    orientation: Four finite xyzw quaternion components.

Returns:
    Tuple of the position array of shape (1, 3) and the orientation array of shape (1, 4).

Raises:
    ValueError: A value has the wrong length or is not finite, or the orientation is not a unit quaternion.
)doc");
    nb::class_<PythonManipulation>(module, "LiveManipulation",
                                   "Native leased pose state. Call apply and tick only on the owning participant worker.",
                                   nb::type_slots(gcSlots<PythonManipulation>()))
        .def(nb::init<nb::handle, double, std::optional<ClockCallback>>(), "backend"_a, nb::kw_only(),
             "lease_seconds"_a = 3.0, "clock"_a = nb::none(),
             nb::sig("def __init__(self, backend: isaacsim.viewports.authoring.PoseBackend, *, "
                     "lease_seconds: float = 3.0, clock: collections.abc.Callable[[], float] | None = None) -> None"),
             R"doc(Create a controller over a pose backend.

Args:
    backend: Object with ``capture``, ``hold``, ``restore`` and ``flush`` methods, such as a ``PoseBackend``.
    lease_seconds: Finite, positive lease renewed by each command.
    clock: Callable returning monotonic seconds for leases, or None for a steady clock. Its exceptions propagate
        from ``apply``, ``release_expired`` and ``tick``.

Raises:
    ValueError: ``lease_seconds`` is not finite and positive.
)doc")
        .def_prop_ro_static(
            "gesture_history_limit", [](nb::handle) { return va::LiveManipulation::s_kGestureHistoryLimit; },
            "Maximum retained started-gesture identifiers for duplicate rejection.")
        .def_prop_ro("backend", &PythonManipulation::getBackend,
                     nb::sig("def backend(self) -> isaacsim.viewports.authoring.PoseBackend"),
                     "The pose backend passed at construction. Raises ``ValueError`` after the controller is cleared.")
        .def("apply", &PythonManipulation::apply, "owner"_a, "body"_a, "view"_a,
             nb::sig("def apply(self, owner: str, body: dict[str, typing.Any], "
                     "view: isaacsim.viewports.authoring.ActivationView) -> dict[str, list[float]]"),
             R"doc(Apply one gesture command; a rejected command does not renew the lease or advance the sequence.

``"begin"`` captures the object's pose and starts a lease, ``"update"`` holds a new pose, ``"heartbeat"`` renews the
lease and holds the current pose, ``"end"`` holds the current pose and releases the object, and ``"cancel"``
restores the captured pose and releases the object. Exceptions raised by the backend propagate unchanged; a failed
hold or restore releases the object.

Args:
    owner: Non-empty session identifier.
    body: Dictionary with ``action``, ``path``, ``gesture`` and an integer ``sequence`` that increases within the
        gesture; ``"update"`` also requires ``position`` and ``orientation``.
    view: Simulation view of the current activation; only its integer ``current_time`` is read here, and the
        backend receives the view unchanged.

Returns:
    Dictionary with the resulting ``position`` and ``orientation`` lists.

Raises:
    ValueError: The command is malformed, for example because ``action``, ``path`` or ``gesture`` is not a non-empty
        string or ``sequence`` is not a nonnegative int; the gesture already began or the object is already held;
        the lease expired or belongs to another gesture; the sequence does not increase; the pose is invalid; the
        clock returned a time that is not finite; or the controller is cleared.
    KeyError: ``body`` has no ``action`` or ``path``.
    TypeError: The clock returned a bool or a value that is not a real number.
)doc")
        .def("release_expired", &PythonManipulation::releaseExpired,
             nb::sig("def release_expired(self) -> dict[str, list[str]]"),
             R"doc(Release expired leases without publishing poses.

Returns:
    Dictionary whose ``held`` list names the objects still held.

Raises:
    ValueError: The clock returned a time that is not finite, or the controller is cleared.
    TypeError: The clock returned a bool or a value that is not a real number.
)doc")
        .def("tick", &PythonManipulation::tick, "view"_a,
             nb::sig("def tick(self, view: isaacsim.viewports.authoring.ActivationView) -> dict[str, list[str]]"),
             R"doc(Release expired leases, hold every pose not yet applied at this activation, and flush the backend.

Args:
    view: Simulation view of the current activation, with an integer ``current_time``.

Returns:
    Dictionary whose ``held`` list names the objects still held.

Raises:
    ValueError: The clock returned a time that is not finite, or the controller is cleared.
    TypeError: The clock returned a bool or a value that is not a real number.
)doc");
}
