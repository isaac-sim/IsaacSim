// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/ViewportManager.hpp>
#include <isaacsim/viewports/manager/nanobind/ConnectionCaster.hpp>
#include <isaacsim/viewports/manager/nanobind/FrameCaster.hpp>
#include <isaacsim/viewports/manager/nanobind/MetadataCaster.hpp>
#include <isaacsim/viewports/visualizers/CommandLedger.hpp>
#include <isaacsim/viewports/visualizers/VisualizerManager.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace nb = nanobind;
using namespace nb::literals;
namespace vm = isaacsim::viewports::manager;
namespace vz = isaacsim::viewports::visualizers;
namespace bridge = vm::bindings;

namespace
{
// The constructor types its callbacks with nb::typed instead of nb::sig, which nb::new_ applies to both __new__ and
// __init__ and which then aborts the import; nanobind rejects a non-callable with TypeError. register keeps an nb::sig
// for its factory's return type and checks callability itself.
using GenerationCallback = nb::typed<nb::callable, nb::int_()>;
using WriterCallback =
    nb::typed<nb::callable, nb::typed<nb::dict, nb::str, nb::any>(nb::str, nb::str, nb::any, nb::int_)>;
using ClockCallback = nb::typed<nb::callable, nb::float_()>;
// A Python backend: the shared connection adapter plus replace_scene.
class PythonBackend final : public bridge::PythonConnection<vz::VisualizerBackend>
{
public:
    using PythonConnection::PythonConnection;
    void replaceScene(const vm::Metadata& objects) override
    {
        bridge::invokePython([&] { m_object->attr("replace_scene")(bridge::toPython(objects)); });
    }
};
}
NB_MODULE(_bindings, module)
{
    module.doc() = "Native visualizer scenes, transactional authoring, and command deduplication.";
    nb::module_::import_("isaacsim.viewports.manager");
    nb::class_<vz::CommandReceipt>(module, "CommandReceipt", "Thread-safe retained outcome of one scene command.")
        .def("resolve", &vz::CommandReceipt::resolve, "result"_a, nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def resolve(self, result: typing.Any) -> None"),
             R"doc(Complete the command with an applied result.

Args:
    result: JSON-compatible result with finite numbers.

Raises:
    TypeError: ``result`` is not JSON-compatible.
    RuntimeError: The receipt is already complete.
)doc")
        .def("reject", &vz::CommandReceipt::reject, "error"_a, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Complete the command with a failure.

Args:
    error: Diagnostic message stored as the failed outcome.

Raises:
    RuntimeError: The receipt is already complete.
)doc")
        .def("status", &vz::CommandReceipt::status, nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def status(self) -> dict[str, typing.Any]"),
             R"doc(Read the outcome without blocking.

Returns:
    Dictionary whose ``state`` is ``"pending"``, ``"applied"`` with a ``result``, or ``"failed"`` with an ``error``.
)doc");
    nb::class_<vz::CommandReservation>(module, "CommandReservation", "Result of ``CommandLedger.reserve``.")
        .def_ro("receipt", &vz::CommandReservation::receipt,
                "Receipt of the command, shared by every reservation of its identifier.")
        .def_ro("first", &vz::CommandReservation::first,
                "True when this call reserved the identifier first and owns the execution.")
        .def_ro("evicted", &vz::CommandReservation::evicted,
                "Identifier of the completed command that this call evicted to make room, or None.");
    nb::class_<vz::CommandLedger>(
        module, "CommandLedger", "Bounded command deduplication; completed receipts are evicted oldest first.")
        .def(
            "__init__",
            [](vz::CommandLedger* ledger, nb::handle capacity)
            {
                new (ledger) vz::CommandLedger(
                    bridge::toInteger<size_t>(capacity, "capacity", 1, std::numeric_limits<int64_t>::max()));
            },
            "capacity"_a.none() = 256, nb::sig("def __init__(self, capacity: int = 256) -> None"),
            R"doc(Create a ledger.

Args:
    capacity: Maximum number of pending and completed commands retained.

Raises:
    TypeError: ``capacity`` is not an integer, such as an ``int`` or ``numpy.int64``; a bool is rejected too.
    ValueError: ``capacity`` is less than 1 or greater than ``2**63 - 1``.
)doc")
        .def("reserve", &vz::CommandLedger::reserve, "command_id"_a, "signature"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Reserve a command, or return the reservation of a repeated identifier.

When the ledger is full, a new identifier evicts the oldest completed command.

Args:
    command_id: Command identifier of 1 to 128 UTF-8 bytes.
    signature: Arguments of the command; a repeated identifier must use the same signature.

Returns:
    The command's receipt, whether this call reserved it first, and the evicted identifier.

Raises:
    ValueError: ``command_id`` is empty or longer than 128 bytes, was used with another signature, or the ledger is
        full of pending commands.
)doc")
        .def("status", &vz::CommandLedger::status, "command_id"_a, nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def status(self, command_id: str) -> dict[str, typing.Any]"),
             R"doc(Read a command's outcome without blocking.

Args:
    command_id: Command identifier.

Returns:
    The receipt's status, or a dictionary whose ``state`` is ``"unknown"`` before reservation or after eviction.
)doc");
    nb::class_<vz::VisualizerBackend, vm::ViewportConnection>(
        module, "NativeVisualizerBackend", "Native visualizer backend.");
    nb::class_<vz::VisualizerManager>(module, "VisualizerManager",
                                      R"doc(Transactional debug scenes shared by visualizers.

Each registered visualizer is a lazy viewport source. Drag updates are private previews; a bound edit commits through
the scene owner's generation-checked writer. Exceptions from ``write_property``, ``generation`` and ``clock``, and from
backend methods that run on the caller's thread (``replace_scene`` during ``put_object`` and ``remove_object``,
``read_frame`` and ``picking_capabilities``), are reported as ``RuntimeError``; ``put_object`` and ``remove_object``
keep the change. A backend's ``pick`` keeps the original exception type. ``commit_edit`` reports a ``replace_scene``
failure in the receipt's ``presentation_error``. The factory, ``describe``, ``set_demand`` and the first
``replace_scene`` run in the background when a viewport connects or its demand changes; their exceptions fail that
viewport and are reported in its state.

Example:

.. code-block:: python

    >>> from isaacsim.viewports.manager import ViewportManager
    >>> from isaacsim.viewports.visualizers import VisualizerManager

    >>> def write_property(path, attribute, value, generation):
    ...     return {"applied": True}
    >>> viewports = ViewportManager()
    >>> visualizers = VisualizerManager(viewports, write_property=write_property)
)doc")
        .def(nb::new_(
                 [](std::shared_ptr<vm::ViewportManager> viewports, std::optional<GenerationCallback> generation,
                    std::optional<WriterCallback> writer, std::optional<ClockCallback> clock)
                 {
                     vz::VisualizerManager::GenerationReader readGeneration = [] { return uint64_t{ 0 }; };
                     vz::VisualizerManager::PropertyWriter writeProperty;
                     if (generation)
                     {
                         auto callback = bridge::retain(*generation);
                         readGeneration = [callback]
                         { return bridge::invokePython([&] { return nb::cast<uint64_t>((*callback)()); }); };
                     }
                     if (writer)
                     {
                         auto callback = bridge::retain(*writer);
                         writeProperty = [callback](const std::string& path, const std::string& attribute,
                                                    const vm::Metadata& value, uint64_t generation)
                         {
                             return bridge::invokePython(
                                 [&] {
                                     return bridge::fromPython(
                                         (*callback)(path, attribute, bridge::toPython(value), generation));
                                 });
                         };
                     }
                     std::function<double()> readClock;
                     if (clock)
                     {
                         auto callback = bridge::retain(*clock);
                         readClock = [callback]
                         { return bridge::invokePython([&] { return nb::cast<double>((*callback)()); }); };
                     }
                     return std::make_shared<vz::VisualizerManager>(std::move(viewports), std::move(readGeneration),
                                                                    std::move(writeProperty), std::move(readClock));
                 }),
             "viewports"_a, nb::kw_only(), "generation"_a = nb::none(), "write_property"_a = nb::none(),
             "clock"_a = nb::none(),
             R"doc(Create a manager over a viewport manager.

Args:
    viewports: ``ViewportManager`` that receives one source per visualizer.
    generation: Callable returning the current scene generation, or None for a constant 0.
    write_property: Callable ``(path, attribute, value, generation)`` that applies a bound edit only while
        ``generation`` is current and returns a receipt dictionary with a boolean ``applied``, or None to disable
        bindings.
    clock: Callable returning monotonic seconds for edit leases, or None for a steady clock.

Raises:
    TypeError: ``viewports`` is not a ``ViewportManager``, or a callback is neither callable nor None.
)doc")
        .def(
            "register",
            [](vz::VisualizerManager& manager, const std::string& name, nb::object factory, const std::string& label,
               const std::string& provider, std::vector<std::string> capabilities, std::optional<std::string> clock)
            {
                if (!PyCallable_Check(factory.ptr()))
                {
                    throw nb::type_error("A visualizer factory must be callable");
                }
                auto callback = bridge::retain(factory);
                nb::gil_scoped_release guard;
                return manager.registerVisualizer(
                    name,
                    [callback]
                    {
                        return bridge::invokePython(
                            [&]() -> std::shared_ptr<vz::VisualizerBackend>
                            {
                                auto backend = (*callback)();
                                if (nb::isinstance<vz::VisualizerBackend>(backend))
                                {
                                    return nb::cast<std::shared_ptr<vz::VisualizerBackend>>(backend);
                                }
                                return std::make_shared<PythonBackend>(backend);
                            });
                    },
                    label, provider, std::move(capabilities), std::move(clock));
            },
            "name"_a, "factory"_a, nb::kw_only(), "label"_a, "provider"_a,
            "capabilities"_a = std::vector<std::string>{ "embedded-interaction" }, "clock"_a = nb::none(),
            nb::sig("def register(self, name: str, factory: collections.abc.Callable[[], "
                    "isaacsim.viewports.visualizers.VisualizerBackend | NativeVisualizerBackend], *, label: str, "
                    "provider: str, capabilities: collections.abc.Sequence[str] = ['embedded-interaction'], "
                    "clock: str | None = None) -> str"),
            R"doc(Register a lazy visualizer.

The factory runs on a background thread each time the source connects, when its first viewport opens after all
earlier viewports closed; the new backend then receives the current scene. A factory's exception fails that viewport
and is reported in its state. A reopened viewport can connect before the previous connection is released, so two
backends can receive scenes for a while. A backend skips a scene that another backend replaced from inside
``replace_scene`` before the delivery reached it. A factory that returns the same backend each time gets each scene
delivery and ``close()`` once per connection, and must stay usable after ``close()`` while another connection holds it.

Args:
    name: Non-empty visualizer name.
    factory: Callable returning a ``VisualizerBackend`` or a ``NativeVisualizerBackend``.
    label: Display label of the viewport source.
    provider: Backend identifier of the viewport source.
    capabilities: Supported optional operations of the viewport source.
    clock: Declared clock of the viewport source, or None.

Returns:
    Viewport source identifier, ``"visualizer:"`` followed by ``name``.

Raises:
    TypeError: ``factory`` is not callable.
    ValueError: ``name``, ``label`` or ``provider`` is empty, or the name or its source is already registered.
    RuntimeError: The viewport manager has stopped.

Example:

.. code-block:: python

    >>> # `PrintingBackend` is the class in the `VisualizerBackend` example.
    >>> visualizers.register("debug", PrintingBackend, label="Debug viewer", provider="printing")
    'visualizer:debug'
)doc")
        .def("unregister", &vz::VisualizerManager::unregisterVisualizer, "name"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Remove a visualizer when it has no open viewports.

Args:
    name: Visualizer name.

Raises:
    ValueError: The visualizer has open viewports.
    KeyError: No visualizer named ``name`` is registered.

Example:

.. code-block:: python

    >>> visualizers.register("scratch", PrintingBackend, label="Scratch viewer", provider="printing")
    'visualizer:scratch'
    >>> visualizers.unregister("scratch")
)doc")
        .def("put_object", &vz::VisualizerManager::putObject, "name"_a, "object_id"_a, "value"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def put_object(self, name: str, object_id: str, value: dict[str, typing.Any]) -> None"),
             R"doc(Create or replace an unbound debug object, and deliver the scene to every connected backend.

Args:
    name: Visualizer name.
    object_id: Non-empty object identifier.
    value: JSON-compatible dictionary whose numbers are finite; other values are rejected during argument
        conversion.

Raises:
    TypeError: ``value`` contains a non-finite number or a value that is not JSON-compatible.
    ValueError: ``object_id`` is empty, ``value`` is not a dictionary, the object is bound to a scene property, or a
        commit for it is in progress.
    KeyError: No visualizer named ``name`` is registered.
    RuntimeError: A backend's ``replace_scene`` raised, also during a scene change that a backend made from inside
        ``replace_scene``; the change is kept and the other backends receive this scene or a newer one.

Example:

.. code-block:: python

    >>> visualizers.put_object("debug", "marker", {"value": [0.0, 0.0, 1.0], "space": "world"})
    >>> visualizers.snapshot("debug")["objects"]["marker"]["value"]
    [0.0, 0.0, 1.0]
)doc")
        .def("remove_object", &vz::VisualizerManager::removeObject, "name"_a, "object_id"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Remove a debug object, its binding and its pending edits.

Every connected backend has received this scene or a newer one on return.

Args:
    name: Visualizer name.
    object_id: Object identifier.

Raises:
    ValueError: A commit for the object is in progress.
    KeyError: The visualizer or the object does not exist.
    RuntimeError: A backend's ``replace_scene`` raised, also during a scene change that a backend made from inside
        ``replace_scene``; the change is kept and the other backends receive this scene or a newer one.

Example:

.. code-block:: python

    >>> visualizers.put_object("debug", "temporary", {"value": 1.0})
    >>> visualizers.remove_object("debug", "temporary")
    >>> "temporary" in visualizers.snapshot("debug")["objects"]
    False
)doc")
        .def("bind_property", &vz::VisualizerManager::bindProperty, "name"_a, "object_id"_a, nb::kw_only(), "path"_a,
             "attribute"_a, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Bind an existing object's value to a scene property in the current generation.

Args:
    name: Visualizer name.
    object_id: Object identifier.
    path: Absolute prim path.
    attribute: Non-empty attribute name.

Raises:
    ValueError: The manager has no ``write_property`` callable, ``path`` is not absolute, ``attribute`` is empty, or
        a commit for the object is in progress.
    KeyError: The visualizer or the object does not exist.

Example:

.. code-block:: python

    >>> visualizers.put_object("debug", "offset", {"value": 0.0})
    >>> visualizers.bind_property("debug", "offset", path="/World/Robot", attribute="offset")
)doc")
        .def("snapshot", &vz::VisualizerManager::snapshot, "name"_a, nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def snapshot(self, name: str) -> dict[str, typing.Any]"),
             R"doc(Read a visualizer's authoritative debug objects and scene identity.

Args:
    name: Visualizer name.

Returns:
    Dictionary with ``name``, ``revision``, ``generation`` and ``objects``.

Raises:
    KeyError: No visualizer named ``name`` is registered.

Example:

.. code-block:: python

    >>> sorted(visualizers.snapshot("debug"))
    ['generation', 'name', 'objects', 'revision']
)doc")
        .def("begin_edit", &vz::VisualizerManager::beginEdit, "name"_a, "object_id"_a, nb::kw_only(), "owner"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Begin an owner-scoped edit; it expires after 60 seconds on the manager's clock without an update.

Args:
    name: Visualizer name.
    object_id: Object to edit.
    owner: Non-empty session identifier.

Returns:
    Edit identifier.

Raises:
    ValueError: ``owner`` is empty, the visualizer has 128 live edits or the owner has 16, or the object is bound in
        an older scene generation.
    KeyError: The visualizer or the object does not exist.

Example:

.. code-block:: python

    >>> edit_id = visualizers.begin_edit("debug", "marker", owner="client-1")
    >>> edit_id  # doctest: +NO_CHECK
    '858259404494344-1'
)doc")
        .def("update_edit", &vz::VisualizerManager::updateEdit, "name"_a, "edit_id"_a, "value"_a, nb::kw_only(),
             "owner"_a, nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def update_edit(self, name: str, edit_id: str, value: typing.Any, *, owner: str) -> None"),
             R"doc(Replace an edit's private preview without writing to the scene, and renew its lease.

Args:
    name: Visualizer name.
    edit_id: Edit identifier.
    value: JSON-compatible preview value whose numbers are finite; other values are rejected during argument
        conversion.
    owner: Owner of the edit.

Raises:
    TypeError: ``value`` contains a non-finite number or a value that is not JSON-compatible.
    ValueError: The edit expired, or its scene generation or object changed. An expired edit is discarded; a changed
        one stays until it expires or is canceled.
    PermissionError: The edit belongs to another owner.
    KeyError: The visualizer or the edit does not exist.

Example:

.. code-block:: python

    >>> visualizers.update_edit("debug", edit_id, [0.0, 0.5, 1.0], owner="client-1")
)doc")
        .def("cancel_edit", &vz::VisualizerManager::cancelEdit, "name"_a, "edit_id"_a, nb::kw_only(), "owner"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Cancel an edit; canceling an unknown, expired or removed edit does nothing.

Args:
    name: Visualizer name.
    edit_id: Edit identifier.
    owner: Owner of the edit.

Raises:
    PermissionError: The edit belongs to another owner.
    KeyError: No visualizer named ``name`` is registered.

Example:

.. code-block:: python

    >>> visualizers.cancel_edit("debug", edit_id, owner="client-1")
)doc")
        .def("commit_edit", &vz::VisualizerManager::commitEdit, "name"_a, "edit_id"_a, nb::kw_only(), "owner"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def commit_edit(self, name: str, edit_id: str, *, owner: str) -> dict[str, typing.Any]"),
             R"doc(Consume and commit an edit once.

A bound object is written through ``write_property``; an unbound object is updated directly. When the receipt
reports ``applied``, the object's value is updated and every connected backend receives that scene or a newer
one; a backend failure is reported in the receipt's ``presentation_error`` instead of being raised.

Args:
    name: Visualizer name.
    edit_id: Edit identifier.
    owner: Owner of the edit.

Returns:
    The ``write_property`` receipt, or ``{"applied": True, "target": "debug"}`` for an unbound object.

Raises:
    ValueError: The edit expired, its scene generation or object changed, or a commit for the object is in progress.
        An expired edit is discarded; otherwise the edit stays until it expires or is canceled.
    PermissionError: The edit belongs to another owner.
    KeyError: The visualizer or the edit does not exist.
    RuntimeError: ``write_property`` raised; the edit is consumed.

Example:

.. code-block:: python

    >>> edit_id = visualizers.begin_edit("debug", "marker", owner="client-1")
    >>> visualizers.update_edit("debug", edit_id, [0.0, 0.5, 1.0], owner="client-1")
    >>> visualizers.commit_edit("debug", edit_id, owner="client-1")
    {'applied': True, 'target': 'debug'}
)doc")
        .def("previews", &vz::VisualizerManager::previews, "name"_a, nb::kw_only(), "owner"_a,
             nb::call_guard<nb::gil_scoped_release>(),
             nb::sig("def previews(self, name: str, *, owner: str) -> dict[str, dict[str, typing.Any]]"),
             R"doc(Read the owner's live previews.

Args:
    name: Visualizer name.
    owner: Owner whose edits to read.

Returns:
    Dictionary mapping each live edit identifier to a dictionary with ``object_id`` and ``value``.

Raises:
    KeyError: No visualizer named ``name`` is registered.

Example:

.. code-block:: python

    >>> edit_id = visualizers.begin_edit("debug", "marker", owner="client-1")
    >>> visualizers.update_edit("debug", edit_id, [1.0, 0.0, 0.0], owner="client-1")
    >>> visualizers.previews("debug", owner="client-1")[edit_id]
    {'object_id': 'marker', 'value': [1.0, 0.0, 0.0]}
)doc");
}
