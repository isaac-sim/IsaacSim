// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

/// @cond INTERNAL_BINDINGS

#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/StatusError.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/common/interfaces/nanobind/ValuesConversion.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/string_view.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <algorithm>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

// Python binds each simulation object, such as a context or a view, with IContext as its one base class, because
// nanobind supports one bound base per class. The class binds the operations of the interfaces it also implements,
// such as IData, IPrim and IStage, with these helpers. Keep IContext its first C++ base: nanobind converts to a bound
// base without a pointer adjustment.
namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace bindings
{
namespace nb = nanobind;
namespace interfaces = isaacsim::common::interfaces;

/** @brief View an object through its IData interface, so overloads resolve against the interface. */
inline interfaces::IData& asData(interfaces::IData& data)
{
    return data;
}

/** @brief View an object through its IData interface, so overloads resolve against the interface. */
inline const interfaces::IData& asData(const interfaces::IData& data)
{
    return data;
}

/** @brief View an object through its IPrim interface, so overloads resolve against the interface. */
inline interfaces::IPrim& asPrim(interfaces::IPrim& prim)
{
    return prim;
}

/** @brief View an object through its IPrim interface, so overloads resolve against the interface. */
inline const interfaces::IPrim& asPrim(const interfaces::IPrim& prim)
{
    return prim;
}

/** @brief View an object through its IStage interface, so overloads resolve against the interface. */
inline interfaces::IStage& asStage(interfaces::IStage& stage)
{
    return stage;
}

/** @brief View an object through its IStage interface, so overloads resolve against the interface. */
inline const interfaces::IStage& asStage(const interfaces::IStage& stage)
{
    return stage;
}

/** @brief Raise StatusError NOT_SUPPORTED for a context without data access. */
[[noreturn]] inline void throwMissingData()
{
    throw interfaces::StatusError(
        interfaces::Status{ interfaces::StatusCode::eNotSupported, "The context does not implement IData", {} });
}

/**
 * @brief Get the data access of a context, for bindings that accept any context.
 * @param[in] context Context to read or write.
 * @return The context as an IData interface.
 * @throws isaacsim::common::interfaces::StatusError With StatusCode::eNotSupported if the context has no data access.
 */
inline interfaces::IData& requireData(interfaces::IContext& context)
{
    auto* data = dynamic_cast<interfaces::IData*>(&context);
    if (!data)
    {
        throwMissingData();
    }
    return *data;
}

/**
 * @brief Get the data access of a context, for bindings that accept any context.
 * @param[in] context Context to read.
 * @return The context as an IData interface.
 * @throws isaacsim::common::interfaces::StatusError With StatusCode::eNotSupported if the context has no data access.
 */
inline const interfaces::IData& requireData(const interfaces::IContext& context)
{
    const auto* data = dynamic_cast<const interfaces::IData*>(&context);
    if (!data)
    {
        throwMissingData();
    }
    return *data;
}

/**
 * @brief Get the data access of a context, sharing its ownership, for bindings that keep it.
 * @param[in] context Context to read or write.
 * @return The context as an IData interface that keeps the context alive.
 * @throws isaacsim::common::interfaces::StatusError With StatusCode::eNotSupported if the context has no data access.
 */
inline std::shared_ptr<interfaces::IData> requireData(const std::shared_ptr<interfaces::IContext>& context)
{
    auto data = std::dynamic_pointer_cast<interfaces::IData>(context);
    if (!data)
    {
        throwMissingData();
    }
    return data;
}

/** @brief What `read_typed()` returns; the class is bound once, by `isaacsim.common.interfaces`. */
struct TypedRead
{
    /** @brief The values, as `read()` returns them. */
    nb::object values;
    /** @brief The type name the provider gives the values (Values::getTypeName()), or no value. */
    std::optional<std::string> typeName;
    /** @brief The publication time of each path's value, when the caller asked for them. */
    std::optional<std::vector<interfaces::Timestamp>> timestamps;
};

/**
 * @brief Bind the IData operations as methods of a class that implements IData.
 * @param[in,out] type Bound class.
 * @param[in] skip Python names of operations that the class binds itself.
 */
template <class Class, class... Bases>
void bindDataOperations(nb::class_<Class, Bases...>& type, std::initializer_list<std::string_view> skip = {})
{
    // nanobind chains a second definition of a name in the same class as an overload instead of replacing it, so a
    // class that binds its own version of an operation names it in skip.
    // An operation that releases the GIL takes a copy of its Query, since Python may change the original meanwhile.
    const auto define = [&type, skip](const char* name, auto&&... arguments)
    {
        if (std::find(skip.begin(), skip.end(), std::string_view(name)) == skip.end())
        {
            type.def(name, std::forward<decltype(arguments)>(arguments)...);
        }
    };
    define(
        "read",
        [](const Class& self, interfaces::Query paths, const std::string& attribute, std::optional<int64_t> time)
        {
            std::optional<interfaces::Result<interfaces::Values>> result;
            {
                nb::gil_scoped_release release;
                result.emplace(asData(self).read(paths, attribute, time));
            }
            return valuesToPython(checked(std::move(*result)));
        },
        nb::arg("paths"), nb::arg("attribute"), nb::arg("time") = nb::none(),
        nb::sig(
            "def read(self, paths: isaacsim.common.interfaces.Query | str | collections.abc.Sequence[str], attribute: str, time: int | None = None) -> warp.array | tuple[warp.array, ...] | str | list[str] | list[list[str]]"),
        R"doc(Read one attribute, one value per path.

On OVStage, a read that selects prims storing the attribute together with prims that show an unauthored schema fallback
of another type can return the fallback's bytes read as the stored type, or read that prim as if it had no value. Read
such prims separately.

Args:
    paths: A reusable Query, one prim path, or a list of prim paths. Explicit lists preserve order and repetitions.
    attribute: Attribute name.
    time: Earlier simulation time in nanoseconds to read the state after, or None for the current input.

Returns:
    A ``warp.array`` for numeric values, a ``tuple[warp.array, ...]`` for multi-array values, or text values as
    ``list[str]`` or ``list[list[str]]``.

Raises:
    StatusError: If a path has no value, the time is out of range, or the read is not allowed now.)doc");
    define(
        "read_typed",
        [](const Class& self, interfaces::Query paths, const std::string& attribute, std::optional<int64_t> time,
           bool timestamps)
        {
            // The one-type scope makes the read refuse prims that store the attribute as different text types.
            TypedRead typed;
            if (timestamps)
            {
                std::optional<interfaces::Result<interfaces::TimestampedValues>> result;
                {
                    nb::gil_scoped_release release;
                    const exceptions::details::OneTypeScope scope;
                    result.emplace(asData(self).readWithTimestamps(paths, attribute, time));
                }
                auto value = checked(std::move(*result));
                typed.typeName = value.values.getTypeName();
                typed.values = valuesToPython(std::move(value.values));
                typed.timestamps = std::move(value.timestamps);
                return typed;
            }
            std::optional<interfaces::Result<interfaces::Values>> result;
            {
                nb::gil_scoped_release release;
                const exceptions::details::OneTypeScope scope;
                result.emplace(asData(self).read(paths, attribute, time));
            }
            auto value = checked(std::move(*result));
            typed.typeName = value.getTypeName();
            typed.values = valuesToPython(std::move(value));
            return typed;
        },
        nb::arg("paths"), nb::arg("attribute"), nb::arg("time") = nb::none(), nb::kw_only(),
        nb::arg("timestamps") = false,
        nb::sig(
            "def read_typed(self, paths: isaacsim.common.interfaces.Query | str | collections.abc.Sequence[str], attribute: str, time: int | None = None, *, timestamps: bool = False) -> isaacsim.common.interfaces.TypedRead"),
        R"doc(Read one attribute, one value per path, with the type the values are stored as.

``type_name`` is the stored type when every selected prim that stores the attribute stores the same type, for one prim
or many, such as ``token``, ``asset`` or ``token_array``. It is ``None`` when the source names no type.

A read of the stage without a time, as a ``UsdContext`` makes, or a ``LocalContext`` without a time outside a run,
refuses prims that store different text types. For reads at a time, a genuine text mix is not detected. type_name is
None locally and may be the wire's ``string`` remotely. On OpenUSD, an unauthored schema attribute counts as its
declared type, so a token beside a prim that shows only a schema's string fallback is refused. On OVStage, on prims
without a schema that declares the name, population keeps a name's first definition: a populated ``string`` defined
after a ``token`` of the same name reads as ``token``, and one defined before it makes both read as the ``string``
does. A populated ``string`` reads as text when Isaac's schemas declare its name, and otherwise as ``uint64``
dictionary ids with ``type_name`` None (known issues of OVStage strings).

Args:
    paths: A reusable Query, one prim path, or a list of prim paths.
    attribute: Attribute name.
    time: Earlier simulation time in nanoseconds to read the state after, or None for the current input.
    timestamps: Whether to also return each path's publication time, as ``read_with_timestamps()`` does.

Returns:
    A ``TypedRead`` with ``values`` as ``read()`` returns them, ``type_name``, and ``timestamps`` when requested.

Raises:
    StatusError: As ``read()`` (or ``read_with_timestamps()``), and with INVALID_ARGUMENT, the ``attribute`` and
        ``incompatible_rows`` details, when a read of the stage without a time selects prims that store different text
        types, such as a token beside a string; read them separately. On OVStage, prims whose declared text types differ
        raise OVStage's INVALID_ARGUMENT with the ``attribute`` detail only.)doc");
    define(
        "read_columns",
        [](const Class& self, interfaces::Query paths, const std::string& attribute,
           const std::vector<int64_t>& columns, std::optional<int64_t> time)
        {
            std::optional<interfaces::Result<interfaces::Values>> result;
            {
                nb::gil_scoped_release release;
                result.emplace(asData(self).readColumns(paths, attribute, columns, time));
            }
            return valuesToPython(checked(std::move(*result)));
        },
        nb::arg("paths"), nb::arg("attribute"), nb::arg("columns"), nb::arg("time") = nb::none(),
        nb::sig(
            "def read_columns(self, paths: isaacsim.common.interfaces.Query | str | collections.abc.Sequence[str], attribute: str, columns: collections.abc.Sequence[int], time: int | None = None) -> warp.array"),
        R"doc(Read selected columns from axis one of a numeric field.

On OVStage, a read that selects prims storing the attribute together with prims that show an unauthored schema fallback
of another type can return the fallback's bytes read as the stored type, or read that prim as if it had no value. Read
such prims separately.

Args:
    paths: Prim paths or a query selecting the result rows.
    attribute: Name of a numeric field with at least two dimensions.
    columns: Member indices in result order. Negative indices count from the end and repetitions are preserved.
    time: Simulation time in nanoseconds, or None for current values.

Returns:
    A Warp array with the selected columns.

Raises:
    StatusError: If a column is out of range or the context cannot read the field.)doc");
    define(
        "read_attributes",
        [](const Class& self, interfaces::Query paths, const std::vector<std::string>& attributes,
           std::optional<int64_t> time)
        {
            std::optional<interfaces::Result<interfaces::AttributeTable>> result;
            {
                nb::gil_scoped_release release;
                result.emplace(asData(self).readAttributes(paths, attributes, time));
            }
            return checked(std::move(*result));
        },
        nb::arg("paths"), nb::arg("attributes"), nb::arg("time") = nb::none(),
        R"doc(Read several numeric attributes of the selected prims together, from one consistent state.

Unlike ``read()``, each row keeps its own shape, so rows of one attribute can differ in size, and a selected prim that
lacks an attribute has ``None`` in that attribute's row instead of failing the read. A provider may document that it
composes a table without a time from separate reads of a live state, which other writers may change between them; the
table's ``time`` is then a lower bound.

On OVStage, a read that selects prims storing the attribute together with prims that show an unauthored schema fallback
of another type can return the fallback's bytes read as the stored type, or read that prim as if it had no value. Read
such prims separately.

Args:
    paths: A reusable Query, one prim path, or a list of prim paths, each once.
    attributes: Attribute names, each once.
    time: Earlier simulation time in nanoseconds to read the state after, or None for the current input.

Returns:
    An ``AttributeTable`` whose columns follow ``attributes`` and whose rows follow its ``paths``.

Raises:
    StatusError: If the implementation cannot read several attributes together (NOT_SUPPORTED), an attribute is text
        (NOT_SUPPORTED), the time is out of range, or the read fails.

Example:

.. code-block:: python

    table = context.read_attributes(["/World/A", "/World/B"], ["sensor:frame:frameId", "points"])
    frame_ids, points = table.columns
    for path, row in zip(table.paths, points.rows):
        if row is not None:
            print(path, row.numpy().shape)  # each row has its own shape
)doc");
    define(
        "read_batch",
        [](const Class& self, interfaces::Query paths, const std::vector<std::string>& attributes,
           std::optional<int64_t> time)
        {
            std::optional<interfaces::Result<std::vector<interfaces::Values>>> result;
            {
                nb::gil_scoped_release release;
                result.emplace(asData(self).readBatch(paths, attributes, time));
            }
            nb::list values;
            for (const auto& value : checked(std::move(*result)))
            {
                values.append(valuesToPython(value));
            }
            return values;
        },
        nb::arg("paths"), nb::arg("attributes"), nb::arg("time") = nb::none(),
        nb::sig(
            "def read_batch(self, paths: isaacsim.common.interfaces.Query | str | collections.abc.Sequence[str], attributes: collections.abc.Sequence[str], time: int | None = None) -> list[warp.array | tuple[warp.array, ...] | str | list[str] | list[list[str]]]"),
        R"doc(Read several attributes of the same prims together, from one state.

A ``RemoteContext`` batch has two exceptions. First, without a time it is not one state in two cases. While the host's
run is paused, the host's table reads its columns live and not atomically, so a write while they are read can show in
one column and not the other. A batch the host's table refuses as not supported, such as one of text or of poses the
host derives, is read column by column from the host, so its columns can come from different states while paused or
during a run. With a time, every column is read at that time. Second, a batch the host's table serves packs the rows of
that table as the client reads it (its ``read_attributes()``), so a column can be laid out as those rows are rather than
as ``read()`` gives it, such as ``(prims, 1)`` where ``read()`` gives ``(prims,)``.

On OVStage, a read that selects prims storing the attribute together with prims that show an unauthored schema fallback
of another type can return the fallback's bytes read as the stored type, or read that prim as if it had no value. Read
such prims separately.

Args:
    paths: Nonempty selection of distinct explicit prim paths, in row order.
    attributes: Nonempty sequence of distinct attribute names, in request order.
    time: Simulation time in nanoseconds, or None for the current state.

Returns:
    One value per attribute, each what ``read(paths, attribute)`` returns: a ``warp.array`` for numeric values,
    a ``tuple[warp.array, ...]`` for multi-array values, or text values as ``list[str]`` or ``list[list[str]]``.
    Device placement depends on the provider. A provider without its own batch read returns only numeric arrays.

Raises:
    StatusError: If a row is missing, the provider cannot read the requested state, or, for a provider without its
        own batch read, row shapes or element types differ within an attribute.)doc");
    define(
        "read_with_timestamps",
        [](const Class& self, interfaces::Query paths, const std::string& attribute, std::optional<int64_t> time)
        {
            std::optional<interfaces::Result<interfaces::TimestampedValues>> result;
            {
                nb::gil_scoped_release release;
                result.emplace(asData(self).readWithTimestamps(paths, attribute, time));
            }
            auto value = checked(std::move(*result));
            return nb::make_tuple(valuesToPython(std::move(value.values)), value.timestamps);
        },
        nb::arg("paths"), nb::arg("attribute"), nb::arg("time") = nb::none(),
        nb::sig(
            "def read_with_timestamps(self, paths: isaacsim.common.interfaces.Query | str | collections.abc.Sequence[str], attribute: str, time: int | None = None) -> tuple[warp.array | tuple[warp.array, ...] | str | list[str] | list[list[str]], list[int]]"),
        R"doc(Read one attribute together with the publication time of each path's own value.

Initial scene values have time zero. A derived hierarchy value, such as a world pose, reports the time its provider
documents: the requested time, or the newest publication time of the values it derives from. A provider that cannot
tell when an old value was published documents the bound it reports instead.

On OVStage, a read that selects prims storing the attribute together with prims that show an unauthored schema fallback
of another type can return the fallback's bytes read as the stored type, or read that prim as if it had no value. Read
such prims separately.

Args:
    paths: A reusable Query, one prim path, or a list of prim paths.
    attribute: Attribute name.
    time: Earlier simulation time in nanoseconds to read the state after, or None for the current input.

Returns:
    A tuple of the values, converted as by ``read()``, and the list of publication times in nanoseconds, one per
    path.

Raises:
    StatusError: If the implementation cannot report publication times (NOT_SUPPORTED), the requested state is not
        retained, or the read fails.)doc");
    define(
        "write",
        [](Class& self, interfaces::Query paths, const std::string& attribute, nb::handle values,
           std::optional<int64_t> time)
        {
            auto converted = valuesFromPython(values);
            std::optional<interfaces::Result<void>> result;
            {
                nb::gil_scoped_release release;
                result.emplace(asData(self).write(paths, attribute, std::move(converted), time));
            }
            checked(std::move(*result));
        },
        nb::arg("paths"), nb::arg("attribute"), nb::arg("values"), nb::arg("time") = nb::none(),
        nb::sig(
            "def write(self, paths: isaacsim.common.interfaces.Query | str | collections.abc.Sequence[str], attribute: str, values: numpy.typing.ArrayLike | warp.array | tuple[warp.array | numpy.ndarray, ...], time: int | None = None) -> None"),
        R"doc(Write one attribute, one value per path.

Args:
    paths: A path-list Query, one prim path, or a list of prim paths, each at most once. Predicates cannot write.
    attribute: Attribute name.
    values: Array-like numeric values whose leading dimension indexes the paths, of a dtype the implementation
        accepts (``float32`` for PhysX engine attributes), a tuple of array objects for multi-array attributes, or
        text as ``list[str]`` or ``list[list[str]]`` with one entry per path.
    time: Output time in nanoseconds, or None for the default time of this data access. A ``LocalContext``, a
        ``RemoteContext``, a ``RemoteSimulationData`` and a ``SimulationServer``'s plain route have no participant
        identity and refuse a time (INVALID_ARGUMENT); other data without times, such as a ``UsdContext``, may refuse
        it (NOT_SUPPORTED); a participant's view takes its own output times.

Raises:
    StatusError: If the write is rejected, for example for a row count mismatch or a repeated column.)doc");
    define(
        "write_batch",
        [](Class& self, const std::vector<std::tuple<interfaces::Query, std::string, nb::object>>& writes,
           std::optional<int64_t> time)
        {
            std::vector<interfaces::AttributeWrite> columns;
            columns.reserve(writes.size());
            for (const auto& [paths, attribute, values] : writes)
            {
                columns.push_back({ paths, attribute, valuesFromPython(values) });
            }
            nb::gil_scoped_release release;
            checked(asData(self).writeBatch(columns, time));
        },
        nb::arg("writes"), nb::kw_only(), nb::arg("time") = nb::none(),
        nb::sig(
            "def write_batch(self, writes: collections.abc.Sequence[tuple[isaacsim.common.interfaces.Query | str | collections.abc.Sequence[str], str, typing.Any]], *, time: int | None = None) -> None"),
        R"doc(Submit attribute writes together for one simulation input time.

Each queued column is published at the same time. A batch rejected on submission leaves no columns queued.

Args:
    writes: Sequence of (paths, attribute, values) entries using the same arguments as ``write()``.
        Each prim and attribute pair can appear once.
    time: Simulation input time in nanoseconds, or None for the next input position. A ``LocalContext``, a
        ``RemoteContext`` and a ``RemoteSimulationData`` refuse a time (INVALID_ARGUMENT), and other data without times
        may refuse it (NOT_SUPPORTED), as ``write()`` does.

Raises:
    StatusError: If the data provider cannot write a batch (NOT_SUPPORTED) or rejects the submission.)doc");
}

/**
 * @brief Bind the IPrim operations as methods of a class that implements IPrim.
 * @param[in,out] type Bound class.
 * @param[in] skip Python names of operations that the class binds itself.
 */
template <class Class, class... Bases>
void bindPrimOperations(nb::class_<Class, Bases...>& type, std::initializer_list<std::string_view> skip = {})
{
    // nanobind chains a second definition of a name in the same class as an overload instead of replacing it, so a
    // class that binds its own version of an operation names it in skip.
    const auto define = [&type, skip](const char* name, auto&&... arguments)
    {
        if (std::find(skip.begin(), skip.end(), std::string_view(name)) == skip.end())
        {
            type.def(name, std::forward<decltype(arguments)>(arguments)...);
        }
    };
    define(
        "get_variant_sets",
        [](const Class& self, const interfaces::Query& paths) { return checked(asPrim(self).getVariantSets(paths)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"),
        R"doc(Get the available variant sets of each selected prim.

Args:
    paths: Prims to inspect.

Returns:
    One dictionary per path, mapping each variant set name to its available choices.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED) or a prim does not exist (NOT_FOUND).)doc");
    define(
        "get_variant_selection",
        [](const Class& self, const interfaces::Query& paths)
        { return checked(asPrim(self).getVariantSelection(paths)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"),
        R"doc(Get the active variant selection of each selected prim.

Args:
    paths: Prims to inspect.

Returns:
    One dictionary per path, mapping each variant set name to its active choice.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED) or a prim does not exist (NOT_FOUND).)doc");
    define(
        "set_variant_selection",
        [](Class& self, const interfaces::Query& paths, const interfaces::VariantSelection& variants)
        { checked(asPrim(self).setVariantSelection(paths, variants)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("variants"),
        R"doc(Apply the same variant selection to each selected prim.

Args:
    paths: Prims to edit.
    variants: Variant choice per variant set name.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), a variant set or choice is unknown
        (INVALID_ARGUMENT), or a prim does not exist (NOT_FOUND).)doc");
    define(
        "apply_api",
        [](Class& self, const interfaces::Query& paths, std::string_view schemaType,
           std::optional<std::string_view> instanceName)
        { return checked(asPrim(self).applyApi(paths, schemaType, instanceName)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("schema_type"),
        nb::arg("instance_name") = nb::none(),
        R"doc(Apply an API schema to each selected prim; an already applied schema counts as applied.

Args:
    paths: Prims to edit.
    schema_type: API schema type name.
    instance_name: Instance name for a multiple-apply schema. Omit it for a single-apply schema.

Returns:
    Whether the schema was applied, one flag per path.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), the schema type is not an applied API schema
        (INVALID_ARGUMENT), or a prim does not exist (NOT_FOUND).)doc");
    define(
        "remove_api",
        [](Class& self, const interfaces::Query& paths, std::string_view schemaType,
           std::optional<std::string_view> instanceName)
        { return checked(asPrim(self).removeApi(paths, schemaType, instanceName)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("schema_type"),
        nb::arg("instance_name") = nb::none(),
        R"doc(Remove an API schema from each selected prim; a schema that is not applied counts as removed.

Args:
    paths: Prims to edit.
    schema_type: API schema type name.
    instance_name: Instance name for a multiple-apply schema. Omit it for a single-apply schema.

Returns:
    Whether the schema was removed, one flag per path.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), the schema type is not an applied API schema
        (INVALID_ARGUMENT), or a prim does not exist (NOT_FOUND).)doc");
    define(
        "is_a",
        [](const Class& self, const interfaces::Query& paths, std::string_view schemaType)
        { return checked(asPrim(self).isA(paths, schemaType)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("schema_type"),
        R"doc(Check whether each selected prim is, or derives from, a schema type.

Args:
    paths: Prims to inspect.
    schema_type: Schema type name.

Returns:
    Whether the prim is of the schema type, one flag per path.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), the schema type is unknown
        (INVALID_ARGUMENT), or a prim does not exist (NOT_FOUND).)doc");
    define(
        "has_api",
        [](const Class& self, const interfaces::Query& paths, std::string_view schemaType,
           std::optional<std::string_view> instanceName)
        { return checked(asPrim(self).hasApi(paths, schemaType, instanceName)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("schema_type"),
        nb::arg("instance_name") = nb::none(),
        R"doc(Check whether an API schema is applied to each selected prim.

Args:
    paths: Prims to inspect.
    schema_type: API schema type name.
    instance_name: Instance name for a multiple-apply schema. Omit it for a single-apply schema.

Returns:
    Whether the schema is applied, one flag per path.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), the schema type is not an applied API schema
        (INVALID_ARGUMENT), or a prim does not exist (NOT_FOUND).)doc");
    define(
        "define_prim",
        [](Class& self, const interfaces::Query& paths, std::string_view typeName)
        { checked(asPrim(self).definePrim(paths, typeName)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("type_name"),
        R"doc(Define each selected prim with the given type, creating missing ancestors.

Defining an existing prim with the same type has no effect.

Args:
    paths: Prims to define.
    type_name: Prim type name.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), a path is not a valid absolute prim path
        (INVALID_ARGUMENT), or a prim already exists with a different type (ALREADY_EXISTS).)doc");
    define(
        "clone_prim",
        [](Class& self, std::string_view source, const std::vector<std::string>& targets)
        { checked(asPrim(self).clonePrim(source, targets)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("source"), nb::arg("targets"),
        R"doc(Clone a prim and its descendants, rebasing internal paths for each destination.

Simulation views stage the edit for publication when the activation completes.
Backends without cloning support raise StatusError with NOT_SUPPORTED.

Args:
    source: Source prim path.
    targets: Explicit destination prim paths, whose parents must exist.

Raises:
    StatusError: If cloning is unsupported or the edit fails. A simulation view may report
        destination conflicts when it publishes the activation.)doc");
    define(
        "remove_prim", [](Class& self, const interfaces::Query& paths) { checked(asPrim(self).removePrim(paths)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"),
        R"doc(Remove each selected prim and its descendants.

Args:
    paths: Prims to remove.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED) or a prim does not exist (NOT_FOUND).)doc");
    define(
        "move_prim",
        [](Class& self, std::string_view source, std::string_view destination)
        { checked(asPrim(self).movePrim(source, destination)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("source"), nb::arg("destination"),
        R"doc(Move one prim and its descendants to a new path.

Args:
    source: Current prim path.
    destination: New prim path, whose parent must exist.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), the source does not exist (NOT_FOUND), the
        destination exists (ALREADY_EXISTS), or its parent does not exist (INVALID_ARGUMENT).)doc");
    define(
        "create_prim_attribute",
        [](Class& self, const interfaces::Query& paths, std::string_view attribute, std::string_view typeName)
        { checked(asPrim(self).createPrimAttribute(paths, attribute, typeName)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("attribute"), nb::arg("type_name"),
        R"doc(Create an attribute of the given type on each selected prim, without a value.

Creating an existing attribute with the same type has no effect.

Args:
    paths: Prims to edit.
    attribute: Attribute name.
    type_name: USD value type name, such as ``"float"`` or ``"double3[]"``.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), the type name is unknown or the attribute
        exists with another type (INVALID_ARGUMENT), or a prim does not exist (NOT_FOUND).)doc");
    define(
        "remove_prim_attribute",
        [](Class& self, const interfaces::Query& paths, std::string_view attribute)
        { checked(asPrim(self).removePrimAttribute(paths, attribute)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("attribute"),
        R"doc(Remove an attribute from each selected prim.

Args:
    paths: Prims to edit.
    attribute: Attribute name.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), or a prim or the attribute does not exist
        (NOT_FOUND).)doc");
    define(
        "get_prim_attribute_connections",
        [](const Class& self, const interfaces::Query& paths, std::string_view attribute)
        { return checked(asPrim(self).getPrimAttributeConnections(paths, attribute)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("attribute"),
        R"doc(Get the connection sources of an attribute on each selected prim.

Args:
    paths: Prims to inspect.
    attribute: Attribute name.

Returns:
    The source attribute paths, such as ``"/World/Material/Shader.outputs:surface"``, one list per path.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), a prim does not exist (NOT_FOUND), or
        connections are not supported (NOT_SUPPORTED).)doc");
    define(
        "set_prim_attribute_connections",
        [](Class& self, const interfaces::Query& paths, std::string_view attribute,
           const std::vector<interfaces::AttributeConnections>& sources)
        { checked(asPrim(self).setPrimAttributeConnections(paths, attribute, sources)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("attribute"), nb::arg("sources"),
        R"doc(Set the connection sources of an existing attribute on each selected prim, replacing the previous ones.

Args:
    paths: Prims to edit.
    attribute: Attribute name.
    sources: Source attribute paths, one list per path. An empty list removes the connections of that path.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), the source count does not match the path count
        (INVALID_ARGUMENT), a prim or the attribute does not exist (NOT_FOUND), or connections are not supported
        (NOT_SUPPORTED).)doc");
    define(
        "get_prim_relationship_targets",
        [](const Class& self, const interfaces::Query& paths, std::string_view relationship)
        { return checked(asPrim(self).getPrimRelationshipTargets(paths, relationship)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("relationship"),
        R"doc(Read direct relationship targets without forwarding.

Args:
    paths: Existing prims to inspect.
    relationship: Relationship name.

Returns:
    Target paths in authored order, one list per selected prim. An absent relationship has no targets.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), a prim does not exist
        (NOT_FOUND), or relationships are not supported (NOT_SUPPORTED).

Example:

.. code-block:: python

    >>> _ = context.define_prim(["/Render/A", "/Render/B"], "RenderProduct")
    >>> context.set_prim_relationship_targets(["/Render/A", "/Render/B"], "orderedVars", [["/Vars/Color"], []])
    >>> context.get_prim_relationship_targets(["/Render/A", "/Render/B"], "orderedVars")
    [['/Vars/Color'], []]
)doc");
    define(
        "set_prim_relationship_targets",
        [](Class& self, const interfaces::Query& paths, std::string_view relationship,
           const std::vector<std::vector<std::string>>& targets)
        { checked(asPrim(self).setPrimRelationshipTargets(paths, relationship, targets)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("paths"), nb::arg("relationship"), nb::arg("targets"),
        R"doc(Replace relationship targets.

Creates a non-custom relationship when absent. Target prims need not exist yet.
Validation of relationship names and targets depends on the implementation.

Args:
    paths: Existing prims to edit.
    relationship: Relationship name.
    targets: Absolute prim paths, one list per selected prim. An empty inner list clears the targets.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), a prim does not
        exist (NOT_FOUND), the target list count does not match the path count (INVALID_ARGUMENT), the implementation
        rejects the name or targets, or relationships are not supported (NOT_SUPPORTED).

Example:

.. code-block:: python

    >>> _ = context.define_prim(["/Render/A", "/Render/B"], "RenderProduct")
    >>> context.set_prim_relationship_targets(
    ...     ["/Render/A", "/Render/B"], "orderedVars", [["/Vars/Color", "/Vars/Depth"], []]
    ... )
    >>> context.get_prim_relationship_targets(["/Render/A", "/Render/B"], "orderedVars")
    [['/Vars/Color', '/Vars/Depth'], []]
)doc");
    define(
        "get_prim_property_metadata",
        [](const Class& self, const interfaces::Query& paths, std::string_view property, std::string_view key)
        {
            std::optional<interfaces::Result<interfaces::Values>> result;
            {
                nb::gil_scoped_release release;
                result.emplace(asPrim(self).getPrimPropertyMetadata(paths, property, key));
            }
            return valuesToPython(checked(std::move(*result)));
        },
        nb::arg("paths"), nb::arg("property_name"), nb::arg("key"),
        nb::sig(
            "def get_prim_property_metadata(self, paths: isaacsim.common.interfaces.Query | str | collections.abc.Sequence[str], property_name: str, key: str) -> warp.array | tuple[warp.array, ...] | str | list[str] | list[list[str]]"),
        R"doc(Read one metadata field of a property on each selected prim, converted like attribute values.

Args:
    paths: Prims to inspect.
    property_name: Attribute or relationship name.
    key: Metadata field name, such as ``"interpolation"`` or ``"elementSize"``.

Returns:
    One value per selected prim. String and token fields give strings, string and token array fields give lists of
    strings, and numeric fields give an array with one row per prim. A field that is not authored reads as an empty
    string, an empty list, or zeros. A backend that keeps no metadata schema reads a field that no selected prim stores
    as empty strings, and one that only some selected prims store as an empty list.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), a prim or the property
        does not exist (NOT_FOUND), the field is unknown or has an unsupported value type (INVALID_ARGUMENT), or property
        metadata is not supported (NOT_SUPPORTED).

Example:

.. code-block:: python

    >>> import numpy as np

    >>> _ = context.define_prim(["/World/Mesh"], "Mesh")
    >>> context.create_prim_attribute(["/World/Mesh"], "normals", "normal3f[]")
    >>> context.create_prim_attribute(["/World/Mesh"], "primvars:st", "texCoord2f[]")
    >>> context.set_prim_property_metadata(["/World/Mesh"], "normals", "interpolation", "faceVarying")
    >>> context.get_prim_property_metadata(["/World/Mesh"], "normals", "interpolation")
    ['faceVarying']
    >>> context.set_prim_property_metadata(["/World/Mesh"], "primvars:st", "elementSize", np.array([2], dtype=np.int32))
    >>> context.get_prim_property_metadata(["/World/Mesh"], "primvars:st", "elementSize").numpy()
    array([[2]], dtype=int32)
)doc");
    define(
        "set_prim_property_metadata",
        [](Class& self, const interfaces::Query& paths, std::string_view property, std::string_view key, nb::handle values)
        {
            const auto converted = valuesFromPython(values);
            nb::gil_scoped_release release;
            checked(asPrim(self).setPrimPropertyMetadata(paths, property, key, converted));
        },
        nb::arg("paths"), nb::arg("property_name"), nb::arg("key"), nb::arg("values"),
        nb::sig(
            "def set_prim_property_metadata(self, paths: isaacsim.common.interfaces.Query | str | collections.abc.Sequence[str], property_name: str, key: str, values: numpy.typing.ArrayLike | warp.array | tuple[warp.array | numpy.ndarray, ...]) -> None"),
        R"doc(Author one metadata field of an existing property on each selected prim, converted to the field's type.

Args:
    paths: Prims to edit.
    property_name: Attribute or relationship name.
    key: Metadata field name, such as ``"interpolation"`` or ``"elementSize"``.
    values: One value per selected prim, given like attribute values: strings, lists of strings, or an array with one
        row per prim. A single string, a scalar, or a batch of one value is applied to every prim.

Raises:
    StatusError: If the operation is not available in the current lifecycle (PRECONDITION_FAILED), a prim or the property
        does not exist (NOT_FOUND), the value count does not match the selection, the values do not match the field's
        type, or the field is unknown or has an unsupported value type (INVALID_ARGUMENT), or property metadata is not
        supported (NOT_SUPPORTED).
)doc");
}

/**
 * @brief Bind the IStage operations as methods of a class that implements IStage.
 * @param[in,out] type Bound class.
 * @param[in] skip Python names of operations that the class binds itself.
 */
template <class Class, class... Bases>
void bindStageOperations(nb::class_<Class, Bases...>& type, std::initializer_list<std::string_view> skip = {})
{
    // nanobind chains a second definition of a name in the same class as an overload instead of replacing it, so a
    // class that binds its own version of an operation names it in skip.
    const auto define = [&type, skip](const char* name, auto&&... arguments)
    {
        if (std::find(skip.begin(), skip.end(), std::string_view(name)) == skip.end())
        {
            type.def(name, std::forward<decltype(arguments)>(arguments)...);
        }
    };
    define(
        "finalize", [](Class& self) { checked(asStage(self).finalize()); }, nb::call_guard<nb::gil_scoped_release>(),
        R"doc(Finalize the current usage of the stage and prepare it for the next one.

For example, an implementation authored through OpenUSD can end authoring and make the stage ready for simulation.
Calling it again has no effect. Implementations without such a transition do nothing.

Raises:
    StatusError: If the transition fails.)doc");
    define(
        "create",
        [](Class& self, std::optional<std::string> path)
        { checked(path ? asStage(self).create(interfaces::StageSource(std::move(*path))) : asStage(self).create()); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("path") = nb::none(),
        R"doc(Create the stage, empty or from a USD file or URL.

Args:
    path: File path or URL of the USD content. Omit it to create an empty stage.

Raises:
    StatusError: If the stage was already created (PRECONDITION_FAILED), or the content cannot be opened.)doc");
    define(
        "create_from_string",
        [](Class& self, std::string contents, std::optional<std::string> assetBaseUri) {
            checked(asStage(self).create(interfaces::SerializedUsd{ std::move(contents), std::move(assetBaseUri) }));
        },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("contents"), nb::arg("asset_base_uri") = nb::none(),
        R"doc(Create the stage from serialized USD text.

Args:
    contents: USD text.
    asset_base_uri: URI of the original layer, used to resolve relative asset paths. Omit it to resolve them as
        for an anonymous layer.

Raises:
    StatusError: If the stage was already created (PRECONDITION_FAILED), the text cannot be parsed, or the
        implementation does not support an asset base URI (NOT_SUPPORTED).)doc");
    define(
        "close", [](Class& self) { checked(asStage(self).close()); }, nb::call_guard<nb::gil_scoped_release>(),
        R"doc(Close the stage and release its resources; unsaved changes are discarded.

Releases the GIL, as closing waits for the operations in progress, which may need it, for example for a notice
listener.

Raises:
    StatusError: If the stage is not created (PRECONDITION_FAILED), or it cannot be closed.)doc");
    define(
        "save",
        [](const Class& self, std::optional<std::string> path)
        { checked(path ? asStage(self).save(interfaces::StageSink(std::move(*path))) : asStage(self).save()); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("path") = nb::none(),
        R"doc(Save the stage to a USD file.

Args:
    path: Destination file path. Omit it to save back to the file the stage was created from.

Raises:
    StatusError: If the stage was not created (PRECONDITION_FAILED), the path is omitted and the stage was not
        created from a file (NOT_SUPPORTED), the path is empty (INVALID_ARGUMENT), or the stage cannot be saved
        there.)doc");
    define(
        "export_to_string",
        [](const Class& self)
        {
            std::string text;
            checked(asStage(self).save(interfaces::StageSink(std::ref(text))));
            return text;
        },
        nb::call_guard<nb::gil_scoped_release>(),
        R"doc(Serialize the stage to USD text.

Returns:
    The USD text of the composed stage.

Raises:
    StatusError: If the stage was not created (PRECONDITION_FAILED), or it cannot be serialized
        (NOT_SUPPORTED).)doc");
    define(
        "add_reference_to_stage",
        [](Class& self, std::string_view usdPath, const interfaces::Query& paths, std::string_view typeName)
        { checked(asStage(self).addReferenceToStage(usdPath, paths, typeName)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("usd_path"), nb::arg("paths"), nb::arg("type_name"),
        R"doc(Add a USD reference to the selected prims, defining them if needed.

Args:
    usd_path: File path or URL of the referenced USD content.
    paths: Prims to add the reference to.
    type_name: Type of the prims to define.

Raises:
    StatusError: If the stage was not created (PRECONDITION_FAILED), the USD path is empty (INVALID_ARGUMENT), or
        the reference cannot be authored.)doc");
    define(
        "set_parameter",
        [](Class& self, std::string_view provider, std::string_view name, interfaces::Parameter value)
        { checked(asStage(self).setParameter(provider, name, std::move(value))); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("provider"), nb::arg("name"), nb::arg("value"),
        R"doc(Set a named configuration parameter of a provider.

Args:
    provider: Provider that owns the parameter, such as ``"stage"``.
    name: Parameter name.
    value: Parameter value.

Raises:
    StatusError: If the stage was not created (PRECONDITION_FAILED), or the provider, name or value type is not
        supported (INVALID_ARGUMENT).)doc");
    define(
        "get_parameter",
        [](const Class& self, std::string_view provider, std::string_view name)
        { return checked(asStage(self).getParameter(provider, name)); },
        nb::call_guard<nb::gil_scoped_release>(), nb::arg("provider"), nb::arg("name"),
        R"doc(Get a named configuration parameter of a provider.

Args:
    provider: Provider that owns the parameter, such as ``"stage"``.
    name: Parameter name.

Returns:
    The parameter value.

Raises:
    StatusError: If the stage was not created (PRECONDITION_FAILED) or the parameter is not set (NOT_FOUND).)doc");
}

} // namespace bindings
} // namespace interfaces
} // namespace common
} // namespace isaacsim

/// @endcond
