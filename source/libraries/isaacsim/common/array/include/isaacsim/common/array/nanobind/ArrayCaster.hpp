// SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include "isaacsim/common/array/Array.hpp"
#include "isaacsim/common/array/ManagedAccess.hpp"

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>

#include <atomic>
#include <cstddef>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <vector>

// A nanobind type caster that exchanges isaacsim::common::array::Array with Python as a wp.array.
// Include this header in any binding translation unit that returns or accepts an Array.
// The specialization below teaches nanobind how to convert both directions:
//   - C++ -> Python (from_cpp): zero-copy, via DLPack and warp.from_dlpack().
//   - Python -> C++ (from_python): zero-copy alias of a strided array-like source on either a
//     CPU or a CUDA device (shared memory); a bare Python scalar built directly as a 0-dim Array; or
//     a Python list/tuple copied via numpy.ascontiguousarray(). Negative-stride, non-numeric, and
//     unsupported-dtype inputs are rejected (the conversion fails, surfacing as nanobind's standard
//     incompatible-arguments error). Because that error names only the expected signature, a
//     conversion that was attempted and failed also reports its specific cause through
//     sys.unraisablehook; see reportConversionFailure().
//
// Deferred export waits are covered by common/array/tests/python/test_array_caster.py using a test-only binding.
// Conversion and reporting behavior is also covered by physics/manager/tests/python/test_array_caster.py.

namespace isaacsim
{
namespace common
{
namespace array
{
namespace details
{

// --- Native Python sequence support ------------------------------------------------------------
// nb::ndarray inputs (warp.array / numpy / DLPack) already carry shape, dtype and a contiguous
// data pointer, so they are aliased zero-copy with no walking. A plain Python list/tuple/scalar has
// no contiguous buffer; it is converted to a C-contiguous numpy array (numpy performs the shape and
// dtype inference and rejects ragged input) and then re-enters the zero-copy ndarray path.

// A list/tuple we should attempt to convert. Deliberately excludes str/bytes (also sequences).
inline bool isPySequence(nanobind::handle object)
{
    return PyList_Check(object.ptr()) || PyTuple_Check(object.ptr());
}

// A leaf Python scalar we know how to store.
inline bool isPyScalar(nanobind::handle object)
{
    return PyBool_Check(object.ptr()) || PyLong_Check(object.ptr()) || PyFloat_Check(object.ptr());
}

// --- Releasing a Python-backed import ----------------------------------------------------------
// The Python references an imported Array keeps alive: the converted argument and nanobind's ndarray.
struct PythonImportOwner
{
    PyObject* source;
    nanobind::ndarray<> imported;

    // Drops the references and this owner, allocated with new. The calling thread must hold the GIL.
    void release() noexcept
    {
        PyObject* releasedSource = source;
        delete this;
        Py_DECREF(releasedSource);
    }

    // The owners the array library's retirement worker released in its current batch, on this thread.
    static std::vector<PythonImportOwner*>& batch() noexcept
    {
        thread_local std::vector<PythonImportOwner*> s_batch;
        return s_batch;
    }
};

// Keeps threads with no Python thread state from taking the GIL once interpreter exit has begun. One per binding
// module; never destroyed, because native threads can release imported Arrays during static destruction.
struct PythonReleaseFence
{
    std::atomic<bool> registered{ false }; // closeAtExit() is registered with atexit
    std::shared_mutex mutex; // held shared from a native thread's check to its last Python call; exclusively to close
    std::atomic<bool> closed{ false }; // set under an exclusive lock; then threads without a thread state release
                                       // nothing

    static PythonReleaseFence& instance()
    {
        static auto* s_fence = new PythonReleaseFence();
        return *s_fence;
    }

    // atexit handler. Interpreter finalization runs atexit handlers before it marks the runtime as finalizing and
    // before Py_IsInitialized() turns false, so a native thread that passed its check under the shared lock still
    // finishes with the GIL first: the GIL is released while waiting for it. The fence stays closed if the
    // interpreter is initialized again.
    static void closeAtExit()
    {
        PythonReleaseFence& fence = instance();
        nanobind::gil_scoped_release unlocked;
        std::unique_lock<std::shared_mutex> lock(fence.mutex);
        fence.closed.store(true);
    }

    // Registers closeAtExit() once per module. The calling thread must hold the GIL. Until it succeeds, threads
    // with no thread state release as any thread does.
    static void registerOnce() noexcept
    {
        PythonReleaseFence& fence = instance();
        if (fence.registered.load())
        {
            return;
        }
        try
        {
            nanobind::module_::import_("atexit").attr("register")(nanobind::cpp_function(&closeAtExit));
            fence.registered.store(true);
        }
        catch (...)
        {
            PyErr_Clear();
        }
    }

    // Releases the owners in [first, last) with the GIL on a thread with no thread state, unless interpreter exit has
    // begun: then they are leaked. The check and the GIL acquisition happen under one shared lock, so closeAtExit()
    // cannot pass between them.
    static void releaseOnNativeThread(PythonImportOwner* const* first, PythonImportOwner* const* last) noexcept
    {
        PythonReleaseFence& fence = instance();
        std::shared_lock<std::shared_mutex> lock(fence.mutex);
        if (fence.closed.load() || !Py_IsInitialized())
        {
            return;
        }
        nanobind::gil_scoped_acquire gil;
        for (; first != last; ++first)
        {
            (*first)->release();
        }
    }
};

// Runs at the end of a retirement batch: takes the GIL once and drops every import the batch released.
inline void releasePythonImportBatch(void*) noexcept
{
    std::vector<PythonImportOwner*> owners;
    owners.swap(PythonImportOwner::batch());
    PythonReleaseFence::releaseOnNativeThread(owners.data(), owners.data() + owners.size());
}

// Drops an imported Array's Python references, a PythonImportOwner allocated with new, from any thread, taking the
// GIL. It takes void* so the generated API reference does not need PythonImportOwner.
//
// When CUDA work that read imported Arrays completes, the array library's retirement worker releases them one after
// another. Taking the GIL for each makes the worker and the running Python thread hand it back and forth once per
// release, so there the references are collected and dropped once for the batch, when it ends. They are still dropped
// on the worker, never on another thread, so a finalizer that needs a lock the main thread holds simply waits for it.
//
// A thread with a Python thread state releases as before, including the main thread in an atexit handler. A thread
// without one, such as the worker, never takes the GIL once interpreter exit has begun (see PythonReleaseFence): from
// then on its references are leaked. So finalizers of imported Python objects must not wait, during interpreter
// exit, for an atexit handler or for a lock the main thread holds: the exit would wait for them.
inline void releasePythonImport(void* releasedOwner) noexcept
{
    auto* owner = static_cast<PythonImportOwner*>(releasedOwner);
    if (!Py_IsInitialized())
    {
        return;
    }
    PythonReleaseFence& fence = PythonReleaseFence::instance();
    if (!fence.registered.load() || PyGILState_GetThisThreadState() != nullptr)
    {
        nanobind::gil_scoped_acquire gil;
        owner->release();
        return;
    }
    if (fence.closed.load())
    {
        return;
    }
    std::vector<PythonImportOwner*>& batch = PythonImportOwner::batch();
    try
    {
        if (!batch.empty() || deferUntilReleaseBatchEnds(&releasePythonImportBatch, nullptr))
        {
            batch.push_back(owner);
            return;
        }
    }
    catch (...)
    {
        // No room to collect it: release it now.
    }
    PythonReleaseFence::releaseOnNativeThread(&owner, &owner + 1);
}

// Reports the in-flight exception as the cause of a conversion that was attempted and genuinely
// failed, as opposed to an argument that simply is not an Array. Call only from inside a catch
// block; rethrowing is how the concrete type is recovered without repeating the handlers at every
// call site, each of which must keep a catch-all to stay noexcept.
//
// A caster signals failure by returning false, which nanobind renders as its generic "incompatible
// function arguments" error -- the same text an unrelated argument type produces. The specific
// cause (an unsupported dtype, a negative stride, an int that overflows int64) is therefore
// invisible at exactly the moment it is most needed. Setting the Python error instead does not
// survive: nanobind's nb_func_error_overload() overwrites any pending error with its own TypeError,
// and while overload resolution is still in flight a stray error would be attributed to whichever
// candidate is tried next. The unraisable hook is the one channel that both reaches the user and
// leaves the error indicator clean for the resolution still in progress.
//
// The report is per conversion attempt, not per call, and nanobind may attempt a conversion more
// than once: it runs two resolution passes over an overloaded function (nb_func.cpp, `pass` loop),
// so a failing argument to one is reported twice, and a std::variant alternative that fails before
// a later one succeeds is reported even though the call goes on to succeed. Both are duplicate or
// premature diagnostics rather than wrong behavior, and are accepted as the price of not discarding
// the cause. Ordering keeps the second case out of reach in practice: Array is the last alternative
// of every variant this library exposes, so an Array that fails fails the whole variant.
inline void reportConversionFailure(nanobind::handle source) noexcept
{
    if (!std::current_exception())
    {
        return; // Defend the bare `throw` below: with nothing in flight it would terminate().
    }

    // Stages `cause` as a Python error and hands it straight to the unraisable hook, which fetches,
    // reports, and clears it. Callers hold the GIL (nanobind casters always do), so the C API is
    // safe to touch here.
    const auto report = [source](const char* cause) noexcept
    {
        PyErr_Clear(); // Drop whatever the failed conversion left behind before staging our own.
        PyErr_Format(PyExc_RuntimeError, "cannot view this object as isaacsim::common::array::Array: %s", cause);
        PyErr_WriteUnraisable(source.ptr());
    };

    try
    {
        throw;
    }
    catch (nanobind::python_error& error)
    {
        // The cause is a Python exception that nanobind stole from the interpreter. Hand it back so
        // the hook reports it with its own type and traceback, which is both richer and safer than
        // stringifying it: python_error::what() builds that string by running Python, and it is
        // itself noexcept, so a failure while formatting terminates the process inside what()
        // rather than surfacing here. Observed with numpy's ragged-input ValueError.
        error.discard_as_unraisable(source);
    }
    catch (const std::exception& error)
    {
        report(error.what());
    }
    catch (...)
    {
        report("unknown C++ exception");
    }
}

} // namespace details
} // namespace array
} // namespace common
} // namespace isaacsim

namespace nanobind
{
namespace detail
{

template <>
struct type_caster<isaacsim::common::array::Array>
{
    using Array = isaacsim::common::array::Array;
    using Value = Array;

    static constexpr auto Name = const_name("warp.array");

    template <typename T_>
    using Cast = movable_cast_t<T_>;

    template <typename T_>
    static constexpr bool can_cast()
    {
        return true;
    }

    // Array is not default-constructible, so (unlike NB_TYPE_CASTER) the caster stores the value in
    // an std::optional; this keeps the caster itself default-constructible as required by the
    // std::variant caster.
    std::optional<Array> value;

    explicit operator Value*()
    {
        return value ? &(*value) : nullptr;
    }
    explicit operator Value&()
    {
        return *value;
    }
    explicit operator Value&&()
    {
        return std::move(*value);
    }

    // Python -> C++: three paths. (1) An array-like source (warp.array or any DLPack/buffer-protocol
    // array) already exposes shape, dtype, strides, and a data pointer, so it is aliased zero-copy
    // by fromNdarray(). (2) A bare Python scalar is constructed directly, preserving a 0-dim shape.
    // (3) A list/tuple is converted to a numpy array and re-enters the zero-copy path. A rejected
    // input returns false, surfacing as nanobind's standard incompatible-arguments error.
    bool from_python(handle src, uint8_t flags, cleanup_list* cleanup) noexcept
    {
        namespace ica = isaacsim::common::array;

        // Fast path: zero-copy alias of an array-like source.
        if (fromNdarray(src, flags, cleanup))
        {
            return true;
        }

        // Fallback A (scalar): a bare Python bool/int/float has no buffer to alias. Construct the
        // Array directly to preserve a 0-dim (scalar) shape; numpy.ascontiguousarray() would force
        // ndim >= 1 and turn it into a shape-(1,) array. The dtype mirrors numpy's scalar inference
        // (bool -> Bool, int -> Int64, float -> Float64). PyBool must be checked before PyLong since
        // bool is a subclass of int in CPython.
        if (ica::details::isPyScalar(src))
        {
            try
            {
                if (PyBool_Check(src.ptr()))
                {
                    value = ica::Array(cast<bool>(src), ica::Dtype::Bool());
                }
                else if (PyLong_Check(src.ptr()))
                {
                    value = ica::Array(cast<int64_t>(src), ica::Dtype::Int64());
                }
                else // PyFloat
                {
                    value = ica::Array(cast<double>(src), ica::Dtype::Float64());
                }
                return true;
            }
            catch (...)
            {
                // cast<int64_t>() throws on a Python int that overflows int64; reject cleanly.
                ica::details::reportConversionFailure(src);
                return false;
            }
        }

        // Fallback B (sequence): a list/tuple has no contiguous buffer to alias. Convert it to a
        // C-contiguous numpy array (numpy performs the shape/dtype inference and ragged-input
        // rejection) and re-enter the zero-copy ndarray path, which aliases the numpy buffer and
        // keeps it alive for the Array's lifetime.
        if (ica::details::isPySequence(src))
        {
            try
            {
                object numpy = module_::import_("numpy");
                object array = numpy.attr("ascontiguousarray")(src);

                // Only numeric arrays are supported. numpy produces dtype=object arrays for strings
                // or heterogeneous input (e.g. ["a", "b"] or [1, "b"]), and can also produce
                // complex/datetime kinds; accept only boolean ('b'), signed ('i'), unsigned ('u')
                // and floating ('f') kinds. The exact bit width is still validated downstream by
                // fromNdarray() -> fromDLPackBorrowed() (which rejects e.g. float128), so this guard only
                // needs to screen out non-numeric kinds that could otherwise slip through.
                object kindObject = array.attr("dtype").attr("kind");
                Py_ssize_t kindLength = 0;
                const char* kind = PyUnicode_AsUTF8AndSize(kindObject.ptr(), &kindLength);
                if (!kind)
                {
                    PyErr_Clear(); // Don't leak a set error out of this noexcept converter.
                    return false;
                }
                if (kindLength != 1 || (kind[0] != 'b' && kind[0] != 'i' && kind[0] != 'u' && kind[0] != 'f'))
                {
                    return false;
                }

                return fromNdarray(array, flags, cleanup);
            }
            catch (...)
            {
                // numpy raises for ragged/inhomogeneous input (e.g. [[1, [2]], [3, [4]]]). The
                // reporter consumes that Python error, leaving the interpreter error flag clear.
                ica::details::reportConversionFailure(src);
                return false;
            }
        }
        return false;
    }

    // Import an array-like source (warp.array or any DLPack/buffer-protocol array) and alias its
    // buffer zero-copy into an Array, on the device the source already lives on (CPU or CUDA).
    // Non-negative strides are preserved, surfacing unsupported negative strides as a clean conversion
    // failure. The resulting Array shares memory with the Python array (writes on either side are
    // visible to the other, until copy() or clone() is called).
    bool fromNdarray(handle src, uint8_t flags, cleanup_list* cleanup) noexcept
    {
        namespace ica = isaacsim::common::array;

        // fromDLPackBorrowed() validates the imported metadata and throws on unsupported inputs, while
        // function is noexcept, so the whole conversion is wrapped. The import is inside the try for
        // scope symmetry only: nanobind's ndarray importer is itself noexcept and reports failure by
        // return value rather than by throwing.
        try
        {
            make_caster<ndarray<>> caster;
            if (!caster.from_python(src, flags, cleanup))
            {
                return false;
            }
            ndarray<>& array = caster.value;

            const nanobind::dlpack::dtype arrayDtype = array.dtype();
            DLTensor tensor{};
            tensor.data = array.data();
            tensor.device = { static_cast<DLDeviceType>(array.device_type()), array.device_id() };
            tensor.ndim = static_cast<int32_t>(array.ndim());
            tensor.dtype = { arrayDtype.code, arrayDtype.bits, arrayDtype.lanes };
            tensor.shape = const_cast<int64_t*>(array.shape_ptr());
            tensor.strides = const_cast<int64_t*>(array.stride_ptr());
            tensor.byte_offset = 0;

            const ica::Array borrowed = ica::fromDLPackBorrowed(tensor);

            // Zero-copy alias of the source buffer (a device pointer for a CUDA source, which
            // fromBuffer() adopts as device storage). Keep both the original argument and nanobind's
            // imported ndarray alive for the lifetime of the Array (and any view that shares its
            // buffer): for a DLPack capsule the source alone is not enough, because importing
            // consumes the capsule and moves ownership of the managed tensor into the ndarray.
            //
            // The ndarray is retained by value rather than as a Python object. nanobind's ndarray is
            // internally reference-counted, so a copy is all that is needed -- and re-exporting one
            // to Python (cast(array)) cannot be used here. For an ndarray imported from a consumed
            // DLPack capsule, nanobind's ndarray_export() fails and raises on its error path; because
            // ndarray_export() is itself noexcept, that raise aborts the process at nanobind's own
            // boundary and never unwinds into the catch below. Verified: re-exporting a consumed
            // capsule terminates with std::bad_cast via __cxa_call_terminate.
            //
            // A raw PyObject* is kept for the source (rather than an nb::object) so the decref happens
            // exactly once, under the GIL, in releasePythonImport() -- an nb::object would decref in the
            // deleter's own destructor without the GIL held. The deleter may run on any thread, at any time,
            // so the references are dropped with the GIL taken there, or once for a retirement batch; an Array
            // that outlives interpreter exit leaks them (PythonReleaseFence, registered here with the GIL held).
            //
            // Because it waits for the GIL, the last reference to such an Array must never be dropped
            // while holding a lock that a thread holding the GIL can wait for: that deadlocks. Code that
            // releases values under a lock moves them out and destroys them after unlocking, as
            // usd::ovstage::WorldState::releaseArrays() and closeStageReleasingArrays() let callers
            // do. This deleter alone cannot close the class: nanobind's own deleters wait for the GIL
            // the same way (the std::shared_ptr py_deleter, std::function's pyfunc_wrapper, a retained
            // nb::ndarray).
            ica::details::PythonReleaseFence::registerOnce();
            PyObject* keepSource = src.ptr();
            Py_INCREF(keepSource);
            auto* owner = new ica::details::PythonImportOwner{ keepSource, array };
            std::shared_ptr<std::byte[]> aliased(static_cast<std::byte*>(array.data()), [owner](std::byte*) noexcept
                                                 { ica::details::releasePythonImport(owner); });

            value = ica::Array::fromBuffer(std::move(aliased), borrowed.capacity(), borrowed.shape(), borrowed.dtype(),
                                           borrowed.device(), 0, borrowed.strides());
            return true;
        }
        catch (...)
        {
            // Only a source that nanobind already imported as an ndarray reaches here; an argument
            // that is not array-like leaves via the quiet `return false` above. Every arrival is
            // therefore a real import failure and worth reporting.
            ica::details::reportConversionFailure(src);
            return false;
        }
    }

    // Resolve warp.from_dlpack once rather than on every conversion: a physics step converts one array per
    // tensor read, so importing the module and walking two attributes each time lands squarely on a hot
    // path. warp.init() is idempotent, so it only needs to run alongside that one-time resolution.
    //
    // warp.init() is safe here only because this function is reached during an actual conversion, never
    // while a module is being imported. Do NOT give any binding a default argument of a type this caster
    // converts (`nb::arg("x") = Array{...}`): nanobind converts default arguments eagerly, inside the
    // module init function, which would run warp.init() re-entrantly during import. That crashed the
    // nanobind stub generator on Windows CI when a Dtype default argument did it; see the matching note
    // in DtypeCaster.hpp, which for that reason resolves Warp without initializing it.
    //
    // The callable is heap-allocated and never freed on purpose. A static nb::object would be destroyed
    // during static destruction, which can run after the interpreter has been finalized and would then
    // decref a dangling PyObject. The cache correspondingly assumes the embedded interpreter lives for
    // the whole process; it is not invalidated by a finalize, so a finalize-then-reinitialize cycle
    // would leave it pointing at a dead object.
    //
    // Callers hold the GIL (nanobind casters always do), but import_() and init() run arbitrary Python
    // and may release it, so two threads can race here. That is left unsynchronized deliberately: both
    // would resolve the same callable and warp.init() is idempotent, so the only consequence is that
    // the losing thread's `object` leaks once.
    static const object& getWarpFromDLPack()
    {
        static object* s_cached = nullptr;
        if (!s_cached)
        {
            object warp = module_::import_("warp");
            warp.attr("init")();
            s_cached = new object(warp.attr("from_dlpack"));
        }
        return *s_cached;
    }

    // C++ -> Python: wrap the Array in a managed DLPack tensor and hand a zero-copy ndarray to
    // warp.from_dlpack(). The managed tensor retains scoped read access until Python releases it.
    static handle from_cpp(const Array& value, rv_policy /*policy*/, cleanup_list* /*cleanup*/) noexcept
    {
        namespace ica = isaacsim::common::array;

        try
        {
            std::unique_ptr<DLManagedTensorVersioned, void (*)(DLManagedTensorVersioned*)> managed(
                [retained = value]
                {
                    // Managed export can wait for a deferred producer. Other Python threads
                    // (including the simulation loop or the producer itself) must remain runnable.
                    gil_scoped_release guard;
                    return ica::toDLPackVersioned(retained);
                }(),
                [](DLManagedTensorVersioned* tensor) noexcept
                {
                    if (tensor)
                    {
                        tensor->deleter(tensor);
                    }
                });
            // `tensor.data` already addresses element 0: every export in this library resolves the
            // Array's view offset rather than publishing a base pointer plus byte_offset, which
            // nanobind's ndarray has no field for and warp would ignore.
            const DLTensor& tensor = managed->dl_tensor;
            std::vector<size_t> shape(static_cast<size_t>(tensor.ndim));
            for (size_t axis = 0; axis < shape.size(); ++axis)
            {
                shape[axis] = static_cast<size_t>(tensor.shape[axis]);
            }

            nanobind::dlpack::dtype dtype{ tensor.dtype.code, tensor.dtype.bits, tensor.dtype.lanes };

            capsule owner(managed.get(),
                          [](void* pointer) noexcept
                          {
                              auto* tensor = static_cast<DLManagedTensorVersioned*>(pointer);
                              tensor->deleter(tensor);
                          });
            managed.release();

            ndarray<> array(tensor.data, shape.size(), shape.data(), owner, tensor.strides, dtype,
                            static_cast<int>(tensor.device.device_type), tensor.device.device_id);

            object result = getWarpFromDLPack()(cast(std::move(array)));
            return result.release();
        }
        catch (python_error& error)
        {
            error.restore();
            return handle();
        }
        catch (const std::exception& error)
        {
            PyErr_SetString(PyExc_RuntimeError, error.what());
            return handle();
        }
    }
};

} // namespace detail
} // namespace nanobind
