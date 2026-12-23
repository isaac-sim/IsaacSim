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

#include "isaacsim/common/array/ArrayLike.hpp"
#include "isaacsim/common/array/Axes.hpp"
#include "isaacsim/common/array/Device.hpp"
#include "isaacsim/common/array/Dtype.hpp"
#include "isaacsim/common/array/Export.h"
#include "isaacsim/common/array/Index.hpp"
#include "isaacsim/common/array/ManagedAccess.hpp"
#include "isaacsim/common/array/Shape.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace array
{

namespace details
{

class ArrayStorageFactory;
class Storage;

} // namespace details

/**
 * @class Array
 * @brief Multi-dimensional array with support for CPU and CUDA devices.
 * @details
 * An Array combines an element buffer with a @ref Shape, element strides, a @ref Dtype, and a
 * @ref Device. Multiple Array instances may share the same underlying buffer; operations
 * such as @ref reshape(), @ref broadcastTo(), and @ref at() can return views over the original
 * allocation without copying data. Copy-construction and copy-assignment are likewise cheap and
 * share the buffer; use @ref copy() to allocate an independent, contiguous buffer, or @ref clone()
 * when you also need to preserve the full buffer layout.
 *
 * Arrays can be constructed from scalar values, or from `std::vector` or `std::array` nested up to
 * four levels deep, via @c ArrayLike, or from an existing buffer via @ref fromBuffer().
 * Device and dtype conversion are available through @ref toDevice() and @ref toDtype().
 *
 * @note The element buffer is reference-counted; @ref reshape(), @ref at(), copy-construction,
 *       and copy-assignment all share it, while @ref copy() and @ref clone() each allocate a
 *       fresh buffer.
 */
class ISAACSIM_COMMON_ARRAY_API Array
{
public:
    /**
     * @brief Constructs an Array from a scalar, or a 1-D to 4-D nested vector or `std::array`.
     * @details
     * The element type is inferred from the element type of @p value unless
     * @p dtype is specified, in which case elements are cast to that type. The array
     * is allocated on @p device.
     *
     * @param[in] value  Scalar, nested vector, or nested `std::array` providing the initial element data.
     * @param[in] dtype  Element type for the resulting array. Inferred from @p value if omitted.
     * @param[in] device Target compute device. Defaults to the CPU.
     * @throws std::runtime_error if @p device is a CUDA device that is not available.
     * @throws std::invalid_argument if a nested @p value has an inhomogeneous shape, that is, sibling vectors
     *         at the same depth have different lengths.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if allocating or filling the CUDA buffer fails.
     */
    Array(const ArrayLike& value, const std::optional<Dtype>& dtype = std::nullopt, const Device& device = Device::Cpu());

    /**
     * @brief Copy-constructs a shallow view of @p other sharing its storage.
     * @details No data is copied: the new array has the same shape, dtype, device, and offset
     *          as @p other and shares ownership of the same reference-counted buffer, so writes
     *          through either array are visible through the other.
     * @param[in] other The Array to copy.
     * @see copy() for an independent, compacted deep copy.
     * @see clone() for a deep copy that preserves the full buffer layout including any pre-element offset.
     */
    Array(const Array& other) = default;
    /**
     * @brief Move-constructs an Array and transfers ownership of its storage.
     * @param[in,out] other The Array to move from.
     */
    Array(Array&& other) = default;
    ~Array() = default;

    /**
     * @brief Copy-assigns this Array as a shallow view of @p other sharing its storage.
     * @details No data is copied: after assignment this array has the same shape, dtype, device,
     *          and offset as @p other and shares ownership of the same reference-counted buffer,
     *          so writes through either array are visible through the other.
     * @param[in] other The Array to copy-assign from.
     * @return Reference to this Array.
     * @see copy() for an independent, compacted deep copy.
     * @see clone() for a deep copy that preserves the full buffer layout including any pre-element offset.
     * @note Only a named array can be assigned to. Assigning to a temporary, such as
     *       `array.at(0) = other`, does not compile because it would rebind the temporary and leave
     *       the elements unchanged; call @ref set() to write elements instead.
     */
    Array& operator=(const Array& other) & = default;
    /**
     * @brief Move-assigns an Array and transfers ownership of its storage.
     * @param[in,out] other The Array to move from.
     * @return Reference to this Array.
     * @note Like copy assignment, only a named array can be assigned to.
     */
    Array& operator=(Array&& other) & = default;

    /**
     * @brief Returns the shape of this array.
     * @return A const reference to the @ref Shape describing the dimensions.
     */
    const Shape& shape() const;

    /**
     * @brief Returns the stride of each axis in elements.
     * @details A zero stride denotes a broadcast axis. Strides are non-negative and have the same
     *          length as @ref shape().
     * @return A const reference to the element strides.
     */
    const std::vector<int64_t>& strides() const;

    /**
     * @brief Returns whether the visible elements use a C-contiguous row-major layout.
     * @return `true` if the array is C-contiguous, otherwise `false`.
     */
    bool isContiguous() const;

    /**
     * @brief Returns whether the element data may be written through this array.
     * @details
     * An array is read-only when any of these holds:
     * - a zero stride replicates an axis longer than one element, which is what @ref broadcastTo()
     *   and @ref fromBuffer() with such strides produce: a write would resolve to one buffer location
     *   from many logical positions;
     * - it was returned by @ref asReadOnly();
     * - it was imported by fromDLPackVersioned() or fromDLPackVersionedDeferred() from a tensor that
     *   sets the DLPack read-only flag;
     * - it is a view of, or a @ref clone() of, a read-only array.
     *
     * Both @ref set() overloads and the mutable @ref data() overload throw on a read-only array.
     *
     * A view created from a read-only array inherits the flag -- `a.broadcastTo(shape).at(0)` stays
     * read-only even though its own strides no longer replicate anything, because `at(0)` and `at(1)`
     * still resolve to the same bytes. Allocating fresh, compacted storage clears it: @ref copy(),
     * @ref broadcastTo() with `copy = true`, any @ref toDevice() or @ref toDtype() that transfers or
     * converts, and @ref reshape() or @ref flatten() of a non-contiguous array, which return a
     * writeable copy.
     *
     * @ref contiguous() is not on that list: it decides purely on layout and has no flag to force an
     * allocation, so it returns an already-contiguous array unchanged and a read-only one stays
     * read-only -- `a.broadcastTo(shape).at(0).contiguous()` still rejects writes. Use @ref copy()
     * when the goal is a writeable buffer rather than a dense layout.
     *
     * @return `true` if writes through this array are permitted, otherwise `false`.
     * @see fromBuffer() for the overlapping layouts this flag does not detect.
     */
    bool isWriteable() const;

    /**
     * @brief Return a read-only view sharing this array's storage and readiness state.
     * @details Does not copy elements or synchronize a CUDA device. The original array retains its access rights;
     *          its owner must not mutate storage while a published view is in use.
     * @return A retained view rejecting writes; copy() creates an independently writeable allocation.
     */
    Array asReadOnly() const;

    /**
     * @brief Returns the compute device on which this array resides.
     * @return The @ref Device of this array.
     */
    Device device() const;

    /**
     * @brief Returns the element data type of this array.
     * @return The @ref Dtype of this array.
     */
    Dtype dtype() const;

    /**
     * @brief Returns the number of dimensions (rank) of this array.
     * @return Number of axes.
     */
    size_t ndim() const;

    /**
     * @brief Returns the total number of elements in this array.
     * @return Product of all dimension sizes, or 1 for a 0-D array.
     */
    size_t size() const;

    /**
     * @brief Returns the total size of the element data in bytes.
     * @return `size() * dtype().size()` bytes.
     */
    size_t nbytes() const;

    /**
     * @brief Returns the size in bytes of the full retained allocation.
     * @details Measured in bytes, not elements. Unlike @ref nbytes(), which covers only this view's
     *          elements, this counts the whole allocation -- including bytes before element 0 and
     *          any stride gaps -- and is shared by every view over it, so it does not change under
     *          @ref at(), @ref reshape(), or @ref broadcastTo().
     * @return Number of bytes available from @ref buffer().
     */
    size_t capacity() const;

    /**
     * @brief Returns the byte offset of element 0 from the start of the retained allocation.
     * @return View offset in bytes.
     */
    size_t offset() const;

    /**
     * @brief Returns a mutable raw pointer to the first element of this array.
     * @details
     * The pointer is offset-adjusted and points directly to element 0 within the
     * underlying buffer, accounting for any slice offset from @ref at().
     *
     * For a CUDA array this is a device pointer into the device allocation: it is valid only for
     * CUDA APIs and kernels on @ref device(), and must not be dereferenced by host code.
     * Prefer @ref acquireWrite() for retained, ordered mutation. If this raw pointer is required,
     * externally serialize every alias and call @ref recordCudaWrite() after enqueueing CUDA writes.
     *
     * The elements this pointer addresses are laid out according to @ref strides(); only a
     * @ref isContiguous() array may be walked as a dense block of @ref nbytes() bytes.
     *
     * @return Mutable pointer to the element data.
     * @throws std::runtime_error if this array is not @ref isWriteable(). Use the `const` overload
     *         to read from a read-only array.
     */
    void* data();

    /**
     * @brief Returns a read-only raw pointer to the first element of this array.
     * @details
     * The pointer is offset-adjusted and points directly to element 0 within the
     * underlying buffer, accounting for any slice offset from @ref at().
     *
     * For a CUDA array this is a device pointer into the device allocation: it is valid only for
     * CUDA APIs and kernels on @ref device(), and must not be dereferenced by host code.
     * This raw accessor does not order pending producer work for another stream; use
     * @ref acquireRead() for retained stream-aware access.
     *
     * @return Const pointer to the element data.
     */
    const void* data() const;

    /**
     * @brief Returns shared ownership of the underlying byte buffer.
     * @details
     * The returned pointer refers to the start of the full allocation, which may
     * precede element 0 when this array is a slice obtained via @ref at(). Use
     * @ref data() to obtain a pointer directly to element 0.
     *
     * For a CUDA array this shares ownership of the device allocation and the stored pointer is a
     * device pointer: it is valid only for CUDA APIs and kernels on @ref device(), and must not be
     * dereferenced by host code.
     *
     * @return Shared pointer to the raw byte buffer.
     */
    std::shared_ptr<std::byte[]> buffer() const;

    /**
     * @brief Returns a view of this array with a different shape over the same buffer.
     * @details
     * Uses @ref Shape::resolve() to interpret the target shape, so @p shape may contain
     * at most one -1 dimension whose size is inferred from the total element count.
     * A C-contiguous array is reshaped without copying. A non-contiguous array is first compacted
     * in logical row-major order.
     *
     * @param[in] shape Target shape, optionally containing one -1 dimension to infer.
     * @return A new Array with the resolved shape.
     * @throws std::invalid_argument if @p shape is incompatible with the total element count.
     * @see Shape::resolve()
     */
    Array reshape(const Shape& shape) const;

    /**
     * @brief Returns this array as a single dimension.
     * @details Shorthand for reshaping to a single dimension holding all @ref size() elements. A
     *          C-contiguous array shares the underlying buffer; a non-contiguous array is compacted
     *          in logical row-major order into a new buffer.
     * @return A new 1-D Array.
     * @see reshape()
     */
    Array flatten() const;

    /**
     * @brief Returns a C-contiguous array containing this array's data.
     * @details Returns a shallow view sharing storage when this array is already contiguous.
     *          Otherwise, materializes the visible elements in logical row-major order.
     *
     * Layout is the only thing considered: there is no flag to force an allocation, and
     * @ref isWriteable() carries over untouched when the array is returned unchanged. A contiguous
     * read-only array therefore comes back read-only.
     *
     * @return A C-contiguous Array with the same shape, dtype, and device.
     * @see copy() to obtain an independent, writeable buffer unconditionally.
     */
    Array contiguous() const;

    /**
     * @brief Returns an independent, compacted deep copy of this array.
     * @details Allocates a new buffer holding @ref nbytes() of elements and copies all visible
     *          elements into it in logical row-major order. The returned array has offset 0 and
     *          C-contiguous strides, so a slice obtained via @ref at() or a strided view is
     *          materialized into a standalone, densely-packed, writeable array.
     * @return A new C-contiguous Array with identical shape, dtype, and device, and an independent
     *         buffer.
     * @see clone() to preserve the full buffer layout including any pre-element offset.
     */
    Array copy() const;

    /**
     * @brief Returns an independent deep copy of this array with its own buffer.
     * @details
     * Duplicates the reachable buffer span, including any bytes preceding element 0, so the
     * offset and strides are preserved (unlike @ref copy(), which compacts the visible elements
     * to offset 0). The returned array does not share storage with this array, and keeps this
     * array's @ref isWriteable() state; use @ref copy() for a writeable buffer.
     *
     * @return A new Array with the same shape, strides, dtype, device, offset, and copied element data.
     */
    Array clone() const;

    /**
     * @brief Constructs an Array that takes shared ownership of an existing byte buffer.
     * @details
     * No data is copied. The resulting array shares ownership of @p buffer with the caller.
     *
     * When @p device is a CUDA device, @p buffer must hold a pointer to memory resident on it (as
     * returned by @ref buffer() for a CUDA array); its deleter is preserved, so whatever owns the
     * device allocation keeps owning it.
     *
     * @p strides that replicate an axis (a zero stride on an axis longer than one element) make the
     * result read-only, as for @ref broadcastTo(). Layouts that overlap *without* a zero stride --
     * shape `{2, 2}` with strides `{1, 1}`, say -- are not detected and are reported as
     * @ref isWriteable(); writing through one overwrites elements in an unspecified order. Supplying
     * an overlapping layout is the caller's responsibility.
     *
     * @param[in] buffer Shared pointer to the byte buffer.
     * @param[in] capacity Size in bytes of the allocation beginning at @p buffer.
     * @param[in] shape  Shape of the array.
     * @param[in] dtype  Element type. Required: raw bytes carry no type of their own.
     * @param[in] device Device on which the buffer resides. Defaults to the CPU.
     * @param[in] offset Byte offset within @p buffer at which element 0 begins.
     * @param[in] strides Element strides for each axis. An empty value selects a C-contiguous layout.
     * @return A new Array backed by @p buffer.
     * @throws std::invalid_argument if the stride rank differs from the shape rank, a stride or a shape
     *         dimension is negative, a non-empty array has a null buffer, the view extends beyond
     *         @p capacity, a CUDA buffer does not reside on @p device, or @p buffer was obtained
     *         from @ref buffer() and @p capacity exceeds that allocation's capacity.
     * @throws std::overflow_error if the contiguous strides or the strided buffer span cannot be represented.
     */
    static Array fromBuffer(std::shared_ptr<std::byte[]> buffer,
                            size_t capacity,
                            const Shape& shape,
                            Dtype dtype,
                            const Device& device = Device::Cpu(),
                            size_t offset = 0,
                            const std::vector<int64_t>& strides = {});

    /**
     * @brief Returns this array on the specified device, or a new array if a transfer or copy is required.
     * @details
     * If @p device matches this array's device and @p copy is `false`, the returned
     * array shares the underlying buffer. If @p copy is `true`, a fresh copy is always
     * returned. When the target device differs, a transfer is performed; a transfer blocks the
     * calling thread until the data has been copied.
     *
     * @param[in] device Target compute device.
     * @param[in] copy   If `true`, always return an independent copy.
     * @return An Array residing on @p device.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if @p device is a CUDA device that is not
     *         available, or if a CUDA operation of the transfer fails.
     */
    Array toDevice(const Device& device, bool copy = false) const;

    /**
     * @brief Returns this array cast to the specified element type, or a new array if a transfer or copy is required.
     * @details
     * If @p dtype matches this array's dtype and @p copy is `false`, the returned
     * array shares the underlying buffer. If @p copy is `true`, a fresh copy is always
     * returned. When the dtype differs, a new buffer is allocated and all elements are
     * cast to @p dtype.
     *
     * @param[in] dtype Target element type.
     * @param[in] copy  If `true`, always return an independent copy.
     * @return An Array with element type @p dtype.
     */
    Array toDtype(Dtype dtype, bool copy = false) const;

    /**
     * @brief Returns this array broadcast to the specified shape, or a new array if a transfer or copy is required.
     * @details
     * If the shape already matches and @p copy is `false`, the returned array shares
     * the underlying buffer. If @p copy is `true`, a fresh copy is always returned.
     * When broadcasting is required and @p copy is `false`, the returned array is a zero-copy view
     * with zero strides along broadcast axes. Such a view is read-only -- see @ref isWriteable() --
     * because every position along a replicated axis resolves to the same buffer location. If
     * @p copy is `true`, the broadcast result is materialized into an independent contiguous buffer
     * that is writeable.
     *
     * @param[in] shape Target shape. Must be broadcast-compatible with this array's shape.
     * @param[in] copy  If `true`, always return an independent copy.
     * @return An Array with shape @p shape, read-only when it replicates elements.
     * @throws std::invalid_argument if this array's shape cannot be broadcast to @p shape.
     * @see Shape::canBroadcastTo()
     */
    Array broadcastTo(const Shape& shape, bool copy = false) const;

    /**
     * @brief Returns the elements selected by a NumPy-style index expression.
     * @details
     * `at(i)` is NumPy's `a[i]`, `at({i, j})` is `a[i, j]`, and `at({})` is `a[()]`, the whole array.
     * Each item of @p index applies to one axis, from the first axis on; axes left without an item are
     * selected whole. See @ref IndexItem for the item kinds. An expression may hold at most one
     * @ref Ellipsis and at most one advanced item: a `std::vector<int64_t>`, or a 1-D integer or
     * boolean Array. Negative positions count from the end of their axis.
     *
     * Without an advanced item, the result is a view sharing this array's buffer that inherits
     * @ref isWriteable(). With one, the result is a new, writeable array holding a copy of the selected
     * elements, and the advanced axis takes the length of the selection. That axis stays in place,
     * unless integer items and the advanced item are separated by a @ref Slice or an @ref Ellipsis; then
     * it moves to the front, as in NumPy.
     *
     * An index Array may reside on any device. It is copied to the host, which blocks the calling
     * thread until a CUDA index Array is ready.
     *
     * @param[in] index Index expression.
     * @return The selected elements.
     * @throws std::out_of_range if @p index holds more axis items than this array has dimensions, an
     *         integer position is out of range, or a boolean Array's length differs from its axis.
     * @throws std::invalid_argument if @p index holds more than one @ref Ellipsis or more than one
     *         advanced item, a @ref Slice step is not positive, or an index Array is not integer or
     *         boolean, or is not 1-D (0-D for an integer).
     * @throws std::overflow_error if a resulting byte offset or stride cannot be represented.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if copying a CUDA index Array to the host or
     *         gathering from a CUDA array fails.
     */
    Array at(const Index& index) const;

    /**
     * @brief Overwrites the contents of this array with the given value.
     * @details
     * Constructs a temporary Array from @p value and delegates to @ref set(const Array&).
     * The value is broadcast and cast to match this array's shape and dtype.
     *
     * @param[in] value Scalar, nested vector, or nested `std::array` to write into this array.
     * @throws std::invalid_argument if a nested @p value has an inhomogeneous shape, or if @p value cannot
     *         be broadcast to this array's shape.
     * @throws std::runtime_error if this array is not @ref isWriteable(), or if this array is on a CUDA
     *         device that is not available.
     */
    void set(const ArrayLike& value);

    /**
     * @brief Overwrites the contents of this array with the elements of @p value.
     * @details
     * @p value is cast to this array's dtype, transferred to this array's device,
     * and broadcast to this array's shape before the data is copied.
     *
     * @param[in] value Source array. Must be broadcast-compatible with this array's shape.
     * @throws std::invalid_argument if @p value cannot be broadcast to this array's shape.
     * @throws std::runtime_error if this array is not @ref isWriteable().
     */
    void set(const Array& value);

    /**
     * @brief Overwrites the elements selected by a NumPy-style index expression.
     * @details
     * Selects elements as @ref at() does, then writes @p value into them in this array.
     * @p value is cast to this array's dtype, transferred to this array's device, and broadcast to the
     * shape of the selection. When an advanced item lists a position more than once, which of the
     * values lands there is unspecified.
     *
     * @param[in] index Index expression.
     * @param[in] value Values to write.
     * @throws std::out_of_range under the same conditions as @ref at().
     * @throws std::invalid_argument under the same conditions as @ref at(), or if @p value
     *         cannot be broadcast to the shape of the selection.
     * @throws std::overflow_error if a resulting byte offset or stride cannot be represented.
     * @throws std::runtime_error if this array is not @ref isWriteable().
     * @throws isaacsim::common::exceptions::CudaRuntimeError if a CUDA operation of the write fails.
     */
    void set(const Index& index, const Array& value);

    /**
     * @brief Overwrites the elements selected by a NumPy-style index expression with a scalar or nested container.
     * @details Constructs a temporary Array from @p value and delegates to @ref set(const Index&, const Array&).
     * @param[in] index Index expression.
     * @param[in] value Scalar, nested vector, or nested `std::array` to write.
     * @throws std::out_of_range under the same conditions as @ref set(const Index&, const Array&).
     * @throws std::invalid_argument under the same conditions as @ref set(const Index&, const Array&), or if
     *         a nested @p value has an inhomogeneous shape.
     * @throws std::overflow_error if a resulting byte offset or stride cannot be represented.
     * @throws std::runtime_error if this array is not @ref isWriteable().
     * @throws isaacsim::common::exceptions::CudaRuntimeError if a CUDA operation of the write fails.
     */
    void set(const Index& index, const ArrayLike& value);

    /**
     * @brief Returns the array contents as a C++ scalar or nested vector, with dtype conversion.
     * @details
     * The requested type `T` determines the output format:
     * - An arithmetic type returns a scalar; the array must contain exactly one element.
     * - A `std::vector` nested N levels deep, for N from 1 to 4, returns an N-D vector; the array
     *   must have `ndim() <= N`. A lower-rank array is read as if it had leading axes of length 1,
     *   so a 0-D array read as `std::vector<std::vector<V>>` returns `{{x}}`.
     * - A `std::array` nested N levels deep, for N from 1 to 4, returns an N-D array; the array must
     *   have `ndim() <= N`, and its shape, with the same leading axes of length 1, must equal the
     *   `std::array` lengths. A shape of (3) reads as `std::array<std::array<V, 3>, 1>` but not as
     *   `std::array<V, 2>`.
     *
     * Elements are cast from the array's dtype to `T` (or its element type).
     *
     * @tparam T Target type: an arithmetic scalar, or an arithmetic type nested in 1 to 4 levels of
     *           `std::vector` or of `std::array`. Any other type fails to compile.
     * @return Array contents as `T`.
     * @throws std::runtime_error if the array rank or element count is incompatible with `T`, or if `T` is
     *         a `std::array` whose lengths do not match the array shape.
     */
    template <typename T>
    T get() const;

    /**
     * @brief Returns the single element of this array as the requested arithmetic type.
     * @details
     * Requires the array to contain exactly one element regardless of shape. The element is cast
     * from the array's dtype to `T`.
     *
     * @tparam T Target arithmetic type.
     * @return The sole element cast to `T`.
     * @throws std::runtime_error if the array does not contain exactly one element.
     */
    template <typename T>
    T item() const;

    /**
     * @brief Returns a human-readable string representation of this array.
     * @return A string of the form `Array(data, shape=shape, dtype='dtype', device='device')`.
     */
    std::string toString() const;

private:
    friend class details::ArrayStorageFactory;

    std::shared_ptr<std::byte[]> _buildCpuBuffer(const ArrayLike& value);

    Array(std::shared_ptr<details::Storage> storage,
          size_t offset,
          Shape shape,
          std::vector<int64_t> strides,
          Dtype dtype,
          Device device,
          bool writeable);

    /**
     * @brief Returns a view of this array's storage under a different shape and stride layout.
     * @details Shares the buffer, dtype, and device, and inherits @ref isWriteable(). The offset
     *          defaults to this array's own.
     * @param[in] shape Shape of the view.
     * @param[in] strides Element strides of the view.
     * @param[in] offset Byte offset of element 0, or this array's offset when empty.
     * @return The view.
     */
    Array _viewWithLayout(Shape shape, std::vector<int64_t> strides, std::optional<size_t> offset = std::nullopt) const;

    size_t _storageSpanNbytes() const;
    void _requireWriteable(const std::string& callerName) const;

    // transpose() builds a permuted view over the operand's buffer and must carry the operand's
    // writeability across, which the public fromBuffer() entry point cannot express.
    friend ISAACSIM_COMMON_ARRAY_API Array transpose(const Array& a, const Axes& axes);

    std::string _formatItem() const;
    std::string _formatData() const;

    template <typename T>
    void _setItem(std::byte* data, const T& value);

    template <typename T>
    T _getItem(const std::byte* data) const;

protected:
    /**
     * @brief Shape of this array.
     */
    Shape m_shape;

    /**
     * @brief Element stride of each axis.
     */
    std::vector<int64_t> m_strides;

    /**
     * @brief Whether writes through this array are permitted.
     */
    bool m_writeable;

    /**
     * @brief Element data type of this array.
     */
    Dtype m_dtype;

    /**
     * @brief Compute device on which this array resides.
     */
    Device m_device;

    /**
     * @brief Byte offset of element 0 within the underlying buffer.
     */
    size_t m_offset;

    /**
     * @brief Reference-counted backing allocation shared by all views.
     */
    std::shared_ptr<details::Storage> m_storage;
};

} // namespace array
} // namespace common
} // namespace isaacsim

#include "isaacsim/common/array/Array.tpp"
#include "isaacsim/common/array/DLPack.hpp"
#include "isaacsim/common/array/Functions.hpp"
#include "isaacsim/common/array/Index.tpp"
