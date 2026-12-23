..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-common-array-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/common/array/Array.hpp``. Link ``isaacsim::common-array``. The header
transitively includes ``ArrayLike.hpp``, ``Axes.hpp``, ``Device.hpp``, ``DLPack.hpp``,
``Dtype.hpp``, ``Functions.hpp``, ``Half.hpp``, ``ManagedAccess.hpp``, and ``Shape.hpp``.

All examples on this page assume this namespace alias:

.. code-block:: cpp

    #include <isaacsim/common/array/Array.hpp>

    namespace array = isaacsim::common::array;

.. _isaacsim-common-array-api-cpp-array:

Array
=====

``array::Array`` is a multi-dimensional array backed by a reference-counted buffer on either the CPU
or a CUDA device.

Construction
------------

Construct an ``array::Array`` from a scalar, or from a ``std::vector`` or ``std::array`` nested up to
four levels deep.
Unless you supply an explicit ``array::Dtype``, the constructor infers the element type from the
value:

.. code-block:: cpp

    // Scalar --- produces a 0-D float32 array.
    array::Array scalar(3.14f);

    // 1-D --- produces a float32 array of shape (3,).
    array::Array vector(std::vector<float>{1.0f, 2.0f, 3.0f});

    // 2-D with explicit dtype --- produces an int32 array of shape (2, 3).
    array::Array matrix(std::vector<std::vector<int32_t>>{{1, 2, 3}, {4, 5, 6}},
                        array::Dtype::Int32());

    // 3-D --- produces a float32 array of shape (2, 1, 2). Every nesting level must be rectangular.
    array::Array volume(std::vector<std::vector<std::vector<float>>>{{{1.0f, 2.0f}}, {{3.0f, 4.0f}}});

    // std::array --- produces a float32 array of shape (2, 3). The shape comes from the array lengths.
    array::Array fixed(std::array<std::array<float, 3>, 2>{{{1.0f, 2.0f, 3.0f}, {4.0f, 5.0f, 6.0f}}});

    // On a CUDA device.
    array::Array cuda_array(std::vector<float>{1.0f, 2.0f, 3.0f}, std::nullopt, array::Device::Cuda());

Inspection
----------

.. code-block:: cpp

    array::Array sample(std::vector<float>{1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f});
    sample = sample.reshape(array::Shape({2, 3}));

    sample.shape();   // array::Shape({2, 3})
    sample.strides(); // std::vector<int64_t>{3, 1}, measured in elements
    sample.isContiguous(); // true
    sample.isWriteable(); // true
    sample.ndim();    // 2
    sample.size();            // 6
    sample.nbytes();  // 24
    sample.dtype();   // array::Dtype::Float32()
    sample.device();  // array::Device::Cpu()

Use ``data()`` to get a raw pointer to element 0. Use ``buffer()`` to get the underlying shared
allocation. For sliced views, this allocation can start before element 0:

.. code-block:: cpp

    const float* ptr = static_cast<const float*>(sample.data());

Views and reshaping
-------------------

``reshape()`` and ``at()`` return views over the same buffer when the requested layout permits it,
as do copy-construction and copy-assignment. ``copy()`` produces an independent, compacted deep
copy. ``contiguous()`` does that compaction only when necessary:

.. code-block:: cpp

    array::Array flat(std::vector<float>{1.0f, 2.0f, 3.0f, 4.0f});

    // Infer the second dimension with -1.
    array::Array grid = flat.reshape(array::Shape({2, -1}));  // shape (2, 2)

    // Slice along axis 0 --- returns a (2,) view.
    array::Array firstRow = grid.at(0);

    // Negative indices count from the end.
    array::Array last_row = grid.at(-1);

    // Shallow copy --- shares the buffer, shape, dtype and offset of the source.
    array::Array alias = grid;

    // Deep copy --- independent, compacted buffer (offset reset to 0).
    array::Array compact = grid.copy();

    // No-op for a contiguous layout; otherwise returns a compacted array.
    array::Array dense = grid.contiguous();

    // Deep copy --- preserves full buffer layout including any pre-element offset.
    array::Array independent = grid.clone();

Device and dtype conversion
---------------------------

``toDevice()`` and ``toDtype()`` return the same array if no conversion is necessary (optionally
forcing a copy with the second argument), or a new array otherwise:

.. code-block:: cpp

    array::Array cpu_array(std::vector<float>{1.0f, 2.0f});

    // Transfer to GPU --- allocates a new CUDA buffer.
    array::Array gpu_array = cpu_array.toDevice(array::Device::Cuda());

    // Cast to double --- allocates a new buffer.
    array::Array f64 = cpu_array.toDtype(array::Dtype::Float64());

    // Always return an independent copy, even when no conversion is needed.
    array::Array copy = cpu_array.toDevice(array::Device::Cpu(), /*copy=*/true);

Broadcasting
------------

``broadcastTo()`` follows NumPy broadcasting rules and returns a zero-copy view with zero strides
along broadcast axes. A view that replicates elements is read-only, because every position along a
replicated axis resolves to the same buffer location. On such an array, ``set()`` and the mutable
``data()`` overload throw ``std::runtime_error``. Views derived from it with ``at()``,
``reshape()``, or ``transpose()`` inherit the restriction. Pass ``true`` as the second argument to
materialize an independent, writeable contiguous copy:

.. note::

   ``contiguous()`` does not remove the restriction. It checks only the layout. It returns an
   already contiguous derived view, such as ``row.broadcastTo(shape).at(0)``, unchanged. The view
   stays read-only. Use ``copy()``, or ``broadcastTo()`` with ``copy = true``, when a writeable
   buffer is necessary.

.. code-block:: cpp

    array::Array row(std::vector<float>{1.0f, 2.0f, 3.0f});   // shape (3,)
    array::Array tiled = row.broadcastTo(array::Shape({4, 3})); // shape (4, 3)

Reading and writing elements
----------------------------

Use ``get<T>()`` to extract the array contents as a C++ scalar, nested vector, or nested
``std::array``. The template argument selects the output rank, and a ``std::array`` must also match
the array shape:

.. code-block:: cpp

    array::Array square(std::vector<std::vector<float>>{{1.0f, 2.0f}, {3.0f, 4.0f}});

    // 2-D output.
    auto nested = square.get<std::vector<std::vector<float>>>();
    auto nestedFixed = square.get<std::array<std::array<float, 2>, 2>>();

    // Scalar --- array must contain exactly one element.
    array::Array single(42.0f);
    float value = single.get<float>();

    // item() also accepts a single element in an array of any shape.
    float element = single.item<float>();

Use ``set()`` to overwrite the array contents. The method broadcasts and casts the argument to match
the array shape and dtype:

.. code-block:: cpp

    array::Array target(std::vector<float>{1.0f, 2.0f, 3.0f});

    // From a scalar or vector.
    target.set(std::vector<float>{4.0f, 5.0f, 6.0f});

    // From another array --- broadcast and cast automatically.
    array::Array seven(7.0f);
    target.set(seven);

Indexing and slicing
--------------------

``at(index)`` reads and ``set(index, value)`` writes the elements selected by a NumPy-style index
expression. Each item applies to one axis, in order, and axes without an item are selected whole.
An index is a single item, a braced list of items, or a ``std::vector<array::IndexItem>`` built at
run time: ``a.at(1)`` is NumPy's ``a[1]``, ``a.at({1, 2})`` is ``a[1, 2]``, and ``a.at({})`` is
``a[()]``, the whole array.

.. list-table::
   :header-rows: 1
   :widths: 40 20 40

   * - Item
     - NumPy
     - Effect
   * - ``int64_t``
     - ``i``
     - Selects one position and removes the axis. Negative positions count from the end.
   * - ``array::slice(start, stop, step)``
     - ``start:stop:step``
     - Selects a range and keeps the axis. Bounds clamp to the axis. The step must be positive.
   * - ``array::Ellipsis{}``
     - ``...``
     - Expands to whole axes. At most one per expression.
   * - ``std::vector<int64_t>``, or a 1-D integer ``array::Array``
     - ``[i, j]``
     - Selects the listed positions along the axis.
   * - 1-D boolean ``array::Array``
     - ``mask``
     - Selects the positions where the mask is ``true``. Its length must match the axis.

An expression may hold at most one advanced item: an integer list, or an integer or boolean
``array::Array``. Integers and slices alone return a view that shares the buffer. An advanced item
returns a new array that holds a copy. As in NumPy, the advanced axis moves to the front when a
slice or an ellipsis separates it from an integer item:

.. code-block:: cpp

    array::Array poses = array::zeros(array::Shape({4, 10, 7}), array::Dtype::Float32());  // (N, links, 7)

    // View of the first three components of every link --- shape (4, 10, 3).
    array::Array positions = poses.at({array::slice(), array::slice(), array::slice(0, 3)});

    // Copy of two links --- shape (4, 2, 7).
    std::vector<int64_t> links{2, 5};
    array::Array selected = poses.at({array::slice(), links});

    // Last component of every link --- shape (4, 10).
    array::Array last = poses.at({array::Ellipsis{}, -1});

``set(index, value)`` casts ``value`` to the array's dtype, transfers it to the array's device, and
broadcasts it to the shape of the selection. It writes in place, also through strided views:

.. code-block:: cpp

    // Write one quaternion into links 2 and 5 of every pose.
    poses.set({array::slice(), links, array::slice(3, std::nullopt)},
              std::vector<float>{0.0f, 0.0f, 0.0f, 1.0f});

    // Zero the poses selected by a mask.
    array::Array mask(std::vector<bool>{true, false, true, false});
    poses.set(mask, 0.0f);

.. note::

   Writing into the array returned by ``at()`` with an advanced item does not change the source,
   because that array is a copy. Use ``set(index, value)`` on the source instead. Assigning to the
   result, as in ``array.at(0) = value``, does not compile; call ``array.set(0, value)`` instead.

String representation
---------------------

``toString()`` returns a human-readable summary:

.. code-block:: cpp

    array::Array pair(std::vector<float>{1.0f, 2.0f});
    pair.toString();
    // Array([1, 2], shape=(2,), dtype='float32', device='cpu')

.. _isaacsim-common-array-api-cpp-dtype:

Dtype
=====

``array::Dtype`` identifies the scalar element type of an array. Supported element types are
``bool``, the fixed-width integer types from ``<cstdint>``, ``array::Half``, ``float``, and ``double``.

``array::Half`` is IEEE half precision (``float16``), held as its 16-bit pattern. Half arrays support
storage, copies, device transfers, DLPack, element access, and casts to and from every other type,
but not arithmetic: an operation that would compute in ``float16`` raises ``std::invalid_argument``.
Cast to ``float32`` first. Comparisons, logical operations, and value tests such as ``isNan()``
accept ``float16`` operands. Conversions to ``float16`` round to nearest, ties to even; conversions
from ``float16`` are exact for floating types and truncate toward zero for in-range integers.

Construction
------------

Construct an ``array::Dtype`` from a ``Kind`` enumerator, a string name, or a named factory:

.. code-block:: cpp

    array::Dtype byFactory = array::Dtype::Float32();
    array::Dtype byKind = array::Dtype(array::Dtype::Kind::eFloat32);
    array::Dtype byName = array::Dtype("float32");       // equivalent to both above
    array::Dtype parsed = array::Dtype::fromString("float32");

    // Compile-time mapping from a C++ type.
    array::Dtype mapped = array::Dtype::fromType<float>();  // array::Dtype::Float32()

Named factories
---------------

.. list-table::
   :header-rows: 1
   :widths: 25 20 15

   * - Factory
     - Kind
     - Size (bytes)
   * - ``Dtype::Bool()``
     - ``eBool``
     - 1
   * - ``Dtype::Int8()``
     - ``eInt8``
     - 1
   * - ``Dtype::Int16()``
     - ``eInt16``
     - 2
   * - ``Dtype::Int32()``
     - ``eInt32``
     - 4
   * - ``Dtype::Int64()``
     - ``eInt64``
     - 8
   * - ``Dtype::UInt8()``
     - ``eUInt8``
     - 1
   * - ``Dtype::UInt16()``
     - ``eUInt16``
     - 2
   * - ``Dtype::UInt32()``
     - ``eUInt32``
     - 4
   * - ``Dtype::UInt64()``
     - ``eUInt64``
     - 8
   * - ``Dtype::Float16()``
     - ``eFloat16``
     - 2
   * - ``Dtype::Float32()``
     - ``eFloat32``
     - 4
   * - ``Dtype::Float64()``
     - ``eFloat64``
     - 8

Queries
-------

.. code-block:: cpp

    array::Dtype t = array::Dtype::Float32();

    t.kind();        // array::Dtype::Kind::eFloat32
    t.size();        // 4
    t.isFloating();  // true
    t.isIntegral();  // false
    t.isSigned();    // true
    t.isUnsigned();  // false
    t.toString();    // "float32"

    array::Dtype::Float32() == array::Dtype::Float32();  // true
    array::Dtype::Float32() != array::Dtype::Int32();    // true

.. _isaacsim-common-array-api-cpp-shape:

Shape
=====

``array::Shape`` holds an ordered sequence of dimension sizes as signed 64-bit integers. An empty
``Shape`` is zero-dimensional (scalar).

Construction
------------

.. code-block:: cpp

    array::Shape s1({3, 4, 5});                           // 3-D shape from initializer list
    array::Shape s2(std::vector<int32_t>{3, 4, 5});       // from a SupportedShapeSpecification vector
    array::Shape s3(12);                                   // 1-D shape with dimension 12

Queries
-------

.. code-block:: cpp

    array::Shape s({3, 4, 5});

    s.ndim();        // 3
    s.size(); // 60
    s.shape();   // std::vector<int64_t>{3, 4, 5}
    s[0];            // 3
    s[-1];           // 5  (negative indices count from the end)
    s.toString();    // "(3, 4, 5)"

Broadcasting and reshape
------------------------

``canBroadcastTo()`` checks NumPy broadcasting compatibility. ``resolve()`` expands a -1 placeholder
in a target shape to the correct dimension size:

.. code-block:: cpp

    array::Shape src({1, 4});
    src.canBroadcastTo(array::Shape({3, 4}));  // true
    src.canBroadcastTo(array::Shape({3, 5}));  // false

    array::Shape base({2, 6});
    base.resolve(array::Shape({3, -1}));  // array::Shape({3, 4})

.. _isaacsim-common-array-api-cpp-device:

Device
======

``array::Device`` identifies a compute device: the CPU (ordinal -1) or a CUDA GPU (non-negative
ordinal).

Construction
------------

.. code-block:: cpp

    array::Device cpu     = array::Device::Cpu();
    array::Device gpu0    = array::Device::Cuda();      // ordinal 0
    array::Device gpu1    = array::Device::Cuda(1);     // ordinal 1
    array::Device from_str = array::Device::fromString("cuda:0");

    // From a SupportedDeviceSpecification.
    array::Device d1 = array::Device(int32_t(0));       // CUDA device 0
    array::Device d2 = array::Device(std::string("cpu"));

Queries
-------

.. code-block:: cpp

    array::Device device = array::Device::Cuda(1);

    device.ordinal();      // 1
    device.isCpu();        // false
    device.isCuda();       // true
    device.isAvailable();  // true if CUDA device 1 is present
    device.toString();     // "cuda:1"

    array::Device::Cpu() == array::Device::Cpu();   // true
    array::Device::Cpu() != array::Device::Cuda();  // true

.. _isaacsim-common-array-api-cpp-device-guard:

DeviceGuard
===========

``array::DeviceGuard`` is an RAII guard that sets the active CUDA device on construction and
restores the previous device on destruction. It has no effect for the CPU.

``DeviceGuard`` is non-copyable and non-movable.

.. code-block:: cpp

    {
        array::DeviceGuard guard(array::Device::Cuda(1));
        // CUDA calls here run on device 1.
    }
    // Previous device is restored.

    // Construct directly from an ordinal.
    {
        array::DeviceGuard guard(1);
        // ...
    }


.. _isaacsim-common-array-api-cpp-functions:

Functions
=========

Free functions in ``isaacsim/common/array/Functions.hpp`` create ``array::Array`` instances,
rearrange their elements, and apply element-wise arithmetic and logical operations. These functions
follow NumPy broadcasting and type-promotion rules. Some functions have an operator alias. Some
functions have overloads that accept a scalar, or a ``std::vector`` or ``std::array`` nested up to
four levels deep, as an operand in place of an ``Array``.

A vector or ``std::array`` operand keeps the dtype of its elements. A scalar operand is weak, as a
Python number is in NumPy 2: it takes the other operand's dtype when both are integers or both are
floating point, and an integer scalar takes a floating-point operand's dtype. ``a + 0.1`` therefore stays ``float32``
for a ``float32`` array, and ``a == 0.1`` is true for an element that holds ``0.1f``. Against a
``bool`` operand an integer scalar is ``int64``, and against a ``bool`` or integer operand a
floating-point scalar is ``float64``.

.. code-block:: cpp

    array::Array bytes(std::vector<uint8_t>{1, 200});
    bytes + 1;    // uint8 --- {2, 201}
    bytes * 0.5;  // float64 --- {0.5, 100.0}
    bytes + 300;  // throws std::overflow_error: 300 is out of range for uint8
    bytes < 300;  // bool --- {true, true}: comparisons stay exact

An integer scalar outside the range of an integer operand's dtype raises ``std::overflow_error`` in
arithmetic, as NumPy raises ``OverflowError``, while comparisons still compare it by value and
``divide()`` computes it in ``float64``. Against a ``float16`` operand a scalar is ``float32`` in
arithmetic, since ``float16`` arrays support no arithmetic, and stays ``float16`` in comparisons. To
keep a scalar's own dtype, pass it as a 0-D ``Array``, as NumPy treats ``np.float64(0.1)``.

Creation
--------

``empty()``, ``zeros()``, and ``ones()`` allocate a new array of a given shape. ``empty()`` leaves
the elements unspecified. Use it for buffers that you will overwrite completely. The other two
functions fill every element:

.. code-block:: cpp

    array::Array uninitialized = array::empty({2, 3});                          // uninitialized, float64, CPU
    array::Array integers = array::zeros({2, 3}, array::Dtype::Int32());   // all 0
    array::Array gpuOnes = array::ones(
        {4}, array::Dtype::Float32(), array::Device::Cuda());  // all 1.0f, on the GPU

    array::zeros({4}, array::Dtype::Bool());  // all false
    array::ones({4}, array::Dtype::Bool());   // all true

    array::empty(array::Shape());  // 0-D: one element, as in np.empty(())

.. note::

   The dtype defaults to ``float64``, as in NumPy. Isaac Sim usually uses single precision. To use
   single precision, pass ``array::Dtype::Float32()``. The default uses twice as much memory and
   makes a conversion necessary at a single-precision boundary.

Element-wise operations and reductions
--------------------------------------

The reductions --- ``all()``, ``any()``, ``sum()``, ``prod()``, ``amin()``, ``amax()``, ``mean()``,
and ``norm()`` --- reduce the full array to a 0-D ``array::Array`` by default. This applies to all
ranks. Pass a list of axes to reduce only those axes, as NumPy's ``axis`` argument does, and pass
``true`` after it to keep each reduced axis with length 1, as ``keepdims`` does. The axis argument is
an ``array::Axes``, which converts from a single axis (``1`` or ``{1}``) or a braced list
(``{0, 2}``) of any integral type, as well as from a ``std::vector`` of any integral type built at
run time. ``std::nullopt`` (or ``{}``) selects every axis, and an empty vector selects none. The
result stays on the operand device, including a CUDA device. Read a 0-D result with
``item<T>()``. ``all()`` and ``any()`` always produce ``bool``. They count a non-zero element as true, so ``NaN`` is true. ``sum()`` and
``prod()`` accumulate in a wider dtype so narrow integers do not overflow. The ``bool`` and signed
integer dtypes widen to ``int64``. The unsigned integers widen to ``uint64``. The ``float32`` and
``float64`` dtypes keep their own dtype. ``amin()`` and ``amax()`` keep the operand's dtype.
``mean()`` and ``norm()`` compute in floating point: ``float32`` and ``float64`` keep their dtype, and
other dtypes produce ``float64``. ``norm()`` is the Euclidean norm, the square root of the sum of
squares, after ``numpy.linalg.norm``.

An empty reduction yields the operation's identity: ``true`` for ``all()``, ``false`` for ``any()``,
``0`` for ``sum()`` and ``norm()``, and ``1`` for ``prod()``. ``mean()`` yields ``NaN``. ``amin()``
and ``amax()`` have no identity and throw ``std::invalid_argument``.

.. note::

   ``amin()`` and ``amax()`` are named after NumPy's ``numpy.amin``/``numpy.amax`` aliases rather
   than ``min``/``max`` because ``<windows.h>`` defines ``min`` and ``max`` as function-like macros.
   The preprocessor runs before name lookup, so the namespace does not protect the call. Without
   ``NOMINMAX``, an include of ``<windows.h>`` causes ``array::min(a)`` to expand the macro and fail
   to compile.

.. code-block:: cpp

    array::Array a(std::vector<float>{1.0f, 2.0f, 3.0f});
    array::Array b(std::vector<float>{10.0f, 20.0f, 30.0f});
    array::Array c(std::vector<float>{1.0f, 0.0f, 3.0f});

    array::add(a, b);        // same as a + b
    array::add(a, 1.0f);     // same as a + b (scalar/vector overload)
    array::subtract(a, b);   // same as a - b
    array::multiply(a, b);   // same as a * b
    array::divide(a, b);     // same as a / b, always float32/float64

    array::negative(a);      // same as -a
    array::absolute(a);      // element-wise |x|

    array::less(a, b);          // same as a < b, always bool
    array::lessEqual(a, b);     // same as a <= b
    array::greater(a, b);       // same as a > b
    array::greaterEqual(a, b);  // same as a >= b
    array::equal(a, b);         // same as a == b
    array::notEqual(a, b);      // same as a != b

    array::logicalNot(a);    // same as !a, always bool
    array::logicalAnd(a, c);  // same as a && c
    array::logicalOr(a, c);   // same as a || c
    array::logicalXor(a, c);  // no operator form

    array::isFinite(a);    // numpy.isfinite, always bool
    array::isNan(a);       // numpy.isnan
    array::isInfinite(a);  // numpy.isinf

    array::all(c).item<bool>();   // false --- element 1 is zero
    array::any(c).item<bool>();   // true
    array::sum(c).item<float>();  // 4.0f
    array::prod(c).item<float>(); // 0.0f
    array::amin(c).item<float>(); // 0.0f
    array::amax(c).item<float>(); // 3.0f
    array::mean(c).item<float>(); // 1.333...f

    array::Array points(std::vector<std::vector<float>>{{3.0f, 4.0f}, {6.0f, 8.0f}});
    array::sum(points, 0);                 // {9.0f, 12.0f}, one sum per column
    array::norm(points, -1);               // {5.0f, 10.0f}, one length per row
    points / array::norm(points, -1, true);  // unit rows: keepdims gives the norms shape {2, 1}
    array::all(points > 0.0f, 1);          // {true, true}, one test per row

The comparisons, the logical operations, and the value tests return a ``bool`` array. Combine them
with ``all()`` and ``any()`` to validate input without copying it to the host:

.. code-block:: cpp

    if (!array::all(array::isFinite(values) && values >= 0.0f).item<bool>())
    {
        throw std::invalid_argument("Values must be finite and non-negative");
    }

The comparisons broadcast and promote their operands like the arithmetic operations, with two
exceptions that keep the result exact. A signed integer and a ``uint64`` operand are compared by
value, although they promote to ``float64``. Operands that promote to ``float16`` are compared in
``float32``. Every comparison with ``NaN`` is false, except ``notEqual()``. The logical operations
treat a non-zero element as true, so ``NaN`` is true. The comparisons, the logical operations
including ``logicalNot()``, and the value tests accept ``float16`` operands.

.. note::

   ``a == b`` returns an element-wise ``bool`` array, as in NumPy, not a single ``bool``. Use
   ``array::all(a == b).item<bool>()`` to test whether two arrays are equal. The overloaded ``&&``
   and ``||`` evaluate both operands; they do not short-circuit like the built-in operators.

In-place operators
------------------

``+=``, ``-=``, ``*=``, and ``/=`` compute the result like ``+``, ``-``, ``*``, and ``/``, then
write it into the buffer the array already refers to, as NumPy's in-place operators do. Every array
that shares the buffer sees the change, including a copy-constructed handle or a view from ``at()``.
Write ``a = a + b`` instead to bind ``a`` to a new buffer.

.. code-block:: cpp

    array::Array table(std::vector<std::vector<float>>{{1.0f, 2.0f}, {3.0f, 4.0f}});
    array::Array tableRow = table.at(1);  // a view of row 1
    tableRow *= 10.0f;                     // table is now {{1, 2}, {30, 40}}
    table += array::transpose(table);  // the operand may overlap: {{2, 32}, {32, 80}}

The result must keep the array's shape and fit its dtype, as in NumPy:

- The operand broadcasts to the array but may not enlarge it. A ``{3}`` array cannot take a
  ``{2, 1}`` operand.
- The result's dtype is cast to the array's dtype under NumPy's ``same_kind`` rule. A cast may
  narrow within a kind, or move up the order ``bool``, unsigned integer, signed integer, floating
  point, but never down it. An ``int32`` array accepts an ``int64`` operand but not ``0.5``, and
  only a floating-point array can be divided in place.

Both failures throw ``std::invalid_argument`` and leave the array unchanged. A read-only array, such
as a ``broadcastTo()`` view, throws ``std::runtime_error``. As with assignment, only a named array
can be updated: ``a.at(0) += b`` does not compile. Bind the view to a name first, or call ``set()``.

When the result keeps the array's dtype, the in-place operators write it straight into the array's
buffer, also through a strided view such as a column, without a temporary array.

A broadcast operand that needs no dtype cast is read in place through zero strides by the binary
element-wise functions, so ``points + offset`` with a ``{3}`` offset and ``{N, 3}`` points of the same
dtype does not first copy the offset to ``N`` rows.

Rearranging elements
--------------------

``transpose()`` returns a zero-copy view with permuted shape and strides. ``take()`` gathers
elements along a single axis. If you omit ``axes``, ``transpose()`` reverses the axes. With an
explicit permutation, axis ``i`` of the result is axis ``axes[i]`` of the operand. ``take()``
selects the listed positions along ``axis``. It resizes that axis to the number of indices. If you
omit ``axis``, it gathers from the flattened operand. Negative axes count from the last dimension
and negative indices from the end of the axis:

.. code-block:: cpp

    array::Array grid23(std::vector<std::vector<float>>{{1.0f, 2.0f, 3.0f}, {4.0f, 5.0f, 6.0f}});

    array::transpose(grid23);  // shape (3, 2) --- {{1, 4}, {2, 5}, {3, 6}}

    // Same, with axes given explicitly.
    array::transpose(grid23, {-1, -2});

    array::take(grid23, {2, 1}, 1);  // shape (2, 2) --- {{3, 2}, {6, 5}}
    array::take(grid23, {0, -1});    // shape (2,)   --- {1, 6}, from the flattened operand

The two operations are different. Only ``take()`` changes the component order *within* an axis. For
an ``(N, 4)`` quaternion array, ``take()`` along the last axis changes ``w, x, y, z`` to
``x, y, z, w``. In contrast, ``transpose()`` gives a ``(4, N)`` array with the component order
unchanged:

.. code-block:: cpp

    array::Array xyzw = array::take(wxyz, {1, 2, 3, 0}, 1);
    array::Array back = array::take(xyzw, {3, 0, 1, 2}, 1);

An out-of-range axis throws ``std::invalid_argument`` and an out-of-range index throws
``std::out_of_range``, mirroring NumPy's split between ``AxisError`` (a ``ValueError``) and
``IndexError``.

.. note::

   ``transpose()`` returns a zero-copy view that shares the operand buffer. Writes through either
   array are visible through the other. Call ``copy()`` on the result for an independent, compacted
   array. ``take()`` gathers into a newly allocated array because a strided view cannot represent an
   arbitrary index list.

Joining and splitting
---------------------

``concatenate()`` joins arrays along an existing axis, and ``stack()`` joins same-shaped arrays along
a new one. Both promote the operands to a common dtype, as NumPy does, and return a new array.
``split()`` is the inverse of ``concatenate()``: give it a number of equal sections or a list of
positions, and it returns views of the operand, so writes through a part change the operand:

.. code-block:: cpp

    array::Array first(std::vector<float>{1.0f, 2.0f, 3.0f});
    array::Array second(std::vector<float>{4.0f, 5.0f, 6.0f});

    array::concatenate({first, second});      // shape (6,)   --- {1, 2, 3, 4, 5, 6}
    array::stack({first, second});            // shape (2, 3) --- {{1, 2, 3}, {4, 5, 6}}
    array::stack({first, second}, -1);        // shape (3, 2) --- {{1, 4}, {2, 5}, {3, 6}}

    array::Array m = array::stack({first, second});
    array::concatenate({m, m}, 1);   // shape (2, 6)
    array::concatenate({m, first}, std::nullopt);  // shape (9,), from the flattened operands

    array::split(m, 3, 1);           // three (2, 1) views: the columns of m
    array::split(first, {1});            // two views: {1} and {2, 3}

A braced list passed to ``split()`` is a list of positions even when it has one entry:
``split(a, {1})`` splits at position 1, like ``numpy.split(a, [1])``, while ``split(a, 1)`` asks for
one section.


.. _isaacsim-common-array-api-cpp-managed-access:

Managed access
==============

Free functions in ``isaacsim/common/array/ManagedAccess.hpp`` give retained, stream-aware access to
the allocation of an ``array::Array``. ``array::Array`` manages allocation, layout, and computation.
``data()`` returns a bare pointer. This pointer does not keep the allocation alive or control the
order of CUDA work.

When a buffer crosses a lifetime or stream boundary, use the ``acquireRead()``/``acquireWrite()``
scopes. Examples include an asynchronous CUDA consumer, a DLPack export, or a provider that fills
a staging buffer. For synchronous work, use the plain accessors.

``acquireRead()`` and ``acquireWrite()`` return move-only scopes. While a scope is held, the
allocation cannot be freed, even if you destroy every ``array::Array`` that refers to it. When you
release the scope, it records the CUDA completion event and lets retirement continue. Readers can
overlap. A writer is exclusive.

Serialization spans every view of one allocation. A scope on ``a.at(0)`` blocks a conflicting scope
on ``a``. Scopes serialize against the *allocation*, not against the ``array::Array`` that you call
them on. Several arrays can refer to one allocation:

.. figure:: /libraries/isaacsim-common/isaacsim-common-array/images/array_views_and_access.svg
   :alt: Three Array views, a, a.at(0) and transpose(a), share one internal allocation. acquireRead returns an
         ArrayReadAccess and acquireWrite or tryAcquireWrite returns an ArrayWriteAccess; the two are mutually
         exclusive.
   :align: center
   :width: 100%

   Every view shares one allocation, and access scopes serialize on that allocation.

Each scope runs the same three-stage protocol. During release, it records the CUDA event that later
consumers wait for. This makes the asynchronous transfer safe:

.. list-table::
   :header-rows: 1
   :widths: 15 42 43

   * - Stage
     - ``ArrayReadAccess``
     - ``ArrayWriteAccess``
   * - Acquire
     - Waits for an active writer to finish, then orders the stream after the last recorded write.
     - Waits for every reader *and* writer to finish, then orders the stream after the last write
       and every completed read.
   * - Hold
     - ``data()`` is valid and the allocation cannot be freed, whatever happens to the Arrays.
     - Same, plus no other scope over the allocation can open.
   * - Release
     - Records consumer completion, so retirement is deferred behind the queued reads.
     - Publishes a new producer-readiness event that later readers on other streams wait on.

.. code-block:: cpp

    array::Array image = array::zeros({1080, 1920, 3}, array::Dtype::UInt8(), array::Device::Cuda());

    {
        // Orders `stream` after the last recorded write before returning.
        array::ArrayReadAccess access = array::acquireRead(image, stream);
        launchConsumer(access.data(), access.nbytes(), stream);
        // Release records consumer completion on `stream`; the allocation outlives `image`
        // if it has to.
    }

    {
        array::ArrayWriteAccess access = array::acquireWrite(image, stream);
        launchProducer(access.data(), stream);
    }

The stream argument is a native ``cudaStream_t`` reinterpreted as ``std::uintptr_t``. Value 0
selects the CUDA legacy default stream, and is the only accepted value for a CPU array. A stream
belonging to a different device than the array throws ``std::invalid_argument``.

For a blocking external API that accepts only a pointer, call ``access.synchronize()`` before you
give it the buffer. Acquisition orders CUDA work on the selected stream, but it does not wait on the
host for that work. Synchronization completes those dependencies and keeps the access. This applies
to reads and writes. It also applies to a destination whose earlier initialization could otherwise
overwrite the result of the external API. The external call must finish its use of the buffer
before the access is released. Repeated ``synchronize()`` calls keep the scope. For CPU accesses and
for default-constructed, moved-from, or released scopes, the call does nothing. A zero-element array
can still hold a live scope. CUDA synchronization failures raise
``isaacsim::common::exceptions::CudaRuntimeError``.

Non-blocking acquisition and external writes
--------------------------------------------

``tryAcquireWrite()`` is ``acquireWrite()`` without the wait. It returns ``std::nullopt`` when
another scope over the allocation is still open. If the caller can publish a new allocation, use
this method to prevent a blocking wait. For example, use it for a reusable staging buffer when an
exported DLPack tensor still holds its previous contents:

.. code-block:: cpp

    array::ArrayWriteAccess acquireStagingWrite(array::Array& staging)
    {
        if (std::optional<array::ArrayWriteAccess> access = array::tryAcquireWrite(staging))
        {
            return std::move(*access);
        }
        // A consumer still holds the previous buffer; hand it over and stage into a new one.
        staging = array::zeros(staging.shape(), staging.dtype(), staging.device());
        return array::acquireWrite(staging);
    }

``recordCudaWrite()`` republishes producer readiness for a CUDA write this library did not admit. It
does not admit or serialize the write, so you should use ``acquireWrite()`` where possible. Call
``recordCudaWrite()`` only after you externally synchronize every alias and submit the final write
through a raw ``data()`` pointer. It throws if the array is not CUDA-resident or if a scope is
currently open.

.. note::

   If the calling thread blocks the requested scope, acquisition throws ``std::runtime_error``. This
   prevents a deadlock. For example, a thread cannot acquire write access while it holds read access
   to the same allocation. The library reports the conflict instead of an indefinite wait.
   Contention between *different* threads still waits normally.

.. _isaacsim-common-array-api-cpp-dlpack-conversion:

DLPack conversion
=================

Conversion preserves non-negative element strides. A null DLPack strides pointer specifies a
C-contiguous layout. The conversion supports the Array scalar dtypes on CPU and CUDA devices. Every
export addresses element 0 through ``data`` and leaves ``byte_offset`` at 0, so consumers that
ignore ``byte_offset`` still read the correct elements from an offset view. Imports use the
producer's ``byte_offset``.

Borrowed conversion
-------------------

``fromDLPackBorrowed()`` and ``toDLPackBorrowed()`` create zero-copy views that carry no ownership:

.. code-block:: cpp

    array::Array values(std::vector<float>{1.0f, 2.0f, 3.0f});

    // The DLTensor borrows data and shape metadata from values.
    DLTensor tensor = array::toDLPackBorrowed(values);

    // The Array borrows the DLTensor's data allocation and copies its metadata.
    array::Array view = array::fromDLPackBorrowed(tensor);

The source allocation must outlive a view imported with ``fromDLPackBorrowed()``. An Array exported
with ``toDLPackBorrowed()`` must remain alive and must not be moved from or assigned while the
``DLTensor`` is in use. These conversions do not synchronize CUDA streams.

Owning conversion
-----------------

When the buffer crosses a lifetime boundary, use the owning entry points. They keep the allocation
for as long as the peer holds it and do the CUDA stream handshake. Each name identifies its DLPack
ABI. Import and export names have matching suffixes:

.. list-table::
   :header-rows: 1
   :widths: 25 30 30

   * - Ownership
     - Import
     - Export
   * - Borrowed (``DLTensor``)
     - ``fromDLPackBorrowed()``
     - ``toDLPackBorrowed()``
   * - Owned, unversioned (``DLManagedTensor``)
     - ``fromDLPackManaged()``
     - ``toDLPackManaged()``
   * - Owned, versioned (``DLManagedTensorVersioned``)
     - ``fromDLPackVersioned()``
     - ``toDLPackVersioned()``

.. code-block:: cpp

    // Export: the caller owns the result and must eventually call its deleter. Scoped read
    // access is retained until then, and consumerStream is ordered after the last write.
    DLManagedTensorVersioned* exported = array::toDLPackVersioned(values, consumerStream);
    exported->deleter(exported);

    // Import a tensor that another library produced: ownership of the managed tensor transfers
    // to the Array, whose storage calls the tensor's deleter once every derived view and GPU
    // access has finished.
    array::Array owned = array::fromDLPackVersioned(produced, producerStream);

``toDLPackVersioned()`` advertises ``DLPACK_FLAG_BITMASK_READ_ONLY`` and ``fromDLPackVersioned()``
propagates that flag to the imported Array. ``toDLPackManaged()`` produces the unversioned
``DLManagedTensor``. This type has no field for read-only status. Treat its published view as
read-only by convention. ``fromDLPackManaged()`` imports a writeable Array.
