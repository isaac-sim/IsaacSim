# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Index arrays with slices, ellipses, integer lists or boolean masks. Use `Array::asReadOnly()` for a
  read-only view and `Array::set()` to update selected elements.
- Use nested `std::array` and `std::vector` inputs up to four dimensions. Join or divide arrays with
  `concatenate()`, `stack()` and `split()`.
- Compare arrays, combine masks, test for nonfinite values, update arrays in place and reduce over
  selected axes. `mean()`, `norm()`, `sqrt()` and `power()` return floating-point results. Arithmetic and
  reductions that would compute in float16 require a cast to float32.
- Exchange float16 arrays with DLPack, NumPy and Warp. `fromDLPackVersionedDeferred()` supports
  tensors whose producers signal readiness later. `fromDLPackDtype()` and `toString(DLDataType)` map and
  describe DLPack element types.

### Changed

- Rebuild C++ dependents for the new `transpose()` signature. It takes `Axes`. Replace assignments
  to temporary views such as `a.at(0) = b` with `a.set(0, b)`.
- Scalar arithmetic follows NumPy 2 promotion rules. For example, `float32Array + 0.1` stays float32.
  Pass a zero-dimensional array to retain a scalar's type. An integer scalar outside an integer operand's
  range raises `std::overflow_error` in arithmetic other than `divide()`.
- A brace-enclosed `Shape` may mix integral types. `bool` entries and a named `std::initializer_list<T>`
  variable are no longer accepted; pass a `std::vector` instead.
- `details::SupportedInputSpecification` is now `ArrayLike`, declared in `isaacsim/common/array/ArrayLike.hpp`.
- `Array::get()` with a `T` it cannot return fails to compile instead of throwing.
- CUDA copies, `contiguous()`, `set()` and `take()` can run asynchronously.
- Default builds include native CUDA kernels for Turing through Blackwell instead of the build machine's GPU.
  Older GPUs require setting `CMAKE_CUDA_ARCHITECTURES` or `CUDAARCHS` when building.

### Fixed

- `Array::set()` handles overlapping views of the same external allocation.
- C++ device parsing rejects malformed CUDA ordinals and out-of-range integers. Negative integer
  ordinals map to the CPU in C++. Python still accepts only `-1` for the CPU.
- Releasing arrays imported from Python on a native thread during interpreter shutdown no longer
  crashes the process. After the binding's exit handler runs, these releases can retain Python objects.

## [7.0.0a1] - 2026-09-16

### Added

- `Array`, `Dtype`, `Shape`, `Device`, and `DeviceGuard` provide multi-dimensional array operations.
- CUDA-backed array operations support Windows.
- Installed C++ headers expose the public array API; CUDA loader and kernel-export details remain private.
- Production-only CMake configurations support `BUILD_TESTING=OFF`.

### Changed

- The distribution metadata uses the canonical `isaacsim-common` project name.
