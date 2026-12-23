# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Adapt OvPhysX tensor layouts and device transfers to the Warp data plane."""

from __future__ import annotations

from collections.abc import Sequence
from typing import Any

import warp as wp
from isaacsim.common.profiling import ovpc
from isaacsim.physics.manager import (
    EntityView,
    NativeTensorAdapter,
    invalid_fill_value,
)
from isaacsim.physics.registration import ImplementationKind, TensorSpecification


def _alloc_from_spec(spec: TensorSpecification, device: str) -> wp.array | None:
    """Allocate a zeroed Warp buffer matching one implementation specification.

    Args:
        spec: Implementation specification with ``shape_hint`` and ``dtype``.
        device: Device string naming where to allocate the buffer.

    Returns:
        Zeroed buffer, or ``None`` when the specification has no positive shape
        or data type.

    """
    shape = [int(s) for s in (getattr(spec, "shape_hint", None) or [])]
    dtype = getattr(spec, "dtype", None)
    # Bail on an empty or zero/negative dim (e.g. a view that currently
    # resolves to 0 entities): a non-empty shape like [0, D] would otherwise
    # pass and allocate a zero-size GPU buffer, silently taking the GPU path
    # with an empty result. Fall back to the default (CPU-staged) read.
    if not shape or dtype is None or any(d <= 0 for d in shape):
        return None
    return wp.zeros(shape, dtype=dtype, device=device)


def _alloc_gpu_out(view: EntityView, impl: str, device: str) -> wp.array | None:
    """Allocate a Warp GPU buffer matching the GET specification.

    The engine reads directly into the buffer so ``get_data`` can return data
    on the requested CUDA device. Return ``None`` when the specification cannot
    be read, has no positive shape or data type, or allocation fails; the caller
    then uses native dispatch.

    Args:
        view: Entity view that owns the registered implementation.
        impl: Registered getter implementation name.
        device: Device string naming where to allocate the output.

    Returns:
        Device-resident output buffer, or ``None`` when no valid buffer can be
        allocated.

    """
    try:
        return _alloc_from_spec(view.get_implementation_specification(impl, ImplementationKind.Get), device)
    except Exception:
        return None


def _alloc_gpu_out_multi(view: EntityView, impl: str, device: str) -> list[wp.array] | None:
    """Allocate one Warp GPU buffer per output of a multi-get implementation.

    The buffers use the implementation's per-output specifications so a native
    GPU multi-read receives a destination on the simulation device. Return
    ``None`` when the implementation exposes no per-output specifications or
    any specification lacks a positive shape or data type. Buffer-allocation
    failures propagate to the caller.

    Args:
        view: Entity view that owns the registered implementation.
        impl: Registered multi-get implementation name.
        device: Device string naming where to allocate the outputs.

    Returns:
        Device-resident output buffers, or ``None`` when the implementation
        specifications cannot determine valid allocations.

    """
    try:
        specs = view.get_multi_implementation_specifications(impl, ImplementationKind.Get)
    except Exception:
        return None
    if not specs:
        return None
    bufs = []
    for s in specs:
        buf = _alloc_from_spec(s, device)
        if buf is None:
            return None
        bufs.append(buf)
    return bufs


def _spec_requires_host(view: EntityView, impl: str, kind: ImplementationKind) -> bool:
    """Check whether an implementation requires host buffers.

    Host-computed implementations, such as USD traversal or CPU rotation, cannot take device buffers. The frontend
    therefore stages data and indices to the CPU.

    Args:
        view: Entity view that owns the registered implementation.
        impl: Registered implementation name.
        kind: Getter or setter implementation kind.

    Returns:
        ``True`` when the implementation specification requires host data;
        ``False`` when it does not or its specification cannot be read.

    """
    try:
        return bool(getattr(view.get_implementation_specification(impl, kind), "requires_host_data", False))
    except Exception:
        return False


def _to_host(x: object | None) -> object | None:
    """Move a CUDA Warp array to host memory.

    Args:
        x: Tensor value to stage.

    Returns:
        A NumPy copy when ``x`` is a CUDA Warp array; otherwise, the original
        value.

    """
    try:
        if x is not None and hasattr(x, "device") and getattr(x.device, "is_cuda", False):
            return x.numpy()
    except Exception:
        pass
    return x


@wp.kernel
def _gather_rows_kernel(
    full: wp.array2d(dtype=Any),
    indices: wp.array(dtype=wp.int32),
    n: int,
    dropped: Any,
    out: wp.array2d(dtype=Any),
) -> None:
    """Gather ``out[k] = full[indices[k]]`` row-wise.

    An out-of-range index yields the dropped-row marker. Writing it here rather than
    pre-filling ``out`` keeps the read to a single pass: every element is written
    exactly once, and the common all-valid selection does not pay for a buffer-wide
    fill it immediately overwrites.

    Args:
        full: Full source matrix.
        indices: Source row index for each output row.
        n: Number of valid rows in ``full``.
        dropped: Value marking a row no valid index produced.
        out: Destination matrix.

    """
    k, j = wp.tid()
    idx = indices[k]
    if idx >= 0 and idx < n:
        out[k, j] = full[idx, j]
    else:
        out[k, j] = dropped


def _gpu_gather_rows(
    full_gpu: wp.array,
    indices: wp.array,
    device: str,
    out: wp.array | None = None,
) -> wp.array:
    """Gather selected rows from a full GPU read without a host transfer.

    OvPhysX has no on-device gather, so the framework reads the full binding into
    a device buffer (``full_gpu``); a single warp kernel then gathers the requested
    rows along axis 0 (any trailing shape and dtype) into the caller's device
    ``out`` when given, or into a fresh buffer otherwise. An out-of-range index
    produces a row filled with the dropped-row marker.

    Args:
        full_gpu: Full device read, shape ``(N, ...)``.
        indices: Row indices to gather; GPU-resident int32 on the sim device.
        device: Device string naming where the result should live.
        out: Optional contiguous caller buffer on the same device and with the
            same data type and element count as the gathered result. Its
            original shape is preserved. A fresh row-shaped buffer is
            allocated when ``None``.

    Returns:
        ``out`` unchanged when provided, or a new device-resident array with
        one row per index otherwise.

    Raises:
        ValueError: If ``indices`` is not GPU-resident int32, or ``out`` is
            provided but does not have the required device, size, data type, or
            contiguous layout.

    """
    warp_device = wp.get_device(device)

    # Indices must be a warp int32 array on the sim device. Reject a device mismatch
    # loudly rather than silently staging -- the same stance as the C++ CPU gather.
    if not (isinstance(indices, wp.array) and indices.device == warp_device):
        raise ValueError("indexed get on a GPU simulation requires GPU indices")
    if indices.dtype != wp.int32:
        raise ValueError("indexed get: indices must be int32")

    # The kernel treats the index buffer as a flat 1-D int32[K]; a 2-D or strided view would
    # select the wrong rows, so require 1-D and contiguous.
    if indices.ndim != 1 or not indices.is_contiguous:
        raise ValueError("indexed get: indices must be 1-D and contiguous")

    n = int(full_gpu.shape[0])
    k = int(indices.shape[0])
    row_shape = tuple(int(d) for d in full_gpu.shape[1:])
    row_elems = 1
    for d in row_shape:
        row_elems *= d

    # The kernel writes the marker for any row no valid index produced, so an
    # out-of-range index is visible in the result instead of reading as a plausible
    # zero. It is passed in rather than pre-filled so the gather stays single-pass.
    # Warp cannot infer a generic scalar parameter from a NumPy value, so hand it one
    # constructed in the buffer's own Warp type.
    dropped = full_gpu.dtype(invalid_fill_value(full_gpu.dtype).item())
    if out is None:
        result = wp.empty((k,) + row_shape, dtype=full_gpu.dtype, device=warp_device)
    else:
        if not (isinstance(out, wp.array) and out.device == warp_device):
            raise ValueError("indexed get: out buffer must be on the sim device")
        if out.dtype != full_gpu.dtype or out.size != k * row_elems:
            raise ValueError("indexed get: out buffer must be index-size with the read's dtype")
        # The gather reshapes `out` to (k, row_elems), which requires row-major contiguity
        # (the C++ CPU gather enforces the same via requireMatchingOut). Reject a strided
        # buffer with a clear message rather than an opaque warp reshape error.
        if not out.is_contiguous:
            raise ValueError("indexed get: out buffer must be contiguous")
        result = out

    # Gather on-device in one kernel. ovphysx has no on-device gather and wp.indexedarray
    # can't bounds-check (a negative index is an illegal access, a positive out-of-range one
    # reads garbage), so gather explicitly and fill an out-of-range index's row with the
    # dropped-row marker. No host round-trip.
    wp.launch(
        _gather_rows_kernel,
        dim=(k, row_elems),
        inputs=[full_gpu.reshape((n, row_elems)), indices, n, dropped],
        outputs=[result.reshape((k, row_elems))],
        device=warp_device,
    )
    return result


@wp.kernel
def _scatter_rows_kernel(
    compact: wp.array2d(dtype=Any),
    indices: wp.array(dtype=wp.int32),
    n: int,
    full: wp.array2d(dtype=Any),
) -> None:
    """Scatter ``full[indices[k]] = compact[k]`` row-wise.

    An out-of-range index is ignored, so no destination row is written. The
    indexed-read gather kernel drops such an index too, but marks its output row.

    Args:
        compact: Compact source matrix.
        indices: Destination row index for each source row.
        n: Number of valid rows in ``full``.
        full: Full destination matrix initialized to zero.

    """
    k, j = wp.tid()
    idx = indices[k]
    if idx >= 0 and idx < n:
        full[idx, j] = compact[k, j]


def _scatter_compact_to_full(data: object, indices: wp.array, n: int) -> wp.array:
    """Expand a compact set buffer to the entity view's full width.

    Input row ``k`` is placed at ``indices[k]``. Non-indexed and out-of-range
    destination rows remain zero.

    The ovphysx write path takes a full ``[N, ...]`` source and writes only the
    indexed rows (``src[idx] -> engine row idx``), so an index-sized buffer must be
    scattered to full width before the raw write. The scatter runs on CPU and CUDA in
    a single warp kernel.

    Indices are validated with metadata-only checks (``int32``, one-dimensional, contiguous, matching
    device) and out-of-range rows are skipped on-device, so there is **no host
    readback**: a negative or out-of-range index cannot write outside ``full``.
    Duplicate destinations are not rejected (that would need a readback); as with any
    scatter their result is device-dependent.

    Args:
        data: Compact tensor with one row per index. Non-Warp array-like
            values are copied to a CPU Warp array.
        indices: Destination row indices.
        n: Number of rows in the full destination.

    Returns:
        Full-width Warp array on the same device as ``data``.

    Raises:
        ValueError: If ``indices`` is not a one-dimensional, contiguous Warp
            ``int32`` array on the data device.

    """
    # `data` may be a plain numpy ndarray (a valid set_data input), not a warp array:
    # numpy has no `.device`, its dtype isn't a warp dtype, and it can't feed the kernel.
    # Coerce a non-warp buffer to a host warp array; warp arrays pass through.
    device = data.device if isinstance(data, wp.array) else "cpu"
    if not isinstance(data, wp.array):
        data = wp.array(data, device=device)

    full = wp.zeros((int(n),) + tuple(data.shape[1:]), dtype=data.dtype, device=device)

    # Indices must be a warp int32 array on `full`'s device -- the same contract as the
    # indexed-read gather. Reject a non-warp input, a non-int32 dtype (no silent
    # conversion), a non-1-D / strided view (the kernel reads a flat int32[K]), and a
    # device mismatch. All metadata checks -- no host readback.
    if not isinstance(indices, wp.array):
        raise ValueError("indexed set: indices must be a warp int32 array")
    if indices.dtype != wp.int32:
        raise ValueError("indexed set: indices must be int32")
    if indices.ndim != 1 or not indices.is_contiguous:
        raise ValueError("indexed set: indices must be 1-D and contiguous")
    if indices.device != full.device:
        raise ValueError("indexed set: indices must be on the data's device")

    k = int(data.shape[0])
    row_elems = 1
    for d in data.shape[1:]:
        row_elems *= int(d)
    # Scatter on-device in one kernel. wp.indexedarray can't bounds-check (a negative
    # index is an illegal access, an out-of-range one writes outside `full`), so scatter
    # explicitly and skip out-of-range indices -- their row is not written. No readback.
    wp.launch(
        _scatter_rows_kernel,
        dim=(k, row_elems),
        inputs=[data.reshape((k, row_elems)), indices, int(n)],
        outputs=[full.reshape((int(n), row_elems))],
        device=full.device,
    )
    return full


def _is_float_dtype(dtype: object | None) -> bool:
    """Return whether a data type is floating point.

    Used to tell a query payload from an entity selection: an operation that rides
    float data through the ``indices`` slot (the SDF view's query points) is not
    selecting entities. Accepts Warp and NumPy data types; anything else, including
    ``None`` and an untyped input such as a list, is not floating point.

    Args:
        dtype: Data type to classify, or ``None``.

    Returns:
        ``True`` when ``dtype`` is a floating-point Warp or NumPy type.

    """
    if dtype is None:
        return False
    if dtype in (wp.float16, wp.float32, wp.float64):
        return True
    try:
        import numpy as _np

        return _np.dtype(dtype).kind == "f"
    except Exception:
        return False


class PhysxTensorAdapter(NativeTensorAdapter):
    """Normalize OvPhysX native tensor layouts, indexing, and device transfers."""

    @ovpc.profile(
        name="PhysxTensorAdapter.get_data",
        category="isaacsim.physics_engines.physx",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def get_data(
        self,
        view: EntityView,
        impl: str,
        indices: object | None = None,
        out: object | None = None,
    ) -> wp.array | None:
        """Read one native tensor and adapt its placement and entity selection.

        Args:
            view: Native entity view to read.
            impl: Registered getter name.
            indices: Entity selection or implementation-specific query buffer.
            out: Optional destination buffer.

        Returns:
            Requested tensor, or ``None`` when the native getter returns no data.

        Raises:
            ValueError: If an indexed read or output buffer violates the device,
                shape, data type, or layout contract.
        """
        # Read the view's device at CALL time: ovphysx resolves it on the first
        # simulate(), so it is only authoritative once stepping has begun.
        try:
            _device = str(view.device)
        except Exception:
            _device = "cpu"
        # A host-native binding cannot accept a CUDA destination. Read it into its
        # native host buffer, copy the full tensor to the simulation device, then
        # perform any indexed gather there. This preserves the public invariant
        # that GPU-simulation reads return GPU tensors even for configuration data
        # that ovphysx 0.6 keeps on the host.
        requires_host = _spec_requires_host(view, impl, ImplementationKind.Get)
        if _device != "cpu" and requires_host:
            host_result = super().get_data(view, impl, None, None)
            if out is not None and indices is None and host_result is not None:
                expected_device = wp.get_device(_device)
                if not (isinstance(out, wp.array) and out.device == expected_device):
                    raise ValueError("get: out buffer must be on the simulation device")
                if out.dtype != host_result.dtype or out.size != host_result.size or not out.is_contiguous:
                    raise ValueError("get: out buffer must match the implementation dtype, size, and layout")
            gpu_result = out if indices is None and out is not None else _alloc_gpu_out(view, impl, _device)
            if host_result is not None and gpu_result is not None:
                wp.copy(gpu_result, host_result)
                if indices is None:
                    return gpu_result
                return _gpu_gather_rows(gpu_result, indices, _device, out=out)

        # Device-native GPU sim: read into a device buffer so results land on the
        # consumer's device. An indexed read does a full device read then gathers
        # to index-size (into the caller's device `out` when given). A non-indexed
        # read fills a fresh buffer only when no `out` is given; a non-indexed
        # external `out` is read into directly by the C++ binding below.
        # The whole block presumes `indices` selects entities, because it probes the impl with no
        # selection and then gathers rows by index. An operation that uses the slot for a query payload
        # instead -- the SDF view rides float32 query points through it -- must skip the probe: a
        # selection-less read is meaningless to it, and the gather below rejects non-int32 anyway.
        _selects_entities = not _is_float_dtype(getattr(indices, "dtype", None))
        if _device != "cpu" and not requires_host and _selects_entities and (indices is not None or out is None):
            gout = _alloc_gpu_out(view, impl, _device)
            if gout is not None:
                warr = super().get_data(view, impl, None, gout)
                # Only when the impl actually read into `gout` (result aliases it
                # by pointer). A GET impl that ignores `out` and returns its OWN
                # buffer (a custom CPU impl's persistent view) has
                # warr.ptr != gout.ptr -- fall through to the raw read below so we
                # don't drop the real result.
                aliases_gout = warr is not None and getattr(warr, "ptr", None) == getattr(gout, "ptr", None)
                if aliases_gout:
                    if indices is None:
                        return gout
                    # Gather the requested rows to index-size on-device, into the
                    # caller's device `out` when provided (else a fresh buffer).
                    return _gpu_gather_rows(gout, indices, _device, out=out)
                # The impl returned its OWN buffer instead of reading into `gout`.
                if indices is None:
                    return warr
                # Indexed: gather from that buffer if it is device-resident (e.g. a
                # custom GPU GET) so the completed read is not discarded; a
                # CPU-resident warr falls through to the raw read rather than feed a
                # device-mismatched gather.
                if warr is not None and getattr(getattr(warr, "device", None), "is_cuda", False):
                    return _gpu_gather_rows(warr, indices, _device, out=out)
        return super().get_data(view, impl, indices, out)

    @ovpc.profile(
        name="PhysxTensorAdapter.set_data",
        category="isaacsim.physics_engines.physx",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def set_data(
        self,
        view: EntityView,
        impl: str,
        data: object | None,
        indices: object | None = None,
    ) -> None:
        """Adapt a single-buffer write to the OvPhysX full-source contract.

        Args:
            view: Native entity view to update.
            impl: Registered setter name.
            data: Input tensor.
            indices: Optional entity selection.

        Raises:
            ValueError: If compact-write indices violate the data type, rank,
                layout, or device contract.
        """
        # OvPhysX writes use a streamless, blocking C ABI. The base adapter waits
        # for Warp producers after these device-buffer transformations.
        # ovphysx requires C-contiguous GPU tensors: make a non-contiguous GPU buffer
        # contiguous on-device (a no-op when already contiguous), never via a host round-trip.
        if isinstance(indices, wp.array) and indices.device.is_cuda and not indices.is_contiguous:
            indices = indices.contiguous()
        if isinstance(data, wp.array) and data.device.is_cuda and not data.is_contiguous:
            data = data.contiguous()
        # Scatter a compact [K, ...] buffer to full [N, ...] (the generic ovphysx write takes
        # only a full source).
        if indices is not None and getattr(data, "shape", None):
            n = int(view.count)
            k = int(data.shape[0])
            if 0 < k < n and k == len(indices):
                data = _scatter_compact_to_full(data, indices, n)
        # Host-only impls (USD writes / CPU rotation) can't take device buffers.
        if _spec_requires_host(view, impl, ImplementationKind.Set):
            data = _to_host(data)
            indices = _to_host(indices)
        super().set_data(view, impl, data, indices)

    @ovpc.profile(
        name="PhysxTensorAdapter.get_data_multi",
        category="isaacsim.physics_engines.physx",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def get_data_multi(
        self,
        view: EntityView,
        impl: str,
        indices: object | None = None,
        out: Sequence[object | None] = (),
    ) -> list[wp.array | None]:
        """Read multiple tensors, validating the raw contact outputs.

        Args:
            view: Native entity view to read.
            impl: Registered multi-getter name.
            indices: Optional entity selection or query buffer.
            out: Optional destination buffers in public output order.

        Returns:
            Tensors in public output order, preserving caller buffers when supplied.

        Raises:
            TypeError: If a contact output is not a Warp array or has the wrong data type.
            ValueError: If contact outputs violate the count, device, shape, or layout contract.
        """
        buffers = list(out or [])
        # The public layout has seven outputs; the native engine view writes the counts, start indices and
        # other-actor identifiers into them itself, on the host or on the device.
        if impl == "raw-contact-data" and buffers and len(buffers) != 7:
            raise ValueError(f"Expected 7 output buffers, got {len(buffers)}")
        try:
            _device = str(view.device)
        except Exception:
            _device = "cpu"
        specs = (
            view.get_multi_implementation_specifications(impl, ImplementationKind.Get)
            if impl == "raw-contact-data"
            else []
        )
        legacy_shapes = [[int(x) for x in s.shape_hint] for s in specs] if len(specs) == 7 else []
        if len(buffers) == 7 and legacy_shapes:
            expected_device = wp.get_device(_device)
            if not isinstance(buffers[0], wp.array) or not buffers[0].shape:
                raise TypeError("raw-contact-data: output buffer 0 must be a non-scalar Warp array")
            record_capacity = int(buffers[0].shape[0])
            expected_shapes = (
                (record_capacity, 1),
                (record_capacity, 3),
                (record_capacity, 3),
                (record_capacity, 1),
                tuple(legacy_shapes[4]),
                tuple(legacy_shapes[5]),
                (record_capacity,),
            )
            for i, buffer in enumerate(buffers):
                if not isinstance(buffer, wp.array):
                    raise TypeError(f"raw-contact-data: output buffer {i} must be a Warp array")
                if buffer.device != expected_device:
                    raise ValueError(f"raw-contact-data: output buffer {i} is on the wrong device")
                expected_dtype = specs[i].dtype
                if buffer.dtype != expected_dtype:
                    raise TypeError(
                        f"raw-contact-data: output buffer {i} has dtype {buffer.dtype}, expected {expected_dtype}"
                    )
                if tuple(buffer.shape) != expected_shapes[i] or not buffer.is_contiguous:
                    raise ValueError(
                        f"raw-contact-data: output buffer {i} has shape {tuple(buffer.shape)} or a "
                        f"non-contiguous layout; expected contiguous {expected_shapes[i]}"
                    )
        # On a GPU sim with no caller `out`, allocate a device buffer per output from the
        # multi-spec so ovphysx's DirectGPU device check passes (it requires a device-matching
        # dst on each output). Host-only impls (requires_host_data) stay CPU-staged, mirroring
        # get_data; impls that expose no per-output specs also fall back (the alloc returns None).
        # The raw contact read keeps its own device buffers between reads, so it takes none from here.
        if not buffers and impl != "raw-contact-data":
            if _device != "cpu" and not _spec_requires_host(view, impl, ImplementationKind.Get):
                buffers = _alloc_gpu_out_multi(view, impl, _device) or []
        return super().get_data_multi(view, impl, indices, buffers)
