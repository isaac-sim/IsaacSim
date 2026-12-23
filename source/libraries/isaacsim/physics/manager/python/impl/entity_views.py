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

"""Provide the string-keyed Warp data plane for the physics manager.

Engines register explicit single-buffer callbacks with ``_register_implementation`` and
multi-buffer callbacks with ``_register_multi_implementation``. Consumers discover named
operations and call ``get_data``, ``set_data``, ``get_data_multi``, or
``set_data_multi``. Newton operation names use their plural contract spelling,
including ``dof-positions`` and ``dof-stiffnesses``. Native engines install
their buffer adaptation with ``register_native_tensor_adapter``. Applications
import this data plane from ``isaacsim.physics.manager``.

The native implementation is exposed through the manager and registration
nanobind modules.

Warp-only data plane
--------------------

The public contract is Warp-only. Python-registered callbacks are mirrored and
invoked directly with Warp values so callback-owned storage and caller-provided
output-buffer identity are preserved. Native dispatch retains the backing owner
of each returned array and remains the fallback for C++-registered backends.

Index contract
--------------

Index validation never reads device values back to the host. Native callbacks
wait for the current Warp streams that produced their buffers before entering
the streamless, blocking C ABI. Python callbacks keep their stream ordering and
CUDA graph capture support. Validation of an ``indices`` selection splits in two:

* **Metadata** -- data type, rank, contiguity, device -- is a host-side property
  of the array, so it costs nothing and is rejected loudly. Indices must be a
  contiguous one-dimensional ``int32`` Warp array on the operation's device.
* **Values** -- whether an index is in range, or repeated -- live in device
  memory. Establishing either would require reading them back, so neither is
  checked and neither raises.

Out-of-range indices are therefore *dropped*, uniformly across CPU and GPU, both
engines, and both the Python and C++ layers:

===========================  ====================================================
operation                    result for an out-of-range index
===========================  ====================================================
``get_data``                 that output row carries the dropped-row marker
``set_data``                 that entity is not written; engine state unchanged
``get_data_multi``           that entity contributes zero records
===========================  ====================================================

The dropped-row marker is the all-bits-set pattern for the buffer's data type:
``NaN`` for floating point, ``-1`` for signed integers, and the maximum for
unsigned. ``bool`` is the documented exception -- every byte is either zero or
truthy, so a dropped row comes back as ``255``, a non-canonical true that a
caller cannot tell from a real one.

Repeated indices are well defined on a read -- the source row is copied to each
output row. On a write they are **undefined**: every write is attempted and the
surviving value depends on device scheduling.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from typing import NamedTuple, Protocol

import warp as wp
from isaacsim.physics.registration import ImplementationKind as _ImplementationKind
from isaacsim.physics.registration import TensorSpecification as _TensorSpecification

from ..bindings._bindings import EntityView, PhysicsManager

# ---------------------------------------------------------------------------
# Warp dispatch layer
#
# The C++ binding exchanges every tensor as a `wp.array` through the Array type
# caster, so results from it need no conversion. A Python implementation invoked
# directly (bypassing the binding) may still hand back a numpy array or any other
# DLPack-capable value, so `_wrap_warp` normalizes those. `set_data` accepts a
# `wp.array` (or anything else the caster imports, e.g. numpy ndarrays).
# ---------------------------------------------------------------------------


def _wrap_warp(
    result: object | list[object] | None,
) -> wp.array | list[wp.array | None] | None:
    """Normalize a binding or implementation result to Warp arrays.

    The binding already hands back ``wp.array`` values through the Array type
    caster, so those pass through untouched. A Python implementation invoked
    directly may return any DLPack-capable value, which is imported here.
    ``None`` and lists keep their structure.

    Args:
        result: Single-buffer or multi-buffer result from a tensor binding.

    Returns:
        A Warp array for a single-buffer result, a list preserving the
        multi-buffer structure, or ``None`` for an empty result.

    """
    if result is None:
        return result
    if isinstance(result, list):
        return [_wrap_warp(item) for item in result]
    if isinstance(result, wp.array):
        return result
    # `wp.from_dlpack` is the one Warp entry point that asserts on an uninitialized
    # runtime instead of initializing on demand, and nothing imports Warp eagerly on
    # this path (the type casters deliberately do not, so that a binding module stays
    # importable without a usable Warp runtime). Initialize here -- at call time, never
    # at import time -- so the first wrap in a fresh process is still zero-copy rather
    # than silently falling back to a copy. `wp.init()` is idempotent.
    wp.init()
    try:
        return wp.from_dlpack(result)
    except Exception:  # pragma: no cover - rare fallback
        return wp.array(result, copy=True)


def invalid_fill_value(dtype: object) -> object:
    """Value marking an output row that no valid index produced.

    Index values live in device memory, so an out-of-range index cannot be rejected
    without a host readback. It is dropped instead, and its output row carries this
    value rather than zero -- zero is a legitimate reading for most bindings, so it
    would be indistinguishable from real data.

    The value is the all-bits-set pattern, derived from the data type rather than
    tabulated: ``NaN`` for floating point (propagates through arithmetic), ``-1``
    for signed integers (counts and offsets are non-negative), and the maximum for
    unsigned integers.

    ``bool`` is the documented exception: every byte is either zero or truthy, so
    the value comes back as a non-canonical true and a caller cannot tell it from a
    real one.

    Args:
        dtype: Warp data type of the output buffer.

    Returns:
        Scalar to fill dropped rows with.

    """
    import numpy as _np

    scalar = _np.zeros(1, dtype=wp.dtype_to_numpy(dtype))
    scalar.view(_np.uint8)[:] = 0xFF
    return scalar[0]


def _require_int32_indices(indices: object | None, op: str) -> None:
    """Enforce the ``int32`` index contract uniformly.

    Reject non-``int32`` integer arrays instead of silently coercing them,
    matching the gather/scatter kernels and the native boundary guard.
    Accept Warp or NumPy ``int32`` arrays. Pass ``None`` and untyped inputs,
    such as lists, through for implementation-specific handling.

    Args:
        indices: Optional index buffer to validate.
        op: Operation name to include in an error message.

    Raises:
        ValueError: If ``indices`` is an integer array whose data type is not
            ``int32``.

    """
    if indices is None:
        return
    dt = getattr(indices, "dtype", None)
    if dt is None or dt is wp.int32:  # None/untyped pass through; warp int32 is the fast path
        return
    # Only a non-int32 INTEGER index array is a contract violation (e.g. int64). A
    # float dtype here is not an index array -- the SDF view rides its float32 query
    # points through the `indices` slot -- so it passes through to the impl.
    bad = dt in (wp.int8, wp.int16, wp.int64, wp.uint8, wp.uint16, wp.uint32, wp.uint64)
    if not bad:
        try:
            import numpy as _np

            npdt = _np.dtype(dt)
            bad = npdt != _np.int32 and npdt.kind in ("i", "u")
        except Exception:
            bad = False
    if bad:
        raise ValueError(f"{op}: indices must be int32 (the umbrella convention); got {dt}")


def _ensure_python_implementation_mirror(view: EntityView) -> None:
    """Ensure an EntityView has mirrors for Python single and multi callbacks.

    Initialize any missing callback and specification dictionaries required by
    direct Python dispatch.

    Args:
        view: Entity view on which to initialize the callback dictionaries.

    """
    if not hasattr(view, "_python_get_implementations"):
        view._python_get_implementations = {}
    if not hasattr(view, "_python_set_implementations"):
        view._python_set_implementations = {}
    if not hasattr(view, "_python_get_multi_implementations"):
        view._python_get_multi_implementations = {}
    if not hasattr(view, "_python_set_multi_implementations"):
        view._python_set_multi_implementations = {}
    if not hasattr(view, "_python_specifications"):
        view._python_specifications = {}


class _PythonDispatchSpec(NamedTuple):
    supports: bool
    supports_indexed_read: bool
    supports_indexed_write: bool
    requires_host_data: bool


class _ArticulationMetatype(Protocol):
    link_names: list[str]
    joint_names: list[str]


def _snapshot_python_dispatch_spec(spec: _TensorSpecification | None) -> _PythonDispatchSpec:
    """Capture the by-value C++ registration semantics for direct dispatch.

    Args:
        spec: Mutable tensor specification supplied during registration, or
            ``None`` to use the default capabilities.

    Returns:
        Immutable snapshot of the dispatch capabilities.

    """
    if spec is None:
        return _PythonDispatchSpec(True, False, False, False)
    return _PythonDispatchSpec(
        bool(spec.supports),
        bool(spec.supports_indexed_read),
        bool(spec.supports_indexed_write),
        bool(spec.requires_host_data),
    )


def _validate_python_dispatch(
    view: EntityView,
    impl: str,
    kind: _ImplementationKind,
    indices: object | None,
    operation: str,
    is_multi: bool,
) -> None:
    """Apply the C++ EntityView capability checks before direct dispatch.

    Python callbacks bypass ``EntityView::{get,set}Data*`` to preserve their
    returned Warp owners, so the wrapper must preserve the same TensorSpecification
    contract rather than invoking callbacks that advertise no support.

    Args:
        view: Entity view that owns the mirrored callback.
        impl: Registered implementation name.
        kind: Getter or setter implementation kind.
        indices: Optional entity index buffer.
        operation: C++ operation name to include in error messages.
        is_multi: Whether to validate a multi-buffer implementation.

    Raises:
        RuntimeError: If the implementation reports that it is unsupported.
        ValueError: If indices are provided for an implementation that does
            not support the corresponding indexed operation.

    """
    # The C++ registry stores TensorSpecification by value. Mirror an immutable snapshot
    # keyed by dispatch mode so later mutation of the caller's Python spec
    # cannot change direct-dispatch behavior. The core separately rejects a
    # single/multi callback pair sharing one (name, kind) identity.
    spec = view._python_specifications[(impl, kind, is_multi)]

    if not spec.supports:
        raise RuntimeError(
            f"EntityView::{operation}: implementation '{impl}' is registered but reports supports=false "
            "(operation not implemented for this engine)"
        )
    if indices is None:
        return

    if kind == _ImplementationKind.Get and not spec.supports_indexed_read:
        raise ValueError(f"EntityView::{operation}: implementation '{impl}' does not support indexed reads")
    if kind == _ImplementationKind.Set and not spec.supports_indexed_write:
        raise ValueError(f"EntityView::{operation}: implementation '{impl}' does not support indexed writes")


def _install_register_implementation_mirror() -> None:
    """Mirror Python-registered single and multi callbacks on each view.

    Direct dispatch passes Warp arrays to Python callbacks without a native
    tensor-descriptor conversion. The mirrors preserve callback-owned storage
    and allow callbacks to return caller-provided output buffers without
    changing identity, for both single- and multi-buffer operations.
    """
    _raw_register_implementation = EntityView._register_implementation
    _raw_register_multi_implementation = EntityView._register_multi_implementation

    def _register_implementation_with_mirror(
        self: EntityView,
        impl: str,
        kind: _ImplementationKind,
        fn: Callable[..., object],
        spec: _TensorSpecification | None = None,
    ) -> bool:
        _ensure_python_implementation_mirror(self)
        snapshot = _snapshot_python_dispatch_spec(spec)
        if spec is None:
            result = _raw_register_implementation(self, impl, kind, fn)
        else:
            result = _raw_register_implementation(self, impl, kind, fn, spec)
        if kind == _ImplementationKind.Get:
            self._python_get_implementations[impl] = fn
        else:
            self._python_set_implementations[impl] = fn
        self._python_specifications[(impl, kind, False)] = snapshot
        return result

    def _register_multi_implementation_with_mirror(
        self: EntityView,
        impl: str,
        kind: _ImplementationKind,
        fn: Callable[..., object],
        spec: _TensorSpecification | None = None,
    ) -> bool:
        _ensure_python_implementation_mirror(self)
        snapshot = _snapshot_python_dispatch_spec(spec)
        if spec is None:
            result = _raw_register_multi_implementation(self, impl, kind, fn)
        else:
            result = _raw_register_multi_implementation(self, impl, kind, fn, spec)
        if kind == _ImplementationKind.Get:
            self._python_get_multi_implementations[impl] = fn
        else:
            self._python_set_multi_implementations[impl] = fn
        self._python_specifications[(impl, kind, True)] = snapshot
        return result

    EntityView._register_implementation = _register_implementation_with_mirror
    EntityView._register_multi_implementation = _register_multi_implementation_with_mirror


_install_register_implementation_mirror()


def _shape_dim(view: EntityView, impl_name: str, dim_idx: int) -> int:
    """Get one dimension from an implementation's shape hint.

    Args:
        view: Entity view to inspect.
        impl_name: Registered getter implementation name.
        dim_idx: Dimension index to read.

    Returns:
        Requested dimension, or ``0`` when the implementation is
        unregistered, reports no support, has no matching shape
        dimension, or reports that dimension as unknown (``-1``).

    """
    if view.has_implementation(impl_name, _ImplementationKind.Get):
        spec = view.get_implementation_specification(impl_name, _ImplementationKind.Get)
        if spec is not None and len(spec.shape_hint) > dim_idx:
            return max(spec.shape_hint[dim_idx], 0)
    return 0


def _live_extent(impl_name: str, dim_idx: int, metadata_name: str) -> property:
    """Build a read-only extent property that follows an implementation's live shape hint.

    The extent is read on access rather than at attach, so it follows the
    view's current shape hint. An unresolved extent (``-1``) reads as ``0``.
    Without a registered getter the view's ``_unregistered_extent`` reports it.

    Args:
        impl_name: Registered getter implementation whose shape gives the extent.
        dim_idx: Dimension of that shape to report.
        metadata_name: Extent name passed to ``_unregistered_extent``.

    Returns:
        Property for ``EntityView``.

    """

    def read(self: EntityView) -> int:
        if self.has_implementation(impl_name, _ImplementationKind.Get):
            return _shape_dim(self, impl_name, dim_idx)
        return self._unregistered_extent(metadata_name)

    return property(read)


def _unregistered_extent(self: EntityView, name: str) -> int:
    """Report an extent that has no registered getter; engine views may override this.

    This is the contract between the manager and engine packages for ``max_dofs``, ``max_links``,
    ``max_shapes``, ``max_fixed_tendons``, and ``max_spatial_tendons``. The manager calls it only when the view
    has no registered getter for the extent; a registered getter's shape always takes precedence. An override
    returns a non-negative extent, ``0`` when unknown, and must not raise. The Newton adapter overrides it to
    forward the backing Newton view.

    Args:
        self: View whose extent is requested.
        name: Extent property name, such as ``max_dofs``.

    Returns:
        ``0``.

    """
    return 0


EntityView._unregistered_extent = _unregistered_extent

EntityView.max_dofs = _live_extent("dof-positions", 1, "max_dofs")
EntityView.max_links = _live_extent("link-transforms", 1, "max_links")
EntityView.max_shapes = _live_extent("material-properties", 1, "max_shapes")
EntityView.max_fixed_tendons = _live_extent("fixed-tendon-stiffnesses", 1, "max_fixed_tendons")
EntityView.max_spatial_tendons = _live_extent("spatial-tendon-stiffnesses", 1, "max_spatial_tendons")


def _call_native(callback: Callable[..., object], *arguments: object) -> object:
    """Wait for Warp buffer producers before calling a streamless native backend.

    The native C ABI completes its own work before returning, but it cannot wait
    on Warp's nonblocking CUDA streams. This includes zero-initialization of
    output buffers, which could otherwise overwrite a completed native read.
    Python callbacks bypass this handoff and remain graph-capturable.

    Args:
        callback: Blocking native tensor callback.
        *arguments: Callback arguments, including input and output buffers.

    Returns:
        The native callback's result.

    """
    devices = {}
    pending = list(arguments)
    while pending:
        argument = pending.pop()
        if isinstance(argument, wp.array) and argument.device.is_cuda:
            devices[argument.device.alias] = argument.device
        elif isinstance(argument, (list, tuple)):
            pending.extend(argument)
    for device in devices.values():
        wp.synchronize_stream(device)
    return callback(*arguments)


class NativeTensorAdapter:
    """Dispatch Warp buffers to a blocking native engine.

    Engines may override these methods to adapt private buffer layouts or device
    requirements. The default methods wait for Warp producers before entering
    the streamless native ABI and normalize returned arrays. Python-registered
    callbacks bypass this adapter and retain their stream ordering.
    """

    def get_data(
        self,
        view: EntityView,
        impl: str,
        indices: object | None = None,
        out: object | None = None,
    ) -> wp.array | None:
        """Read one native tensor.

        Args:
            view: Native entity view.
            impl: Registered getter name.
            indices: Optional selection or query buffer.
            out: Optional caller-owned destination.

        Returns:
            Warp result retaining its native owner, or ``None`` for an empty result.
        """
        return _wrap_warp(_call_native(type(view).get_data, view, impl, indices, out))

    def set_data(
        self,
        view: EntityView,
        impl: str,
        data: object | None,
        indices: object | None = None,
    ) -> None:
        """Write one native tensor.

        Args:
            view: Native entity view.
            impl: Registered setter name.
            data: Input buffer.
            indices: Optional selection buffer.
        """
        _call_native(type(view).set_data, view, impl, data, indices)

    def get_data_multi(
        self,
        view: EntityView,
        impl: str,
        indices: object | None = None,
        out: Sequence[object | None] = (),
    ) -> list[wp.array | None]:
        """Read native tensors in their registered order.

        Args:
            view: Native entity view.
            impl: Registered multi-getter name.
            indices: Optional selection or query buffer.
            out: Optional caller-owned destinations.

        Returns:
            Warp results retaining their native owners, with empty entries preserved.
        """
        return _wrap_warp(_call_native(type(view).get_data_multi, view, impl, indices, list(out or [])))

    def set_data_multi(
        self,
        view: EntityView,
        impl: str,
        data: Sequence[object] | None,
        indices: object | None = None,
    ) -> None:
        """Write native tensors in their registered order.

        Args:
            view: Native entity view.
            impl: Registered multi-setter name.
            data: Input buffers.
            indices: Optional selection buffer.
        """
        _call_native(type(view).set_data_multi, view, impl, list(data or []), indices)


_DEFAULT_NATIVE_ADAPTER = NativeTensorAdapter()
_NATIVE_ADAPTERS: dict[str, NativeTensorAdapter] = {}


def _native_adapter(view: EntityView) -> NativeTensorAdapter:
    """Resolve the adapter a view dispatches through, where ``None`` selects the default.

    Args:
        view: View with Warp dispatch attached.

    Returns:
        The view's engine adapter, or the default adapter when it has none.
    """
    adapter = view._native_tensor_adapter
    return _DEFAULT_NATIVE_ADAPTER if adapter is None else adapter


def register_native_tensor_adapter(simulation_name: str, adapter: NativeTensorAdapter) -> None:
    """Select a simulation's native tensor adapter for subsequently created views.

    Register during engine activation, before consumers create views. Re-registering
    replaces the adapter for new views; existing views retain their adapter.

    Args:
        simulation_name: Exact, case-sensitive simulation name used by ``create_entity``.
        adapter: Engine-owned native buffer adaptation. Python callbacks bypass it.
    """
    _NATIVE_ADAPTERS[simulation_name] = adapter


def unregister_native_tensor_adapter(simulation_name: str) -> None:
    """Remove a simulation's native tensor adapter for subsequently created views.

    Call during engine shutdown. New views of ``simulation_name`` use the default adapter;
    existing views retain their adapter. Removing an unregistered simulation does nothing.

    Args:
        simulation_name: Exact, case-sensitive simulation name used by ``create_entity``.
    """
    _NATIVE_ADAPTERS.pop(simulation_name, None)


def attach_warp_dispatch(
    view: EntityView | None,
    view_kind: str | None = None,
    *,
    native_adapter: NativeTensorAdapter | None = None,
) -> EntityView | None:
    """Attach Warp dispatch for single- and multi-buffer EntityView methods.

    ``view_kind`` is the registered entity name, such as ``rigid-contact``, and
    selects view-specific metadata behavior even when a no-match view registers
    no operations.

    Dynamic instance methods invoke mirrored Python callbacks directly with
    Warp values. When no Python callback is mirrored, they call the native
    methods, whose returned arrays retain their backing storage owner.

    Single-buffer results are returned as ``wp.array``. Multi-buffer results
    retain their list structure and each element is returned as ``wp.array``.
    Engine-owned native adapters determine buffer allocation and layout adaptation.
    They can read ``view.device`` at call time when an engine selects its device
    after creating the view.

    Args:
        view: Entity view to augment, or ``None`` when the native factory
            returned no view.
        view_kind: Registered entity name used to identify view-specific
            metadata behavior.
        native_adapter: Engine-owned native buffer adaptation. Omit it for
            direct native dispatch. Mirrored Python callbacks bypass this adapter.
            Attaching an already attached view replaces only the default
            adapter; an engine-specific adapter is kept.

    Returns:
        The augmented entity view, or ``None`` when ``view`` is ``None``.

    Raises:
        ValueError: If ``view`` is already attached to an engine-specific
            adapter and ``native_adapter`` names a different one.

    """
    if view is None:
        return view
    if getattr(view, "_warp_dispatch_attached", False):
        # An engine factory that attaches its own views leaves the default adapter in place, so the
        # engine's registered adapter can still take over when create_entity attaches again.
        current = view._native_tensor_adapter
        if native_adapter is not None and native_adapter is not current:
            if current is not None:
                raise ValueError("attach_warp_dispatch: view is already attached to a different native adapter")
            view._native_tensor_adapter = native_adapter
        return view
    _ensure_python_implementation_mirror(view)
    # ``None`` selects the default adapter. The dispatch methods resolve it at call time so a later
    # attach can replace the default.
    view._native_tensor_adapter = native_adapter
    raw_get_multi = getattr(view.__class__, "get_data_multi", None)
    raw_set_multi = getattr(view.__class__, "set_data_multi", None)

    def get_data(
        impl: str,
        indices: object | None = None,
        out: object | None = None,
        _self: EntityView = view,
    ) -> wp.array | None:
        """Read one tensor from a registered implementation.

        Args:
            impl: Registered getter implementation name.
            indices: Optional implementation-specific entity-index or query
                buffer. Integer index arrays must use ``int32``. An out-of-range
                index is dropped rather than rejected and its output row carries
                the dropped-row marker; a repeated index copies the source row to
                each output row. See the module's index contract.
            out: Optional caller-owned output buffer. When the implementation
                writes into this buffer, the returned array aliases its
                storage.
            _self: Entity view captured by the dispatch closure.

        Returns:
            A Warp array containing the requested data, or ``None`` when the
            implementation returns no data.

        Raises:
            IndexError: If ``impl`` has no registered single-buffer getter.
            RuntimeError: If the registered implementation is unsupported.
            TypeError: If an input or output buffer has an unsupported data
                type.
            ValueError: If the indices or output buffer violate the
                implementation contract.

        """
        _require_int32_indices(indices, "indexed get")
        py_fn = _self._python_get_implementations.get(impl)
        if py_fn is not None:
            _validate_python_dispatch(_self, impl, _ImplementationKind.Get, indices, "getData", False)
            return _wrap_warp(py_fn(indices, out))
        return _native_adapter(_self).get_data(_self, impl, indices, out)

    def set_data(
        impl: str,
        data: object | None,
        indices: object | None = None,
        _self: EntityView = view,
    ) -> None:
        """Write one tensor through a registered implementation.

        Args:
            impl: Registered setter implementation name.
            data: Tensor data to write, or ``None`` for Python callbacks that
                accept an empty data buffer.
            indices: Optional implementation-specific entity-index buffer.
                Integer index arrays must use ``int32``. An out-of-range index is
                dropped rather than rejected and its entity is left unwritten; a
                repeated index leaves the surviving value undefined. See the
                module's index contract. An empty index buffer
                performs no write.
            _self: Entity view captured by the dispatch closure.

        Raises:
            IndexError: If ``impl`` has no registered single-buffer setter.
            RuntimeError: If the registered implementation is unsupported.
            TypeError: If an input buffer has an unsupported data type.
            ValueError: If the indices violate the implementation contract.

        """
        _require_int32_indices(indices, "indexed set")
        py_fn = _self._python_set_implementations.get(impl)
        # A 0-row indexed set writes nothing -- an explicit no-op. Empty indices must not
        # reach the raw write, where "no indices" means a full write of all N rows.
        if indices is not None and len(indices) == 0:
            return
        if py_fn is not None:
            # Direct callbacks keep producer stream ordering and CUDA graph capture;
            # native adaptation may synchronize or reshape buffers, so bypass it.
            _validate_python_dispatch(_self, impl, _ImplementationKind.Set, indices, "setData", False)
            py_fn(data, indices)
            return
        _native_adapter(_self).set_data(_self, impl, data, indices)

    view.get_data = get_data
    view.set_data = set_data

    if raw_get_multi is not None:

        def get_data_multi(
            impl: str,
            indices: object | None = None,
            out: Sequence[object | None] = (),
            _self: EntityView = view,
        ) -> list[wp.array | None]:
            """Read multiple tensors from a registered implementation.

            Args:
                impl: Registered multi-get implementation name.
                indices: Optional implementation-specific entity-index or
                    query buffer. Integer index arrays must use ``int32``. An
                    out-of-range index is dropped rather than rejected and
                    contributes zero records, which is indistinguishable from an
                    entity that had none. See the module's index contract.
                out: Optional caller-owned output buffers. Returned arrays
                    alias entries that the implementation uses as outputs.
                _self: Entity view captured by the dispatch closure.

            Returns:
                Warp arrays preserving the implementation's output order.
                Empty outputs remain ``None``.

            Raises:
                IndexError: If ``impl`` has no registered multi-buffer getter.
                RuntimeError: If the registered implementation is
                    unsupported.
                TypeError: If an input or output buffer has an unsupported
                    data type.
                ValueError: If the indices or output buffers violate the
                    implementation contract.

            """
            _require_int32_indices(indices, "indexed get")
            py_fn = _self._python_get_multi_implementations.get(impl)
            if py_fn is not None:
                _validate_python_dispatch(_self, impl, _ImplementationKind.Get, indices, "getDataMulti", True)
                return _wrap_warp(py_fn(indices, list(out or [])))
            return _native_adapter(_self).get_data_multi(_self, impl, indices, out)

        view.get_data_multi = get_data_multi

    if raw_set_multi is not None:

        def set_data_multi(
            impl: str,
            data: Sequence[object] | None,
            indices: object | None = None,
            _self: EntityView = view,
        ) -> None:
            """Write multiple tensors through a registered implementation.

            Args:
                impl: Registered multi-set implementation name.
                data: Tensor buffers in implementation-defined order.
                indices: Optional implementation-specific entity-index
                    buffer. Integer index arrays must use ``int32``.
                _self: Entity view captured by the dispatch closure.

            Raises:
                IndexError: If ``impl`` has no registered multi-buffer setter.
                RuntimeError: If the registered implementation is
                    unsupported.
                TypeError: If an input buffer has an unsupported data type.
                ValueError: If the indices violate the implementation
                    contract.

            """
            _require_int32_indices(indices, "indexed set")
            py_fn = _self._python_set_multi_implementations.get(impl)
            buffers = list(data or [])
            if py_fn is not None:
                _validate_python_dispatch(_self, impl, _ImplementationKind.Set, indices, "setDataMulti", True)
                py_fn(buffers, indices)
            else:
                _native_adapter(_self).set_data_multi(_self, impl, buffers, indices)

        view.set_data_multi = set_data_multi

    # Contact view shape metadata
    if view.has_implementation("contact-force-matrix", _ImplementationKind.Get):
        view.filter_count = _shape_dim(view, "contact-force-matrix", 1)
    view.sensor_count = view.count  # count is set to sensor count by contact view

    # sensor_names: prefer the backend-registered `sensor-names` metadata (the
    # authoritative resolved sensor paths, in binding-row order). A contact view
    # reports exactly its sensors -- empty for a zero-sensor (no-match) view,
    # which registers nothing, so the generic prim-path fallback would otherwise
    # surface the unmatched query glob. Only a non-contact view uses that fallback.
    _sensor_meta = view.get_metadata("sensor-names")
    if _sensor_meta is not None:
        view.sensor_names = list(_sensor_meta)
    elif view_kind == "rigid-contact":
        view.sensor_names = []
    else:
        view.sensor_names = list(view.resolved_prim_paths)

    # prim_paths: resolved prim paths after pattern expansion.
    # Use resolved_prim_paths if available,
    # otherwise fall back to the construction paths.
    try:
        view.prim_paths = list(view.resolved_prim_paths)
    except AttributeError:
        view.prim_paths = list(view.paths)

    # ------------------------------------------------------------------
    # Structured force and articulation metadata helpers
    # ------------------------------------------------------------------

    def apply_forces_and_torques_at_position(
        forces: object | None,
        torques: object | None = None,
        positions: object | None = None,
        indices: object | None = None,
        _v: EntityView = view,
    ) -> None:
        """Apply world-frame forces and torques at optional positions.

        When only forces are supplied and the view provides a pure-force
        operation, apply them at each body's center of mass. Other
        combinations are packed as force, torque, and position triples, with
        zero vectors substituted for omitted components. Supplying neither
        forces nor torques performs no operation.

        Args:
            forces: Force vectors in backend force units, or ``None`` when
                only torques are applied.
            torques: Optional torque vectors in backend torque units.
            positions: Optional application positions in stage distance units.
            indices: Optional ``int32`` entity-index buffer. Use ``None`` to
                address every entity in the view.
            _v: Entity view captured by the dispatch closure.

        """
        import numpy as _np

        if forces is None and torques is None:
            return
        _first = next(x for x in (forces, torques, positions) if x is not None)
        device = _first.device if isinstance(_first, wp.array) else "cpu"
        n = _first.shape[0] if hasattr(_first, "shape") else len(_first)

        def _to_numpy(x: object | None, n: int) -> object:
            if x is None:
                return _np.zeros((n, 3), dtype=_np.float32)
            if isinstance(x, wp.array):
                return x.numpy().reshape(-1, 3)
            return _np.asarray(x, dtype=_np.float32).reshape(-1, 3)

        # When no position is given, apply force at COM via the pure-force
        # binding to avoid a phantom torque from the world-origin moment arm.
        _force_impl = (
            "forces"
            if _v.has_implementation("forces", _ImplementationKind.Set)
            else "apply-forces" if _v.has_implementation("apply-forces", _ImplementationKind.Set) else None
        )
        if forces is not None and positions is None and torques is None and _force_impl is not None:
            # Pass GPU warp arrays directly to avoid GPU->CPU->GPU roundtrip.
            if isinstance(forces, wp.array) and forces.dtype == wp.float32:
                f_data = forces.reshape((-1, 3)) if forces.ndim != 2 else forces
            else:
                f_np = _to_numpy(forces, n)
                f_data = wp.from_numpy(f_np, dtype=wp.float32, device=device) if str(device) != "cpu" else f_np
            _v.set_data(_force_impl, f_data, indices)
            return

        f = _to_numpy(forces, n)
        tau = _to_numpy(torques, n)
        pos = _to_numpy(positions, n)
        wrench_np = _np.concatenate([f, tau, pos], axis=-1).astype(_np.float32)

        # Convert to GPU warp array if input forces were on GPU
        wrench = wp.from_numpy(wrench_np, dtype=wp.float32, device=device) if str(device) != "cpu" else wrench_np

        _v.set_data("apply-forces-and-torques-at-position", wrench, indices)

    view.apply_forces_and_torques_at_position = apply_forces_and_torques_at_position

    # get_metatype(env_index) -- USD traversal to extract link/joint names for one env.
    # Only added for articulation views (those with dof-positions).
    if view.has_implementation("dof-positions", _ImplementationKind.Get) and not hasattr(view, "get_metatype"):

        def get_metatype(
            env_index: int = 0,
            _v: EntityView = view,
        ) -> _ArticulationMetatype | None:
            """Get resolved link and joint names for one articulation.

            The traversal includes rigid-body prims as links and joints whose
            two bodies are both set. Duplicate leaf names receive a numeric
            suffix.

            Args:
                env_index: Index into the view's resolved articulation-root
                    paths.
                _v: Entity view captured by the dispatch closure.

            Returns:
                An object with ``link_names`` and ``joint_names`` lists, or
                ``None`` when the USD stage identifier, articulation root, or
                requested index cannot be resolved.

            """
            try:
                from pxr import Usd, UsdPhysics, UsdUtils

                paths = getattr(_v, "prim_paths", [])
                root_path = paths[env_index] if env_index < len(paths) else None
                if not root_path:
                    return None
                # Use the C++-exposed usd_stage_id for exact stage lookup.
                sid = _v.usd_stage_id
                stage = None
                for s in UsdUtils.StageCache.Get().GetAllStages():
                    if sid and UsdUtils.StageCache.Get().GetId(s).ToLongInt() == sid:
                        stage = s
                        break
                    # Fallback: match by prim path when sid is 0 (without an explicit stage ID).
                    if not sid and s.GetPrimAtPath(root_path).IsValid():
                        stage = s
                        break
                if stage is None:
                    return None
                root = stage.GetPrimAtPath(root_path)
                if not root or not root.IsValid():
                    return None

                _JOINT_TYPES = frozenset(
                    (
                        "PhysicsRevoluteJoint",
                        "PhysicsPrismaticJoint",
                        "PhysicsFixedJoint",
                        "PhysicsSphericalJoint",
                        "PhysicsJoint",
                        "PhysicsD6Joint",
                    )
                )
                link_names, joint_names = [], []
                seen_l, seen_j = set(), set()

                def _unique(name: str, seen: set[str]) -> str:
                    n, k = name, 0
                    while n in seen:
                        n = f"{name}_{k}"
                        k += 1
                    seen.add(n)
                    return n

                for prim in Usd.PrimRange(root):
                    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                        link_names.append(_unique(prim.GetName(), seen_l))
                    if prim.GetTypeName() in _JOINT_TYPES:
                        # Exclude world-attachment joints (body0 not targeting an articulation prim)
                        j = UsdPhysics.Joint(prim)
                        b0 = j.GetBody0Rel().GetTargets() if j else []
                        b1 = j.GetBody1Rel().GetTargets() if j else []
                        if b0 and b1:  # both bodies set = inter-link joint
                            joint_names.append(_unique(prim.GetName(), seen_j))

                class _Meta:
                    pass

                m = _Meta()
                m.link_names = link_names
                m.joint_names = joint_names
                return m
            except Exception:
                return None

        view.get_metatype = get_metatype

    # wake_up / put_to_sleep -- delegate to "wake-up"/"put-to-sleep" SET impls.
    if view.has_implementation("wake-up", _ImplementationKind.Set):

        def wake_up(
            indices: object | None = None,
            _v: EntityView = view,
        ) -> None:
            """Wake selected rigid bodies or articulations.

            Args:
                indices: Optional entity index buffer. Use ``None`` to wake
                    every entity in the view.
                _v: Entity view captured by the dispatch closure.

            """
            _v.set_data("wake-up", wp.zeros(0, dtype=wp.int32), indices)

        def put_to_sleep(
            indices: object | None = None,
            _v: EntityView = view,
        ) -> None:
            """Put selected rigid bodies or articulations to sleep.

            Args:
                indices: Optional entity index buffer. Use ``None`` to affect
                    every entity in the view.
                _v: Entity view captured by the dispatch closure.

            Raises:
                RuntimeError: If the engine cannot put bodies to sleep, as in
                    an OvPhysX DirectGPU scene, which disables sleeping.

            """
            _v.set_data("put-to-sleep", wp.zeros(1, dtype=wp.float32), indices)

        view.wake_up = wake_up
        view.put_to_sleep = put_to_sleep

    # "apply-forces-and-torques-at-position" Python fallback (when C++ did not
    # register the impl, e.g. transforms binding failed or view is articulation).
    if not view.has_implementation("apply-forces-and-torques-at-position", _ImplementationKind.Set):
        _ensure_python_implementation_mirror(view)
        if view.has_implementation("link-wrenches", _ImplementationKind.Set):

            def _articulation_force_at_position(
                data: object,
                indices: object | None = None,
                _v: EntityView = view,
            ) -> None:
                if (isinstance(data, wp.array) and data.ndim == 2) or (
                    not isinstance(data, wp.array) and hasattr(data, "ndim") and data.ndim == 2
                ):
                    N = _v.count
                    L = (data.shape[0] // N) if N > 0 else 0
                    out = data.reshape((N, L, 9))
                else:
                    out = data
                _v.set_data("link-wrenches", out, indices)

            view._python_set_implementations["apply-forces-and-torques-at-position"] = _articulation_force_at_position
        elif view.has_implementation("wrenches", _ImplementationKind.Set):

            def _rigid_body_force_at_position(
                data: object,
                indices: object | None = None,
                _v: EntityView = view,
            ) -> None:
                if isinstance(data, wp.array):
                    out = data.reshape(-1, 9) if data.ndim > 2 else data
                else:
                    import numpy as _np

                    out = _np.asarray(data, dtype=_np.float32).reshape(-1, 9)
                _v.set_data("wrenches", out, indices)

            view._python_set_implementations["apply-forces-and-torques-at-position"] = _rigid_body_force_at_position

    view._warp_dispatch_attached = True
    return view


def create_entity(
    simulation_name: str,
    entity_type: str,
    paths: str | Sequence[str],
    options: dict[str, object] | None = None,
    device: str | None = None,
) -> EntityView | None:
    """Create a Warp-backed entity view from a registered engine factory.

    Args:
        simulation_name: Exact, case-sensitive name of a registered simulation.
        entity_type: Registered entity type, such as ``"articulation"`` or
            ``"rigid-contact"``.
        paths: One prim-path pattern, or a sequence of patterns and explicit
            prim paths, selecting the entities. Elements are passed to the
            engine verbatim as globs. A single pattern is expanded by the
            engine; several are resolved and concatenated in the given order.
        options: Engine-defined construction arguments that paths alone cannot
            express, such as a contact view's ``"filter-patterns"`` and
            ``"max-contact-data-count"`` or an SDF view's ``"num-points"``. An
            engine ignores the option names it does not read.
        device: Device string such as ``"cpu"`` or ``"cuda:0"`` naming where
            the view's tensors live, or ``None`` to leave the engine's own
            value in place. Only engines that cannot report their device need
            this; the value may also be assigned later through the view's
            ``device`` attribute, since each read re-reads it.

    Returns:
        Entity view augmented with Warp dispatch, or ``None`` when the
        registered factory elects not to create one. A valid empty view is
        returned unchanged rather than converted to ``None``.

    Raises:
        ValueError: If ``paths`` is empty or contains an empty pattern.
        IndexError: If ``simulation_name`` has no factory for ``entity_type``.
        RuntimeError: If the factory returns a view that is not an ``EntityView``.

    """
    # A bare pattern is one path, not a sequence of characters. `str` satisfies `Sequence[str]`, so
    # list() would otherwise split it silently into a per-character path list that matches nothing.
    path_list = [paths] if isinstance(paths, str) else list(paths)
    # Reject an empty selection, whether written as an empty list or an empty pattern: neither has
    # anything to resolve, and an empty pattern is the ambiguous match-nothing/match-all case in C++.
    if not path_list or any(not path for path in path_list):
        raise ValueError(f"create_entity: {entity_type!r} requires non-empty prim-path patterns")
    view = PhysicsManager.get_instance().create_entity(
        simulation_name=simulation_name, entity_type=entity_type, paths=path_list, options=options
    )
    if view is None:
        return None
    if device is not None:
        view.device = device
    return attach_warp_dispatch(view, entity_type, native_adapter=_NATIVE_ADAPTERS.get(simulation_name))


__all__ = [
    "EntityView",
    "NativeTensorAdapter",
    "attach_warp_dispatch",
    "create_entity",
    "invalid_fill_value",
    "register_native_tensor_adapter",
    "unregister_native_tensor_adapter",
]
