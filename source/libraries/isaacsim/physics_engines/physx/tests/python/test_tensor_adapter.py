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

"""Verify the engine-owned tensor adapter preserves native buffer contracts."""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest
import warp as wp
from isaacsim.physics_engines.physx.impl.tensors import PhysxTensorAdapter


class _NativeView:
    count = 5
    device = "cpu"

    def get_implementation_specification(self, impl, kind):
        return SimpleNamespace(requires_host_data=False)

    def get_multi_implementation_specifications(self, impl, kind):
        return []

    def set_data(self, impl, data, indices):
        self.written = data
        self.indices = indices

    def get_data(self, impl, indices, out):
        return out

    def get_data_multi(self, impl, indices, out):
        self.outputs = out
        return out


def test_native_compact_write_expands_at_engine_boundary():
    view = _NativeView()
    data = wp.array([[1.0, 2.0], [3.0, 4.0]], dtype=wp.float32, device="cpu")
    indices = wp.array([1, 3], dtype=wp.int32, device="cpu")

    PhysxTensorAdapter().set_data(view, "positions", data, indices)

    np.testing.assert_array_equal(view.written.numpy(), [[0, 0], [1, 2], [0, 0], [3, 4], [0, 0]])
    assert view.indices is indices


def test_native_read_preserves_caller_output():
    view = _NativeView()
    out = wp.empty((5, 3), dtype=wp.float32, device="cpu")

    assert PhysxTensorAdapter().get_data(view, "positions", out=out) is out


def test_contact_read_rejects_private_six_buffer_layout():
    view = _NativeView()
    with pytest.raises(ValueError, match="Expected 7 output buffers, got 6"):
        PhysxTensorAdapter().get_data_multi(view, "raw-contact-data", out=[None] * 6)
    assert not hasattr(view, "outputs")


def test_native_multi_read_preserves_caller_outputs():
    view = _NativeView()
    out = [wp.empty((5, 3), dtype=wp.float32, device="cpu")]

    result = PhysxTensorAdapter().get_data_multi(view, "custom-data", out=out)

    assert result[0] is out[0]


@pytest.fixture
def cpu_as_gpu(monkeypatch):
    """Exercise device-layout adaptation with CPU storage when CUDA is unavailable.

    Only the public ``warp.get_device`` and ``warp.zeros`` entry points that the adapter
    calls are redirected. Replacing the adapter module's ``wp`` global instead would
    also change how Warp compiles that module's generic kernels, which resolve
    ``wp.tid()`` through the module globals, and would cache a kernel with the wrong
    launch dimensionality.
    """
    get_device, zeros = wp.get_device, wp.zeros

    def _host(device):
        return "cpu" if isinstance(device, str) and device.startswith("cuda") else device

    monkeypatch.setattr(wp, "get_device", lambda ident=None: get_device(_host(ident)))
    monkeypatch.setattr(
        wp, "zeros", lambda shape=None, dtype=float, device=None, **kwargs: zeros(shape, dtype, _host(device), **kwargs)
    )


class _NativeContactView(_NativeView):
    device = "cuda:0"

    def get_multi_implementation_specifications(self, impl, kind):
        return [
            SimpleNamespace(shape_hint=shape, dtype=dtype)
            for shape, dtype in (
                ((3, 1), wp.float32),
                ((3, 3), wp.float32),
                ((3, 3), wp.float32),
                ((3, 1), wp.float32),
                ((2,), wp.int32),
                ((2,), wp.int32),
                ((3,), wp.int64),
            )
        ]

    def get_data_multi(self, impl, indices, out):
        self.outputs = out
        self.allocated = [wp.zeros(1, dtype=wp.float32, device="cpu") for _ in range(7)]
        return out if out else self.allocated


@pytest.mark.parametrize("external", [False, True])
def test_raw_contact_read_passes_the_public_layout_to_the_engine(cpu_as_gpu, external):
    """The engine writes the public seven-output layout itself, so nothing is allocated or split here."""
    view = _NativeContactView()
    out = (
        [
            wp.zeros(spec.shape_hint, dtype=spec.dtype, device="cpu")
            for spec in view.get_multi_implementation_specifications(None, None)
        ]
        if external
        else []
    )

    result = PhysxTensorAdapter().get_data_multi(view, "raw-contact-data", out=out)

    if external:
        assert view.outputs == out
        assert all(actual is supplied for actual, supplied in zip(view.outputs, out, strict=True))
        assert all(actual is supplied for actual, supplied in zip(result, out, strict=True))
    else:
        # No buffers of the caller's: the engine view keeps its own device buffers between reads.
        assert not view.outputs
        assert all(actual is allocated for actual, allocated in zip(result, view.allocated, strict=True))


_FULL = np.arange(10, dtype=np.float32).reshape(5, 2)


class _GpuView:
    """Native view on a simulated CUDA device that records every native read."""

    device = "cuda:0"
    count = 5

    def __init__(self, requires_host: bool = False, own_buffer: bool = False) -> None:
        self.requires_host = requires_host
        self.own_buffer = own_buffer
        self.reads = []

    def get_implementation_specification(self, impl, kind):
        return SimpleNamespace(requires_host_data=self.requires_host, shape_hint=[5, 2], dtype=wp.float32)

    def get_data(self, impl, indices, out):
        self.reads.append((indices, out))
        if self.requires_host or self.own_buffer or out is None:
            return wp.array(_FULL, dtype=wp.float32, device="cpu")
        wp.copy(out, wp.array(_FULL, dtype=wp.float32, device="cpu"))
        return out


@pytest.mark.parametrize("requires_host", [False, True])
def test_gpu_read_gathers_selected_rows_and_marks_dropped(cpu_as_gpu, requires_host):
    view = _GpuView(requires_host=requires_host)
    indices = wp.array([3, 7, 1], dtype=wp.int32, device="cpu")

    result = PhysxTensorAdapter().get_data(view, "positions", indices)

    assert len(view.reads) == 1 and view.reads[0][0] is None
    values = result.numpy()
    np.testing.assert_array_equal(values[[0, 2]], _FULL[[3, 1]])
    assert np.isnan(values[1]).all()


def test_host_native_read_is_copied_to_simulation_buffer(cpu_as_gpu):
    view = _GpuView(requires_host=True)
    out = wp.empty((5, 2), dtype=wp.float32, device="cpu")

    assert PhysxTensorAdapter().get_data(view, "positions", out=out) is out
    np.testing.assert_array_equal(out.numpy(), _FULL)
    with pytest.raises(ValueError, match="dtype, size, and layout"):
        PhysxTensorAdapter().get_data(view, "positions", out=wp.empty((4, 2), dtype=wp.float32, device="cpu"))


def test_gpu_read_falls_back_when_native_returns_its_own_host_buffer(cpu_as_gpu):
    view = _GpuView(own_buffer=True)
    indices = wp.array([2], dtype=wp.int32, device="cpu")

    whole = PhysxTensorAdapter().get_data(view, "positions")
    PhysxTensorAdapter().get_data(view, "positions", indices)

    np.testing.assert_array_equal(whole.numpy(), _FULL)
    assert len(view.reads) == 3
    assert view.reads[2][0] is indices and view.reads[2][1] is None


def test_gpu_read_gathers_from_native_device_buffer(cpu_as_gpu, monkeypatch):
    import isaacsim.physics_engines.physx.impl.tensors as tensor_adapter

    native_buffer = wp.array(_FULL, dtype=wp.float32, device="cpu")
    # Mark the CPU array as device-resident so the adapter treats it as a native GPU buffer.
    # Warp reads the real device when it releases the array, so restore it after the test.
    monkeypatch.setattr(native_buffer, "device", SimpleNamespace(is_cuda=True))

    class _DeviceBufferView(_GpuView):
        def get_data(self, impl, indices, out):
            self.reads.append((indices, out))
            return native_buffer

    view = _DeviceBufferView()
    gathers = []
    monkeypatch.setattr(tensor_adapter, "_gpu_gather_rows", lambda *args, **kwargs: gathers.append(args) or "gathered")
    indices = wp.array([2], dtype=wp.int32, device="cpu")

    assert PhysxTensorAdapter().get_data(view, "positions", indices) == "gathered"
    assert len(view.reads) == 1
    assert gathers[0][0] is native_buffer and gathers[0][1] is indices


def test_float_query_payload_bypasses_entity_selection(cpu_as_gpu):
    view = _GpuView()
    points = wp.array([[0.0, 1.0, 2.0]], dtype=wp.float32, device="cpu")

    PhysxTensorAdapter().get_data(view, "sdf-and-gradients", points)

    assert len(view.reads) == 1 and view.reads[0][0] is points


@pytest.mark.parametrize(
    ("rows", "indices"),
    [(5, [0, 1, 2, 3, 4]), (2, [1, 3, 4])],
    ids=["full-width", "count-mismatch"],
)
def test_write_passes_through_without_scatter(rows, indices):
    view = _NativeView()
    data = wp.array(np.ones((rows, 2), dtype=np.float32), device="cpu")
    selection = wp.array(indices, dtype=wp.int32, device="cpu")

    PhysxTensorAdapter().set_data(view, "positions", data, selection)

    assert view.written is data
    assert view.indices is selection


class _CudaLike:
    """Report a CUDA device and stage to NumPy like a device Warp array."""

    device = SimpleNamespace(is_cuda=True)
    shape = (5, 2)

    def numpy(self):
        return _FULL


def test_host_only_write_stages_device_buffers():
    view = _NativeView()
    view.get_implementation_specification = lambda impl, kind: SimpleNamespace(requires_host_data=True)

    PhysxTensorAdapter().set_data(view, "positions", _CudaLike())

    assert view.written is _FULL


def test_shutdown_unregisters_tensor_adapter(monkeypatch):
    import isaacsim.physics_engines.physx.impl as backend
    from isaacsim.physics.manager.impl import entity_views as manager_tensors

    adapters = {"physx": PhysxTensorAdapter(), "other": PhysxTensorAdapter()}
    monkeypatch.setattr(manager_tensors, "_NATIVE_ADAPTERS", adapters)
    monkeypatch.setattr(backend, "_bindings", None)
    backend.shutdown()
    assert list(adapters) == ["physx", "other"]

    monkeypatch.setattr(backend, "_bindings", SimpleNamespace(shutdown=lambda: None))
    backend.shutdown()
    assert list(adapters) == ["other"]
