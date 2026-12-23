# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Optional CPU and CUDA inference through Warp-NN or ONNX Runtime."""

from __future__ import annotations

import io
import os
from types import ModuleType

import warp as wp
from isaacsim.common.profiling import ovpc

from .binding import BoundPolicy
from .dependencies import require_package
from .model_base import StreamPolicyModel
from .spec import PolicyArtifact


def _read_onnx(artifact: PolicyArtifact, interface: BoundPolicy, extra: str) -> tuple[bytes, str, str]:
    """Validate a self-contained, single-input/output float32 model during preparation.

    Args:
        artifact: Integrity-checked local deployment files.
        interface: Prepared feature widths and device.
        extra: Installation extra named in a missing-dependency error.

    Returns:
        Verified model bytes, input name, and output name.

    Raises:
        ImportError: ONNX is not installed; the message names ``extra``.
        ModuleNotFoundError: A dependency of ONNX is absent.
        ValueError: The artifact, its digest, external tensors, or input/output interface is unsupported.
        onnx.checker.ValidationError: The ONNX model is malformed.
    """
    onnx = require_package("onnx", extra)
    if artifact.format != "onnx":
        raise ValueError("ONNX runtimes require an ONNX artifact.")
    data = artifact.read_model()
    model = onnx.load_model_from_string(data)
    if any(tensor.data_location == onnx.TensorProto.EXTERNAL for tensor in model.graph.initializer):
        raise ValueError(
            "Prepare a self-contained ONNX file with embedded, verified external tensors before deployment."
        )
    onnx.checker.check_model(model)
    constants = {tensor.name for tensor in model.graph.initializer}
    inputs = [value for value in model.graph.input if value.name not in constants]
    outputs = list(model.graph.output)
    if len(inputs) != 1 or len(outputs) != 1:
        raise ValueError("The ONNX policy must have one observation input and one action output.")
    for value, width in ((inputs[0], interface.observation_width), (outputs[0], interface.action_width)):
        tensor = value.type.tensor_type
        if tensor.elem_type != onnx.TensorProto.FLOAT or len(tensor.shape.dim) != 2:
            raise ValueError("ONNX policy inputs and outputs must be rank-two float32 tensors.")
        for dimension, expected in zip(tensor.shape.dim, (1, width), strict=True):
            if dimension.HasField("dim_value") and dimension.dim_value != expected:
                raise ValueError(f"ONNX tensor {value.name!r} does not match the bound policy shape (1, {width}).")
    return data, inputs[0].name, outputs[0].name


class WarpOnnxPolicyModel(StreamPolicyModel):
    """Execute supported ONNX operators through Warp-NN on CPU or CUDA.

    Warp-NN parses the verified model bytes directly rather than executing through
    Microsoft ONNX Runtime. Output storage is borrowed until the next call.
    CUDA execution orders consumption on the invoking Warp stream. Keep externally
    owned input storage alive until work on that stream has completed.

    Args:
        artifact: Local self-contained ONNX model and deployment configuration.
        interface: Fixed observation/action widths and device.

    Raises:
        ImportError: Warp-NN or ONNX is not installed; install the ``policy`` extra.
        ModuleNotFoundError: A dependency of Warp-NN or ONNX is absent.
        ValueError: The model digest does not match or the model is
            not a self-contained ONNX graph with one compatible float32 input and output.
        onnx.checker.ValidationError: The ONNX model is malformed.
        NotImplementedError: Warp-NN does not support an operator in the model.

    Example:
        >>> model = WarpOnnxPolicyModel(artifact, interface)
        >>> action = model(observation)
    """

    def __init__(self, artifact: PolicyArtifact, interface: BoundPolicy) -> None:
        require_package("warp_nn", "policy")
        from warp_nn.runtime import OnnxRuntime

        self._prepare(interface)
        data, self._input_name, self._output_name = _read_onnx(artifact, interface, "policy")
        self._network = self._graph = self._graph_output = None
        if self._work is None:
            self._network = OnnxRuntime(io.BytesIO(data), device=self.device)
            self._run()
        else:
            try:
                with self._work.activate():
                    self._network = OnnxRuntime(io.BytesIO(data), device=self.device)
                    self._capture_graph()
            except BaseException:
                self.close()
                raise

    @ovpc.profile(
        name="WarpOnnxPolicyModel.capture_graph",
        category="isaacsim.robot_motion.policy",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def _capture_graph(self) -> None:
        """Warm the CUDA executor and capture inference with fixed input and output buffers."""
        self._run()
        wp.synchronize_stream(self._work.stream)
        with wp.ScopedCapture(stream=self._work.stream) as capture:
            self._graph_output = self._evaluate_network()
            wp.copy(self._output, self._graph_output)
        self._graph = capture.graph

    def _evaluate_network(self) -> wp.array:
        """Return the network result for the fixed input."""
        return self._network({self._input_name: self._input})[self._output_name]

    def _infer(self) -> wp.array:
        """Return the network output, replaying the fixed CUDA graph when prepared."""
        if self._graph is not None:
            wp.capture_launch(self._graph, stream=self._work.stream)
            return self._output
        return self._evaluate_network()

    def _release_provider(self) -> None:
        """Release the network and its graph after pending device access completes."""
        self._graph = self._graph_output = self._network = None


class OnnxRuntimePolicyModel(StreamPolicyModel):
    """Execute a verified ONNX policy with CPU or CUDA I/O binding.

    The executor binds its own buffers to the provider selected by the interface device.
    CUDA work is ordered with the invoking Warp stream, and graphs that require CPU
    execution are rejected. Keep externally owned inputs alive until work on that stream
    has completed. The output buffer is borrowed until the next call or close.

    Args:
        artifact: Local self-contained ONNX model and deployment configuration.
        interface: Fixed observation/action widths and device.

    Raises:
        ImportError: ONNX Runtime or ONNX is not installed; install ``policy-onnx`` for
            CPU or ``policy-onnx-cuda`` for CUDA.
        ModuleNotFoundError: A dependency of ONNX Runtime or ONNX is absent.
        ValueError: The model digest does not match, or the model is
            not a self-contained ONNX graph with one compatible float32 input and output.
        onnx.checker.ValidationError: The ONNX model is malformed.
        RuntimeError: ONNX Runtime did not make the required execution provider available,
            or model-supplied session configuration is enabled in the environment.
        Exception: ONNX Runtime cannot create or run the session. Its error types, such as
            ``Fail`` or ``NotImplemented``, are defined in
            ``onnxruntime.capi.onnxruntime_pybind11_state`` and derive directly from ``Exception``.
    """

    def __init__(self, artifact: PolicyArtifact, interface: BoundPolicy) -> None:
        extra = "policy-onnx-cuda" if interface.device.is_cuda else "policy-onnx"
        ort = require_package("onnxruntime", extra)
        if os.environ.get("ORT_LOAD_CONFIG_FROM_MODEL") == "1":
            raise RuntimeError("Unset ORT_LOAD_CONFIG_FROM_MODEL: ONNX policies require explicit session options.")
        data, input_name, output_name = _read_onnx(artifact, interface, extra)
        provider = "CUDAExecutionProvider" if interface.device.is_cuda else "CPUExecutionProvider"
        if provider not in ort.get_available_providers():
            if interface.device.is_cuda:
                raise RuntimeError(
                    "ONNX Runtime CUDA execution is unavailable. Install the policy-onnx-cuda extra "
                    "instead of policy-onnx and make its CUDA libraries available."
                )
            raise RuntimeError("ONNX Runtime CPU execution is unavailable.")
        self._prepare(interface)
        self._session = self._io = self._run_options = None
        try:
            if self._work is None:
                self._prepare_session(ort, data, input_name, output_name, provider)
            else:
                with self._work.activate():
                    self._prepare_session(ort, data, input_name, output_name, provider)
        except BaseException:
            self.close()
            raise

    def _prepare_session(self, ort: ModuleType, data: bytes, input_name: str, output_name: str, provider: str) -> None:
        import numpy as np

        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        device_type, ordinal = "cpu", 0
        providers: list[str | tuple[str, dict[str, str]]] = [provider]
        if self._work is not None:
            device_type, ordinal = "cuda", self.device.ordinal
            options.add_session_config_entry("session.disable_cpu_ep_fallback", "1")
            providers = [
                (
                    provider,
                    {
                        "device_id": str(ordinal),
                        "user_compute_stream": str(self._work.stream.cuda_stream),
                        "use_tf32": "0",
                    },
                )
            ]
            self._run_options = ort.RunOptions()
            # DeviceWork orders input producers and output consumers on this stream.
            self._run_options.add_run_config_entry("disable_synchronize_execution_providers", "1")
        # Embedded model configuration must not override provider selection or fallback policy.
        self._session = ort.InferenceSession(
            data, sess_options=options, providers=providers, enable_fallback=False, read_config_from_model=False
        )
        active = self._session.get_providers()
        if active != [provider] and not (self.device.is_cuda and active == [provider, "CPUExecutionProvider"]):
            raise RuntimeError(f"ONNX Runtime did not load {provider} for {self.device}.")
        self._io = self._session.io_binding()
        self._io.bind_input(input_name, device_type, ordinal, np.float32, self._input.shape, self._input.ptr)
        self._io.bind_output(output_name, device_type, ordinal, np.float32, self._output.shape, self._output.ptr)
        self._run()

    @ovpc.profile(
        name="OnnxRuntimePolicyModel._infer",
        category="isaacsim.robot_motion.policy",
        modes=ovpc.InstrumentationMode.NVTX | ovpc.InstrumentationMode.RECORD,
    )
    def _infer(self) -> wp.array:
        """Submit ONNX Runtime inference into the bound action buffer.

        Returns:
            The prepared device output buffer.
        """
        self._session.run_with_iobinding(self._io, self._run_options)
        return self._output

    def _release_provider(self) -> None:
        """Release I/O bindings before their session and shared buffers."""
        self._io = self._session = self._run_options = None
