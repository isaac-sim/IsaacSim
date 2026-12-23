# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Real ONNX graphs, exact artifact bytes, CPU inference, and provider-free imports."""

from __future__ import annotations

import hashlib
import sys
from pathlib import Path

import numpy as np
import onnx
import pytest
import warp as wp
from cuda_stall import prepare_cuda_stall, stall_cuda_stream
from isaacsim.robot_motion.policy import (
    OnnxRuntimePolicyModel,
    PolicyArtifact,
    PolicyBinding,
    Term,
    WarpOnnxPolicyModel,
    bind_policy,
    load_policy_model,
)


@pytest.fixture
def artifact(tmp_path: Path) -> PolicyArtifact:
    """Create a deterministic two-layer float32 ONNX policy.

    Args:
        tmp_path: Temporary model directory.

    Returns:
        Integrity-checked ONNX artifact.
    """
    helper = onnx.helper
    weights = np.array([[1, -2], [0.5, 1], [-1, 0.25]], dtype=np.float32)
    bias = np.array([0.3, -0.2], dtype=np.float32)
    graph = helper.make_graph(
        [
            helper.make_node("MatMul", ["observations", "weight"], ["product"]),
            helper.make_node("Add", ["product", "bias"], ["sum"]),
            helper.make_node("Tanh", ["sum"], ["targets"]),
        ],
        "policy",
        [helper.make_tensor_value_info("observations", onnx.TensorProto.FLOAT, [1, 3])],
        [helper.make_tensor_value_info("targets", onnx.TensorProto.FLOAT, [1, 2])],
        initializer=[
            onnx.numpy_helper.from_array(weights, "weight"),
            onnx.numpy_helper.from_array(bias, "bias"),
        ],
    )
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)], ir_version=9)
    path = tmp_path / "policy.onnx"
    path.write_bytes(model.SerializeToString())
    return PolicyArtifact.from_files(
        str(path), "env.yaml", "io.yaml", model_sha256=hashlib.sha256(path.read_bytes()).hexdigest()
    )


def _onnxruntime_with_loadable_cuda(artifact: PolicyArtifact) -> None:
    """Skip unless ONNX Runtime can run a supported graph on its CUDA provider.

    Args:
        artifact: ONNX policy whose operators the CUDA provider supports.
    """
    ort = pytest.importorskip("onnxruntime")
    if "CUDAExecutionProvider" not in ort.get_available_providers():
        pytest.skip("requires the ONNX Runtime CUDA distribution")
    # The distribution lists its provider even when the provider's CUDA libraries cannot load.
    session = ort.InferenceSession(artifact.model_path, providers=["CUDAExecutionProvider"])
    if "CUDAExecutionProvider" not in session.get_providers():
        pytest.skip("requires CUDA libraries that the ONNX Runtime CUDA provider can load")


@pytest.mark.parametrize(
    ("provider", "module", "requirement"),
    [
        (WarpOnnxPolicyModel, "warp_nn", r"isaacsim-robot-motion\[policy\]"),
        (OnnxRuntimePolicyModel, "onnxruntime", "policy-onnx"),
    ],
)
def test_missing_provider_reports_installation_requirement(
    provider: type, module: str, requirement: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Report the selected extra when an optional executor is missing.

    Args:
        provider: Public model provider to construct.
        module: Package to hide.
        requirement: Expected optional-extra installation guidance.
        monkeypatch: Temporary import-state fixture.
    """
    monkeypatch.setitem(sys.modules, module, None)
    interface = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("b", "a")),)),
        robot_joint_space=("a", "b"),
    )
    with pytest.raises(ImportError, match=requirement):
        provider(None, interface)


@pytest.mark.parametrize("runtime", ["warp-nn", "onnxruntime"])
def test_onnx_cpu_matches_reference_and_owns_stable_output(artifact: PolicyArtifact, runtime: str) -> None:
    """Exercise real CPU inference, shared output lifetime, reset, and input validation.

    Args:
        artifact: Deterministic local ONNX fixture.
        runtime: Provider under test.
    """
    if runtime == "onnxruntime":
        pytest.importorskip("onnxruntime")
    interface = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("b", "a")),)),
        robot_joint_space=("a", "b"),
    )
    model = load_policy_model(artifact, interface, runtime=runtime)
    generator = np.random.default_rng(23)
    pointer = None
    try:
        for _ in range(8):
            values = generator.normal(size=(1, 3)).astype(np.float32)
            observation = wp.array(values, dtype=wp.float32, device="cpu")
            result = model(observation)
            copied = wp.clone(result)
            expected = np.tanh(values @ np.array([[1, -2], [0.5, 1], [-1, 0.25]]) + [0.3, -0.2])
            np.testing.assert_allclose(copied.numpy(), expected, rtol=2e-5, atol=2e-5)
            assert result.ptr == pointer if pointer is not None else True
            pointer = result.ptr
            model.reset()
        with pytest.raises(ValueError, match="layout"):
            model(wp.zeros((1, 4), dtype=wp.float32, device="cpu"))
        with pytest.raises(ValueError, match="device"):
            model(wp.zeros((1, 3), dtype=wp.float64, device="cpu"))
    finally:
        model.close()
        model.close()
    np.testing.assert_allclose(copied.numpy(), expected, rtol=2e-5, atol=2e-5)
    with pytest.raises(RuntimeError, match="closed"):
        model.reset()
    with pytest.raises(RuntimeError, match="closed"):
        model(observation)


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
@pytest.mark.parametrize("runtime", ["warp-nn", "onnxruntime"])
def test_cuda_matches_cpu_across_caller_streams(artifact: PolicyArtifact, runtime: str) -> None:
    """Preserve CUDA output ordering and storage across consecutive inference calls.

    Args:
        artifact: Verified tiny ONNX fixture.
        runtime: ONNX executor to validate.
    """
    if runtime == "onnxruntime":
        _onnxruntime_with_loadable_cuda(artifact)
    binding = PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("b", "a")),))
    cpu = bind_policy(binding, robot_joint_space=("a", "b"))
    gpu = bind_policy(binding, robot_joint_space=("a", "b"), device="cuda:0")
    reference = load_policy_model(artifact, cpu, runtime=runtime)
    model = load_policy_model(artifact, gpu, runtime=runtime)
    streams = [wp.Stream(gpu.device), wp.Stream(gpu.device)]
    values = [wp.array([[index + 0.2, 0.1, -0.2]], dtype=wp.float32, device="cpu") for index in range(4)]
    expected = [reference(value).numpy().copy() for value in values]
    sources = [value.to(gpu.device) for value in values]
    inputs = [wp.zeros_like(source) for source in sources]
    outputs = [wp.empty((1, 2), dtype=wp.float32, device=gpu.device) for _ in values]
    scratch = [prepare_cuda_stall(gpu.device) for _ in streams]
    try:
        # Warm the consumer before queuing the work we want to overlap.
        wp.copy(outputs[0], model(sources[0]))
        wp.synchronize_device(gpu.device)
        for index, (source, observation, output) in enumerate(zip(sources, inputs, outputs, strict=True)):
            stream_index = index % len(streams)
            with wp.ScopedStream(streams[stream_index], sync_enter=False, sync_exit=False):
                # Both address reuse and producer readiness must be correct even when prior
                # work on a caller has not completed by the time inference is submitted.
                stall_cuda_stream(25_000_000, scratch[stream_index])
                wp.copy(observation, source)
                result = model(observation)
                assert result.device == gpu.device
                stall_cuda_stream(125_000_000, scratch[stream_index])
                wp.copy(output, result)
        model.reset()
    finally:
        model.close()
        reference.close()
    for copy, reference_value in zip(outputs, expected, strict=True):
        np.testing.assert_allclose(copy.numpy(), reference_value, rtol=2e-5, atol=2e-5)


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
@pytest.mark.parametrize("runtime", ["warp-nn", "onnxruntime"])
def test_cuda_close_releases_the_provider_after_pending_inference(
    artifact: PolicyArtifact, runtime: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Finish inference that is still queued before close releases the provider.

    Args:
        artifact: Verified tiny ONNX fixture.
        runtime: ONNX executor to validate.
        monkeypatch: Observes the provider release.
    """
    if runtime == "onnxruntime":
        _onnxruntime_with_loadable_cuda(artifact)
    binding = PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("b", "a")),))
    gpu = bind_policy(binding, robot_joint_space=("a", "b"), device="cuda:0")
    model = load_policy_model(artifact, gpu, runtime=runtime)
    observation = wp.array([[0.2, 0.1, -0.2]], dtype=wp.float32, device=gpu.device)
    scratch = prepare_cuda_stall(gpu.device)
    caller = wp.Stream(gpu.device)
    released = []
    release = model._release_provider
    try:
        # The first inference can block the host for as long as a stall.
        model(observation)
        wp.synchronize_device(gpu.device)
        with wp.ScopedStream(caller, sync_enter=False, sync_exit=False):
            stall = stall_cuda_stream(250_000_000, scratch)
            model(observation)

        def release_after_checking() -> None:
            # The stall has ended only if close waited for the inference queued behind it.
            released.append(stall.is_complete)
            release()

        monkeypatch.setattr(model, "_release_provider", release_after_checking)
    finally:
        model.close()
    assert released == [True]


@pytest.mark.parametrize("runtime", ["warp-nn", "onnxruntime"])
def test_onnx_integrity_and_interface_rejected_before_execution(artifact: PolicyArtifact, runtime: str) -> None:
    """Reject model/layout mismatches and changed model bytes during construction.

    Args:
        artifact: Deterministic local ONNX fixture.
        runtime: Provider under test.
    """
    if runtime == "onnxruntime":
        pytest.importorskip("onnxruntime")
    interface = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 1, ("a",)),)),
        robot_joint_space=("a",),
    )
    with pytest.raises(ValueError, match="shape"):
        load_policy_model(artifact, interface, runtime=runtime)
    Path(artifact.model_path).write_bytes(b"changed after the expected digest was recorded")
    with pytest.raises(ValueError, match="SHA-256"):
        load_policy_model(artifact, interface, runtime=runtime)


@pytest.mark.parametrize("runtime", ["warp-nn", "onnxruntime"])
def test_onnx_rejects_noncontiguous_inputs(artifact: PolicyArtifact, runtime: str) -> None:
    """All providers reject borrowed strided input rather than reinterpret its pointer.

    Args:
        artifact: Verified tiny ONNX fixture.
        runtime: CPU executor to validate.
    """
    if runtime == "onnxruntime":
        pytest.importorskip("onnxruntime")
    interface = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("a", "b")),)),
        robot_joint_space=("a", "b"),
    )
    model = load_policy_model(artifact, interface, runtime=runtime)
    try:
        for observation in (None, np.zeros((1, 3)), wp.zeros((1, 6), device="cpu")[:, ::2]):
            with pytest.raises(ValueError, match="layout"):
                model(observation)
    finally:
        model.close()


def test_onnxruntime_rejects_unavailable_cpu_provider(
    artifact: PolicyArtifact, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Require the explicitly selected execution provider before constructing a session.

    Args:
        artifact: Verified tiny ONNX fixture.
        monkeypatch: Temporarily hide CPUExecutionProvider.
    """
    ort = pytest.importorskip("onnxruntime")
    monkeypatch.setattr(ort, "get_available_providers", lambda: ["CUDAExecutionProvider"])
    interface = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("a", "b")),)),
        robot_joint_space=("a", "b"),
    )
    with pytest.raises(RuntimeError, match="CPU execution is unavailable"):
        load_policy_model(artifact, interface, runtime="onnxruntime")


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_onnxruntime_cuda_does_not_fall_back_to_cpu(artifact: PolicyArtifact, monkeypatch: pytest.MonkeyPatch) -> None:
    """Refuse a session if CUDA is missing or session initialization drops CUDA."""
    ort = pytest.importorskip("onnxruntime")
    interface = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("b", "a")),)),
        robot_joint_space=("a", "b"),
        device="cuda:0",
    )
    monkeypatch.setattr(ort, "get_available_providers", lambda: ["CPUExecutionProvider"])
    with pytest.raises(RuntimeError, match="CUDA execution is unavailable"):
        load_policy_model(artifact, interface, runtime="onnxruntime", device="cuda:0")

    class CpuSession:
        def __init__(self, *_args: object, **_kwargs: object) -> None:
            assert _kwargs["enable_fallback"] is False

        def get_providers(self) -> list[str]:
            return ["CPUExecutionProvider"]

    monkeypatch.setattr(ort, "get_available_providers", lambda: ["CUDAExecutionProvider", "CPUExecutionProvider"])
    monkeypatch.setattr(ort, "InferenceSession", CpuSession)
    with pytest.raises(RuntimeError, match="did not load CUDAExecutionProvider"):
        load_policy_model(artifact, interface, runtime="onnxruntime", device="cuda:0")


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_onnxruntime_cuda_rejects_graphs_that_need_cpu_nodes(
    artifact: PolicyArtifact, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Reject implicit CPU node placement even when the CUDA provider loads."""
    # The provider loads for a supported graph, so the rejection below is about this graph.
    _onnxruntime_with_loadable_cuda(artifact)
    from onnxruntime.capi.onnxruntime_pybind11_state import Fail

    helper = onnx.helper
    graph = helper.make_graph(
        [helper.make_node("Unique", ["observations"], ["targets"], axis=1)],
        "cpu_only_node",
        [helper.make_tensor_value_info("observations", onnx.TensorProto.FLOAT, [1, 3])],
        [helper.make_tensor_value_info("targets", onnx.TensorProto.FLOAT, [1, "count"])],
    )
    path = tmp_path / "cpu_only.onnx"
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)], ir_version=9)
    helper.set_model_props(model, {"ort_config": '{"session_options":{"intra_op_num_threads":1}}'})
    monkeypatch.delenv("ORT_LOAD_CONFIG_FROM_MODEL", raising=False)
    path.write_bytes(model.SerializeToString())
    cpu_only = PolicyArtifact.from_files(str(path), "env.yaml", "io.yaml")
    interface = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 1, ("a",)),)),
        robot_joint_space=("a", "b"),
        device="cuda:0",
    )
    with pytest.raises(Fail, match="fallback to CPU EP"):
        load_policy_model(cpu_only, interface, runtime="onnxruntime", device="cuda:0")
    monkeypatch.setenv("ORT_LOAD_CONFIG_FROM_MODEL", "1")
    with pytest.raises(RuntimeError, match="Unset ORT_LOAD_CONFIG_FROM_MODEL"):
        load_policy_model(cpu_only, interface, runtime="onnxruntime", device="cuda:0")
