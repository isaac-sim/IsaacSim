# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate TorchScript admission, numerical behavior, integrity, and lifecycle."""

from __future__ import annotations

import hashlib
from pathlib import Path

import numpy as np
import pytest
import warp as wp
from cuda_stall import prepare_cuda_stall, stall_cuda_stream
from isaacsim.robot_motion.policy import (
    PolicyArtifact,
    PolicyBinding,
    Term,
    bind_policy,
    load_policy_model,
)


def _compare(artifact: PolicyArtifact, binding: PolicyBinding, names: tuple[str, ...]) -> None:
    """Compare prepared CPU inference with eager Torch and exercise borrowed storage.

    Args:
        artifact: Verified TorchScript policy.
        binding: Input and action semantics.
        names: Articulation joint order.
    """
    import torch

    interface = bind_policy(binding, robot_joint_space=names)
    reference = torch.jit.load(artifact.model_path, map_location="cpu").eval()
    model = load_policy_model(artifact, interface, runtime="torch")
    pointer = None
    try:
        for value in (0.0, 0.25, -0.75, 1.0):
            observation = wp.full((1, interface.observation_width), value, dtype=wp.float32, device="cpu")
            output = model(observation)
            copied = wp.clone(output)
            assert output.device.is_cpu
            assert output.is_contiguous
            if pointer is not None:
                assert pointer == output.ptr
            pointer = output.ptr
            with torch.inference_mode():
                expected = reference(wp.to_torch(observation)).numpy()
            np.testing.assert_allclose(copied.numpy(), expected, rtol=2e-5, atol=2e-5)
            model.reset()
        for invalid in (
            None,
            np.zeros((1, 3)),
            wp.zeros((1, 4), device="cpu"),
            wp.zeros((1, 3), dtype=wp.float64, device="cpu"),
            wp.zeros((1, 6), device="cpu")[:, ::2],
        ):
            with pytest.raises(ValueError, match="layout|device"):
                model(invalid)
    finally:
        model.close()
        model.close()
    np.testing.assert_allclose(copied.numpy(), expected, rtol=2e-5, atol=2e-5)
    with pytest.raises(RuntimeError, match="closed"):
        model(observation)
    with pytest.raises(RuntimeError, match="closed"):
        model.reset()


@pytest.fixture
def torch_artifact(tmp_path: Path) -> PolicyArtifact:
    """Create a verified TorchScript policy with three inputs and two outputs.

    Args:
        tmp_path: Isolated temporary directory supplied by pytest.

    Returns:
        Verified artifact with model bytes and descriptor paths.
    """
    torch = pytest.importorskip("torch")
    torch.manual_seed(12)
    model = torch.nn.Sequential(torch.nn.Linear(3, 8), torch.nn.ELU(), torch.nn.Linear(8, 2)).eval()
    path = tmp_path / "policy.pt"
    torch.jit.script(model).save(str(path))
    return PolicyArtifact.from_files(
        str(path), "env.yaml", "io.yaml", model_sha256=hashlib.sha256(path.read_bytes()).hexdigest()
    )


def test_torch_cpu_matches_eager(torch_artifact: PolicyArtifact) -> None:
    """Retain stable CPU output buffers for a real TorchScript graph."""
    binding = PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("b", "a")),))
    _compare(torch_artifact, binding, ("a", "b"))


@pytest.mark.parametrize("device,alias", [("cpu", "cpu:0"), ("cuda:0", "cuda")])
def test_torch_accepts_alias_for_bound_device(tmp_path: Path, device: str, alias: str) -> None:
    """Keep explicit equivalent device constants valid during graph admission."""
    torch = pytest.importorskip("torch")
    if device == "cuda:0" and not (wp.is_cuda_available() and torch.cuda.is_available()):
        pytest.skip("requires CUDA in both Warp and Torch")

    class Network(torch.nn.Module):
        def __init__(self) -> None:
            super().__init__()
            self.alias = alias

        def forward(self, x: torch.Tensor) -> torch.Tensor:
            return x + torch.zeros_like(x, device=self.alias)

    path = tmp_path / "alias.pt"
    torch.jit.script(Network()).save(str(path))
    artifact = PolicyArtifact.from_files(
        str(path), "env.yaml", "io.yaml", model_sha256=hashlib.sha256(path.read_bytes()).hexdigest()
    )
    names = ("a", "b", "c")
    binding = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 3, names),)),
        robot_joint_space=names,
        device=device,
    )
    model = load_policy_model(artifact, binding, runtime="torch")
    try:
        sample = wp.array([[0.2, 1.0, -0.5]], dtype=wp.float32, device=device)
        np.testing.assert_array_equal(model(sample).numpy(), sample.numpy())
    finally:
        model.close()


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_torch_cuda_orders_inference_and_borrowed_actions(torch_artifact: PolicyArtifact) -> None:
    """CUDA graph replay preserves producer and consumer ordering on two caller streams."""
    torch = pytest.importorskip("torch")
    if not torch.cuda.is_available():
        pytest.skip("requires a CUDA-enabled Torch wheel")
    binding = PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("b", "a")),))
    interface = bind_policy(binding, robot_joint_space=("a", "b"), device="cuda:0")
    reference = torch.jit.load(torch_artifact.model_path, map_location="cpu").eval()
    host = np.arange(12, dtype=np.float32).reshape(4, 1, 3) / 5
    with torch.inference_mode():
        expected = [reference(torch.from_numpy(row)).numpy() for row in host]
    device = interface.device
    model = load_policy_model(torch_artifact, interface, runtime="torch")
    streams = [wp.Stream(device), wp.Stream(device)]
    scratch = [prepare_cuda_stall(device) for _ in streams]
    sources = [wp.array(row, dtype=wp.float32, device=device) for row in host]
    observations = [wp.zeros_like(source) for source in sources]
    outputs = [wp.empty((1, 2), dtype=wp.float32, device=device) for _ in sources]
    try:
        with pytest.raises(ValueError, match="layout or device"):
            model(wp.zeros((1, 3), dtype=wp.float32, device="cpu"))
        wp.copy(outputs[0], model(sources[0]))
        wp.synchronize_device(device)
        pointer = None
        for index, (source, observation, output) in enumerate(zip(sources, observations, outputs, strict=True)):
            caller = index % len(streams)
            with wp.ScopedStream(streams[caller], sync_enter=False, sync_exit=False):
                stall_cuda_stream(25_000_000, scratch[caller])
                wp.copy(observation, source)
                action = model(observation)
                assert action.device == device
                if pointer is None:
                    pointer = action.ptr
                assert action.ptr == pointer
                stall_cuda_stream(125_000_000, scratch[caller])
                wp.copy(output, action)
        model.reset()
    finally:
        model.close()
        model.close()
    for output, reference_value in zip(outputs, expected, strict=True):
        np.testing.assert_allclose(output.numpy(), reference_value, rtol=2e-5, atol=2e-5)
    with pytest.raises(RuntimeError, match="closed"):
        model(observations[0])


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device")
def test_torch_cuda_close_releases_the_graph_after_pending_inference(
    torch_artifact: PolicyArtifact, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Finish inference that is still queued before close releases the captured graph.

    Args:
        torch_artifact: Verified tiny TorchScript fixture.
        monkeypatch: Observes the provider release.
    """
    torch = pytest.importorskip("torch")
    if not torch.cuda.is_available():
        pytest.skip("requires a CUDA-enabled Torch wheel")
    binding = PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("b", "a")),))
    interface = bind_policy(binding, robot_joint_space=("a", "b"), device="cuda:0")
    model = load_policy_model(torch_artifact, interface, runtime="torch")
    observation = wp.array([[0.2, 0.1, -0.2]], dtype=wp.float32, device=interface.device)
    scratch = prepare_cuda_stall(interface.device)
    caller = wp.Stream(interface.device)
    released = []
    release = model._release_provider
    try:
        # The first inference can block the host for as long as a stall.
        model(observation)
        wp.synchronize_device(interface.device)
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


@pytest.mark.skipif(not wp.is_cuda_available(), reason="requires a CUDA device for the binding")
def test_torch_cuda_requires_cuda_enabled_torch(monkeypatch: pytest.MonkeyPatch) -> None:
    """A CPU-only Torch install cannot execute a CUDA binding or fall back to CPU."""
    torch = pytest.importorskip("torch")
    monkeypatch.setattr(torch.cuda, "is_available", lambda: False)
    binding = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("b", "a")),)),
        robot_joint_space=("a", "b"),
        device="cuda:0",
    )
    artifact = PolicyArtifact.from_files("unused.pt", "env.yaml", "io.yaml", model_sha256="0" * 64)
    with pytest.raises(RuntimeError, match="CUDA-enabled Torch"):
        load_policy_model(artifact, binding, runtime="torch")


@pytest.mark.parametrize("submodule", [False, True])
@pytest.mark.parametrize("assignment", [False, True])
def test_torch_rejects_persistent_mutation_without_reset(tmp_path: Path, submodule: bool, assignment: bool) -> None:
    """Inspect forward, including called modules, before warmup can change persistent state.

    Args:
        tmp_path: Temporary model artifact directory.
        submodule: Whether the mutating module is nested.
        assignment: Whether forward replaces a buffer instead of writing through its view.
    """
    torch = pytest.importorskip("torch")

    class Counter(torch.nn.Module):
        def __init__(self) -> None:
            super().__init__()
            self.register_buffer("count", torch.zeros(1))
            self.assignment = assignment

        def forward(self, x: torch.Tensor) -> torch.Tensor:
            if self.assignment:
                self.count = self.count + 1.0
            else:
                alias = self.count.view(1)
                alias.add_(1.0)
            return x + self.count

    network = torch.nn.Sequential(Counter()) if submodule else Counter()
    path = tmp_path / "stateful.pt"
    torch.jit.script(network).save(str(path))
    artifact = PolicyArtifact.from_files(
        str(path), "env.yaml", "io.yaml", model_sha256=hashlib.sha256(path.read_bytes()).hexdigest()
    )
    interface = bind_policy(
        PolicyBinding((Term("joint_pos", 1, ("a",)),), (Term("joint_position", 1, ("a",)),)),
        robot_joint_space=("a",),
    )
    # Alias analysis cannot separate an attribute write from an input write; report the persistent state.
    with pytest.raises(ValueError, match="stateful") as error:
        model = load_policy_model(artifact, interface, runtime="torch")
        model.close()
    assert "inputs" not in str(error.value)


def test_torch_allows_readonly_buffers_and_local_inplace_activation(tmp_path: Path) -> None:
    """Stateless models may read constants and mutate invocation-local intermediates.

    Args:
        tmp_path: Temporary verified model directory.
    """
    torch = pytest.importorskip("torch")

    class Network(torch.nn.Module):
        def __init__(self) -> None:
            super().__init__()
            self.register_buffer("offset", torch.tensor([1.0, -0.5, 0.2]))

        def forward(self, x: torch.Tensor) -> torch.Tensor:
            return (x + self.offset).relu_()[:, :2]

    path = tmp_path / "policy.pt"
    torch.jit.script(Network()).save(str(path))
    artifact = PolicyArtifact.from_files(
        str(path), "env.yaml", "io.yaml", model_sha256=hashlib.sha256(path.read_bytes()).hexdigest()
    )
    binding = PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("a", "b")),))
    _compare(artifact, binding, ("a", "b"))


def test_torch_integrity_precedes_deserialization(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Changed bytes must never reach Torch's deserializer.

    Args:
        tmp_path: Temporary model directory.
        monkeypatch: Temporary deserializer replacement.
    """
    torch = pytest.importorskip("torch")
    path = tmp_path / "policy.pt"
    path.write_bytes(b"expected")
    artifact = PolicyArtifact.from_files(
        str(path), "env.yaml", "io.yaml", model_sha256=hashlib.sha256(b"expected").hexdigest()
    )
    path.write_bytes(b"changed")

    def forbidden(*args: object, **kwargs: object) -> None:
        raise AssertionError("Unverified model reached deserialization")

    monkeypatch.setattr(torch.jit, "load", forbidden)
    interface = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 1, ("a",)),)), robot_joint_space=("a",)
    )
    with pytest.raises(ValueError, match="SHA-256"):
        load_policy_model(artifact, interface, runtime="torch")


@pytest.mark.parametrize("kind", ["random", "input-write", "reset", "tuple", "dtype", "shape", "device"])
def test_torch_rejects_unsupported_exports(tmp_path: Path, kind: str) -> None:
    """Reject nondeterminism, persistent state, and incompatible outputs at preparation.

    Args:
        tmp_path: Temporary export directory.
        kind: Unsupported behavior to export.
    """
    torch = pytest.importorskip("torch")

    class Network(torch.nn.Module):
        def __init__(self) -> None:
            super().__init__()
            self.kind = kind

        def forward(self, x: torch.Tensor) -> torch.Tensor:
            if self.kind == "random":
                return x + torch.rand_like(x)
            if self.kind == "input-write":
                return x.add_(1.0)
            if self.kind == "device":
                return x.to("cuda").cpu()
            if self.kind == "dtype":
                return x.double()
            if self.kind == "shape":
                return x[:, :2]
            return x

    class Reset(Network):
        @torch.jit.export
        def reset(self) -> None:
            self.kind = "changed"

    class TupleOutput(torch.nn.Module):
        def forward(self, x: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
            return x, x

    network = Reset() if kind == "reset" else TupleOutput() if kind == "tuple" else Network()
    path = tmp_path / "unsupported.pt"
    torch.jit.script(network).save(str(path))
    artifact = PolicyArtifact.from_files(
        str(path), "env.yaml", "io.yaml", model_sha256=hashlib.sha256(path.read_bytes()).hexdigest()
    )
    names = ("a", "b", "c")
    interface = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 3, names),)), robot_joint_space=names
    )
    causes = {
        "random": "aten::rand_like",
        "input-write": "inputs",
        "reset": "no-op reset",
        "tuple": "output",
        "dtype": "output",
        "shape": "output",
        "device": "Model constants must be on cpu",
    }
    with pytest.raises(ValueError, match=causes[kind]):
        model = load_policy_model(artifact, interface, runtime="torch")
        model.close()


def test_torchscript_requires_trusted_digest() -> None:
    """Require a trusted hash before describing executable TorchScript, without importing Torch."""
    with pytest.raises(ValueError, match="trusted"):
        PolicyArtifact.from_files("policy.pt", "env.yaml", "io.yaml")
    artifact = PolicyArtifact.from_files("policy.pt", "env.yaml", "io.yaml", model_sha256="A" * 64)
    assert artifact.format == "torchscript"
    assert artifact.model_sha256 == "a" * 64


@pytest.mark.parametrize(
    "format,runtime",
    [("onnx", "torch"), ("torchscript", "onnxruntime"), ("torchscript", "warp-nn"), ("onnx", "unknown")],
)
def test_factory_rejects_unsupported_pairs_without_imports(format: str, runtime: str) -> None:
    """Reject unsupported pairings without selecting another provider or opening files.

    Args:
        format: Artifact format to pair.
        runtime: Explicit provider selection.
    """
    artifact = PolicyArtifact("missing.model", "env.yaml", format, "io.yaml", model_sha256="a" * 64)
    interface = bind_policy(
        PolicyBinding((Term("base_lin_vel", 3),), (Term("joint_position", 2, ("a", "b")),)),
        robot_joint_space=("a", "b"),
    )
    with pytest.raises(ValueError, match="Unsupported model format/runtime"):
        load_policy_model(artifact, interface, runtime=runtime)


def test_missing_torch_reports_its_extra(monkeypatch: pytest.MonkeyPatch) -> None:
    """Constructing TorchScript without Torch names only the selected optional extra.

    Args:
        monkeypatch: Temporarily hide Torch's top-level import.
    """
    import sys

    from isaacsim.robot_motion.policy import TorchScriptPolicyModel

    monkeypatch.setitem(sys.modules, "torch", None)
    with pytest.raises(ImportError, match="policy-torch"):
        TorchScriptPolicyModel(None, None)
