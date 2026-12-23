# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Optional CPU or CUDA inference for trusted feed-forward TorchScript exports."""

from __future__ import annotations

import io

import warp as wp
from isaacsim.common.profiling import ovpc

from .binding import BoundPolicy
from .dependencies import require_package
from .model_base import StreamPolicyModel
from .spec import PolicyArtifact


def _freeze_feed_forward(policy: object, torch: object, device: object) -> object:
    """Freeze and admit only a deterministic graph with no persistent writes.

    Freezing inlines module calls and constant parameters, but retains mutable
    module attributes. Reject those attributes and unresolved calls, then use
    Torch's alias analysis to detect writes through views of constants or inputs.
    Local in-place activations remain valid: they do not survive an invocation.
    This is an admission contract, not a sandbox for untrusted TorchScript.

    Args:
        policy: Verified, deserialized module in evaluation mode.
        torch: Lazily imported Torch package.
        device: Torch device on which tensor constants and inference must reside.

    Returns:
        Frozen stateless module used for warmup and subsequent inference.

    Raises:
        ValueError: The graph has stateful, random, or opaque execution.
    """
    try:
        frozen = torch.jit.freeze(policy)
        graph = frozen.inlined_graph
        aliases = graph.alias_db()

        def inspect_block(block: object) -> None:
            """Reject unsupported operations recursively, including control-flow blocks.

            Args:
                block: Graph block inspected before any forward invocation.

            Raises:
                ValueError: An operation is stateful, nondeterministic, or opaque.
            """
            for node in block.nodes():
                kind = node.kind()
                if (
                    kind
                    in {
                        "prim::GetAttr",
                        "prim::SetAttr",
                        "prim::CallMethod",
                        "prim::CallFunction",
                        "prim::PythonOp",
                        "prim::fork",
                    }
                    or not kind.startswith(("aten::", "prim::"))
                    or node.isNondeterministic()
                ):
                    raise ValueError(f"Unsupported stateful or opaque operation {kind}.")
                if kind == "prim::Constant":
                    for value in node.outputs():
                        if aliases.has_writers(value):
                            raise ValueError("Mutation of model constants is unsupported.")
                        constant = value.toIValue()
                        if isinstance(constant, (torch.device, torch.Tensor)):
                            location = constant if isinstance(constant, torch.device) else constant.device
                            # CPU ordinals are aliases; unqualified CUDA uses the scoped device.
                            if location.type != device.type or (
                                device.type == "cuda" and location.index not in (None, device.index)
                            ):
                                raise ValueError(f"Model constants must be on {device}.")
                for child in node.blocks():
                    inspect_block(child)

        # Alias analysis lets a written module attribute alias the input; reject attributes first.
        inspect_block(graph)
        if any(aliases.has_writers(value) for value in graph.inputs()):
            raise ValueError("Mutation of model inputs is unsupported.")
        return frozen
    except (RuntimeError, ValueError) as error:
        raise ValueError(f"Torch policy requires a deterministic feed-forward graph: {error}") from error


class TorchScriptPolicyModel(StreamPolicyModel):
    """Run a verified, deterministic feed-forward TorchScript model on CPU or CUDA.

    Loading verifies the exact bytes before deserialization. A trusted digest is
    mandatory: graph admission is not a security sandbox. Stateful, random, and
    opaque graphs are rejected before warmup. CUDA requires a CUDA-enabled Torch
    build and an export that can be captured in a CUDA graph. Inference and the
    borrowed output stay on the bound device; CUDA consumption is ordered on the
    caller's Warp stream. Keep externally owned inputs alive until their stream
    work completes. Torch is imported only when this provider is constructed.

    Args:
        artifact: Local TorchScript artifact with a trusted SHA-256 digest.
        interface: Fixed input/output widths and deployment device.

    Raises:
        ImportError: Torch is not installed; install the ``policy-torch`` extra.
        ModuleNotFoundError: A dependency of Torch is absent.
        ValueError: The artifact is not TorchScript, its digest does not match, the graph is
            not deterministic and feed-forward, or the output is not a compatible float32 tensor.
        RuntimeError: Torch cannot use the requested CUDA device, deserialize the verified
            export, or run or capture its graph.
    """

    def __init__(self, artifact: PolicyArtifact, interface: BoundPolicy) -> None:
        torch = require_package("torch", "policy-torch")
        if artifact.format != "torchscript":
            raise ValueError("Torch runtime requires a TorchScript artifact.")
        if interface.device.is_cuda and not torch.cuda.is_available():
            raise RuntimeError("CUDA Torch execution requires a CUDA-enabled Torch build with a visible device.")
        self._torch = torch
        self._torch_device = torch.device(str(interface.device))
        self._policy = self._tensor = self._graph = self._graph_output = self._torch_stream = None
        stream = None
        if interface.device.is_cuda:
            # Torch capture needs a non-blocking stream to stay independent of the legacy default stream.
            self._torch_stream = torch.cuda.Stream(device=self._torch_device)
            stream = wp.stream_from_torch(self._torch_stream)
        self._prepare(interface, stream=stream)
        try:
            if self._work is None:
                self._load_policy(artifact)
                self._run()
            else:
                with (
                    self._work.activate(),
                    torch.cuda.device(self._torch_device),
                    torch.cuda.stream(self._torch_stream),
                ):
                    self._load_policy(artifact)
                    self._capture_graph()
        except BaseException:
            self.close()
            raise

    def _load_policy(self, artifact: PolicyArtifact) -> None:
        torch = self._torch
        self._policy = torch.jit.load(io.BytesIO(artifact.read_model()), map_location=self._torch_device).eval()
        reset = getattr(self._policy, "reset", None)
        if reset is not None and any(node.kind() != "prim::Constant" for node in reset.graph.nodes()):
            raise ValueError(
                "Policy deployment supports feed-forward exports with a no-op reset; recurrent state is unsupported."
            )
        self._policy = _freeze_feed_forward(self._policy, torch, self._torch_device)
        self._tensor = wp.to_torch(self._input)

    @ovpc.profile(
        name="TorchScriptPolicyModel.capture_graph",
        category="isaacsim.robot_motion.policy",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def _capture_graph(self) -> None:
        # Warm the JIT before capture to avoid capturing first-use initialization.
        for _ in range(3):
            self._run()
        self._torch_stream.synchronize()
        graph = self._torch.cuda.CUDAGraph()
        with self._torch.cuda.graph(graph, stream=self._torch_stream):
            self._graph_output = self._evaluate()
        self._graph = graph

    @ovpc.profile(
        name="TorchScriptPolicyModel.infer",
        category="isaacsim.robot_motion.policy",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def _infer(self) -> wp.array:
        if self._graph is not None:
            # Torch launches on its current stream, which must match the Warp owner's stream.
            with self._torch.cuda.stream(self._torch_stream):
                self._graph.replay()
            return self._graph_output
        return self._evaluate()

    def _evaluate(self) -> wp.array:
        """Run the module with autograd disabled and expose its tensor as a Warp view.

        Returns:
            Float32 result on the bound device, copied by the shared executor.

        Raises:
            ValueError: The model does not return a compatible float32 action tensor.
        """
        with self._torch.inference_mode():
            result = self._policy(self._tensor)
            if (
                not isinstance(result, self._torch.Tensor)
                or result.device != self._torch_device
                or result.dtype != self._torch.float32
                or tuple(result.shape) != self._output.shape
            ):
                raise ValueError(f"Model output must be {self.device} float32 {self._output.shape}.")
            # Torch permits arbitrary singleton strides in contiguous tensors; Warp requires packed strides.
            return wp.from_torch(result.contiguous().view(-1).view(self._output.shape))

    def _release_provider(self) -> None:
        """Release graph and tensor storage after the shared owner drains pending CUDA work."""
        self._graph = self._graph_output = self._tensor = self._policy = self._torch_stream = None
