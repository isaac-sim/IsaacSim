# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Optional inference with an explicit Warp-buffer boundary."""

from __future__ import annotations

from typing import Protocol

import warp as wp

from .binding import BoundPolicy
from .onnx_model import OnnxRuntimePolicyModel, WarpOnnxPolicyModel
from .spec import PolicyArtifact
from .torch_model import TorchScriptPolicyModel


class PolicyModel(Protocol):
    """Consume float32 ``(1, O)`` and return borrowed ``(1, A)`` arrays on the configured device.

    CPU inference is synchronous. CUDA inference orders work on the caller's Warp stream.
    Copy borrowed actions before another inference call to retain their values.
    Instances are not reentrant.
    """

    def __call__(self, observation: wp.array) -> wp.array:
        """Infer one action from device observations.

        Args:
            observation: Borrowed float32 observations with shape (1, O).

        Returns:
            Borrowed float32 action buffer with shape (1, A).
        """

    def reset(self) -> None:
        """Reset the feed-forward executor; recurrent exports are unsupported."""

    def close(self) -> None:
        """Finish pending work before releasing resources."""


def load_policy_model(
    artifact: PolicyArtifact, interface: BoundPolicy, *, device: str | None = None, runtime: str = "warp-nn"
) -> PolicyModel:
    """Select the supported model format/runtime pair without fallback.

    :class:`WarpOnnxPolicyModel`, :class:`OnnxRuntimePolicyModel`, and
    :class:`TorchScriptPolicyModel` document each provider's failure conditions.

    Loading prepares the provider and runs one inference. The first CUDA Warp-NN load
    in a process compiles Warp kernels, which takes tens of seconds while the Warp
    kernel cache is empty, so load the model outside a time-limited simulation
    activation.

    Args:
        artifact: Prepared local model/configuration files.
        interface: Bound feature widths and device. The joint order of the binding is not used.
        device: Optional Warp device override. Defaults to the interface's device; an explicit
            device must match it. All three executors support CPU and CUDA.
        runtime: Explicit inference provider: ``warp-nn`` or ``onnxruntime`` for ``onnx``
            artifacts, or ``torch`` for ``torchscript`` artifacts.

    Returns:
        Prepared device-buffer model.

    Raises:
        ValueError: The device or format/runtime pair is unsupported, or the selected
            provider rejects the artifact.
        ImportError: The selected provider's installation extra is missing.
        ModuleNotFoundError: A dependency of the selected provider is absent.
        onnx.checker.ValidationError: An ONNX model is malformed.
        NotImplementedError: Warp-NN does not support an operator in the model.
        RuntimeError: ONNX Runtime cannot provide the selected execution provider, or Torch cannot
            deserialize or execute the export.
        Exception: ONNX Runtime cannot create or run its session.
    """
    if device is not None and wp.get_device(device) != interface.device:
        raise ValueError("Model and interface must use the same device.")
    providers = {
        ("onnx", "warp-nn"): WarpOnnxPolicyModel,
        ("onnx", "onnxruntime"): OnnxRuntimePolicyModel,
        ("torchscript", "torch"): TorchScriptPolicyModel,
    }
    provider = providers.get((artifact.format, runtime))
    if provider is None:
        raise ValueError(f"Unsupported model format/runtime pair: {artifact.format}/{runtime}.")
    return provider(artifact, interface)
