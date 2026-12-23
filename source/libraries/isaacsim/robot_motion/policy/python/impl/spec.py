# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Local, integrity-checked policy artifacts; no simulator or storage services."""

from __future__ import annotations

import hashlib
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import yaml


def read_artifact_bytes(path: str) -> bytes:
    """Read a prepared local file, rejecting remote URLs.

    Args:
        path: Local file name.

    Returns:
        File contents.

    Raises:
        ValueError: The path is a URL.
    """
    if "://" in str(path):
        raise ValueError("Prepare policy artifacts locally before loading them.")
    return Path(path).expanduser().read_bytes()


def read_verified_artifact_bytes(path: str, expected: str | None, *, label: str) -> bytes:
    """Read once and verify the bytes that will be passed to a model loader.

    Args:
        path: Prepared local artifact.
        expected: Trusted SHA-256, or None for an unsigned non-executable artifact.
        label: Artifact name used in integrity errors.

    Returns:
        Verified file contents.

    Raises:
        ValueError: The supplied digest does not match the file.
    """
    data = read_artifact_bytes(path)
    if expected is not None and hashlib.sha256(data).hexdigest() != expected.lower():
        raise ValueError(f"{label} SHA-256 does not match.")
    return data


@dataclass(frozen=True)
class PolicyArtifact:
    """Describe local policy files independently of their execution runtime.

    Args:
        model_path: Local exported model.
        env_config_path: Local Isaac Lab environment YAML.
        format: Model serialization format, ``onnx`` or ``torchscript``.
        descriptor_path: Local IO descriptor YAML.
        model_sha256: Expected model digest from a trusted source.

    Raises:
        ValueError: The format, local paths, or model digest is invalid, or a TorchScript digest is absent.

    Example:
        >>> artifact = PolicyArtifact.from_files("policy.onnx", "env.yaml", "IO_descriptors.yaml")
        >>> artifact.format
        'onnx'
    """

    model_path: str
    env_config_path: str
    format: str
    descriptor_path: str
    model_sha256: str | None = None

    def __post_init__(self) -> None:
        """Validate configuration values before deployment.

        Raises:
            ValueError: The format, local paths, or model digest is invalid.
        """
        if self.format not in {"onnx", "torchscript"}:
            raise ValueError(f"Unsupported model format {self.format!r}.")
        for path in (self.model_path, self.env_config_path, self.descriptor_path):
            if "://" in str(path):
                raise ValueError("Policy artifacts must be prepared local files.")
        if self.format == "torchscript" and self.model_sha256 is None:
            raise ValueError("TorchScript requires model_sha256 from a trusted source.")
        if self.model_sha256 is not None:
            digest = self.model_sha256.lower()
            if len(digest) != 64 or any(c not in "0123456789abcdef" for c in digest):
                raise ValueError("model_sha256 must be a full hexadecimal SHA-256 digest.")
            object.__setattr__(self, "model_sha256", digest)

    @classmethod
    def from_files(
        cls,
        model_path: str,
        env_config_path: str,
        descriptor_path: str,
        *,
        format: str | None = None,
        model_sha256: str | None = None,
    ) -> PolicyArtifact:
        """Describe explicit local files without reading their contents.

        Args:
            model_path: Exported model path.
            env_config_path: Environment YAML path.
            descriptor_path: IO descriptor path.
            format: Explicit format, or infer from the model suffix.
            model_sha256: Expected digest from a trusted source.

        Returns:
            Validated artifact description.

        Raises:
            ValueError: The format, local paths, or model digest is invalid, or a TorchScript digest is absent.

        Example:

        .. code-block:: python

            from isaacsim.robot_motion.policy import PolicyArtifact

            artifact = PolicyArtifact.from_files("policy.onnx", "env.yaml", "IO_descriptors.yaml")
            print(artifact.format)  # onnx
        """
        if format is None:
            format = {".onnx": "onnx", ".pt": "torchscript"}.get(Path(model_path).suffix.lower())
        return cls(str(model_path), str(env_config_path), format, str(descriptor_path), model_sha256)

    def load_descriptor(self) -> Mapping:
        r"""Read the local IO descriptor.

        Returns:
            Parsed descriptor mapping.

        Raises:
            OSError: The descriptor file cannot be read.
            yaml.YAMLError: The descriptor YAML is malformed or contains an unsupported tag.
            ValueError: The descriptor does not contain a YAML mapping.

        Example:

        .. code-block:: python

            import tempfile
            from pathlib import Path
            from isaacsim.robot_motion.policy import PolicyArtifact

            with tempfile.TemporaryDirectory() as directory:
                descriptor = Path(directory) / "IO_descriptors.yaml"
                descriptor.write_text("observations: {}\n")
                artifact = PolicyArtifact.from_files("policy.onnx", "env.yaml", str(descriptor))
                print(artifact.load_descriptor())  # {"observations": {}}
        """
        value = yaml.safe_load(read_artifact_bytes(self.descriptor_path))
        if not isinstance(value, Mapping):
            raise ValueError("The IO descriptor must be a mapping.")
        return value

    def read_model(self) -> bytes:
        """Read and verify the exact bytes passed to the runtime.

        Returns:
            Model bytes, checked against ``model_sha256`` when it is provided.

        Raises:
            OSError: The model file cannot be read.
            ValueError: The supplied digest does not match the file.

        Example:

        .. code-block:: python

            import hashlib
            import tempfile
            from pathlib import Path
            from isaacsim.robot_motion.policy import PolicyArtifact

            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "policy.onnx"
                data = b"example model bytes"
                path.write_bytes(data)
                artifact = PolicyArtifact.from_files(
                    str(path), "env.yaml", "IO_descriptors.yaml",
                    model_sha256=hashlib.sha256(data).hexdigest(),
                )
                print(artifact.read_model() == data)  # True
        """
        return read_verified_artifact_bytes(self.model_path, self.model_sha256, label="Policy model")
