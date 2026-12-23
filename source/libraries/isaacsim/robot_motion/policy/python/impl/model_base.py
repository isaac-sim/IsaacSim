# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Shared storage, validation, and lifecycle for policy executors."""

from __future__ import annotations

import warp as wp

from .binding import BoundPolicy
from .execution import DeviceWork


class DevicePolicyModel:
    """Own stable device input/output storage for a single, non-reentrant executor."""

    def _prepare(self, interface: BoundPolicy) -> None:
        """Allocate fixed buffers for the bound feature widths.

        Args:
            interface: Prepared widths and deployment device.
        """
        self.device = interface.device
        self._input = wp.zeros((1, interface.observation_width), dtype=wp.float32, device=self.device)
        self._output = wp.zeros((1, interface.action_width), dtype=wp.float32, device=self.device)
        self._closed = False

    def __call__(self, observation: wp.array) -> wp.array:
        """Infer into stable, borrowed action storage.

        Args:
            observation: Contiguous float32 observations on the prepared device with the prepared shape.

        Returns:
            Actions valid until the next inference or close. Copy them to retain values.

        Raises:
            ValueError: The input or provider output has an incompatible layout or device.
            RuntimeError: The model is closed.
        """
        self._require_open()
        self._validate_array(observation, self._input, "input")
        wp.copy(self._input, observation)
        self._run()
        return self._output

    def reset(self) -> None:
        """Clear input storage; supported exports have no recurrent state.

        Raises:
            RuntimeError: The model is closed.
        """
        self._require_open()
        self._input.zero_()

    def close(self) -> None:
        """Release provider resources and buffers; repeated calls are safe."""
        if not self._closed:
            self._release()
            self._input = self._output = None
            self._closed = True

    def _run(self) -> None:
        """Validate provider output before publishing it into the borrowed buffer.

        Raises:
            ValueError: The provider output has an incompatible layout or device.
        """
        result = self._infer()
        self._validate_array(result, self._output, "output")
        if result.ptr != self._output.ptr:
            wp.copy(self._output, result)

    def _validate_array(self, value: wp.array, expected: wp.array, label: str) -> None:
        """Check the shared float32 device-buffer contract.

        Args:
            value: Borrowed input or provider result.
            expected: Prepared buffer defining the required layout.
            label: Buffer role for diagnostics.

        Raises:
            ValueError: Shape, dtype, contiguity, or device does not match.
        """
        if (
            not isinstance(value, wp.array)
            or value.device != self.device
            or value.dtype != wp.float32
            or value.shape != expected.shape
            or not value.is_contiguous
        ):
            raise ValueError(
                f"Unexpected policy {label} layout or device; expected {self.device} float32 {expected.shape}."
            )

    def _require_open(self) -> None:
        """Reject use after close.

        Raises:
            RuntimeError: The model is closed.
        """
        if self._closed:
            raise RuntimeError("Policy model is closed.")

    def _infer(self) -> wp.array:
        """Execute the provider on the prepared input.

        Returns:
            Borrowed provider output.

        Raises:
            NotImplementedError: The provider has not implemented inference.
        """
        raise NotImplementedError

    def _release(self) -> None:
        """Release provider-specific references.

        Raises:
            NotImplementedError: The provider has not implemented cleanup.
        """
        raise NotImplementedError


class StreamPolicyModel(DevicePolicyModel):
    """Order input, inference, and borrowed output on the caller's Warp stream."""

    def _prepare(self, interface: BoundPolicy, *, stream: wp.Stream | None = None) -> None:
        super()._prepare(interface)
        self._work = DeviceWork(self.device, stream=stream) if self.device.is_cuda else None

    def __call__(self, observation: wp.array) -> wp.array:
        """Infer after input production and before consumption on the caller's stream.

        Args:
            observation: Contiguous float32 input on the prepared device.

        Returns:
            Borrowed action storage, valid until the next inference or close.

        Raises:
            ValueError: The input or provider output layout or device does not match.
            RuntimeError: The executor is closed.
        """
        if self._work is None:
            return super().__call__(observation)
        self._require_open()
        with self._work.activate():
            return super().__call__(observation)

    def reset(self) -> None:
        """Clear input storage in order with pending inference work.

        Raises:
            RuntimeError: The executor is closed.
        """
        if self._work is None:
            super().reset()
        else:
            self._require_open()
            with self._work.activate():
                super().reset()

    def _release(self) -> None:
        if self._work is not None:
            self._work.close()
        self._release_provider()

    def _release_provider(self) -> None:
        raise NotImplementedError
