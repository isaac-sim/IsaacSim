# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Functions for selecting and managing the supported simulation backends."""

from __future__ import annotations

import contextlib
import threading
from collections.abc import Generator
from enum import Enum
from typing import Literal

from isaacsim.common.logging import Logger

_log = Logger("isaacsim.core.experimental.utils.impl.backend")

_context = threading.local()  # thread-local storage to handle nested contexts and concurrent access

# Fabric Scene Delegate is a Kit application feature. Standalone (Kit-free) execution has no Fabric scene delegate, so
# it defaults to disabled. A Kit adapter may set this flag to mirror the ``/app/useFabricSceneDelegate`` setting.
_fsd_enabled = False

# Simulation-state mode for articulations. Standalone execution has no application settings, so it defaults to
# disabled. A Kit adapter may set this to mirror the ``/isaacsim/articulation/simStateMode`` setting.
_default_simstate_mode = "disabled"


class SimStateMode(str, Enum):
    """Mode for SimState backend integration with articulation data."""

    DISABLED = "disabled"
    """SimState is not used; existing backend selection applies (default)."""

    EXCLUSIVE = "exclusive"
    """SimState replaces the normal backend; data only goes to SimStateStorage."""

    MIRROR = "mirror"
    """SimState runs in parallel; data goes to both SimStateStorage AND the normal backend."""


def get_simstate_mode() -> SimStateMode:
    """Get the current SimState mode from the context manager or the process default.

    The mode is determined using the following priority:

    1. **Context manager override**: If ``use_backend("simstate")`` is active,
       EXCLUSIVE mode is used regardless of the process default.
       This allows programmatic control for specific code blocks.

    2. **Process default**: Otherwise, the module's process-wide default mode is used. It is
       ``"disabled"`` unless an integration layer sets it; this function reads no application setting.

    3. **Fallback**: If the process default is empty or not a valid mode, DISABLED is used (with a
       warning for an invalid value), which preserves the original tensor/usd backend behavior.

    Returns:
        The current SimState mode.

    Example:

    .. code-block:: python

        >>> import isaacsim.core.experimental.utils.backend as backend_utils
        >>>
        >>> # Check the current mode (the process default)
        >>> mode = backend_utils.get_simstate_mode()
        >>> if mode == backend_utils.SimStateMode.MIRROR:
        ...     print("SimState is running in mirror mode")
        >>>
        >>> # Override with context manager for a specific block
        >>> with backend_utils.use_backend("simstate"):
        ...     # Forces EXCLUSIVE mode, regardless of the process default
        ...     pass
    """
    # Priority 1: Check if "simstate" backend is explicitly set via context manager.
    # This allows code to programmatically override the process default for
    # specific operations. The context manager always triggers EXCLUSIVE mode
    # (not MIRROR) because wrapping code implies redirecting those operations.
    if getattr(_context, "backend", None) == "simstate":
        return SimStateMode.EXCLUSIVE

    # Priority 2: Use the process default.
    # Standalone (Kit-free) execution has no application settings, so the simulation-state mode defaults to disabled.
    # A Kit adapter may set ``_default_simstate_mode`` to mirror the ``/isaacsim/articulation/simStateMode`` setting.
    mode_str = _default_simstate_mode or "disabled"
    try:
        return SimStateMode(mode_str.lower())
    except ValueError:
        _log.warning(f"Invalid simStateMode '{mode_str}', falling back to 'disabled'")
        return SimStateMode.DISABLED


@contextlib.contextmanager
def use_backend(
    backend: Literal["usd", "usdrt", "fabric", "tensor", "simstate"],
    *,
    raise_on_unsupported: bool = False,
    raise_on_fallback: bool = False,
) -> Generator[None, None, None]:
    """Context manager that sets a thread-local backend value.

    .. warning::

        The :guilabel:`usdrt` and :guilabel:`fabric` backends require Fabric Scene Delegate (FSD) to be enabled.
        FSD can be enabled in *apps/.kit* experience files by setting ``app.useFabricSceneDelegate = true``.

    Args:
        backend: The value to set in the context.
        raise_on_unsupported: Whether to raise an exception if the backend is not supported when requested.
        raise_on_fallback: Whether to raise an exception if the backend is supported,
            but a fallback is being used at a particular point in time when requested.

    Raises:
        RuntimeError: If the ``usdrt`` or ``fabric`` backend is specified but Fabric Scene Delegate (FSD) is disabled.

    Example:

    .. code-block:: python

        >>> import isaacsim.core.experimental.utils.backend as backend_utils
        >>>
        >>> with backend_utils.use_backend("usdrt"):
        ...    # operate on the specified backend
        ...    pass
        >>> # operate on the default backend
    """
    # check if USDRT/fabric backend
    if backend in ["usdrt", "fabric"] and not _fsd_enabled:
        raise RuntimeError(
            "'usdrt' and 'fabric' backends require Fabric Scene Delegate (FSD) to be enabled. "
            "Enable FSD in .kit experience settings ('app.useFabricSceneDelegate = true') to use them."
        )
    # store previous context value if it exists
    previous_backend = getattr(_context, "backend", None)
    previous_raise_on_unsupported = getattr(_context, "raise_on_unsupported", False)
    previous_raise_on_fallback = getattr(_context, "raise_on_fallback", False)
    # set new context value
    try:
        _context.backend = backend
        _context.raise_on_unsupported = raise_on_unsupported
        _context.raise_on_fallback = raise_on_fallback
        yield
    # remove context value or restore previous one if it exists
    finally:
        if previous_backend is None:
            delattr(_context, "backend")
        else:
            _context.backend = previous_backend
        _context.raise_on_unsupported = previous_raise_on_unsupported
        _context.raise_on_fallback = previous_raise_on_fallback


def get_current_backend(supported_backends: list[str], *, raise_on_unsupported: bool | None = None) -> str:
    """Get the current backend value if it exists.

    Args:
        supported_backends: The list of supported backends.
        raise_on_unsupported: Whether to raise an error if the backend is not supported when requested.
            If set to a value other than ``None``, this parameter has precedence over the context value.

    Returns:
        The current backend value or the default value (first supported backend) if no backend is active.
        An unsupported active backend also falls back to the first supported backend, with a warning, unless
        raising is requested.

    Raises:
        RuntimeError: The active backend is not supported and ``raise_on_unsupported`` (or, when it is ``None``,
            the context's raise-on-unsupported state) is set.
    """
    backend = getattr(_context, "backend", supported_backends[0])
    if backend not in supported_backends:
        if raise_on_unsupported is None:
            raise_on_unsupported = getattr(_context, "raise_on_unsupported", False)
        if raise_on_unsupported:
            supported_backends = ", ".join([f"'{item}'" for item in supported_backends])
            raise RuntimeError(f"Unsupported backend: '{backend}'. Supported backends: {supported_backends}")
        _log.warning(f"Unsupported backend: '{backend}'. Falling back to '{supported_backends[0]}' backend.")
        return supported_backends[0]
    return backend


def is_backend_set() -> bool:
    """Check if a backend is set in the context.

    Returns:
        Whether a backend is set in the context.
    """
    return getattr(_context, "backend", None) is not None


def should_raise_on_unsupported() -> bool:
    """Check whether an exception should be raised, depending on the context's raise on unsupported state.

    Returns:
        Whether an exception should be raised on unsupported backend.
    """
    return getattr(_context, "raise_on_unsupported", False)


def should_raise_on_fallback() -> bool:
    """Check whether an exception should be raised, depending on the context's raise on fallback state.

    Returns:
        Whether an exception should be raised on fallback backend.
    """
    return getattr(_context, "raise_on_fallback", False)
