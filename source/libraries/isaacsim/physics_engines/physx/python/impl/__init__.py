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

"""Implement the OvPhysX simulation backend.

The backend wraps the OvPhysX SDK behind the physics manager simulation and
tensor APIs. Importing :mod:`isaacsim.physics_engines.physx` activates and
registers the native backend. This implementation module retains explicit
lifecycle and readback helpers for compatibility and testing.
"""

from __future__ import annotations

import atexit
import os
import sys
from types import ModuleType

_bindings: ModuleType | None = None


def _backend() -> ModuleType:
    """Load and return the native OvPhysX bindings.

    Returns:
        Cached native bindings module.

    """
    global _bindings
    if _bindings is None:
        from isaacsim.physics_engines import runtime

        # OVStage has to be in place before the binding loads: libovphysx imports it
        # by basename on Windows and by SONAME on Linux, and neither reaches a copy
        # that is not beside it. setup() registers the DLL directories on Windows and
        # loads the library globally on Linux, so the binding's import resolves to
        # that one instance either way.
        runtime.setup()
        from isaacsim.physics_engines.physx.bindings import _bindings as native

        # This does not import or modify process-wide `pxr`.
        _bindings = native
    return _bindings


def activate() -> bool:
    """Activate and register the OvPhysX backend if needed.

    If registering the backend's tensor adapter raises, for example because ``isaacsim.physics.manager``
    cannot be imported, the native backend is shut down again before the exception propagates.

    Returns:
        True when the native backend reports successful activation.

    """
    native = _backend()
    if not native.activate():
        return False

    try:
        from isaacsim.physics.manager import register_native_tensor_adapter

        from .tensors import PhysxTensorAdapter

        register_native_tensor_adapter("physx", PhysxTensorAdapter())
    except BaseException:
        # Roll back here: shutdown() must not import a manager that failed to import.
        native.shutdown()
        raise
    return True


def shutdown() -> None:
    """Shut down the OvPhysX backend if its bindings were loaded.

    Interpreter exit of the process that imported this module calls this function, so applications
    need not call it.
    """
    if _bindings is not None:
        # Only an imported manager can hold the tensor adapter. Importing it here could retry a failed import.
        manager = sys.modules.get("isaacsim.physics.manager")
        if manager is not None:
            manager.unregister_native_tensor_adapter("physx")
        _bindings.shutdown()


def set_suppress_readback(enable: bool) -> None:
    """Set the process-wide PhysX readback-suppression option.

    Set it before attaching the stage: tensor views follow the value recorded then.

    Args:
        enable: True to suppress CPU readback for the DirectGPU workflow.

    """
    _backend().set_suppress_readback(enable)


def get_suppress_readback() -> bool:
    """Get the readback-suppression value last set through this backend.

    A scene keeps the value it read when it was created, so this does not describe an attached scene.

    Returns:
        The value last passed to :func:`set_suppress_readback`, or False if it has never been set.

    """
    return _backend().get_suppress_readback()


def set_tensor_device_ordinal(ordinal: int) -> None:
    """Declare the device holding this backend's tensors.

    OvPhysX exposes no query for the device its scene selected, so the caller that configured the tensor
    device states it here. Every entity view reports this value and re-reads it on each access, so it may
    be declared after those views exist. It does not place every field there: a view that the engine
    creates returns fields without a DirectGPU read path in host memory, and the views of
    ``isaacsim.physics.manager`` copy those fields to this device.

    Args:
        ordinal: CUDA device ordinal, or -1 for host memory.

    """
    _backend().set_tensor_device_ordinal(ordinal)


def get_tensor_device_ordinal() -> int:
    """Get the declared tensor-device ordinal.

    Returns:
        The ordinal passed to :func:`set_tensor_device_ordinal`, or -1 when none was declared.

    """
    return _backend().get_tensor_device_ordinal()


__all__ = [
    "activate",
    "shutdown",
    "set_suppress_readback",
    "get_suppress_readback",
    "set_tensor_device_ordinal",
    "get_tensor_device_ordinal",
]


def _shutdown_at_exit(owner_pid: int) -> None:
    """Shut the backend down at interpreter exit of the process that imported this module.

    Args:
        owner_pid: Process identifier of the importing process. A forked child inherits this
            handler but not the engine's worker threads, so it does not shut down.

    """
    if os.getpid() == owner_pid:
        shutdown()


# OvPhysX's exit handler ends the process before static destructors run, so the process-wide owners
# of its instance are released here; interpreter exit handlers run before it. A participant that
# still holds the instance releases it, and with it OvPhysX, when interpreter exit destroys that
# participant. Registered first: shutdown is harmless if activation fails.
atexit.register(_shutdown_at_exit, os.getpid())

if not activate():
    raise RuntimeError("OvPhysX backend activation failed.")
