# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Lazy imports for optional policy execution packages."""

from __future__ import annotations

import importlib
from types import ModuleType


def require_package(module: str, extra: str) -> ModuleType:
    """Import an optional package without hiding failures inside its dependencies.

    Args:
        module: Top-level Python import name.
        extra: Robot-motion installation extra that provides it.

    Returns:
        Imported module.

    Raises:
        ImportError: The selected optional package is absent.
        ModuleNotFoundError: A dependency of the selected package is absent.
    """
    try:
        return importlib.import_module(module)
    except ModuleNotFoundError as error:
        if error.name != module:
            raise
        raise ImportError(f"Install isaacsim-robot-motion[{extra}] in the application's Python environment.") from error
