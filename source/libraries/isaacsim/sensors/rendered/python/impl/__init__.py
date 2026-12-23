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

"""The provider that renders sensors, such as cameras, lidars and radars, for a sensor participant."""

from __future__ import annotations

import os
import sys
from pathlib import Path
from typing import Any

from isaacsim.common.system import (
    add_dll_directories,
    find_package_directory,
    get_shared_library_file_name,
    load_shared_library,
)

# Load the OVStage runtime that the ovsensors provider links before the binding is imported.
import isaacsim.usd.ovstage  # noqa: F401  # isort: skip
import isaacsim.sensors.interfaces  # noqa: F401  # isort: skip


def _load_ovsensors_runtime() -> None:
    """Load the native libraries of the ``ovsensors`` package before the binding needs them.

    Do nothing if the ``ovsensors`` package is not installed. The binding then finds the libraries by itself, for
    example in a build tree.

    Raises:
        RuntimeError: If the package is installed without its native libraries, or they cannot be loaded.
    """
    try:
        runtime = find_package_directory("ovsensors") / "bin"
    except RuntimeError:
        return
    add_dll_directories([runtime])
    load_shared_library(runtime / get_shared_library_file_name("ovsensors"))
    load_shared_library(runtime / get_shared_library_file_name("ovsensors_provider_ovrtx"))


_load_ovsensors_runtime()

from isaacsim.sensors.rendered.bindings._bindings import (  # noqa: E402
    _loaded_library_path,
    _make_render_provider,
)

# The file name of the RTX renderer library of the ovrtx distribution, and a symbol it exports.
_OVRTX_LIBRARY = get_shared_library_file_name("ovrtx-dynamic")
_OVRTX_SYMBOL = "ovrtx_create_renderer"
# The module that defines RtxConfig. A lite-only installation has no isaacsim.rendering.full.rtx, and an RtxConfig
# exists only once that module is loaded, so it is looked up rather than imported.
_RTX_CONFIG_MODULE = "isaacsim.rendering.full.rtx.bindings._bindings"


def _is_rtx_config(config: Any) -> bool:
    """Tell whether a configuration is an ``RtxConfig`` of ``isaacsim.rendering.full.rtx``."""
    module = sys.modules.get(_RTX_CONFIG_MODULE)
    return module is not None and isinstance(config, module.RtxConfig)


def renderer_library(config: Any) -> str:
    """Get the absolute path of the renderer library that a renderer configuration names.

    ``RtxConfig()`` gives the copy of the distribution's ``libovrtx-dynamic`` that the process already loaded, such
    as the one importing ``ovrtx`` loads, when there is one, as a renderer participant of that configuration uses it
    too. Otherwise, a configuration that names an absolute path gives that path: ``GlConfig()`` and
    ``VkConfig()`` always do, and ``RtxConfig()`` does when ``ISAACSIM_FULL_RTX_LIBRARY`` names one, since the
    configuration takes that override. A relative path with a directory resolves against the working directory. A
    file name alone, such as the ``libovrtx-dynamic`` that ``RtxConfig()`` names by default, is the file of that
    name in the ``bin`` directory of the ``ovrtx`` package, which ships the RTX runtime.

    Args:
        config: Renderer library configuration with a ``library`` attribute, such as ``GlConfig()`` of
            ``isaacsim.rendering.lite.gl``.

    Returns:
        The absolute path of the library.

    Raises:
        RuntimeError: If the configuration names a file that the ``ovrtx`` package does not ship, or the package is not
            installed.

    Example:

    .. code-block:: python

        >>> from isaacsim.rendering.lite.gl import GlConfig
        >>> from isaacsim.sensors.rendered import renderer_library

        >>> library = renderer_library(GlConfig())
    """
    if _is_rtx_config(config):
        loaded = _loaded_library_path(_OVRTX_LIBRARY, _OVRTX_SYMBOL)
        if loaded is not None:
            return loaded
    library = Path(config.library)
    if library.is_absolute():
        return str(library)
    if library.parent != Path():
        return str(library.resolve())
    candidate = find_package_directory("ovrtx") / "bin" / library.name
    if not candidate.is_file():
        raise RuntimeError(
            f"The renderer library {library} is not an absolute path and the ovrtx package has no such file"
        )
    return str(candidate)


def _library_path(library_or_config: Any) -> str:
    """Resolve a library path, or a renderer configuration with :func:`renderer_library`."""
    if isinstance(library_or_config, (str, os.PathLike)):
        return os.fspath(library_or_config)
    return renderer_library(library_or_config)


def make_render_provider(library_or_config: Any) -> Any:
    """Create a provider that renders sensors, such as cameras, lidars and radars, for one sensor participant.

    The provider renders through a library that implements the OVRTX C ABI: OVRTX, OpenGL or Vulkan. Hand it to
    ``isaacsim.sensors.participant.make_participant`` in its ``providers``; the participant serves the RenderProducts
    it discovers on the stage, and each of their RenderVars publishes the output its ``sourceName`` names, such as
    ``LdrColor``. A provider serves one participant, so create one for each participant.

    Key the provider by its renderer's ``RENDERER_ID``, such as ``"lite.gl"`` of ``isaacsim.rendering.lite.gl``: a
    product's ``isaac:sensor:provider`` token selects the provider that renders it. A product without a token is not
    served.

    The renderer decides which RenderVars it produces: a RenderVar it does not produce, such as a normals image on
    OpenGL, publishes invalid frames, and the participant reports once per sensor that the output is missing. The
    renderer renders the frames due in each step, and the participant publishes the newest; in a process joined to a
    host, it reads where the host's physics put the bodies. The renderer library stays loaded for the rest of the
    process. On Linux, a library that implements the OVRTX C ABI at another major or minor version than the provider
    requires is released instead: ovsensors refuses it before it creates a renderer. Only a configuration's
    ``library`` is used: the renderer is created with its default settings, so other settings of the configuration do
    not reach it.

    Args:
        library_or_config: Absolute path of the renderer library, or a renderer configuration with a ``library``
            attribute, such as ``GlConfig()``, resolved as :func:`renderer_library` does.

    Returns:
        The provider, available until a participant takes it.

    Raises:
        StatusError: If the path is not absolute or has a NUL character, the library cannot be loaded, or ovsensors
            cannot create the provider over it, such as over a library that implements another OVRTX version or a
            renderer that fails to start. The message names the ovsensors status and, for ``INTERNAL``, what the
            library reports.
        RuntimeError: If a configuration names a file that the ``ovrtx`` package does not ship.

    Example:

    .. code-block:: python

        >>> from isaacsim.rendering.lite.gl import RENDERER_ID, GlConfig
        >>> from isaacsim.sensors.participant import make_participant
        >>> from isaacsim.sensors.rendered import make_render_provider

        >>> cameras = make_participant(
        ...     context=context,
        ...     rate=RationalRate(30, 1),
        ...     name="cameras",
        ...     providers={RENDERER_ID: make_render_provider(GlConfig())},
        ... )
    """
    return _make_render_provider(_library_path(library_or_config))


__all__ = [
    "make_render_provider",
    "renderer_library",
]
