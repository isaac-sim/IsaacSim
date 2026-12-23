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

"""Run the C++ falling cube rendering example."""

from __future__ import annotations

import argparse
import importlib
import os
import sys
import tempfile
from pathlib import Path
from types import ModuleType
from typing import NamedTuple

# A registered directory is revoked once the handle returned for it is collected.
_DLL_DIRECTORY_HANDLES: list[object] = []


class RenderResult(NamedTuple):
    """Scene state at the end of a sampled rendering run."""

    #: Cube height before physics advances.
    initial_height: float
    #: Cube height after the last physics step.
    final_height: float
    #: Number of completed physics steps.
    steps: int
    #: Whether the cube stopped moving within the step budget.
    settled: bool
    #: Physics steps whose frames were requested.
    captured_steps: tuple[int, ...]


def _register_sdk_runtime() -> None:
    """Make the installed SDK discoverable on Windows.

    Windows resolves the extension's dependencies while importing it, before any Python
    here could redirect the search, and reuses a library already loaded under the same
    name. The SDK is read where it was installed rather than copied beside the extension,
    which would shadow the libraries the Python distributions load. The build recorded the
    directories, because nothing at runtime reveals which SDK the extension was linked
    against. Linux resolves the same libraries through an RPATH.

    Raises:
        RuntimeError: If a recorded directory is missing from this build tree.
    """
    if sys.platform != "win32":
        return

    import _render_cube_runtime

    # The build records the directories relative to the generated module, so a build tree that
    # moves after being built resolves them where it now sits.
    anchor = Path(_render_cube_runtime.__file__).parent
    for directory in _render_cube_runtime.RUNTIME_DIRECTORIES:
        resolved = (anchor / directory).resolve()
        if not resolved.is_dir():
            raise RuntimeError(f"The build recorded an SDK runtime directory this tree does not have: {resolved}")
        _DLL_DIRECTORY_HANDLES.append(os.add_dll_directory(str(resolved)))


def _load_extension() -> tuple[ModuleType, str]:
    """Import the example extension module once its dependencies can be resolved.

    Returns:
        The example's C++ extension module, and the absolute path of the OVRTX renderer library.

    """
    # Preload Client and its Python USD dependencies before the extension can load
    # the native SDK's separate USD runtime.
    import isaacsim.client.prims  # noqa: F401
    import isaacsim.context.local  # noqa: F401

    _register_sdk_runtime()
    # Importing the engine package owns backend registration and process lifecycle, just
    # as it does in the Python examples.
    import isaacsim.physics_engines.physx  # noqa: F401
    from isaacsim.rendering.full.rtx import RtxConfig

    # Importing the rendered sensors package loads the ovsensors runtime that the extension
    # links. renderer_library() resolves the OVRTX library that the ovrtx package ships, or
    # the one ISAACSIM_FULL_RTX_LIBRARY names, as the Python example does.
    from isaacsim.sensors.rendered import renderer_library

    return importlib.import_module("_render_cube_cpp"), renderer_library(RtxConfig())


def _parse_arguments() -> argparse.Namespace:
    """Parse the command line.

    Returns:
        Parsed arguments.

    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Directory for the captured frames. Defaults to a new temporary directory.",
    )
    return parser.parse_args()


def main(output: Path | None = None) -> RenderResult:
    """Simulate a falling cube in C++ and save sampled frames.

    Args:
        output: Frame directory; defaults to a new temporary directory.

    Returns:
        Initial height, final height, completed physics steps, whether the cube stopped moving, and the saved steps.
    """
    output_directory = output or Path(tempfile.mkdtemp(prefix="render_cube_cpp_"))
    output_directory.mkdir(parents=True, exist_ok=True)
    extension, renderer = _load_extension()
    return RenderResult(*extension.render_cube(str(output_directory), renderer))


if __name__ == "__main__":
    try:
        main(_parse_arguments().output)
    except KeyboardInterrupt:
        pass
