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

"""Provide shared assertions and resource lookup for Isaac Sim tests."""

import os
import pathlib
import subprocess
import sys

import numpy as np
import warp as wp
from warp._src.types import np_dtype_to_warp_type

# USDA header of a stage that follows the simulation stage convention: Z-up, in meters and kilograms. Start the USDA of a
# stage that a simulation or an OVStage context takes with it.
SIMULATION_STAGE_HEADER = '#usda 1.0\n(\n    upAxis = "Z"\n    metersPerUnit = 1\n    kilogramsPerUnit = 1\n)\n'


def simulation_stage_header(**metadata: str | float) -> str:
    """Make the USDA header of a simulation stage that also authors other stage metadata.

    Args:
        **metadata: Other stage metadata by name, such as ``defaultPrim="World"`` or ``timeCodesPerSecond=60``. A
            string is written quoted, and a number as it is.

    Returns:
        ``#usda 1.0`` and a metadata block that is Z-up, in meters and kilograms, with the other metadata.
    """
    lines = "".join(
        f'    {key} = "{value}"\n' if isinstance(value, str) else f"    {key} = {value!r}\n"
        for key, value in metadata.items()
    )
    return SIMULATION_STAGE_HEADER[: -len(")\n")] + lines + ")\n"


def finite_float_elements(*, min_value: float = -1e6, max_value: float = 1e6) -> dict:
    """Handle finite float elements.

    Args:
        min_value: Minimum random value.
        max_value: Maximum random value.

    Returns:
        The resulting value.
    """
    return {
        "allow_nan": False,
        "allow_infinity": False,
        "min_value": np.float32(min_value),
        "max_value": np.float32(max_value),
    }


def resolve_resource_path(path: str) -> str:
    """Resolve resource path.

    Args:
        path: Filesystem path to process.

    Returns:
        The resulting value.

    Raises:
        RuntimeError: ``ISAACSIM_TEST_RESOURCE_ROOT`` is not set or does not contain ``TEST_RESOURCES.md``.
        FileNotFoundError: The resolved resource path does not exist.
    """
    resource_root = os.environ.get("ISAACSIM_TEST_RESOURCE_ROOT", "")
    if not resource_root:
        raise RuntimeError("ISAACSIM_TEST_RESOURCE_ROOT environment variable is not set")
    resource_dir = pathlib.Path(resource_root)
    if not (resource_dir / "TEST_RESOURCES.md").exists():
        raise RuntimeError(
            f"Unable to resolve test resources path as no 'TEST_RESOURCES.md' file was found under '{resource_dir}'"
        )
    resource_path = resource_dir / path
    if not resource_path.exists():
        raise FileNotFoundError(f"Resource path '{resource_path}' does not exist")
    return str(resource_path)


def read_stored_column(stage_pointer: int, path: str, name: str) -> tuple[np.ndarray, int] | None:
    """Read one prim's latest stored value of an attribute from World State, with its publication ordinal.

    The value is the column as the run stored it, where a context could serve engine data, derive a value or refuse
    the read. Call it while nothing writes the stage, such as while the simulation is paused.

    Args:
        stage_pointer: Native pointer of the OVStage stage, as a context's ``stage_pointer`` gives it.
        path: Prim path.
        name: Attribute name.

    Returns:
        The prim's value, flattened, and the ordinal of its column, or None when the stage stores no such column for
        the prim.
    """
    import ovstage
    from isaacsim.usd.ovstage import borrow_stage

    native = borrow_stage(stage_pointer)
    try:
        with ovstage.PathDictionary(native) as dictionary, dictionary.create_path_list_from_strings([path]) as listed:
            with native.query_from_path_list(listed) as query:
                latest = ovstage.OrdinalRange.latest(ovstage.ORDINAL_MAX)
                with native.read_attributes(query, [dictionary.intern_token(name)], latest) as read:
                    read.wait()
                    group = read.fetch_next()
                    if group is None:
                        return None
                    with group:
                        column = group.columns[0]
                        row = column.data_row_index(0)
                        value = column.array(row) if column.is_array else column.array(0)[row]
                        return np.array(value, copy=True).reshape(-1), int(column.ordinal)
    finally:
        native.destroy()


# Run in a fresh process: report the mapped files that belong to gRPC, by their names, or to the gRPC transport.
_MAPPED_GRPC_LIBRARIES_SCRIPT = """
import importlib, os, sys
importlib.import_module(sys.argv[1])
with open("/proc/self/maps", encoding="utf-8") as maps:
    paths = {line.split()[-1] for line in maps if "/" in line}
for path in sorted(paths):
    name = os.path.basename(path)
    if "/transport/grpc/" in path or "grpc" in name or name.startswith("libgpr"):
        print(path)
"""


def find_mapped_grpc_libraries(module: str) -> list[str]:
    """Import a module in a fresh process and find the gRPC libraries the process maps.

    A mapped file is gRPC's when its file name contains ``grpc`` or starts with ``libgpr``, or when it lies in the
    ``isaacsim.transport.grpc`` package. Only Linux reports the mapped files.

    Args:
        module: Name of the module to import.

    Returns:
        The paths of the mapped gRPC libraries, sorted.

    Raises:
        subprocess.CalledProcessError: The process failed, for example because the module failed to import.
    """
    loaded = subprocess.run(
        [sys.executable, "-c", _MAPPED_GRPC_LIBRARIES_SCRIPT, module], capture_output=True, text=True, check=True
    )
    return loaded.stdout.splitlines()


_RUN_FUNCTION_SCRIPT = """
import faulthandler, runpy, sys
faulthandler.dump_traceback_later(float(sys.argv[3]), exit=True)
runpy.run_path(sys.argv[1])[sys.argv[2]]()
"""


def run_in_subprocess(path: str, function: str, *, timeout: float = 60.0) -> None:
    """Run a function of a test file in a fresh process, which fails instead of hanging if it deadlocks.

    Before the timeout, the process prints the traceback of every thread, which shows where each one waits, and exits.
    It does so 10 seconds before the timeout, or after 80% of a timeout shorter than 50 seconds.

    Args:
        path: Path of the file that defines the function, usually ``__file__``.
        function: Name of a module-level function of that file that takes no arguments.
        timeout: Seconds the function may take; positive.

    Raises:
        ValueError: The timeout is not positive.
        subprocess.CalledProcessError: The function raised, or it did not return in time.
        subprocess.TimeoutExpired: The process hung before it could print the tracebacks.
    """
    if timeout <= 0:
        raise ValueError(f"timeout must be positive, got {timeout}")
    dump = max(timeout * 0.8, timeout - 10)
    subprocess.run([sys.executable, "-c", _RUN_FUNCTION_SCRIPT, path, function, str(dump)], check=True, timeout=timeout)


def check_array(
    a: wp.array | list[wp.array],
    *,
    shape: list[int] | None = None,
    dtype: type | None = None,
    device: str | wp.Device | None = None,
) -> None:
    """Check that the given array matches the expected shape, dtype, and device.

    Args:
        a: Value to check.
        shape: Expected array shape.
        dtype: Expected data type.
        device: Expected device.
    """
    for i, x in enumerate(a if isinstance(a, (list, tuple)) else [a]):
        assert isinstance(x, wp.array), f"check_array [{i}]: {repr(x)} ({type(x)}) is not a Warp array"
        if shape is not None:
            assert tuple(x.shape) == tuple(
                shape
            ), f"check_array [{i}]: Unexpected shape: expected {shape}, got {x.shape}"
        if dtype is not None:
            assert x.dtype == np_dtype_to_warp_type.get(
                dtype, dtype
            ), f"check_array [{i}]: Unexpected dtype: expected {dtype}, got {x.dtype}"
        if device is not None:
            assert x.device == wp.get_device(
                device
            ), f"check_array [{i}]: Unexpected device: expected {device}, got {x.device}"


def check_allclose(
    a: wp.array | np.ndarray | list[wp.array | np.ndarray],
    b: wp.array | np.ndarray | list[wp.array | np.ndarray],
    *,
    rtol: float = 1e-03,
    atol: float = 1e-05,
) -> None:
    """Check that the given arrays are all close.

    Args:
        a: Value to check.
        b: Expected value to compare against.
        rtol: Relative tolerance for value comparisons.
        atol: Absolute tolerance for value comparisons.
    """
    a = a if isinstance(a, (list, tuple)) else [a]
    b = b if isinstance(b, (list, tuple)) else [b]
    assert len(a) == len(b), f"check_allclose: Unexpected input length: {len(a)} != {len(b)}"
    for i, (x, y) in enumerate(zip(a, b, strict=True)):
        if isinstance(x, wp.array):
            x = x.numpy()
        if isinstance(y, wp.array):
            y = y.numpy()
        np.testing.assert_allclose(x, y, rtol=rtol, atol=atol, err_msg=f"Iteration {i}" if len(a) > 1 else "")


def check_equal(
    a: wp.array | np.ndarray | list[wp.array | np.ndarray] | list[str] | list[list[str]],
    b: wp.array | np.ndarray | list[wp.array | np.ndarray] | list[str] | list[list[str]],
) -> None:
    """Check that the given arrays or lists of strings are equal.

    Args:
        a: Value to check.
        b: Expected value to compare against.

    Raises:
        AssertionError: ``a`` and ``b`` differ in kind, length, or value.
        ValueError: ``a`` and ``b`` have unsupported types.
    """
    # lists
    if isinstance(a, list) or isinstance(b, list):
        assert isinstance(a, list) and isinstance(
            b, list
        ), f"check_equal: Unexpected input type. Expected list, got: {type(a)} and {type(b)}"
        assert len(a) == len(b), f"check_equal: Unexpected input length: {len(a)} != {len(b)}"
        for x, y in zip(a, b, strict=True):
            check_equal(x, y)
    # strings
    elif isinstance(a, str) or isinstance(b, str):
        assert isinstance(a, str) and isinstance(
            b, str
        ), f"check_equal: Unexpected input type. Expected string, got: {type(a)} and {type(b)}"
        assert a == b
    # arrays
    elif isinstance(a, (wp.array, np.ndarray)) or isinstance(b, (wp.array, np.ndarray)):
        assert isinstance(a, (wp.array, np.ndarray)) and isinstance(
            b, (wp.array, np.ndarray)
        ), f"check_equal: Unexpected input type. Expected array, got: {type(a)} and {type(b)}"
        if isinstance(a, wp.array):
            a = a.numpy()
        if isinstance(b, wp.array):
            b = b.numpy()
        np.testing.assert_equal(a, b)
    else:
        raise ValueError(f"check_equal: Unexpected types for a ({type(a)}) and/or b ({type(b)})")
