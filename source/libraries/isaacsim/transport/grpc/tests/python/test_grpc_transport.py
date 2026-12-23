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

"""Create gRPC connections and listeners from Python."""

from __future__ import annotations

import importlib.util
import subprocess
import sys
import textwrap

import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.protocol.ovsim import IWorldStateConnection, IWorldStateListener
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig
from isaacsim_test import find_mapped_grpc_libraries


def test_a_connection_needs_a_target() -> None:
    """A connection is an IWorldStateConnection for its target, which must not be empty."""
    connection = GrpcConnection.create(GrpcConnectionConfig("127.0.0.1:1"))
    assert isinstance(connection, IWorldStateConnection)
    assert connection.target == "127.0.0.1:1"
    with pytest.raises(StatusError) as refused:
        GrpcConnection.create(GrpcConnectionConfig(""))
    assert refused.value.code == StatusCode.INVALID_ARGUMENT


def test_a_listener_checks_its_limits_and_binds_only_when_started() -> None:
    """A listener keeps the C++ defaults, refuses limits that are not positive, and has no port before it starts."""
    config = GrpcListenerConfig()
    assert (config.address, config.maximum_request_bytes, config.maximum_threads) == (
        "127.0.0.1:0",
        64 * 1024 * 1024,
        16,
    )
    listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0", maximum_threads=2))
    assert isinstance(listener, IWorldStateListener)
    assert listener.port == 0
    for limits in ({"maximum_request_bytes": 0}, {"maximum_threads": -1}):
        with pytest.raises(StatusError) as refused:
            GrpcListener.create(GrpcListenerConfig(**limits))
        assert refused.value.code == StatusCode.INVALID_ARGUMENT


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="reads the process's memory map")
def test_importing_the_transport_maps_grpc() -> None:
    """The check that other libraries map no gRPC library finds the transport's gRPC libraries."""
    mapped = find_mapped_grpc_libraries("isaacsim.transport.grpc")
    assert any("/transport/grpc/" in path for path in mapped), mapped
    assert any("libgrpc++" in path for path in mapped), mapped


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="reads the process's memory map")
@pytest.mark.parametrize(
    "modules",
    [
        ("isaacsim.usd.ovstage", "isaacsim.transport.grpc"),
        ("isaacsim.rendering.manager", "isaacsim.transport.grpc"),
        ("isaacsim.physics_engines.physx", "isaacsim.transport.grpc"),
        ("isaacsim.transport.grpc", "isaacsim.usd.ovstage", "isaacsim.physics_engines.physx"),
        ("isaacsim.transport.grpc", "isaacsim.rendering.manager"),
        ("isaacsim.transport.grpc", "isaacsim.physics_engines.physx"),
    ],
)
def test_the_transport_imports_in_any_order_with_isaac_sims_cxx_runtime(modules: tuple[str, ...]) -> None:
    """The transport imports before or after libraries that bundle an older C++ runtime than gRPC needs.

    The process maps ``isaacsim/lib/libstdc++.so.6``, which ``isaacsim-common`` provides, whichever loads first, and
    gRPC from ``isaacsim/lib`` too. Only a build tree's run path maps both from the toolchain environment instead,
    whose C++ runtime the ``isaacsim/lib`` file copies.

    Args:
        modules: Modules to import in order in a fresh process.
    """
    missing = [module for module in modules if importlib.util.find_spec(module) is None]
    if missing:
        pytest.skip(f"Not installed: {', '.join(missing)}")
    script = textwrap.dedent(f"""
        import filecmp
        import os

        import {", ".join(modules)}
        import isaacsim

        with open("/proc/self/maps") as maps:
            # The sixth field of a mapping is the file's path, which can hold spaces.
            fields = (line.rstrip("\\n").split(maxsplit=5) for line in maps)
            paths = {{mapping[5] for mapping in fields if len(mapping) == 6}}
        mapped = {{path for path in paths if "/libstdc++.so" in path}}
        isaac_libraries = [os.path.realpath(os.path.join(directory, "lib")) for directory in isaacsim.__path__]
        isaac_runtimes = [
            path
            for path in (os.path.join(directory, "libstdc++.so.6") for directory in isaac_libraries)
            if os.path.isfile(path)
        ]
        assert len(mapped) == 1 and isaac_runtimes, (mapped, isaac_runtimes)
        runtime = next(iter(mapped))
        assert any(filecmp.cmp(runtime, path, shallow=False) for path in isaac_runtimes), (mapped, isaac_runtimes)
        grpc = [path for path in paths if "/libgrpc++" in path]
        # A CMake build tree holds the package in its python directory.
        build_tree = any(
            os.path.isfile(os.path.join(directory, os.pardir, os.pardir, "CMakeCache.txt"))
            for directory in isaacsim.__path__
        )
        if build_tree and not any(os.path.dirname(path) in isaac_libraries for path in grpc):
            assert grpc, paths
        else:
            assert grpc and all(os.path.dirname(path) in isaac_libraries for path in grpc), (grpc, isaac_libraries)
            assert any(os.path.samefile(runtime, path) for path in isaac_runtimes), (mapped, isaac_runtimes, grpc)
        """)
    imported = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, check=False)
    assert imported.returncode == 0, imported.stderr
