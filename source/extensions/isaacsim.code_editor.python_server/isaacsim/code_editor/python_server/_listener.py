# SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Run Python-server sockets independently of Kit update dispatch."""

from __future__ import annotations

import asyncio
import socket
import sys
import threading
from collections.abc import Awaitable, Callable
from concurrent.futures import Future

from .server import BoundEndpoint


class ListenerThread:
    """Own TCP listeners and accepted streams on a dedicated asyncio loop."""

    def __init__(self, handle: Callable[[asyncio.StreamReader, asyncio.StreamWriter], Awaitable[None]]) -> None:
        self._handle = handle
        self._servers: set[asyncio.Server] = set()
        # Use a standard loop here, independent of Kit's asyncio policy.
        ready: Future[asyncio.AbstractEventLoop] = Future()
        self._stop = asyncio.Event()
        self._thread = threading.Thread(target=self._run, args=(ready,), name="isaacsim-python-server-io", daemon=True)
        self._thread.start()
        self._loop = ready.result()

    def _run(self, ready: Future[asyncio.AbstractEventLoop]) -> None:
        # Construct the loop on its owning thread. On Windows creating a
        # proactor loop on the main thread changes its signal wakeup fd.
        try:
            with asyncio.Runner(loop_factory=asyncio.DefaultEventLoopPolicy().new_event_loop) as runner:
                ready.set_result(runner.get_loop())
                runner.run(self._serve())
        except Exception as exc:
            if ready.done():
                raise
            ready.set_exception(exc)

    async def _serve(self) -> None:
        await self._stop.wait()
        for server in self._servers:
            server.close()
        self._servers.clear()
        # Runner cancels accepted streams and drains their cleanup on this loop.

    async def open(self, host: str, port: int) -> tuple[asyncio.Server, tuple[BoundEndpoint, ...]]:
        """Bind the configured endpoint and return the addresses actually bound."""

        async def bind() -> tuple[asyncio.Server, tuple[BoundEndpoint, ...]]:
            server = await asyncio.start_server(
                self._handle, host, port, family=socket.AF_INET, reuse_port=None if sys.platform == "win32" else True
            )
            self._servers.add(server)
            endpoints = tuple(BoundEndpoint(host=s.getsockname()[0], port=s.getsockname()[1]) for s in server.sockets)
            return server, endpoints

        return await asyncio.wrap_future(asyncio.run_coroutine_threadsafe(bind(), self._loop))

    async def close(self, server: asyncio.Server) -> None:
        """Release a listening socket, allowing accepted requests to finish."""

        async def unbind() -> None:
            server.close()
            self._servers.discard(server)
            await server.wait_closed()

        await asyncio.wrap_future(asyncio.run_coroutine_threadsafe(unbind(), self._loop))

    def shutdown(self) -> None:
        """Close all sockets and join the I/O thread at extension shutdown."""
        self._loop.call_soon_threadsafe(self._stop.set)
        self._thread.join()
