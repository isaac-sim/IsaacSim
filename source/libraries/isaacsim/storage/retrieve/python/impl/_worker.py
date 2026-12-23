# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Execute one retrieval using only the selected worker environment and SimReady."""

from __future__ import annotations

import asyncio
import contextlib
import json
import os
import signal
import sys
import threading
import traceback
from pathlib import Path


async def _retrieve(request: dict) -> str:
    """Delegate retrieval and profile derivation to the installed SimReady runtime.

    Args:
        request: URI, profile, and optional derived-result cache directory.

    Returns:
        Local USD path returned by SimReady.

    Raises:
        ModuleNotFoundError: SimReady Retrieve is not installed in the worker environment.
    """
    try:
        from simready.retrieve import fetch
    except ModuleNotFoundError as error:
        # Keep failures of SimReady's own imports intact; only a missing Retrieve gets install guidance.
        if error.name not in {"simready", "simready.retrieve"}:
            raise
        raise ModuleNotFoundError(
            "SimReady Retrieve is not installed in the worker environment. Install "
            '"isaacsim-storage[retrieve]" on Linux x86-64 or Windows x64, or install simready-retrieve '
            "into the environment of python_executable.",
            name=error.name,
        ) from error

    return await fetch(request["uri"], request.get("profile"), derive_cache_path=request.get("derive_cache_path"))


def _exit_when_client_exits(pipe: int) -> None:
    """Stop this worker, and the process group it leads, once the client closes its pipe.

    Args:
        pipe: Read end of the pipe whose only writer is the client.
    """
    # Read the descriptor directly: a daemon thread blocked in a buffered read aborts interpreter shutdown.
    # A read error also means the client can no longer be observed, so treat it like end of file.
    with contextlib.suppress(OSError):
        while os.read(pipe, 4096):
            pass
    # Only a group leader owns its group; otherwise the group may include the client itself.
    if sys.platform != "win32" and os.getpgrp() == os.getpid():
        os.killpg(os.getpgrp(), signal.SIGKILL)
    os._exit(1)


def main(request_file: str, result_file: str) -> int:
    """Write one retrieval result and return a process exit status.

    Args:
        request_file: UTF-8 JSON request file.
        result_file: UTF-8 JSON result destination.

    Returns:
        Zero on success or one when retrieval fails.

    Raises:
        OSError: The result file cannot be written.
    """
    try:
        request = json.loads(Path(request_file).read_text(encoding="utf-8"))
        path = asyncio.run(_retrieve(request))
        response = {"path": str(Path(path).absolute())}
        exit_code = 0
    except Exception as error:
        traceback.print_exc()
        response = {"error": f"{type(error).__name__}: {error}"}
        exit_code = 1
    Path(result_file).write_text(json.dumps(response), encoding="utf-8")
    return exit_code


if __name__ == "__main__":
    # Script execution puts this package directory first on the import path, where its modules
    # could shadow top-level modules that SimReady imports.
    if sys.path and Path(sys.path[0]).resolve() == Path(__file__).resolve().parent:
        del sys.path[0]
    # Move the client's pipe off standard input so SimReady and the processes it starts neither inherit
    # it nor block reading it; os.dup returns a non-inheritable descriptor.
    client_pipe = os.dup(0)
    with open(os.devnull, "rb") as null:
        os.dup2(null.fileno(), 0)
    threading.Thread(target=_exit_when_client_exits, args=(client_pipe,), daemon=True).start()
    raise SystemExit(main(*sys.argv[1:]))
