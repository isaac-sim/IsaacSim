# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Send an exported image descriptor to a local consumer through LocalTextureServer."""

# doc-snippet: requires=linux

# [start-local-textures]
import json
import os
import socket
from contextlib import ExitStack
from tempfile import TemporaryDirectory, TemporaryFile
from unittest.mock import patch

from isaacsim.viewports.presentation import LocalTextureServer

# Give this example a private socket directory and restore the environment on exit.
with TemporaryDirectory() as runtime, patch.dict(os.environ, XDG_RUNTIME_DIR=runtime), ExitStack() as cleanup:
    # A file stands in for the DMA-BUF descriptor that a renderer exports.
    image = cleanup.enter_context(TemporaryFile())
    image.write(b"pixels")
    image.flush()
    sessions = {"session-1": image}  # The application authorizes and expires sessions.

    def read(request: dict) -> tuple[dict, list[int], object]:
        """Answer one request with image metadata, its descriptors, and the owner of the exported storage."""
        source = sessions[request["session"]]  # A KeyError is sent to the client as an error reply.
        return {"width": 2, "height": 1, "format": "rgba8"}, [source.fileno()], source

    server = LocalTextureServer(read)
    cleanup.callback(server.close)

    # The consumer, normally in another process, receives its own copy of the descriptor.
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as client:
        client.connect(server.path)
        client.send(json.dumps({"session": "session-1"}).encode())
        reply, descriptors, _, _ = socket.recv_fds(client, 8192, 4)
    for descriptor in descriptors:
        cleanup.callback(os.close, descriptor)
    print(json.loads(reply), len(descriptors))  # {'width': 2, 'height': 1, 'format': 'rgba8'} 1
    assert json.loads(reply)["format"] == "rgba8" and len(descriptors) == 1
    assert descriptors[0] != image.fileno() and os.pread(descriptors[0], 6, 0) == b"pixels"
# [end-local-textures]
