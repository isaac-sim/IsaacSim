# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Call a running viewer's HTTP service and wait, bounded, for its asynchronous work."""

from __future__ import annotations

import json
import time
from collections.abc import Callable
from typing import TYPE_CHECKING
from urllib.error import HTTPError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

if TYPE_CHECKING:
    from isaacsim.viewer import Viewer


def request(viewer: Viewer, path: str, body: dict | None = None) -> tuple[int, object, object]:
    """Call the live HTTP service.

    Args:
        viewer: Running viewer.
        path: Route including query parameters.
        body: Optional JSON request body.

    Returns:
        HTTP status, decoded body and response headers.
    """
    base = urlsplit(viewer.url)
    req = Request(
        f"{base.scheme}://{base.netloc}{path}",
        data=None if body is None else json.dumps(body).encode(),
        headers={"Content-Type": "application/json"},
    )
    try:
        reply = urlopen(req, timeout=10)
    except HTTPError as error:
        reply = error
    with reply:
        content = reply.read()
        if "application/json" in reply.headers.get("Content-Type", ""):
            content = json.loads(content)
        return reply.status, content, reply.headers


def wait_until(condition: Callable[[], bool], *, timeout: float = 3.0) -> None:
    """Wait for asynchronous work with a bounded, diagnostic deadline.

    Args:
        condition: Predicate that becomes true when the expected work completes.
        timeout: Maximum wait in seconds.
    """
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "Asynchronous viewer work did not complete"
        time.sleep(0.005)


def wait_for_frame(viewer: Viewer, owner: str, pane: str, *, frame_id: int | None = None) -> tuple:
    """Wait for background delivery without pumping controls or presentation.

    Args:
        viewer: Running viewer whose HTTP service supplies the image.
        owner: Session owning the pane.
        pane: Image subscription identifier.
        frame_id: Required publication identity, or None to accept any image.

    Returns:
        HTTP status, image payload and response headers.
    """
    response = None

    def received() -> bool:
        nonlocal response
        response = request(viewer, f"/managed-frame?session={owner}&id={pane}")
        return response[0] == 200 and (frame_id is None or int(response[2]["X-Frame-frame-id"]) == frame_id)

    wait_until(received)
    return response
