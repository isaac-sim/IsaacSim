# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check that HTTP actions are validated and applied only in the example loop."""

from __future__ import annotations

import threading
import unittest
from http import HTTPStatus
from types import SimpleNamespace
from typing import Any
from urllib.error import HTTPError
from urllib.parse import parse_qs, urlsplit
from urllib.request import Request, urlopen

from isaacsim.application.host import Access, Router, ServiceError
from isaacsim.viewer import Viewer, ViewerConfig
from isaacsim.viewports import CallbackSource, Viewport
from main import Counter


class CounterTests(unittest.TestCase):
    """Exercise the example's actual route handlers and action queue."""

    def setUp(self) -> None:
        """Create fresh state and register its routes."""
        self.counter = Counter()
        self.router = Router()
        self.counter.register_routes(self.router)
        self.action = self.router.resolve("POST", "/example/action")

    def submit(self, body: dict[str, Any]) -> dict[str, bool]:
        """Call the HTTP handler with a parsed request body.

        Args:
            body: Parsed JSON supplied by a client.

        Returns:
            The handler's acknowledgement.
        """
        return self.action.handler(SimpleNamespace(json=lambda: body))

    def test_actions_wait_for_the_owner_loop(self) -> None:
        """Submitting on a request thread must not change Python state."""
        thread = threading.Thread(target=lambda: self.submit({"action": "increment"}))
        thread.start()
        thread.join()
        self.assertEqual(self.counter.snapshot()["count"], 0)
        self.counter.process_events()
        self.assertEqual(self.counter.snapshot(), {"count": 1, "message": "Count: 1"})
        self.submit({"action": "hello"})
        self.counter.process_events()
        self.assertEqual(self.counter.snapshot()["message"], "Hello from Python! Count: 1")
        self.submit({"action": "reset"})
        self.counter.process_events()
        self.assertEqual(self.counter.snapshot(), {"count": 0, "message": "Count: 0"})
        self.assertEqual(self.action.access, Access.COMMAND)
        self.assertEqual(self.router.resolve("GET", "/example/state").access, Access.SESSION)

    def test_invalid_actions_and_queue_overflow_are_rejected(self) -> None:
        """Refuse malformed requests and cap pending work."""
        for body in [{}, {"action": []}, {"action": "unknown"}, {"action": "reset", "extra": True}]:
            with self.assertRaises(ServiceError) as error:
                self.submit(body)
            self.assertEqual(error.exception.status, HTTPStatus.BAD_REQUEST)
        for _ in range(64):
            self.submit({"action": "increment"})
        with self.assertRaises(ServiceError) as error:
            self.submit({"action": "increment"})
        self.assertEqual(error.exception.status, HTTPStatus.TOO_MANY_REQUESTS)
        self.counter.process_events()
        self.assertEqual(self.counter.snapshot()["count"], 64)

    def test_live_viewer_validates_requests_and_enforces_roles(self) -> None:
        """Send real HTTP requests through the example's running viewer routes."""
        import json

        # A viewport whose callback never produces a frame, so the test needs no renderer.
        viewport = Viewport(CallbackSource(lambda: None), source_id="test")
        viewer = Viewer(viewport, ViewerConfig(desktop=False))
        self.counter.register_routes(viewer.router)

        def call(method: str, path: str, body: object = None) -> tuple[int, dict[str, Any]]:
            """Call the local viewer without exposing its credential."""
            base = urlsplit(viewer.url)
            req = Request(
                f"{base.scheme}://{base.netloc}{path}",
                method=method,
                data=json.dumps(body).encode() if method == "POST" else None,
                headers={"Content-Type": "application/json"},
            )
            try:
                reply = urlopen(req, timeout=10)
            except HTTPError as error:
                reply = error
            with reply:
                return reply.status, json.loads(reply.read())

        try:
            with viewer:
                self.assertEqual(call("GET", "/example/state")[0], 401)
                self.assertEqual(call("POST", "/example/action", {"action": "increment"})[0], 401)
                token = parse_qs(urlsplit(viewer.url).query)["token"][0]
                _, owner = call("POST", "/connect", {"role": "constructor", "token": token})
                _, observer = call("POST", "/connect", {"role": "observer"})
                owner_query = f"?session={owner['session_id']}"
                observer_query = f"?session={observer['session_id']}"
                self.assertEqual(call("GET", "/example/state" + observer_query)[0], 200)
                self.assertEqual(call("POST", "/example/action" + observer_query, {"action": "increment"})[0], 403)
                self.assertEqual(
                    call("POST", "/example/action" + owner_query, {"action": "increment"}), (200, {"queued": True})
                )
                self.assertEqual(call("GET", "/example/state" + owner_query)[1]["count"], 0)
                self.counter.process_events()
                self.assertEqual(call("GET", "/example/state" + owner_query)[1]["count"], 1)
                _, operator = call("POST", "/connect", {"role": "operator"})
                operator_query = f"?session={operator['session_id']}"
                self.assertEqual(
                    call("POST", "/example/action" + operator_query, {"action": "hello"}), (200, {"queued": True})
                )
                self.counter.process_events()
                self.assertEqual(
                    call("GET", "/example/state" + operator_query)[1]["message"], "Hello from Python! Count: 1"
                )
                for body in [None, [], {"action": []}, {"action": "unknown"}]:
                    self.assertEqual(call("POST", "/example/action" + owner_query, body)[0], 400)
        finally:
            viewer.close()
            viewport.close()


if __name__ == "__main__":
    result = unittest.main(exit=False)
    if not result.result.wasSuccessful():
        raise SystemExit(1)
    print("Custom panel callback tests passed.")
