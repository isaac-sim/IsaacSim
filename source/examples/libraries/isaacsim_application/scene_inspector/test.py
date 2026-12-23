# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise the example's real read-only host, scene data, and OpenGL viewport."""

from __future__ import annotations

import json
import tempfile
import time
import unittest
from email.message import Message
from pathlib import Path
from typing import Any
from urllib.error import HTTPError
from urllib.parse import urlencode
from urllib.request import Request, urlopen

from isaacsim.viewports.authoring import OrbitCamera, framing_distance, standard_view_angles
from main import build_host


class SceneInspectorTests(unittest.TestCase):
    """Check the public routes supplied by the example's actual host configuration."""

    def setUp(self) -> None:
        """Start the example and authenticate with its constructor credential."""
        self.host = build_host()
        self.addCleanup(self.host.stop)
        self.host.start()
        connection = self._json("POST", "/connect", {"role": "constructor", "token": self.host.token}, status=201)
        self.assertEqual(connection["role"], "constructor")
        self.assertFalse(connection["capabilities"]["stage_writes"])
        self.query = urlencode({"session": connection["session_id"]})
        simulation = self._json("GET", "/simulations")["simulations"][0]
        self.resource = f"/simulations/{simulation['simulation_id']}/world-state"

    def _request(self, method: str, path: str, body: dict[str, Any] | None = None) -> tuple[int, Message, bytes]:
        """Send a real HTTP request, retaining error responses for policy assertions."""
        request = Request(
            self.host.url + path,
            method=method,
            data=None if body is None else json.dumps(body).encode(),
            headers={"Content-Type": "application/json"},
        )
        try:
            response = urlopen(request, timeout=15)
        except HTTPError as error:
            response = error
        with response:
            return response.status, response.headers, response.read()

    def _json(self, method: str, path: str, body: dict[str, Any] | None = None, *, status: int = 200) -> dict[str, Any]:
        """Read a JSON reply and require its expected HTTP status."""
        actual, _, payload = self._request(method, path, body)
        result = json.loads(payload)
        self.assertEqual(actual, status, result)
        return result

    def _read(self, path: str, name: str) -> Any:
        """Read the latest value of one published attribute through the simulation data route."""
        # Omitting the time range reads the latest sealed time in one request, so no publication can expire it.
        response = self._json(
            "POST",
            self.resource + ":read",
            {
                "read": {
                    "select": ["usd-path", name],
                    "filter": {
                        "predicates": [
                            {"attribute": "usd-path", "op": "IN", "values": {"packed_string": {"values": [path]}}}
                        ]
                    },
                }
            },
        )
        column = response["result_sets"][0]["columns"][1]
        return next(iter(column.values()))["values"][0]

    def test_read_only_viewer(self) -> None:
        """Keep browsing, inspection, rendering, and picking while refusing valid edit requests."""
        cube = "/World/BlueCube"
        self.assertFalse(self._json("GET", "/capabilities")["stage_writes"])
        self.assertIn(cube, self._read("/World", "usd-children"))
        self.assertEqual(self._read(cube, "size"), 1.0)
        metadata = self._json("GET", "/prim/metadata?" + urlencode({"path": cube}))
        self.assertTrue(metadata["valid"])
        size = next(row for row in metadata["attributes"] if row["name"] == "size")
        self.assertTrue(size["readable"])
        self.assertTrue(all(not row["writable"] for row in metadata["attributes"]))
        self.assertEqual(size["write_reason"], "This host serves the stage read-only")

        # Constructor rights ensure the configured host policy causes these denials.
        for name, value, kind in (("size", 2.0, "double"), ("visibility", "invisible", "token")):
            with self.subTest(attribute=name):
                before = self._read(cube, name)
                error = self._json(
                    "POST",
                    self.resource + ":write?" + self.query,
                    {
                        "write": [
                            {
                                "update": {
                                    "keys": {"packed_string": {"values": [cube]}},
                                    "attributes": [name],
                                    "columns": [{f"packed_{kind}": {"values": [value]}}],
                                }
                            }
                        ]
                    },
                    status=403,
                )
                self.assertEqual(error["code"], "PERMISSION_DENIED")
                self.assertEqual(error["details"]["reason"], "read_only")
                self.assertEqual(self._read(cube, name), before)
        with tempfile.TemporaryDirectory() as directory:
            error = self._json(
                "POST",
                "/content/mkdir?" + self.query,
                {"parent": directory, "name": "forbidden"},
                status=503,
            )
            self.assertEqual(error["code"], "no_content_edit")
            self.assertFalse((Path(directory) / "forbidden").exists())

        generation = self._json("GET", "/state")["generation"]
        deadline = time.monotonic() + 10
        while True:
            snapshot = self._json(
                "POST",
                "/prim/inspection?" + self.query,
                {"paths": [cube], "generation": generation, "refresh": True},
            )
            if snapshot["state"] == "ready":
                break
            self.assertEqual(snapshot["state"], "pending", snapshot)
            self.assertLess(time.monotonic(), deadline, "Live inspection did not become ready")
            time.sleep(0.05)
        self.assertIn(cube, snapshot["objects"])
        self.assertIsNotNone(snapshot["objects"][cube]["pose"])

        pane = self._json("POST", "/managed-viewports/open?" + self.query, {"source": "lite.gl"})
        self._json(
            "POST",
            "/managed-viewports/update?" + self.query,
            {"id": pane["id"], "visible": True, "width": 640, "height": 480},
        )
        deadline = time.monotonic() + 30
        while True:
            streams = self._json("GET", "/capabilities?" + self.query)["view_streams"]
            if streams:
                break
            self.assertLess(time.monotonic(), deadline, "Viewport output did not become ready")
            time.sleep(0.05)
        camera = self._json("GET", "/viewport?view=0&" + self.query)["cameras"]["free"]
        target = tuple(self._read(cube, "omni:fabric:worldMatrix")[12:15])
        pose = OrbitCamera(
            target, framing_distance(self._read(cube, "size") * 3**0.5 / 2), *standard_view_angles("perspective")
        )
        self._json(
            "POST",
            self.resource + ":write?" + self.query,
            {
                "write": [
                    {
                        "update": {
                            "keys": {"packed_string": {"values": [camera]}},
                            "attributes": ["omni:xform", "focusDistance", "omni:resetXformStack"],
                            "columns": [
                                {"packed_matrix4d": {"values": [list(pose.matrix())]}},
                                {"packed_float": {"values": [pose.distance]}},
                                {"packed_bool": {"values": [True]}},
                            ],
                        }
                    }
                ],
            },
        )
        self.assertEqual(self._read(camera, "omni:xform"), list(pose.matrix()))
        frame_path = "/frame?" + urlencode({"id": streams[0]["stream"], "timeout_s": 2}) + "&" + self.query
        while True:
            status, headers, pixels = self._request("GET", frame_path)
            self.assertIn(status, (200, 204))
            if status == 200:
                self.assertTrue(headers.get_content_type().startswith("image/"))
                self.assertTrue(pixels)
                picked = self._json("POST", "/pick?view=0&" + self.query, {"x": 0.5, "y": 0.5})
                if cube in [hit["prim_path"] for hit in picked["hits"]]:
                    break
            self.assertLess(time.monotonic(), deadline, "The rendered cube could not be picked")
            time.sleep(0.05)
        self._json("POST", "/selection?" + self.query, {"paths": [cube]})
        self._json("POST", "/managed-viewports/close?" + self.query, {"id": pane["id"]})
        self.assertIsNone(self._json("GET", "/state")["failure"])


if __name__ == "__main__":
    result = unittest.main(exit=False)
    if not result.result.wasSuccessful():
        raise SystemExit(1)
    print("Read-only scene inspector test passed.")
