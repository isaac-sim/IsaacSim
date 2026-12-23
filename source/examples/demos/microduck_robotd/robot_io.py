# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Simulate the MicroDuck servos, IMU, ToF sensor, and head camera that Pollen's daemons read in simulation."""

from __future__ import annotations

import json
import queue
import socket
import socketserver
import struct
import threading
import time

import numpy as np

PROTOCOL = 1
"""Body protocol version; ``hello`` must carry the same value."""
SERVOS = (
    "left_hip_yaw",
    "left_hip_roll",
    "left_hip_pitch",
    "left_knee",
    "left_ankle",
    "neck_pitch",
    "head_pitch",
    "head_yaw",
    "head_roll",
    "mouth",
    "right_hip_yaw",
    "right_hip_roll",
    "right_hip_pitch",
    "right_knee",
    "right_ankle",
)
"""Servo order on the wire."""
NOMINAL_VOLTS = 7.4
NOMINAL_TEMPERATURE_C = 32.0
FRAME_WIDTH, FRAME_HEIGHT, FRAME_RATE = 640, 360, 30
"""Head-camera frames as Pollen's simulator sends them; set ``mediad``'s ``[media] quality`` to ``360p30``."""
# BT.601 limited range, as mediad decodes frames: Y in [16, 235], U and V in [16, 240].
_UYVY = np.array([[-0.168736, -0.331264, 0.5], [0.299, 0.587, 0.114], [0.5, -0.418688, -0.081312]])
_UYVY *= [[224 / 255], [219 / 255], [224 / 255]]


class RobotIoServer(socketserver.ThreadingTCPServer):
    """Answer one JSON request per line from the latest sensors, and queue commands for the control loop.

    Args:
        address: Host and port to listen on.
        sensors: First ``read`` answer.
        tof: First ``tof`` answer.
    """

    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, address: tuple[str, int], sensors: dict, tof: dict) -> None:
        super().__init__(address, _Handler)
        #: Latest ``read`` answer, updated each control step.
        self.sensors = sensors
        #: Latest ``tof`` answer for ``tofd --sim``, updated each control step.
        self.tof = tof
        self._commands: queue.SimpleQueue[dict] = queue.SimpleQueue()
        threading.Thread(target=self.serve_forever, daemon=True).start()

    def requests(self) -> list[dict]:
        """Return the ``write``, ``gain``, and ``torque`` requests received since the last call.

        Returns:
            The requests, oldest first.
        """
        return [self._commands.get_nowait() for _ in range(self._commands.qsize())]

    def answer(self, request: dict) -> dict:
        """Answer one request.

        Args:
            request: Decoded request with its ``op``.

        Returns:
            The answer to send back.

        Raises:
            ValueError: If the request has the wrong protocol, target count, or operation.
        """
        op = request["op"]
        if op == "hello":
            if request["protocol"] != PROTOCOL:
                raise ValueError(
                    f"the daemon speaks protocol {request['protocol']} and this simulator speaks {PROTOCOL}"
                )
            return {"protocol": PROTOCOL}
        if op == "read":
            return self.sensors
        if op == "tof":
            return self.tof
        if op == "slow":
            return {"volts": NOMINAL_VOLTS, "temps_c": [NOMINAL_TEMPERATURE_C] * len(SERVOS)}
        if op == "write":
            request = {"op": op, "targets": [float(target) for target in request["targets"]]}
            if len(request["targets"]) != len(SERVOS):
                raise ValueError(f"write needs {len(SERVOS)} targets")
        elif op == "gain":
            request = {"op": op, "kp": int(request["kp"])}
        elif op == "torque":
            request = {"op": op, "on": bool(request["on"])}
        else:
            raise ValueError(f"unknown op {op!r}")
        self._commands.put(request)
        return {}


class _Handler(socketserver.StreamRequestHandler):
    def handle(self) -> None:
        # Nagle would delay each small answer by up to 40 ms, twice the 20 ms control tick.
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        for line in self.rfile:
            try:
                answer = self.server.answer(json.loads(line))
            except Exception as error:
                answer = {"error": str(error)}
            self.wfile.write(json.dumps(answer).encode() + b"\n")


def to_uyvy(rgb: np.ndarray) -> bytes:
    """Pack an RGB image as UYVY, the format of ``mediad``'s camera pipeline, with the chroma of each pixel pair averaged.

    Args:
        rgb: Image shaped ``(height, width, 3)`` with an even width.

    Returns:
        The packed frame, two bytes per pixel.
    """
    u, y, v = np.moveaxis(rgb.astype(np.float32) @ _UYVY.T + [128.0, 16.0, 128.0], -1, 0)
    packed = np.stack([(u[:, 0::2] + u[:, 1::2]) / 2, y[:, 0::2], (v[:, 0::2] + v[:, 1::2]) / 2, y[:, 1::2]], axis=-1)
    return np.clip(packed, 0, 255).astype(np.uint8).tobytes()


class FrameServer(socketserver.ThreadingTCPServer):
    """Send the latest head-camera image to ``mediad --sim-camera`` as length-prefixed UYVY frames.

    Args:
        address: Host and port to listen on.
    """

    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, address: tuple[str, int]) -> None:
        super().__init__(address, _FrameHandler)
        #: Latest RGB image from the renderer.
        self.image: np.ndarray | None = None
        threading.Thread(target=self.serve_forever, daemon=True).start()


class _FrameHandler(socketserver.BaseRequestHandler):
    def handle(self) -> None:
        self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        due = time.monotonic()
        try:
            while True:
                if self.server.image is not None:
                    frame = to_uyvy(self.server.image)
                    self.request.sendall(struct.pack("<I", len(frame)) + frame)
                due = max(due + 1 / FRAME_RATE, time.monotonic())
                time.sleep(max(0.0, due - time.monotonic()))
        except OSError:
            pass  # mediad went away.
