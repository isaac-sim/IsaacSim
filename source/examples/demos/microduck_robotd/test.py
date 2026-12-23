# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Drive the public example with fake Pollen daemons and check body and camera replies."""

from __future__ import annotations

import json
import socket
import struct
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import patch

import main as example
from robot_io import FRAME_HEIGHT, FRAME_WIDTH, PROTOCOL, SERVOS, FrameServer, RobotIoServer


def test() -> None:
    """Read the body at robotd's 50 Hz and the head camera while the example runs."""
    assert example._robot_usd("~/assets") == str(Path.home() / "assets" / example._ROBOT_ASSET)
    assert example._robot_usd("assets") == str(Path.cwd() / "assets" / example._ROBOT_ASSET)
    assert example._robot_usd(Path.cwd().as_uri()) == str(Path.cwd() / example._ROBOT_ASSET)
    assert example._robot_usd("ovstorage://example") == f"ovstorage://example/{example._ROBOT_ASSET}"
    frames, held, released, tof, images = [], [], [], [], []
    yaw = SERVOS.index("head_yaw")
    # The clients wait as long as the example runs: its first camera frame follows simulation start-up, which
    # compiles kernels and starts the renderer, and can take minutes on a cold cache.
    finished = threading.Event()

    def receive(connection: socket.socket, size: int, index: int) -> bytes:
        data = bytearray()
        while len(data) < size:
            try:
                chunk = connection.recv(size - len(data))
            except TimeoutError:
                if finished.is_set():
                    raise TimeoutError(
                        f"The example ended before the head camera sent frame {index + 1} of 10."
                    ) from None
                continue
            if not chunk:
                raise ConnectionError("The frame server closed the connection.")
            data += chunk
        return bytes(data)

    def robotd(address: tuple[str, int]) -> None:
        # A fixed per-call deadline is safe: the body server answers from its own thread, even while the first
        # physics steps compile kernels.
        with socket.create_connection(address, timeout=30) as connection, connection.makefile("r") as lines:

            def call(**request: object) -> dict:
                connection.sendall(json.dumps(request).encode() + b"\n")
                return json.loads(lines.readline())

            assert call(op="hello", protocol=PROTOCOL, joints=len(SERVOS)) == {"protocol": PROTOCOL}
            assert call(op="bad") == {"error": "unknown op 'bad'"}
            assert call(op="slow")["volts"] > 0
            assert call(op="gain", kp=160) == {}
            tof.append(call(op="tof"))
            while not finished.is_set():
                frame = call(op="read")
                frames.append(frame)
                if frame["sim_time"] > 4.2 and not held:
                    held.append(frame)
                    targets = list(frame["positions"])
                    targets[yaw] = 0.3
                    assert call(op="torque", on=True) == {}
                    assert call(op="write", targets=targets) == {}
                if frame["sim_time"] > 4.75 and not released:
                    assert call(op="torque", on=False) == {}
                    released.append(frame)
                if frame["sim_time"] > 4.85 and released:
                    break
                time.sleep(0.02)

    def mediad(address: tuple[str, int]) -> None:
        with socket.create_connection(address, timeout=1) as connection:
            for index in range(10):
                (size,) = struct.unpack("<I", receive(connection, 4, index))
                images.append(receive(connection, size, index))

    with ThreadPoolExecutor(max_workers=2) as clients:
        pending = []

        def body_server(address: tuple[str, int], sensors: dict, depth: dict) -> RobotIoServer:
            server = RobotIoServer(address, sensors, depth)
            pending.append(clients.submit(robotd, server.server_address))
            return server

        def frame_server(address: tuple[str, int]) -> FrameServer:
            server = FrameServer(address)
            pending.append(clients.submit(mediad, server.server_address))
            return server

        with patch.object(example, "RobotIoServer", body_server), patch.object(example, "FrameServer", frame_server):
            try:
                example.main(["--headless", "--port", "0", "--duration", "5", "--camera", "--frame-port", "0"])
            finally:
                finished.set()
        for client in pending:
            client.result()

    end = frames[-1]["sim_time"] if frames else float("nan")
    assert held, f"The example ended at sim time {end:.2f} s before robotd turned the torque on."
    assert released, f"The example ended at sim time {end:.2f} s before robotd turned the torque off."
    assert len(frames) > 100, f"Read only {len(frames)} frames in 5 s."
    assert tof[0]["status"][-1] == 5 and tof[0]["status"][0] == 255, tof
    assert all(len(image) == FRAME_WIDTH * FRAME_HEIGHT * 2 for image in images), len(images)
    assert images and max(images[-1][1::2]) - min(images[-1][1::2]) > 10, "The head-camera image is blank."
    assert len(frames[-1]["positions"]) == len(frames[-1]["velocities"]) == len(SERVOS)
    assert abs(held[0]["imu"]["gravity"][2] + 1) < 0.01 and held[0]["trunk_z"] > 0.1, held[0]
    head_yaw = [frame["positions"][yaw] for frame in frames if 4.2 < frame["sim_time"] < 4.75]
    assert max(head_yaw) > 0.25, head_yaw


if __name__ == "__main__":
    test()
    print("robotd body example passed.")
