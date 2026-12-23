# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Host a falling cube's physics at 60 Hz, served to a renderer process and a controller process it starts."""

from __future__ import annotations

import argparse
import os
import secrets
import subprocess
import sys
import tempfile
import threading
from contextlib import ExitStack
from dataclasses import dataclass
from pathlib import Path

import isaacsim.physics_engines.physx  # noqa: F401
from isaacsim.context.local import make_local_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import make_simulation
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig
from scene import CUBE, PHYSICS_RATE, RENDER_RATE, SIMULATION_ID, TIMEOUT_NS, TOKEN_VARIABLE, author_scene

HERE = Path(__file__).parent


@dataclass(frozen=True)
class RunResult:
    """What the run produced: the renderer's frames in time order, and the cube's height at the end."""

    frames: list[Path]
    cube_height: float


def main(output: Path, *, backend: str = "lite.gl") -> RunResult:
    """Own the scene and the run, run PhysX, and serve the renderer and the controller in their own processes.

    Args:
        output: Directory where the renderer's process saves its frames.
        backend: Renderer the renderer's process uses, lite.gl or full.rtx.

    Returns:
        The saved frames and the cube's final height.

    Raises:
        StatusError: The run failed, for example because a process exited with an error during it.
        RuntimeError: A process exited with an error after the run ended.
    """
    output.mkdir(parents=True, exist_ok=True)
    # Only the processes this one starts learn the token, so no other process can join or control the run.
    token = secrets.token_hex(16)
    with ExitStack() as cleanup:
        context = make_local_context()
        context.create()
        cleanup.callback(context.close)
        author_scene(context)
        context.finalize()
        simulation = make_simulation(context.stage_id, startup_timeout_ns=TIMEOUT_NS, activation_timeout_ns=TIMEOUT_NS)
        cleanup.enter_context(simulation)
        simulation.create()
        physics_config = PhysicsConfig()
        physics_config.rate = PHYSICS_RATE
        simulation.attach_participant("physics", make_physics(physics_config), position=1)
        # The renderer runs in another process, so its slot here has no participant. Time zero waits for its
        # initialization activation, so the run cannot start without it.
        simulation.attach_participant("renderer", position=2, initialization=True)
        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        config = SimulationServerConfig(
            SIMULATION_ID,
            [listener],
            access_token=token,
            bind_participant=simulation.endpoint_binder(RENDER_RATE),
            accept_control=True,
        )
        # This process's context also serves the reads of the processes that join it.
        with SimulationServer.start(simulation, context, config):
            address = f"127.0.0.1:{listener.port}"
            environment = {**os.environ, TOKEN_VARIABLE: token}
            renderer = [
                sys.executable,
                str(HERE / "renderer.py"),
                address,
                "--output",
                str(output),
                "--backend",
                backend,
            ]
            controller = [sys.executable, str(HERE / "controller.py"), address]
            processes: dict[str, subprocess.Popen] = {}
            watchers: list[threading.Thread] = []

            # A process that exits early fails the run, instead of leaving it waiting for that process forever.
            def watch(name: str, process: subprocess.Popen) -> None:
                if process.wait() != 0:
                    simulation.fail(f"The {name} process failed")

            try:
                # Each process is kept and watched as soon as it starts, so the cleanup below also covers a
                # renderer whose controller then fails to start.
                for name, command in (("renderer", renderer), ("controller", controller)):
                    process = processes[name] = subprocess.Popen(command, env=environment)
                    watcher = threading.Thread(target=watch, args=(name, process))
                    watcher.start()
                    watchers.append(watcher)
                # This process never plays: the controller plays and stops the run, which this waits for.
                simulation.wait()
            finally:
                simulation.stop()
                # The server stays up while the processes finish: the renderer still saves its last frame. Each
                # process gets a minute to exit; one that hangs is then killed.
                for watcher in watchers:
                    watcher.join(timeout=60.0)
                for process in processes.values():
                    if process.poll() is None:
                        process.kill()
                for watcher in watchers:
                    watcher.join()
                for process in processes.values():
                    process.wait()
            failed = [name for name, process in processes.items() if process.returncode != 0]
            if failed:
                raise RuntimeError(f"The {' and '.join(failed)} process failed")
        height = float(context.read(CUBE, "omni:fabric:worldMatrix").numpy().reshape(16)[14])
    frames = sorted(output.glob("frame_*.png"))
    print(f"The renderer process saved {len(frames)} frames to {output}; cube height {height:.3f}.", flush=True)
    return RunResult(frames, height)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="PNG output directory; defaults to a new temporary directory.")
    parser.add_argument(
        "--backend", choices=("lite.gl", "full.rtx"), default="lite.gl", help="Renderer of the renderer process."
    )
    arguments = parser.parse_args()
    output = arguments.output or Path(tempfile.mkdtemp(prefix="three_process_render_"))
    try:
        main(output, backend=arguments.backend)
    except KeyboardInterrupt:
        raise SystemExit(130) from None
