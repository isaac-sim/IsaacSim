# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Launch an Electron client that starts a separate application host module."""

# doc-snippet: requires=linux,display

import os
import socket
import tempfile
import textwrap
import time
from pathlib import Path

# Stand-in application: a renderer entry that starts the app shell, and a host that records a client connection.
start = Path.cwd()
workspace = tempfile.TemporaryDirectory()
application = Path(workspace.name)
(application / "renderer").mkdir()
(application / "renderer" / "index.js").write_text(
    "import { startApp } from '@isaacsim/application/renderer';\n"
    "await startApp({ id: 'my-application', title: 'My application', panels: ['viewports'] });\n"
)
(application / "my_application").mkdir()
(application / "my_application" / "__init__.py").write_text("")
(application / "my_application" / "host.py").write_text(textwrap.dedent("""
        import argparse
        import os
        import sys
        import threading
        import time
        from pathlib import Path

        from isaacsim.application.host import AppHost, World, add_host_arguments
        from isaacsim.simulation import RationalRate

        parser = argparse.ArgumentParser()
        add_host_arguments(parser)
        parser.add_argument("--scene", required=True)
        arguments = parser.parse_args()


        def open_world(scene, wake):
            layer = '#usda 1.0\\n(upAxis = "Z"; metersPerUnit = 1; kilogramsPerUnit = 1)\\ndef Xform "World" {}\\n'
            return World.open(layer, scene=scene, rate=RationalRate(60), on_capture_submit=wake)


        host = AppHost(open_world=open_world, scene=arguments.scene, port=arguments.port)


        def record_client():
            # Wait for a client session and an open world; "capture" is set once the world exists.
            while not host.sessions.all() or host.simulation.status()["capture"] is None:
                time.sleep(0.05)
            Path(os.environ["MY_APPLICATION_CONNECTED"]).write_text(arguments.scene)


        threading.Thread(target=record_client, daemon=True).start()
        sys.exit(host.serve(on_listening=lambda: print("SERVICE_READY", flush=True)))
        """))
connected = application / "connected"
os.environ["MY_APPLICATION_CONNECTED"] = str(connected)
os.environ["PYTHONPATH"] = os.pathsep.join(filter(None, [str(application), os.environ.get("PYTHONPATH")]))
os.chdir(application)

# Run alongside other desktop hosts without using their default port.
with socket.socket() as probe:
    probe.bind(("127.0.0.1", 0))
    os.environ["MY_APPLICATION_PORT"] = str(probe.getsockname()[1])


# [start-launch]
from pathlib import Path

from isaacsim.application.client import start_desktop

desktop = start_desktop(
    {
        "title": "My application",
        "rendererDir": str(Path("renderer").resolve()),
        "rendererEntry": "index.js",
        "envPrefix": "MY_APPLICATION",
    },
    host_module="my_application.host",
    host_arguments=["--scene", "scene.usda"],
)
# [end-launch]

try:
    deadline = time.monotonic() + 120
    while not connected.exists() and desktop.returncode is None and time.monotonic() < deadline:
        time.sleep(0.1)
finally:
    desktop.close()

assert connected.exists(), "The Electron client never connected to the host"
assert connected.read_text() == "scene.usda", "The host did not receive host_arguments"
assert desktop.returncode == 0, f"Electron exited with status {desktop.returncode}"
os.chdir(start)
workspace.cleanup()
