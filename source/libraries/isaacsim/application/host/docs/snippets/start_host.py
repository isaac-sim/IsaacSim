# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Start a CPU-only application host with a cube, query its health route, and stop it on Enter."""

import io
import re
import sys


class Tee(io.StringIO):
    """Keep what the program prints and still show it, also when the program fails."""

    def write(self, text: str) -> int:
        """Write to the real standard output and keep a copy."""
        sys.__stdout__.write(text)
        return super().write(text)


# Stand in for the user: press Enter at the prompt, and keep what the program prints.
sys.stdin = io.StringIO("\n")
printed = sys.stdout = Tee()

# [start-host]
from collections.abc import Callable
from urllib.request import urlopen

from isaacsim.application.host import AppHost, World
from isaacsim.simulation import RationalRate

ROOT_LAYER = """#usda 1.0
(
    upAxis = "Z"
    metersPerUnit = 1
    kilogramsPerUnit = 1
)
def Xform "World"
{
    def Cube "Cube"
    {
    }
}
"""


def open_world(scene: str, wake: Callable[[], None]) -> World:
    """Open the cube world under the ``scene`` name; ``wake`` wakes the host when a command is queued."""
    return World.open(
        ROOT_LAYER,
        scene=scene,
        rate=RationalRate(60),
        on_capture_submit=wake,
    )


with AppHost(open_world=open_world, scene="example.usda") as host:
    print(f"Host API: {host.url}")
    with urlopen(f"{host.url}/health", timeout=5) as response:
        print(response.read().decode())
    input("Press Enter to stop the host. ")
# [end-host]

sys.stdout = sys.__stdout__
url = re.search(r"^Host API: (http://127\.0\.0\.1:\d+)$", printed.getvalue(), re.MULTILINE)[1]
assert '\n{"ok": true}\n' in printed.getvalue()
try:
    urlopen(f"{url}/health", timeout=5)
except TimeoutError:
    raise AssertionError("The host still accepts connections after it stopped") from None
except OSError:  # URLError, or a reset connection, means nothing serves the port.
    pass
else:
    raise AssertionError("The host still serves after the with statement")
