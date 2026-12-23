# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Launch an application from a JSON main-process manifest."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from isaacsim.application.client import launch_desktop


def main() -> int:
    """Read the manifest and return the desktop exit status.

    Returns:
        Desktop process exit status.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path, help="JSON main-process manifest")
    parser.add_argument("--host-module", help="Python host module in the current environment")
    arguments, host_arguments = parser.parse_known_args()
    manifest = json.loads(arguments.manifest.read_text(encoding="utf-8"))
    return launch_desktop(manifest, host_module=arguments.host_module, host_arguments=host_arguments)


if __name__ == "__main__":
    raise SystemExit(main())
