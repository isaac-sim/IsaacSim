# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# [start-retrieve]
"""Download a SimReady asset and prepare it for a target profile."""

from __future__ import annotations

import argparse
import asyncio

from isaacsim.storage.retrieve import fetch


def main() -> None:
    """Retrieve the asset and print its USD path."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--uri", help="SimReady asset URI, preferably pinned to a dataset commit")
    parser.add_argument("--python", help="Python interpreter of a separate SimReady environment (optional)")
    parser.add_argument("--profile", default="Asset-Optimization@1.1.0", help="SimReady target profile")
    args = parser.parse_args()
    if args.uri is None:
        parser.print_help()
        return
    local_path = asyncio.run(
        fetch(
            args.uri,
            profile=args.profile,
            python_executable=args.python,
        )
    )
    print(f"Asset saved to: {local_path}")


if __name__ == "__main__":
    main()
# [end-retrieve]
