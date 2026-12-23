# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test the borrowed stage example."""

from __future__ import annotations

import main as example


def main() -> None:
    """Verify the context reads the authored prims after ``finalize()``, and both owners keep their stages with them.

    Raises:
        RuntimeError: The finalized context or an owner misses a prim that a borrowing context authored.
    """
    result = example.main()
    expected = ["Cube", "Sphere"]
    if result != {"finalized": expected, "editor": expected, "runtime": expected}:
        raise RuntimeError(f"Owners do not read the borrowed authoring: {result}")
    print("Borrowed stage test passed.")


if __name__ == "__main__":
    main()
