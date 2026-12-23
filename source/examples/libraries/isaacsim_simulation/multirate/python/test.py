# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test the multirate orchestration example."""

from __future__ import annotations

import main as example


def main() -> None:
    """Verify exact rates, NoOutput skips, async results, and bounded completion.

    Raises:
        RuntimeError: The run misses its target time, activation counts, controller times, async result order, or
            final command.
    """
    result = example.main()
    if result.final_time != 100_000_000:
        raise RuntimeError("Bounded run did not reach its target")
    if result.producer_count != 7 or len(result.reported_commands) != 4:
        raise RuntimeError("Incorrect fixed-rate activation counts")
    if result.controller_times != [0, 33_333_333, 50_000_000, 66_666_667, 100_000_000]:
        raise RuntimeError("Controller did not follow actual publications")
    if result.commands != [10, 30, 40, 50, 70] or result.reported_commands != [10, 30, 50, 70]:
        raise RuntimeError("Incorrect async results or pipeline order")
    if result.final_command != 70:
        raise RuntimeError("The owner did not read the final command")
    print("Multirate orchestration test passed.")


if __name__ == "__main__":
    main()
