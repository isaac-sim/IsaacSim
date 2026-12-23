# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Isolate viewer texture sockets from the test runner's account configuration."""

from collections.abc import Iterator
from tempfile import TemporaryDirectory

import pytest


@pytest.fixture(autouse=True)
def texture_runtime_directory(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    """Provide a private, short runtime path for native texture sockets.

    Args:
        monkeypatch: Fixture restoring the inherited environment after each test.

    Yields:
        An environment with an owned runtime directory.
    """
    # Pytest's nested temporary paths can exceed the Unix socket address limit.
    with TemporaryDirectory(prefix="isaac-gpu-") as runtime:
        monkeypatch.setenv("XDG_RUNTIME_DIR", runtime)
        yield
