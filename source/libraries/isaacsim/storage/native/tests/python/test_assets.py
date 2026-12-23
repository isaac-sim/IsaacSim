# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test asset-root configuration without network or simulator dependencies."""

from __future__ import annotations

import warnings
from pathlib import Path

import pytest
from isaacsim.storage.native import get_asset_root_path, get_assets_root_path


@pytest.mark.parametrize("configured", [None, "", " ", "\t\r\n "])
def test_public_default(monkeypatch: pytest.MonkeyPatch, configured: str | None) -> None:
    """Use the published collection when configuration is absent or blank.

    Args:
        monkeypatch: Fixture for isolated environment changes.
        configured: Optional blank environment override.
    """
    monkeypatch.delenv("ISAACSIM_ASSET_ROOT", raising=False)
    if configured is not None:
        monkeypatch.setenv("ISAACSIM_ASSET_ROOT", configured)
    expected = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.3"
    assert get_asset_root_path() == expected


@pytest.mark.parametrize(
    ("configured", "expected"),
    [
        ("https://assets.example/Isaac/6.1///", "https://assets.example/Isaac/6.1"),
        ("omniverse://asset-server/Assets/", "omniverse://asset-server/Assets"),
        ("/mnt/Isaac Assets/", "/mnt/Isaac Assets"),
        ("assets/", "assets"),
        (" \t/mnt/Isaac Assets/\n", "/mnt/Isaac Assets"),
        ("file:///", "file:///"),
        ("file:///mnt/Isaac Assets/", "file:///mnt/Isaac Assets"),
        ("C:/Isaac Assets/", "C:/Isaac Assets"),
        ("C:\\Isaac Assets\\", "C:\\Isaac Assets"),
        ("\\\\server\\share\\assets\\", "\\\\server\\share\\assets"),
        ("/", "/"),
        ("C:/", "C:/"),
        ("C:\\", "C:\\"),
        ("//server/share/", "//server/share/"),
    ],
)
def test_configured_root(monkeypatch: pytest.MonkeyPatch, configured: str, expected: str) -> None:
    """Normalize URL and local roots without losing filesystem anchors.

    Args:
        monkeypatch: Fixture for isolated environment changes.
        configured: Root supplied by the caller.
        expected: Normalized root with its filesystem anchor preserved.
    """
    monkeypatch.setenv("ISAACSIM_ASSET_ROOT", configured)
    assert get_asset_root_path() == expected


def test_configuration_is_read_on_each_call(monkeypatch: pytest.MonkeyPatch) -> None:
    """Observe environment changes made after the public function was imported.

    Args:
        monkeypatch: Fixture for isolated environment changes.
    """
    monkeypatch.setenv("ISAACSIM_ASSET_ROOT", "/first/")
    assert get_asset_root_path() == "/first"
    monkeypatch.setenv("ISAACSIM_ASSET_ROOT", "/second/")
    assert get_asset_root_path() == "/second"


@pytest.mark.parametrize("configured", [None, "", " \t", " /local/Isaac Assets/ ", "file:///"])
def test_deprecated_alias(monkeypatch: pytest.MonkeyPatch, configured: str | None) -> None:
    """Preserve the old result and point the deprecation warning at the caller.

    Args:
        monkeypatch: Fixture for isolated environment changes.
        configured: Optional root override to resolve through both public names.
    """
    monkeypatch.delenv("ISAACSIM_ASSET_ROOT", raising=False)
    if configured is not None:
        monkeypatch.setenv("ISAACSIM_ASSET_ROOT", configured)
    expected = get_asset_root_path()
    with pytest.warns(DeprecationWarning, match=r"use get_asset_root_path\(\) instead") as recorded:
        assert get_assets_root_path() == expected
    assert len(recorded) == 1
    assert Path(recorded[0].filename).resolve() == Path(__file__).resolve()

    monkeypatch.setenv("ISAACSIM_ASSET_ROOT", "/updated/")
    with pytest.warns(DeprecationWarning):
        assert get_assets_root_path() == "/updated"


def test_primary_api_has_no_deprecation_warning(monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep the primary API usable when deprecations are treated as errors.

    Args:
        monkeypatch: Fixture for isolated environment changes.
    """
    monkeypatch.setenv("ISAACSIM_ASSET_ROOT", "/assets/")
    with warnings.catch_warnings():
        warnings.simplefilter("error", DeprecationWarning)
        assert get_asset_root_path() == "/assets"
