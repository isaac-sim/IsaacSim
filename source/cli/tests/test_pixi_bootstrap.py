# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test the repository-pinned Pixi bootstrap that the CLI uses."""

from __future__ import annotations

import hashlib
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from isaacsim_cli.core import pixi_bootstrap


class PixiBootstrapTestCase(unittest.TestCase):
    """Tests for repository-pinned Pixi bootstrap behavior."""

    def setUp(self) -> None:
        """Create an isolated repository layout."""
        self.temporary_directory = tempfile.TemporaryDirectory()
        self.repository_root = Path(self.temporary_directory.name)
        self.payload = b"verified-pixi"
        self.digest = hashlib.sha256(self.payload).hexdigest()
        self.metadata_path = self.repository_root / "pixi-bootstrap.json"
        self._write_metadata()

    def tearDown(self) -> None:
        """Remove the isolated repository layout."""
        self.temporary_directory.cleanup()

    def _write_metadata(self, *, url: str | None = None, digest: str | None = None) -> None:
        """Write bootstrap metadata for a Linux x86-64 test artifact."""
        document = {
            "version": "0.75.0",
            "platforms": {
                "linux-x86_64": {
                    "url": url
                    or "https://github.com/prefix-dev/pixi/releases/download/v0.75.0/pixi-x86_64-unknown-linux-musl",
                    "sha256": digest or self.digest,
                }
            },
        }
        self.metadata_path.write_text(json.dumps(document), encoding="utf-8")

    def _ensure_pixi(self) -> Path:
        """Bootstrap the test artifact for the isolated repository."""
        return pixi_bootstrap.ensure_pixi(
            repository_root=self.repository_root,
            platform_name="linux-x86_64",
            metadata_path=self.metadata_path,
        )

    def test_ensure_pixi_downloads_and_reuses_verified_artifact(self) -> None:
        """Verify that bootstrap publishes and reuses only a matching artifact."""

        def download(release: pixi_bootstrap.PixiRelease, output: object) -> None:
            self.assertEqual(release.version, "0.75.0")
            output.write(self.payload)

        with mock.patch.object(pixi_bootstrap, "_download_release", side_effect=download) as mocked_download:
            executable = self._ensure_pixi()
            self.assertEqual(executable.read_bytes(), self.payload)
            self.assertEqual(self._ensure_pixi(), executable)
        mocked_download.assert_called_once()

    def test_ensure_pixi_rejects_digest_mismatch(self) -> None:
        """Verify that bootstrap does not publish an artifact with the wrong digest."""

        def download(_release: pixi_bootstrap.PixiRelease, output: object) -> None:
            output.write(b"wrong-pixi")

        with mock.patch.object(pixi_bootstrap, "_download_release", side_effect=download):
            with self.assertRaisesRegex(pixi_bootstrap.PixiBootstrapError, "digest mismatch"):
                self._ensure_pixi()
        cache_directory = self.repository_root / "_build" / "cache" / "pixi" / "0.75.0" / "linux-x86_64"
        self.assertFalse((cache_directory / "pixi").exists())
        self.assertEqual(list(cache_directory.glob("pixi-download-*")), [])

    def test_ensure_pixi_rejects_unverified_existing_artifact(self) -> None:
        """Verify that bootstrap fails closed when a cache entry has changed."""
        executable = self.repository_root / "_build" / "cache" / "pixi" / "0.75.0" / "linux-x86_64" / "pixi"
        executable.parent.mkdir(parents=True)
        executable.write_bytes(b"untrusted")
        with self.assertRaisesRegex(pixi_bootstrap.PixiBootstrapError, "Unverified Pixi cache entry"):
            self._ensure_pixi()

    @unittest.skipIf(os.name == "nt", "Windows does not use Unix executable mode bits.")
    def test_ensure_pixi_repairs_verified_executable_permissions(self) -> None:
        """Make a verified offline-preseeded artifact executable before reuse."""
        executable = self.repository_root / "_build" / "cache" / "pixi" / "0.75.0" / "linux-x86_64" / "pixi"
        executable.parent.mkdir(parents=True)
        executable.write_bytes(self.payload)
        executable.chmod(0o600)
        self.assertEqual(self._ensure_pixi(), executable)
        self.assertTrue(os.access(executable, os.X_OK))

    def test_ensure_pixi_rejects_nonofficial_url(self) -> None:
        """Verify that bootstrap metadata cannot select an arbitrary download host."""
        self._write_metadata(url="https://example.com/pixi")
        with self.assertRaisesRegex(pixi_bootstrap.PixiBootstrapError, "approved official HTTPS URL"):
            self._ensure_pixi()

    def test_windows_cuda_driver_blocker_is_created_and_reused(self) -> None:
        """Shadow the optional system CUDA loader with a stable invalid application-local file."""
        cache_root = self.repository_root / "_build" / "cache" / "pixi" / "0.77.1" / "windows-x86_64"
        cache_root.mkdir(parents=True)
        pixi_bootstrap._install_windows_cuda_driver_blocker(cache_root)
        blocker = cache_root / "nvcuda.dll"
        self.assertEqual(blocker.read_bytes(), pixi_bootstrap.WINDOWS_CUDA_DRIVER_BLOCKER)
        pixi_bootstrap._install_windows_cuda_driver_blocker(cache_root)

    def test_windows_cuda_driver_blocker_rejects_unverified_content(self) -> None:
        """Do not silently replace an unexpected DLL in the trusted Pixi cache."""
        cache_root = self.repository_root / "_build" / "cache" / "pixi" / "0.77.1" / "windows-x86_64"
        cache_root.mkdir(parents=True)
        (cache_root / "nvcuda.dll").write_bytes(b"unexpected")
        with self.assertRaisesRegex(pixi_bootstrap.PixiBootstrapError, "Unverified CUDA driver blocker"):
            pixi_bootstrap._install_windows_cuda_driver_blocker(cache_root)

    @unittest.skipIf(os.name == "nt", "Windows symbolic-link creation requires additional privileges.")
    def test_ensure_pixi_rejects_symlinked_cache(self) -> None:
        """Verify that bootstrap does not write through a linked cache directory."""
        outside = self.repository_root / "outside"
        outside.mkdir()
        for parts in (("_build", "cache"), ("_build", "cache", "pixi")):
            with self.subTest(parts=parts):
                redirected = self.repository_root.joinpath(*parts)
                redirected.parent.mkdir(parents=True, exist_ok=True)
                redirected.symlink_to(outside, target_is_directory=True)
                with self.assertRaisesRegex(pixi_bootstrap.PixiBootstrapError, "not a real directory"):
                    self._ensure_pixi()
                redirected.unlink()

    @unittest.skipIf(os.name == "nt", "Windows symbolic-link creation requires additional privileges.")
    def test_ensure_pixi_supports_symlinked_build_output_directory(self) -> None:
        """Allow developers to keep build outputs on another filesystem."""
        scratch = self.repository_root / "scratch"
        scratch.mkdir()
        (self.repository_root / "_build").symlink_to(scratch, target_is_directory=True)
        with mock.patch.object(
            pixi_bootstrap, "_download_release", side_effect=lambda release, output: output.write(self.payload)
        ):
            executable = self._ensure_pixi()
        self.assertTrue(executable.resolve().is_relative_to(scratch))
        self.assertEqual(executable.read_bytes(), self.payload)

    def test_ensure_pixi_rejects_build_output_file(self) -> None:
        """Report a clear error when the build output path is not a directory."""
        (self.repository_root / "_build").write_bytes(b"")
        with self.assertRaisesRegex(pixi_bootstrap.PixiBootstrapError, "Cannot create build output directory"):
            self._ensure_pixi()

    @unittest.skipIf(os.name == "nt", "Windows symbolic-link creation requires additional privileges.")
    def test_ensure_pixi_rejects_dangling_build_output_link(self) -> None:
        """Report a clear error when the build output link has no target."""
        (self.repository_root / "_build").symlink_to(self.repository_root / "missing", target_is_directory=True)
        with self.assertRaisesRegex(pixi_bootstrap.PixiBootstrapError, "Cannot create build output directory"):
            self._ensure_pixi()

    @unittest.skipIf(os.name == "nt", "Windows does not use Unix directory permissions.")
    def test_ensure_pixi_keeps_build_outputs_accessible_and_cache_private(self) -> None:
        """Keep normal build-directory permissions while restricting downloaded tools."""
        previous_umask = os.umask(0o022)
        try:
            with mock.patch.object(
                pixi_bootstrap, "_download_release", side_effect=lambda release, output: output.write(self.payload)
            ):
                self._ensure_pixi()
        finally:
            os.umask(previous_umask)
        build = self.repository_root / "_build"
        self.assertEqual(build.stat().st_mode & 0o777, 0o755)
        self.assertEqual((build / "cache").stat().st_mode & 0o777, 0o700)
