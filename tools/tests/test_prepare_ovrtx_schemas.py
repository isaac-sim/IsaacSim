# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test the pinned OVRTX schema extraction boundary."""

from __future__ import annotations

import hashlib
import io
import sys
import tempfile
import unittest
import urllib.error
from pathlib import Path
from unittest import mock
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import prepare_ovrtx_schemas as schemas  # noqa: E402

ARCHIVE_RESOURCES = (
    "plugInfo.json",
    "omni_sensors/plugInfo.json",
    "omni_sensors/generatedSchema.usda",
    "usd_particle_field/plugInfo.json",
    "usd_particle_field/generatedSchema.usda",
    "future_family/plugInfo.json",
    "future_family/generatedSchema.usda",
)


class OvrtxSchemaArchiveTests(unittest.TestCase):
    """Only verified schema resources enter the build tree."""

    def test_extract_and_reuse_verified_resources(self) -> None:
        """Preserve identical resources and exclude unrelated archive members."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            archive = root / "schemas.zip"
            with ZipFile(archive, "w") as output:
                for resource in ARCHIVE_RESOURCES:
                    output.writestr(f"ovrtx-schemas/{resource}", resource)
                output.writestr("ovrtx-schemas/renderer.so", "unrelated binary")
                output.writestr("../unrelated", "excluded")
            digest = hashlib.sha256(archive.read_bytes()).hexdigest()
            destination = root / "staged"
            with mock.patch.object(schemas, "SHA256", digest):
                schemas.stage_schemas(archive, destination)
                paths = [destination / resource for resource in ARCHIVE_RESOURCES]
                times = [path.stat().st_mtime_ns for path in paths]
                schemas.stage_schemas(archive, destination)
            self.assertEqual([path.read_text() for path in paths], list(ARCHIVE_RESOURCES))
            self.assertEqual([path.stat().st_mtime_ns for path in paths], times)
            self.assertFalse((root / "unrelated").exists())
            self.assertEqual(
                {path.relative_to(destination).as_posix() for path in destination.rglob("*") if path.is_file()},
                set(ARCHIVE_RESOURCES),
            )

    def test_reject_resource_path_traversal_before_mutation(self) -> None:
        """Reject a resource that escapes the schema package before writing files."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            archive = root / "schemas.zip"
            destination = root / "staged"
            with ZipFile(archive, "w") as output:
                output.writestr("ovrtx-schemas/plugInfo.json", "manifest")
                output.writestr("ovrtx-schemas/../escape/plugInfo.json", "invalid")
            with mock.patch.object(schemas, "SHA256", hashlib.sha256(archive.read_bytes()).hexdigest()):
                with self.assertRaisesRegex(ValueError, "Invalid schema resource path"):
                    schemas.stage_schemas(archive, destination)
            self.assertFalse(destination.exists())

    def test_offline_requires_verified_cache_without_network(self) -> None:
        """Fail on an absent or corrupt cache without attempting a download."""
        with tempfile.TemporaryDirectory() as directory:
            cache = Path(directory) / "schemas.zip"
            data = b"verified archive"
            with (
                mock.patch.object(schemas, "SHA256", hashlib.sha256(data).hexdigest()),
                mock.patch.object(schemas.urllib.request, "urlopen") as fetch,
            ):
                with self.assertRaisesRegex(FileNotFoundError, "not cached"):
                    schemas.download_archive(cache, offline=True)
                cache.write_bytes(b"corrupt")
                with self.assertRaisesRegex(ValueError, "SHA-256"):
                    schemas.download_archive(cache, offline=True)
                cache.write_bytes(data)
                self.assertEqual(schemas.download_archive(cache, offline=True), cache)
                fetch.assert_not_called()

    def test_offline_accepts_explicit_archive(self) -> None:
        """Allow a verified local archive without a populated download cache."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            archive = root / "schemas.zip"
            destination = root / "staged"
            with ZipFile(archive, "w") as output:
                for resource in ARCHIVE_RESOURCES:
                    output.writestr(f"ovrtx-schemas/{resource}", resource)
            with (
                mock.patch.object(schemas, "SHA256", hashlib.sha256(archive.read_bytes()).hexdigest()),
                mock.patch.object(
                    sys, "argv", ["prepare", "--offline", "--archive", str(archive), "--destination", str(destination)]
                ),
                mock.patch.object(schemas.urllib.request, "urlopen") as fetch,
            ):
                schemas.main()
                fetch.assert_not_called()
            self.assertTrue((destination / "omni_sensors/generatedSchema.usda").is_file())

    def test_offline_reuses_default_build_cache(self) -> None:
        """Stage cached schemas without a network request or a source-tree cache."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            archive = root / "_build" / "cache" / "schema-archives" / f"ovrtx-schemas@{schemas.VERSION}.zip"
            archive.parent.mkdir(parents=True)
            with ZipFile(archive, "w") as output:
                for resource in ARCHIVE_RESOURCES:
                    output.writestr(f"ovrtx-schemas/{resource}", resource)
            with (
                mock.patch.object(schemas, "REPOSITORY_ROOT", root),
                mock.patch.object(schemas, "SHA256", hashlib.sha256(archive.read_bytes()).hexdigest()),
                mock.patch.dict(schemas.os.environ, {}, clear=True),
                mock.patch.object(sys, "argv", ["prepare", "--offline"]),
                mock.patch.object(schemas.urllib.request, "urlopen") as fetch,
            ):
                schemas.main()
                fetch.assert_not_called()
            destination = root / "_build" / "isaacsim-libraries-target-deps" / "ovrtx_schemas"
            self.assertTrue((destination / "omni_sensors/generatedSchema.usda").is_file())
            self.assertFalse((root / ".cache").exists())

    def test_reject_mismatched_archive_before_mutation(self) -> None:
        """Reject missing or altered archives before creating output files."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            archive = root / "schemas.zip"
            destination = root / "staged"
            with self.assertRaises(FileNotFoundError):
                schemas.stage_schemas(archive, destination)
            archive.write_bytes(b"wrong release")
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                schemas.stage_schemas(archive, destination)
            self.assertFalse(destination.exists())

    def test_download_verifies_before_caching_and_reuses_cache(self) -> None:
        """A cached package needs no network; a corrupt download creates no cached file."""
        with tempfile.TemporaryDirectory() as directory:
            cache = Path(directory) / "cache" / "schemas.zip"
            data = b"verified archive"
            with mock.patch.object(schemas, "SHA256", hashlib.sha256(data).hexdigest()):
                with mock.patch.object(schemas.urllib.request, "urlopen", return_value=io.BytesIO(data)) as fetch:
                    self.assertEqual(schemas.download_archive(cache), cache)
                    fetch.assert_called_once_with(schemas.URL, timeout=120)
                with mock.patch.object(schemas.urllib.request, "urlopen") as fetch:
                    schemas.download_archive(cache)
                    fetch.assert_not_called()
                cache.unlink()
                with mock.patch.object(schemas.urllib.request, "urlopen", return_value=io.BytesIO(b"wrong")):
                    with self.assertRaisesRegex(ValueError, "SHA-256"):
                        schemas.download_archive(cache)
                self.assertFalse(cache.exists())

    def test_download_recovers_from_expired_release_redirect(self) -> None:
        """Fetch a fresh release redirect and cache only verified content."""
        data = b"verified archive"
        with tempfile.TemporaryDirectory() as directory:
            cache = Path(directory) / "cache" / "schemas.zip"
            expired = urllib.error.HTTPError(schemas.URL, 618, "jwt:expired", {}, None)
            with (
                mock.patch.object(schemas, "SHA256", hashlib.sha256(data).hexdigest()),
                mock.patch.object(schemas.urllib.request, "urlopen", side_effect=[expired, io.BytesIO(data)]) as fetch,
            ):
                self.assertEqual(schemas.download_archive(cache), cache)
            self.assertEqual(cache.read_bytes(), data)
            self.assertEqual(fetch.call_count, 2)
            self.assertEqual(fetch.call_args_list[0], mock.call(schemas.URL, timeout=120))
            request = fetch.call_args.args[0]
            self.assertTrue(request.full_url.startswith(f"{schemas.URL}?cache_bust="))
            self.assertTrue(request.full_url.removeprefix(f"{schemas.URL}?cache_bust="))
            self.assertEqual(request.get_header("Cache-control"), "no-cache")
            self.assertEqual(fetch.call_args.kwargs, {"timeout": 120})

    def test_download_rejects_corrupt_content_after_expired_redirect(self) -> None:
        """Keep the cache empty if the refreshed download fails verification."""
        with tempfile.TemporaryDirectory() as directory:
            cache = Path(directory) / "cache" / "schemas.zip"
            expired = urllib.error.HTTPError(schemas.URL, 618, "jwt:expired", {}, None)
            with mock.patch.object(schemas.urllib.request, "urlopen", side_effect=[expired, io.BytesIO(b"wrong")]):
                with self.assertRaisesRegex(ValueError, "SHA-256"):
                    schemas.download_archive(cache)
            self.assertFalse(cache.parent.exists())

    def test_download_propagates_http_errors_with_bounded_retry(self) -> None:
        """Retry HTTP 618 once and propagate other HTTP failures immediately."""
        for status, expected_requests in ((618, 2), (403, 1), (404, 1)):
            with self.subTest(status=status), tempfile.TemporaryDirectory() as directory:
                cache = Path(directory) / "cache" / "schemas.zip"
                errors = [
                    urllib.error.HTTPError(schemas.URL, status, "Download failed", {}, None)
                    for _ in range(expected_requests)
                ]
                with mock.patch.object(schemas.urllib.request, "urlopen", side_effect=errors) as fetch:
                    with self.assertRaises(urllib.error.HTTPError) as raised:
                        schemas.download_archive(cache)
                self.assertIs(raised.exception, errors[-1])
                self.assertEqual(fetch.call_count, expected_requests)
                self.assertFalse(cache.parent.exists())
