# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Release catalog validation and loading."""

from __future__ import annotations

import asyncio
import json
from dataclasses import replace
from http.client import HTTPException
from importlib.resources import files
from pathlib import Path
from urllib.error import HTTPError
from urllib.parse import urlsplit
from urllib.request import Request, url2pathname, urlopen

from isaacsim_cli.core.contract import SYSTEM_REQUIREMENTS
from isaacsim_cli.core.gitsource import COMMIT_HASH, validate_repository
from isaacsim_cli.core.models import PYTHON_VERSION, USD_VARIANT, BackendError, Catalog, Example, Series, decode_catalog
from packaging.version import Version


def _url(value: str) -> str:
    """Accept only HTTPS and file release URLs.

    Args:
        value: Release URL to validate.

    Returns:
        Validated release URL.

    Raises:
        BackendError: The URL does not use HTTPS or file.
    """
    if not isinstance(value, str) or urlsplit(value).scheme not in {"https", "file"}:
        raise BackendError("Use an HTTPS or file release URL.")
    return value


def validate_release(document: object) -> dict:
    """Validate the release protocol; consumers validate their own selections.

    Args:
        document: Decoded document to validate.

    Returns:
        Validated release catalog.

    Raises:
        BackendError: The release catalog is invalid.
    """  # noqa: DOC501
    try:
        if document["schema_version"] != 3 or document["python_version"] != PYTHON_VERSION:
            raise ValueError(f"Use a Git catalog (schema 3, Python {PYTHON_VERSION})")
        document["repository"] = validate_repository(document["repository"])
        if not COMMIT_HASH.fullmatch(document["source_revision"]):
            raise ValueError("The source revision must be a full commit hash")
        if SYSTEM_REQUIREMENTS not in document["common_files"] or any(
            not isinstance(item["files"], list) or not item["files"] for item in document["examples"]
        ):
            raise ValueError("Missing common runner inputs or example file inventory")
        if any(path.endswith("/example.toml") for item in document["examples"] for path in item["files"]):
            raise ValueError("This catalog predates isaacsim.toml manifests")
        Version(document["version"])
        _url(document["index_url"])
        for url in document.get("extra_index_urls", []):
            _url(url)
        if any(not {"dependencies", "variants"} <= project.keys() for project in document["packages"].values()):
            raise ValueError("Missing SDK dependency metadata")
        if any(
            not isinstance(item["title"], str) or not isinstance(item["id"], str) or not item["id"]
            for item in (*document["examples"], *document["series"])
        ):
            raise ValueError("Invalid example or series id or title")
        example_ids = {item["id"] for item in document["examples"]}
        if any(
            not isinstance(series["examples"], list)
            or not all(isinstance(key, str) and key in example_ids for key in series["examples"])
            for series in document["series"]
        ):
            raise ValueError("Invalid series example list")
        variants = document["usd_variants"]
        if (
            not isinstance(variants, list)
            or not variants
            or not all(isinstance(item, str) and USD_VARIANT.fullmatch(item) for item in variants)
        ):
            raise ValueError("Invalid USD variants")
        if "docs_url" in document and (
            urlsplit(document["docs_url"]).scheme != "https" or not document["docs_url"].isprintable()
        ):
            raise ValueError("The documentation URL must use HTTPS")
    except (AttributeError, KeyError, TypeError, ValueError) as error:
        raise BackendError(f"Invalid examples release: {error}") from error
    try:
        decode_release_catalog(document)
    except BackendError as error:
        raise BackendError(f"Invalid examples release: {error}. Use a current release catalog.") from error
    return document


def release_selections(release: dict, *, series: bool = True) -> dict[str, list[str]]:
    """Map each published example ID, and optionally each series ID, to the example IDs it selects.

    Args:
        release: Validated release catalog.
        series: Whether series IDs are selectors.

    Returns:
        Example IDs by selector.
    """
    choices = {item["id"]: [item["id"]] for item in release["examples"]}
    if series:
        choices.update({item["id"]: item["examples"] for item in release["series"]})
    return choices


def decode_release_catalog(release: dict) -> Catalog:
    """Decode the current release catalog's published display metadata.

    Args:
        release: Published release metadata.

    Returns:
        Example and series catalog.
    """
    catalog = decode_catalog(
        {
            "schema_version": release["schema_version"],
            "examples": [
                {key: value for key, value in item.items() if key in Example.__dataclass_fields__}
                for item in release["examples"]
            ],
            "series": [
                {key: value for key, value in item.items() if key in Series.__dataclass_fields__}
                for item in release["series"]
            ],
        }
    )
    return replace(catalog, docs_url=release.get("docs_url", ""), source_url=_source_url(release))


def _source_url(release: dict) -> str:
    """Return the browsable examples directory for an HTTPS GitHub or GitLab release repository."""
    repository, revision = release.get("repository", ""), release.get("source_revision", "")
    if urlsplit(repository).scheme != "https" or not revision:
        return ""
    tree = "tree" if urlsplit(repository).hostname == "github.com" else "-/tree"
    return f"{repository.removesuffix('.git')}/{tree}/{revision}/source/examples"


def _fetch(request: Request) -> bytes:
    with urlopen(request, timeout=30) as response:
        return response.read()


async def load_release(url: str | None = None) -> dict:
    """Read the bundled catalog or an explicit catalog URL.

    Args:
        url: Catalog URL, or None to read the bundled catalog.

    Returns:
        Validated bundled or downloaded release catalog.

    Raises:
        BackendError: No bundled catalog exists or the catalog cannot be read.
    """
    origin = "remote catalog" if url else "bundled release.json"
    try:
        if url:
            request = Request(_url(url))
            if request.type == "file":
                path = Path(url2pathname(request.selector))
                origin = str(path)
                if not path.is_file():
                    raise BackendError(f"Expected a regular file for the examples catalog: {path}")
            data = await asyncio.to_thread(_fetch, request)
        else:
            bundled = files("isaacsim_cli").joinpath("release.json")
            if isinstance(bundled, Path) and bundled.exists() and not bundled.is_file():
                raise BackendError(f"Expected a regular file for the bundled catalog: {bundled}")
            data = bundled.read_bytes()
    except FileNotFoundError as error:
        if not url:
            raise BackendError("No bundled catalog. Supply --release-url or build with --catalog PATH.") from error
        raise BackendError(f"Cannot read examples catalog: {origin}") from error
    except HTTPError as error:
        raise BackendError(f"Cannot download examples catalog: HTTP {error.code}") from error
    except (OSError, HTTPException, ValueError) as error:
        # Network exceptions may contain the full URL, including query parameters.
        detail = type(error).__name__ if origin == "remote catalog" else str(error)
        raise BackendError(f"Cannot read examples catalog ({origin}): {detail}") from error
    try:
        return validate_release(json.loads(data))
    except (RecursionError, ValueError) as error:
        raise BackendError(f"Cannot read examples catalog ({origin}): {error}") from error
