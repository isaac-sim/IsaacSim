# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Generate a committed example inventory for the CLI bundled release catalog."""

from __future__ import annotations

import argparse
import io
import json
import os
import re
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path
from urllib.parse import quote, urlsplit

from packaging.requirements import Requirement
from packaging.utils import canonicalize_name
from packaging.version import Version

CLI = "source/cli/_run.py"


def package(root: Path, output: Path, **settings: object) -> dict:
    """Generate a catalog from the committed source tree, independent of local edits.

    Platforms and variants are publisher inputs; wheel availability must be checked before publication.

    Args:
        root: Repository or fixture root directory.
        output: Directory receiving release metadata.
        **settings: Publisher inputs for version, repository, indexes, platforms, variants, and SDK artifacts.

    Returns:
        Generated release catalog.

    Raises:
        ValueError: The package settings, SDK catalog, repository, wheel index, USD variants, platforms, documentation
            URL, output location, or wheel metadata are invalid.
    """
    root, output = root.resolve(), output.resolve()
    revision = subprocess.check_output(["git", "-C", str(root), "rev-parse", "HEAD"], text=True).strip()
    if settings.get("source_revision") not in (None, revision):
        raise ValueError("Generate the catalog from a checkout of the requested commit")
    settings["source_revision"] = revision
    repository = settings.get("repository", "")
    if not repository or repository.startswith("-"):
        raise ValueError("Declare the published repository URL")
    if "://" in repository and urlsplit(repository).scheme in {"http", "git"}:
        raise ValueError("Use an HTTPS, SSH, or file repository URL, or a local repository path")
    if Path(repository).exists():
        settings["repository"] = str(Path(repository).resolve())
    sdk_catalog = settings.pop("sdk_catalog", None)
    sdk_artifacts = settings.pop("sdk_artifacts", None)
    sdk_base_url = settings.pop("sdk_base_url", None)
    if sdk_catalog:
        sdk = json.loads(Path(sdk_catalog).read_text(encoding="utf-8"))
        if sdk["python_version"] != "3.12":
            raise ValueError("The SDK catalog must target Python 3.12")
        for key in ("version", "index_url", "usd_variants", "platforms"):
            settings[key] = sdk[key]
        for key in ("extra_index_urls", "sdks"):
            if key in sdk:
                settings[key] = sdk[key]
    if sdk_artifacts is not None:
        settings["sdks"] = json.loads(Path(sdk_artifacts).read_text(encoding="utf-8"))
    if not settings.get("version") or not settings.get("index_url"):
        raise ValueError("Supply --sdk-catalog or --version, --index-url, --usd-variant and --platform")
    settings["version"] = str(Version(settings["version"]))
    if urlsplit(settings["index_url"]).scheme not in {"https", "file"}:
        raise ValueError("The wheel index must use HTTPS or file")
    if not settings.get("docs_url"):
        settings.pop("docs_url", None)
    elif urlsplit(settings["docs_url"]).scheme != "https" or not settings["docs_url"].isprintable():
        raise ValueError("The documentation URL must use HTTPS")
    for key in ("usd_variants", "platforms"):
        if not settings.get(key):
            raise ValueError("Declare the published USD variants and platforms")
        settings[key] = sorted(set(settings[key]))
    # Keep in sync with USD_VARIANT in source/cli/core/models.py.
    if not all(re.fullmatch(r"[0-9]usd[0-9]{4}", variant) for variant in settings["usd_variants"]):
        raise ValueError("USD variants must be wheel build tags such as 1usd2608")
    if output.exists():
        raise ValueError(f"Output already exists: {output}")
    if output.is_relative_to(root / "source/examples") or output.is_relative_to(root / "source/benchmarks"):
        raise ValueError("Package output must remain outside the examples and benchmarks source trees")
    with tempfile.TemporaryDirectory(prefix=".examples-snapshot-") as temporary:
        snapshot = Path(temporary)
        archive = subprocess.check_output(
            [
                "git",
                "-C",
                str(root),
                "archive",
                revision,
                "source/examples",
                "source/benchmarks",
                "source/applications",
                "source/cli",
                ":(exclude)source/cli/tests",
                "source/libraries",
                "LICENSE",
            ]
        )
        with tarfile.open(fileobj=io.BytesIO(archive)) as source:
            source.extractall(snapshot, filter="data")
        cli = [sys.executable, "-B", str(snapshot / CLI)]
        result = subprocess.run(
            [*cli, "packaging", "--source-root", str(snapshot)],
            capture_output=True,
            text=True,
            check=True,
        )
        listing = subprocess.run(
            [*cli, "list", "--source-root", str(snapshot), "--format", "json"],
            capture_output=True,
            text=True,
            check=True,
        )
    inventory = json.loads(result.stdout)
    catalog = json.loads(listing.stdout)
    if inventory["schema_version"] != 3 or catalog["schema_version"] != 3:
        raise ValueError("Unsupported examples packaging schema")
    for collection in ("examples", "series"):
        metadata = {item["id"]: item for item in catalog[collection]}
        inventory[collection] = [{**metadata[item["id"]], **item} for item in inventory[collection]]
    packages = sdk["packages"] if sdk_catalog else inventory["packages"]
    if sdk_base_url and "sdks" not in settings:
        version = settings["version"]
        settings["sdks"] = {
            platform: {
                name.replace("-", "_"): {
                    "url": f"{sdk_base_url.rstrip('/')}/"
                    + quote(f"{version}/{platform}/{name.replace('-', '_')}-{version}-{platform}-sdk.tar.xz", safe="/")
                }
                for name in packages
            }
            for platform in settings["platforms"]
        }
    required = {module.replace("_", "-") for example in inventory["examples"] for module in example["modules"]}
    for package in packages.values():
        dependencies = list(package["dependencies"])
        for optional in package.get("optional_dependencies", {}).values():
            dependencies.extend(optional)
        required.update(canonicalize_name(Requirement(value).name) for value in dependencies)
    if missing := required - packages.keys():
        raise ValueError(f"No wheel metadata for {', '.join(sorted(missing))}")
    for example in inventory["examples"]:
        for module in example["module_requirements"]:
            name = canonicalize_name(module["name"])
            declared = packages[name].get("optional_dependencies", {})
            if unknown := set(module.get("extras", ())) - declared.keys():
                raise ValueError(
                    f"Example {example['id']} requests undeclared extras for {name}: {', '.join(sorted(unknown))}. "
                    "Use a package catalog that provides the requested capabilities."
                )
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".examples-package-", dir=output.parent) as temporary:
        stage = Path(temporary) / "release"
        stage.mkdir()
        release = {
            "schema_version": 3,
            **settings,
            "python_version": "3.12",
            "packages": packages,
            "common_files": inventory["common_files"],
            "examples": [
                {key: value for key, value in example.items() if key != "modules"} for example in inventory["examples"]
            ],
            "series": inventory["series"],
        }
        (stage / "release.json").write_text(json.dumps(release, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        os.replace(stage, output)
    return release


def main() -> int:
    """Create local release artifacts using explicit publisher configuration.

    Returns:
        Process exit status.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--version")
    parser.add_argument(
        "--repository",
        default="https://github.com/isaac-sim/IsaacSim.git",
        help="Published GitLab/GitHub repository URL",
    )
    parser.add_argument("--sdk-catalog", type=Path, help="Reuse wheel and native SDK metadata from an existing catalog")
    parser.add_argument("--sdk-base-url", help="Published SDK directory containing version/platform archives")
    parser.add_argument("--sdk-artifacts", type=Path, help="Published native SDK URLs and metadata as JSON")
    parser.add_argument("--docs-url", help="Published Isaac Sim libraries documentation root for example links")
    parser.add_argument("--source-revision")
    parser.add_argument("--index-url")
    parser.add_argument("--extra-index-url", dest="extra_index_urls", action="append", default=[])
    parser.add_argument("--usd-variant", dest="usd_variants", action="append")
    parser.add_argument(
        "--platform",
        dest="platforms",
        action="append",
        choices=("linux_x86_64", "linux_aarch64", "win_amd64"),
    )
    settings = vars(parser.parse_args())
    root, output = settings.pop("source_root"), settings.pop("output")
    try:
        release = package(root, output, **settings)
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        detail = error.stderr if isinstance(error, subprocess.CalledProcessError) and error.stderr else str(error)
        parser.exit(1, f"Cannot package examples: {detail}\n")
    print(f"Cataloged {len(release['examples'])} examples in {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
