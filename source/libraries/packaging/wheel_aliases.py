# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Build compatibility distributions that depend on a validated library wheel."""

from __future__ import annotations

import base64
import csv
import email.parser
import email.policy
import hashlib
import io
import json
import re
import tomllib
import zipfile
from pathlib import Path


def read_wheel_aliases(project_directory: Path) -> tuple[str, ...]:
    """Read unique alternative distribution names from a package declaration.

    Args:
        project_directory: Directory containing the package's pyproject.toml.

    Returns:
        Alternative names normalized for wheel filenames.

    Raises:
        RuntimeError: Alias names are malformed, duplicated, or match the primary name.
    """
    data = tomllib.loads((project_directory / "pyproject.toml").read_text(encoding="utf-8"))
    aliases = data.get("tool", {}).get("isaacsim-library", {}).get("wheel-aliases", [])
    if not isinstance(aliases, list) or any(
        not isinstance(name, str) or re.fullmatch(r"[a-z][a-z0-9]*(?:-[a-z0-9]+)*", name) is None for name in aliases
    ):
        raise RuntimeError(f"Invalid wheel-aliases in {project_directory}")
    normalized = tuple(name.replace("-", "_") for name in aliases)
    primary = re.sub(r"[-_.]+", "_", data["project"]["name"]).lower()
    if len(set(normalized)) != len(normalized) or primary in normalized:
        raise RuntimeError(f"Duplicate wheel-aliases in {project_directory}")
    return normalized


def build_wheel_alias(source: Path, alias: str, output_directory: Path) -> Path:
    """Build a compatibility wheel that requires the primary distribution at the same version.

    Args:
        source: Validated primary wheel.
        alias: Alternative distribution name normalized for wheel filenames.
        output_directory: Directory for the alternative wheel.

    Returns:
        Newly written wheel with updated ownership metadata and RECORD hashes.

    Raises:
        RuntimeError: The alias is invalid or the source contains wheel signatures.
    """
    if re.fullmatch(r"[a-z][a-z0-9_]*", alias) is None:
        raise RuntimeError(f"Invalid wheel alias: {alias}")
    group, version, suffix = source.name.split("-", 2)
    if alias == group:
        raise RuntimeError("Wheel alias must differ from its primary distribution")
    source_prefix, alias_prefix = f"{group}-{version}", f"{alias}-{version}"
    output_directory.mkdir(parents=True, exist_ok=True)
    destination = output_directory / f"{alias_prefix}-{suffix}"
    records: list[tuple[str, str, str]] = []
    with zipfile.ZipFile(source) as original, zipfile.ZipFile(destination, "w", zipfile.ZIP_DEFLATED) as wheel:
        for entry in original.infolist():
            if entry.filename.endswith((".dist-info/RECORD.jws", ".dist-info/RECORD.p7s")):
                raise RuntimeError("Signed wheels cannot be republished under an alternative name")
            if entry.is_dir() or entry.filename == f"{source_prefix}.dist-info/RECORD":
                continue
            # Runtime files have one owner. Keep only distribution metadata and attribution.
            name = entry.filename
            manifest_suffix = f"/share/isaacsim/packages/{group}/package.json"
            if not (
                name in (f"{source_prefix}.dist-info/METADATA", f"{source_prefix}.dist-info/WHEEL")
                or name.startswith(
                    (f"{source_prefix}.dist-info/licenses/", f"{source_prefix}.data/data/share/licenses/{group}/")
                )
                or name.endswith(manifest_suffix)
            ):
                continue
            for extension in ("dist-info", "data"):
                name = name.replace(f"{source_prefix}.{extension}/", f"{alias_prefix}.{extension}/", 1)
            for category in ("isaacsim/packages", "licenses"):
                name = name.replace(f"/share/{category}/{group}/", f"/share/{category}/{alias}/", 1)
            payload = original.read(entry)
            if name == f"{alias_prefix}.dist-info/METADATA":
                metadata = email.parser.BytesParser().parsebytes(payload)
                metadata.replace_header("Name", alias.replace("_", "-"))
                if "Requires-Dist" in metadata:
                    del metadata["Requires-Dist"]
                primary_name = group.replace("_", "-")
                metadata["Requires-Dist"] = f"{primary_name}=={version}"
                for extra in metadata.get_all("Provides-Extra", []):
                    metadata["Requires-Dist"] = f'{primary_name}[{extra}]=={version}; extra == "{extra}"'
                payload = metadata.as_bytes(policy=email.policy.compat32.clone(max_line_length=0))
            elif name.endswith(f"/share/isaacsim/packages/{alias}/package.json"):
                manifest = json.loads(payload)
                manifest["name"] = alias
                manifest["dependencies"] = {group: f"=={version}"}
                manifest["modules"] = []
                manifest["python_imports"] = []
                payload = (json.dumps(manifest, indent=2, sort_keys=True) + "\n").encode("utf-8")
            info = zipfile.ZipInfo(name, date_time=entry.date_time)
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = entry.external_attr
            info.create_system = entry.create_system
            wheel.writestr(info, payload)
            digest = base64.urlsafe_b64encode(hashlib.sha256(payload).digest()).rstrip(b"=").decode("ascii")
            records.append((name, f"sha256={digest}", str(len(payload))))
        record_name = f"{alias_prefix}.dist-info/RECORD"
        records.append((record_name, "", ""))
        content = io.StringIO(newline="")
        csv.writer(content, lineterminator="\n").writerows(records)
        record_info = zipfile.ZipInfo(record_name, date_time=original.infolist()[0].date_time)
        record_info.compress_type = zipfile.ZIP_DEFLATED
        wheel.writestr(record_info, content.getvalue().encode("utf-8"))
    return destination
