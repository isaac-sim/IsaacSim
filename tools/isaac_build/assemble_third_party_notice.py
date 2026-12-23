# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Assemble the packaged third-party notice from the public notice inventory."""

from __future__ import annotations

import argparse
import os
import re
import sys
import tempfile
from collections.abc import Iterable
from pathlib import Path

REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_INDEX = REPOSITORY_ROOT / "THIRD_PARTY_NOTICE.md"
DEFAULT_LICENSE_DIRECTORY = REPOSITORY_ROOT / "licenses"
DEFAULT_OUTPUT = REPOSITORY_ROOT / "_build" / "generated" / "ThirdPartyNotices.txt"

TABLE_HEADER = "| Package | Version | License | License text |"
TABLE_SEPARATOR = "| --- | --- | --- | --- |"
LEGACY_TABLE_HEADER = "| Package | Version | Ecosystem | License | Homepage | Surfaces | Required by | License text |"
TABLE_SEPARATORS = {
    TABLE_HEADER: TABLE_SEPARATOR,
    LEGACY_TABLE_HEADER: "| --- | --- | --- | --- | --- | --- | --- | --- |",
}
LICENSE_LINK_RE = re.compile(r"^.*\| \[([A-Za-z0-9._+-]+\.txt|Notice|License)\]\(([^)]+)\) \|$")
LICENSE_FILENAME_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9._+-]*\.txt")
NOTICE_PAGE_LINK_RE = re.compile(r"^- \[[^\[\]]+\]\(licenses/([a-z0-9-]+-notices\.md)\)$")
NOTICE_PAGE_FILENAME_RE = re.compile(r"[a-z0-9-]+-notices\.md")
NOTICE_PREAMBLE = (
    "THIRD-PARTY NOTICES",
    "===================",
    "",
    "Third-party software notices and license terms.",
    "",
)
METADATA_PREFIXES = ("Package: ", "Version: ", "Ecosystem: ", "License: ", "Homepage: ")
SOURCE_LICENSE_PREFIXES = ("Source license statement: ", "Source license declaration: ")


class AssemblyError(RuntimeError):
    """Raised when the tracked notice inventory cannot be assembled safely."""


def _read_index_page(index_path: Path, *, license_prefix: str) -> tuple[list[str], list[str]]:
    try:
        contents = index_path.read_text(encoding="utf-8")
    except (OSError, UnicodeError) as error:
        raise AssemblyError(f"Cannot read the notice index {index_path}: {error}") from error

    lines = contents.splitlines()
    headers = [(index, TABLE_SEPARATORS[line]) for index, line in enumerate(lines) if line in TABLE_SEPARATORS]
    if len(headers) != 1:
        raise AssemblyError(f"Notice index must contain exactly one generated package table: {index_path}")
    header_index, separator = headers[0]
    if header_index + 1 >= len(lines) or lines[header_index + 1] != separator:
        raise AssemblyError(f"Notice index has an invalid generated package table header: {index_path}")

    pages = []
    if license_prefix:
        pages = [match[1] for line in lines[:header_index] if (match := NOTICE_PAGE_LINK_RE.fullmatch(line))]
        if len(pages) != len(set(pages)):
            raise AssemblyError(f"Notice index contains duplicate notice pages: {index_path}")

    filenames: list[str] = []
    for line_number, line in enumerate(lines[header_index + 2 :], start=header_index + 3):
        match = LICENSE_LINK_RE.fullmatch(line)
        if match is None:
            raise AssemblyError(f"Notice index has an invalid package row at {index_path}:{line_number}")
        display_name, target = match.groups()
        target_name = target.removeprefix(license_prefix)
        if not target.startswith(license_prefix) or LICENSE_FILENAME_RE.fullmatch(target_name) is None:
            raise AssemblyError(f"Notice index has an invalid package row at {index_path}:{line_number}")
        if display_name not in {target_name, "License", "Notice"}:
            raise AssemblyError(f"Notice index license link text and target differ at {index_path}:{line_number}")
        filenames.append(target_name)

    if not filenames and not pages:
        raise AssemblyError(f"Notice index contains no package rows: {index_path}")
    return filenames, pages


def _list_license_files(license_directory: Path) -> tuple[set[str], set[str]]:
    if not license_directory.is_dir():
        raise AssemblyError(f"License directory does not exist: {license_directory}")

    filenames: set[str] = set()
    pages: set[str] = set()
    for path in license_directory.iterdir():
        if path.is_symlink() or not path.is_file():
            raise AssemblyError(f"License directory contains a non-regular file: {path}")
        if LICENSE_FILENAME_RE.fullmatch(path.name):
            filenames.add(path.name)
        elif NOTICE_PAGE_FILENAME_RE.fullmatch(path.name):
            pages.add(path.name)
        else:
            raise AssemblyError(f"License directory contains an invalid filename: {path.name}")
    return filenames, pages


def _read_license_record(path: Path) -> tuple[str, str, str]:
    try:
        raw = path.read_bytes()
        text = raw.decode("utf-8")
    except (OSError, UnicodeError) as error:
        raise AssemblyError(f"Cannot read license record {path}: {error}") from error
    if b"\r" in raw or not text.endswith("\n"):
        raise AssemblyError(f"License record must use LF line endings and end with a newline: {path}")

    lines = text.splitlines()
    if len(lines) < len(METADATA_PREFIXES) + 2:
        raise AssemblyError(f"License record is incomplete: {path}")
    values: list[str] = []
    for line, prefix in zip(lines[: len(METADATA_PREFIXES)], METADATA_PREFIXES, strict=True):
        if not line.startswith(prefix) or line == prefix:
            raise AssemblyError(f"License record has invalid generated metadata: {path}")
        values.append(line.removeprefix(prefix))
    offset = len(METADATA_PREFIXES)
    while offset < len(lines) and lines[offset].startswith(SOURCE_LICENSE_PREFIXES[0]):
        pair = lines[offset : offset + len(SOURCE_LICENSE_PREFIXES)]
        if len(pair) != len(SOURCE_LICENSE_PREFIXES) or any(
            not line.startswith(prefix) or line == prefix
            for line, prefix in zip(pair, SOURCE_LICENSE_PREFIXES, strict=True)
        ):
            raise AssemblyError(f"License record has incomplete source license metadata: {path}")
        offset += len(SOURCE_LICENSE_PREFIXES)
    if offset >= len(lines) or lines[offset] != "":
        raise AssemblyError(f"License record metadata is not followed by a blank line: {path}")
    return values[0], values[1], text


def read_notice_records(index_path: Path, license_directory: Path) -> dict[str, tuple[str, str, str]]:
    """Read license records in root and linked notice page order.

    Args:
        index_path: Path of the tracked notice index.
        license_directory: Directory containing the license files.

    Returns:
        Filenames mapped to package names, versions and complete record text.

    Raises:
        AssemblyError: The index has duplicate or missing links, or the license directory contains unindexed files.
    """
    filenames, pages = _read_index_page(index_path, license_prefix="licenses/")
    available, available_pages = _list_license_files(license_directory)
    if missing_pages := sorted(set(pages) - available_pages):
        raise AssemblyError(f"Notice index references missing notice pages: {', '.join(missing_pages)}")
    if extra_pages := sorted(available_pages - set(pages)):
        raise AssemblyError(f"License directory contains unindexed notice pages: {', '.join(extra_pages)}")
    for page in pages:
        group_filenames, _ = _read_index_page(license_directory / page, license_prefix="")
        filenames.extend(group_filenames)
    indexed = set(filenames)
    if len(indexed) != len(filenames):
        raise AssemblyError(f"Notice index contains duplicate license links: {index_path}")
    if missing := sorted(indexed - available):
        raise AssemblyError(f"Notice index references missing license files: {', '.join(missing)}")
    if extra := sorted(available - indexed):
        raise AssemblyError(f"License directory contains unindexed files: {', '.join(extra)}")

    return {filename: _read_license_record(license_directory / filename) for filename in filenames}


def render_notice_records(records: Iterable[tuple[str, str, str]]) -> str:
    """Render a consolidated notice in record order.

    Args:
        records: Package names, versions and complete record text.

    Returns:
        Rendered notice text.
    """
    lines = list(NOTICE_PREAMBLE)
    for index, (package, version, license_text) in enumerate(records, start=1):
        heading = f"{index}. {package} {version}"
        lines.extend((heading, "-" * len(heading), license_text.rstrip(), "", ""))
    return "\n".join(lines).rstrip() + "\n"


def render_third_party_notice(index_path: Path, license_directory: Path) -> str:
    """Render one deterministic packaged notice from the tracked index and license files.

    Args:
        index_path: Path of the tracked notice index.
        license_directory: Directory containing the license files.

    Returns:
        Rendered notice text.

    Raises:
        AssemblyError: The notice index and license records are inconsistent or invalid.
    """
    return render_notice_records(read_notice_records(index_path, license_directory).values())


def write_third_party_notice(index_path: Path, license_directory: Path, output_path: Path) -> None:
    """Atomically write the packaged notice assembled from the tracked public inventory."""
    output = render_third_party_notice(index_path, license_directory).encode("utf-8")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary_name = tempfile.mkstemp(prefix=f".{output_path.name}.", dir=output_path.parent)
    temporary_path = Path(temporary_name)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(output)
        os.replace(temporary_path, output_path)
    finally:
        temporary_path.unlink(missing_ok=True)


def main(arguments: list[str] | None = None) -> int:
    """Assemble the packaged notice from command-line paths."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--index", type=Path, default=DEFAULT_INDEX)
    parser.add_argument("--licenses", type=Path, default=DEFAULT_LICENSE_DIRECTORY)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    options = parser.parse_args(arguments)
    try:
        write_third_party_notice(options.index, options.licenses, options.output)
    except AssemblyError as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    print(f"Assembled third-party notices at {options.output.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
