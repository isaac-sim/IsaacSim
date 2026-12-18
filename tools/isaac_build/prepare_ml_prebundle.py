# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Prepare the installed ML dependencies for the Isaac Sim runtime."""

from __future__ import annotations

import base64
import csv
import hashlib
import tempfile
from pathlib import Path

_TORCH_ZLIB_RECORD = "torch-2.11.0+cu128.dist-info"
_TORCH_ZLIB_SHA256 = "1f047faec08d9a35c304fb4a7cf13853589359a8f7cbfdd48c5d5807712dcf05"
_TORCH_ZLIB_SIZE = 89_088


def prepare_windows_prebundle(target_dir: str, _installer_globals: dict, installer_context: dict) -> None:
    """Remove unused DLLs from the Windows ML prebundle and its installed metadata.

    This Torch wheel bundles cuDNN with its own zlib. TorchVision's native
    image extension uses the DLL from the running Python interpreter.

    Args:
        target_dir: Directory containing the installed packages.
        _installer_globals: Unused globals provided by the Repo Build callback.
        installer_context: Repo Build context containing the target platform.

    Raises:
        RuntimeError: An installed RECORD is missing or ambiguous, or the
            Torch zlib payload differs from the validated wheel.
    """
    if installer_context["platform_target"] != "windows-x86_64":
        return

    target = Path(target_dir)
    projections = (
        _dll_projection(target, "torch", "torch/lib/zlibwapi.dll"),
        _dll_projection(target, "torchvision", "torchvision/python312.dll"),
    )
    for dll, record, retained in projections:
        if retained is None:
            dll.unlink(missing_ok=True)
            continue

        temporary = tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", newline="", dir=record.parent, delete=False)
        replacement = Path(temporary.name)
        try:
            with temporary:
                csv.writer(temporary, lineterminator="\n").writerows(retained)
            dll.unlink(missing_ok=True)
            replacement.replace(record)
        finally:
            replacement.unlink(missing_ok=True)


def _dll_projection(target: Path, distribution: str, dll_path: str) -> tuple[Path, Path, list[list[str]] | None]:
    """Prepare the paths and metadata for removing an installed DLL.

    Args:
        target: Root of the Windows prebundle.
        distribution: Name of the installed Python distribution.
        dll_path: Path to the DLL relative to the prebundle root.

    Returns:
        The DLL path, its distribution's RECORD path, and the rows to retain.
        The rows are None when the RECORD already omits the DLL.

    Raises:
        RuntimeError: If the RECORD is missing or ambiguous, or the Torch DLL
            or its RECORD entry differs from the validated wheel.
        OSError: If a required file cannot be read.
    """
    records = list(target.glob(f"{distribution}-*.dist-info/RECORD"))
    if len(records) != 1:
        raise RuntimeError(f"Expected one installed {distribution} RECORD in {target}")
    record = records[0]
    dll = target / dll_path

    with record.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.reader(stream))
    removed = [index for index, row in enumerate(rows) if row and row[0].replace("\\", "/").casefold() == dll_path]
    if distribution == "torch" and (removed or dll.exists()):
        if record.parent.name != _TORCH_ZLIB_RECORD or len(removed) > 1:
            raise RuntimeError(
                f"Expected at most one {dll_path} entry in {_TORCH_ZLIB_RECORD}/RECORD, "
                f"found {len(removed)} in {record}"
            )

        # Validate the remaining side of an interrupted projection before completing it.
        if dll.exists() and (not dll.is_file() or hashlib.sha256(dll.read_bytes()).hexdigest() != _TORCH_ZLIB_SHA256):
            raise RuntimeError(f"Unexpected {dll_path} payload. Revalidate removal for this Torch wheel.")
        encoded_hash = base64.urlsafe_b64encode(bytes.fromhex(_TORCH_ZLIB_SHA256)).decode("ascii").rstrip("=")
        if removed and rows[removed[0]][1:] != [f"sha256={encoded_hash}", str(_TORCH_ZLIB_SIZE)]:
            raise RuntimeError(f"Unexpected RECORD checksum or size for {dll_path}")

    retained = [row for index, row in enumerate(rows) if index not in removed] if removed else None
    return dll, record, retained
