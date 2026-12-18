# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Prepare the installed Cloud dependencies for the Isaac Sim runtime."""

from __future__ import annotations

import csv
import tempfile
from pathlib import Path


def remove_pythonwin_scintilla(target_dir: str, _installer_globals: dict, installer_context: dict) -> None:
    """Remove the unused Pythonwin Scintilla DLL from the Windows Cloud prebundle.

    Args:
        target_dir: Directory containing the installed Cloud dependencies.
        _installer_globals: Unused globals supplied by the Repo Build callback.
        installer_context: Repo Build context identifying the target platform.

    Raises:
        RuntimeError: The Cloud prebundle lacks a unique pywin32 RECORD.
    """
    if installer_context["platform_target"] != "windows-x86_64":
        return

    target = Path(target_dir)
    dll_path = "pythonwin/scintilla.dll"
    records = list(target.glob("pywin32-*.dist-info/RECORD"))
    if len(records) != 1:
        raise RuntimeError(f"Expected one installed pywin32 RECORD in {target}")
    record = records[0]

    with record.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.reader(stream))
    retained = [row for row in rows if not row or row[0].replace("\\", "/").casefold() != dll_path]
    if len(retained) != len(rows):
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", newline="", dir=record.parent, delete=False
        ) as stream:
            replacement = Path(stream.name)
            csv.writer(stream, lineterminator="\n").writerows(retained)
        try:
            replacement.replace(record)
        finally:
            replacement.unlink(missing_ok=True)

    (target / dll_path).unlink(missing_ok=True)
