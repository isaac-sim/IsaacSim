# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Record selected Windows build paths without dumping the process environment."""

from __future__ import annotations

import json
import os
import re
import sys
import time
from collections.abc import Mapping
from pathlib import Path
from typing import Any

_VARIABLES = (
    "SystemRoot",
    "ProgramFiles",
    "ProgramFiles(x86)",
    "COMSPEC",
    "PATHEXT",
    "TEMP",
    "TMP",
    "INCLUDE",
    "LIB",
    "LIBPATH",
    "VSINSTALLDIR",
    "VS170COMNTOOLS",
    "DevEnvDir",
    "VCINSTALLDIR",
    "VCToolsInstallDir",
    "VCToolsVersion",
    "WindowsSdkDir",
    "WindowsSDKVersion",
    "WindowsSDKLibVersion",
    "UniversalCRTSdkDir",
    "UCRTVersion",
    "VSCMD_VER",
    "__VSCMD_PREINIT_PATH",
    "PREFIX",
    "BUILD_PREFIX",
    "CONDA_PREFIX",
    "RECIPE_DIR",
    "SRC_DIR",
)
_TOOLS = ("cmd.exe", "cl.exe", "link.exe", "rc.exe", "mt.exe", "cmake.exe", "ninja.exe", "vswhere.exe")


def _path_entries(value: str) -> list[dict[str, Any]]:
    """Describe entries in search order, keeping original quotes visible.

    Args:
        value: Windows PATH value to inspect.

    Returns:
        Indexed directory entries and their diagnostic flags.
    """
    entries = []
    for index, entry in enumerate(value.split(";")):
        issues = []
        if not entry:
            issues.append("empty entry searches the current directory")
        if '"' in entry:
            issues.append("contains quotes")
            if entry.count('"') % 2:
                issues.append("unmatched quote")
        if re.search(r"%[^%]+%", entry):
            issues.append("unexpanded variable")
        try:
            exists = bool(entry) and Path(entry.replace('"', "")).is_dir()
        except (OSError, ValueError):
            exists = False
        if entry and not exists:
            issues.append("directory missing or inaccessible")
        entries.append({"index": index, "value": entry, "directory_exists": exists, "issues": issues})
    return entries


def _redact(value: Any, environments: tuple[Mapping[str, str], ...]) -> Any:
    """Redact credential values and URLs even if they appear inside a selected path.

    Args:
        value: Snapshot to sanitize.
        environments: Environment mappings used to identify credential values.

    Returns:
        Sanitized snapshot with the original structure.
    """
    secrets = {
        text
        for environment in environments
        for name, text in environment.items()
        if text and re.search(r"TOKEN|SECRET|PASSWORD|CREDENTIAL|API_KEY|PRIVATE_KEY|ACCESS_KEY", name, re.I)
    }

    def sanitize(item: Any) -> Any:
        """Sanitize strings throughout a nested snapshot."""
        if isinstance(item, str):
            for secret in sorted(secrets, key=len, reverse=True):
                item = item.replace(secret, "<redacted>")
            return re.sub(r"[a-zA-Z][a-zA-Z0-9+.-]*://[^\s;]+", "<redacted-url>", item)
        if isinstance(item, dict):
            return {key: sanitize(text) for key, text in item.items()}
        if isinstance(item, list):
            return [sanitize(text) for text in item]
        return item

    return sanitize(value)


def log_windows_diagnostics(
    root: Path,
    phase: str,
    environment: Mapping[str, str],
    *,
    inherited: Mapping[str, str] | None = None,
    context: Mapping[str, Any] | None = None,
    force: bool = False,
) -> None:
    """Log path issues and retain a JSON snapshot in the job's existing timing artifacts.

    CI records snapshots automatically; local callers can set ISAACSIM_WINDOWS_DIAGNOSTICS=1.
    Failure callers use force=True. Diagnostic collection must not change the command's result.

    Args:
        root: Repository root containing the diagnostic output directory.
        phase: Setup step identified by the snapshot.
        environment: Effective child-process environment.
        inherited: Original environment to compare, or None to use the current process.
        context: Selected operation details such as compiler path or activation status.
        force: Record local failures even when successful-setup logging is disabled.
    """
    inherited = inherited if inherited is not None else os.environ
    if not force and not any(
        inherited.get(name, "").lower() not in ("", "0", "false")
        for name in ("CI", "GITLAB_CI", "CI_JOB_ID", "ISAACSIM_WINDOWS_DIAGNOSTICS")
    ):
        return
    try:
        snapshots = {}
        for label, source in (("inherited", inherited), ("effective", environment)):
            values = {name.casefold(): value for name, value in source.items()}
            paths = _path_entries(values.get("path", ""))
            candidates = {}
            for tool in _TOOLS:
                matches = []
                for entry in paths:
                    if entry["value"]:
                        candidate = Path(entry["value"].replace('"', "")) / tool
                        try:
                            if candidate.is_file():
                                matches.append(str(candidate))
                        except (OSError, ValueError):
                            pass
                candidates[tool] = matches
            snapshots[label] = {
                "path": paths,
                "path_character_count": len(values.get("path", "")),
                "variables": {name: values[name.casefold()] for name in _VARIABLES if name.casefold() in values},
                "tool_candidates_in_path_order": candidates,
            }
        report = _redact(
            {
                "schema_version": 1,
                "phase": phase,
                "cwd": os.getcwd(),
                "context": dict(context or {}),
                "environments": snapshots,
            },
            (inherited, environment),
        )
        summary = {
            "phase": phase,
            "context": report["context"],
            "cwd": report["cwd"],
            "path_character_counts": {
                label: snapshot["path_character_count"] for label, snapshot in report["environments"].items()
            },
            "path_issues": {
                label: [entry for entry in snapshot["path"] if entry["issues"]]
                for label, snapshot in report["environments"].items()
            },
            "effective_tool_candidates": report["environments"]["effective"]["tool_candidates_in_path_order"],
            "effective_toolchain_variables": {
                name: value
                for name, value in report["environments"]["effective"]["variables"].items()
                if name not in ("INCLUDE", "LIB", "LIBPATH", "__VSCMD_PREINIT_PATH")
            },
        }
        print("Windows diagnostics: " + json.dumps(summary, ensure_ascii=True), flush=True)
        job_id = inherited.get("CI_JOB_ID", "local")
        if not re.fullmatch(r"[A-Za-z0-9_-]+", job_id):
            job_id = "local"
        safe_phase = re.sub(r"[^A-Za-z0-9_-]", "-", phase)
        output = (
            root / "_build" / "ci" / "timings" / job_id / f"windows-{safe_phase}-{os.getpid()}-{time.time_ns()}.json"
        )
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(report, indent=2, ensure_ascii=True) + "\n", encoding="utf-8")
        print(f"Windows diagnostics artifact: {output.relative_to(root).as_posix()}", flush=True)
    except (OSError, ValueError) as error:
        print(f"Windows diagnostics unavailable ({type(error).__name__})", file=sys.stderr, flush=True)


def log_dependency_activation(root: Path, environment: Mapping[str, str], *, since: float) -> None:
    """Inspect recent generated Conda activation assignments without executing their scripts.

    Args:
        root: Repository root containing Pixi build directories.
        environment: Parent environment used to interpret allowlisted assignments.
        since: Earliest script modification time to inspect, in seconds since the epoch.
    """
    try:
        scripts = [
            path for path in (root / ".pixi/bld").glob("*/*/work/build_env.bat") if path.stat().st_mtime >= since
        ]
        scripts.sort(key=lambda path: path.stat().st_mtime, reverse=True)
        allowed = {name.casefold() for name in (*_VARIABLES, "PATH", "PREFIX", "BUILD_PREFIX", "CONDA_PREFIX")}
        for script in scripts[:5]:
            selected = dict(environment)
            for line in script.read_text(encoding="utf-8", errors="replace").splitlines():
                match = re.fullmatch(r'@?SET "([^=]+)=(.*)"\s*', line, re.I)
                if not match or match[1].casefold() not in allowed:
                    continue
                names = {name.casefold(): name for name in selected}
                value = re.sub(
                    r"%([^%]+)%",
                    lambda variable: selected.get(names.get(variable[1].casefold(), ""), variable[0]),
                    match[2],
                )
                selected[names.get(match[1].casefold(), match[1])] = value
            log_windows_diagnostics(
                root,
                "dependency-activation-assignments",
                selected,
                inherited=environment,
                context={"script": str(script), "note": "SET assignments only; CALL side effects are not evaluated"},
                force=True,
            )
    except (OSError, ValueError) as error:
        print(f"Windows dependency diagnostics unavailable ({type(error).__name__})", file=sys.stderr, flush=True)
