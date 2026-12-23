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

"""Run each documentation snippet program in a separate Python process.

``ISAACSIM_DOC_SNIPPETS_DIR`` names one ``docs/snippets`` directory. A snippet declares what it needs on a line of the
form ``# doc-snippet: requires=cuda,display`` and the CTest resource locks it shares on a line of the form
``# doc-snippet: locks=ovrtx_renderer``. A snippet whose requirements this machine does not meet is skipped, unless
``ISAACSIM_DOC_SNIPPETS_REQUIRE`` lists that requirement; then the skip is a failure.
``ISAACSIM_DOC_SNIPPETS_SKIP`` lists requirements to treat as unavailable without probing them.
"""

from __future__ import annotations

import contextlib
import ctypes
import ctypes.util
import ctypes.wintypes
import os
import platform
import re
import secrets
import signal
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import pytest

# CMake sets each CTest timeout to this limit times the number of programs, so this limit always fires first.
TIMEOUT_SECONDS = 600
# CMake reads lock lines with the same exact form, so near misses are errors rather than ignored lines.
DIRECTIVE_LIKE = re.compile(r"^.*\bdoc[-_ ]?snippets?\b.*$", re.MULTILINE | re.IGNORECASE)
DIRECTIVE = re.compile(r"# doc-snippet: (?P<key>requires|locks)=(?P<names>[a-z0-9_]+(?:,[a-z0-9_]+)*)")
LOCKS = frozenset({"ovrtx_renderer", "physics_backend"})


def _has_cuda() -> bool:
    """Return whether the CUDA driver initializes and reports a device."""
    library = ctypes.util.find_library("nvcuda" if sys.platform == "win32" else "cuda")
    if library is None:
        return False
    try:
        driver = ctypes.CDLL(library)
    except OSError:
        return False
    count = ctypes.c_int(0)
    return driver.cuInit(0) == 0 and driver.cuDeviceGetCount(ctypes.byref(count)) == 0 and count.value > 0


def _has_display() -> bool:
    """Return whether a desktop session accepts windows, by connecting to it."""
    if sys.platform == "win32":
        # A service session's window station is not visible, so windows cannot appear.
        user32 = ctypes.windll.user32
        user32.GetProcessWindowStation.restype = ctypes.wintypes.HANDLE
        user32.GetUserObjectInformationW.argtypes = [
            ctypes.wintypes.HANDLE,
            ctypes.c_int,
            ctypes.c_void_p,
            ctypes.wintypes.DWORD,
            ctypes.c_void_p,
        ]
        flags = (ctypes.c_uint32 * 3)()  # USEROBJECTFLAGS: fInherit, fReserved, dwFlags
        station = user32.GetProcessWindowStation()
        uoi_flags, wsf_visible = 1, 1
        if not user32.GetUserObjectInformationW(station, uoi_flags, flags, ctypes.sizeof(flags), None):
            return False
        return bool(flags[2] & wsf_visible)
    if os.environ.get("WAYLAND_DISPLAY"):
        socket = Path(os.environ["WAYLAND_DISPLAY"])
        if not socket.is_absolute():
            socket = Path(os.environ.get("XDG_RUNTIME_DIR", "/nonexistent")) / socket
        if socket.is_socket():
            return True
    # Probe local displays only; connecting to an unreachable remote host can block for minutes.
    if not os.environ.get("DISPLAY", "").startswith((":", "unix:")):
        return False
    library = ctypes.util.find_library("X11")
    if library is None:
        return False
    x11 = ctypes.CDLL(library)
    x11.XOpenDisplay.restype = ctypes.c_void_p
    x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
    x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
    display = x11.XOpenDisplay(None)
    if not display:
        return False
    x11.XCloseDisplay(display)
    return True


REQUIREMENTS: dict[str, Callable[[], bool]] = {
    "linux": lambda: sys.platform.startswith("linux"),
    "windows": lambda: sys.platform == "win32",
    "x86_64": lambda: platform.machine().lower() in {"x86_64", "amd64"},
    "cuda": _has_cuda,
    "display": _has_display,
}


def parse_directives(source: str) -> dict[str, list[str]]:
    """Return the requirement and lock names that a snippet declares.

    Args:
        source: Snippet program text.

    Returns:
        Names per directive key, ``requires`` and ``locks``.

    Raises:
        ValueError: A directive line is malformed or names an unknown requirement or lock.
    """
    directives: dict[str, list[str]] = {"requires": [], "locks": []}
    for line in DIRECTIVE_LIKE.findall(source):
        body = DIRECTIVE.fullmatch(line)
        if body is None:
            raise ValueError(f"Malformed directive {line!r}; use '# doc-snippet: requires=a,b' or 'locks=a'")
        directives[body["key"]].extend(body["names"].split(","))
    for key, known in (("requires", REQUIREMENTS.keys()), ("locks", LOCKS)):
        unknown = sorted(set(directives[key]) - set(known))
        if unknown:
            raise ValueError(f"Unknown doc-snippet {key} {unknown}; use {sorted(known)}")
    return directives


def _snippets() -> list[Path]:
    """Return the snippet programs in ``ISAACSIM_DOC_SNIPPETS_DIR``, sorted by path."""
    snippets_dir = Path(os.environ.get("ISAACSIM_DOC_SNIPPETS_DIR", ""))
    if not snippets_dir.is_dir():
        raise RuntimeError(f"ISAACSIM_DOC_SNIPPETS_DIR is not a directory: {snippets_dir!s}")
    return sorted(snippets_dir.glob("*.py"))


def _run(snippet: Path, cwd: Path) -> subprocess.CompletedProcess[str]:
    """Run a snippet in its own process group so a timeout also stops the processes it started."""
    group = (
        {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP}
        if sys.platform == "win32"
        else {"start_new_session": True}
    )
    process = subprocess.Popen(
        [sys.executable, str(snippet)],
        cwd=cwd,
        env={**os.environ, "PYTHONIOENCODING": "utf-8", "PYTHONOPTIMIZE": "0"},
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        encoding="utf-8",
        errors="replace",
        **group,
    )
    try:
        output, _ = process.communicate(timeout=TIMEOUT_SECONDS)
    except subprocess.TimeoutExpired:
        if sys.platform == "win32":
            subprocess.run(["taskkill", "/F", "/T", "/PID", str(process.pid)], capture_output=True, check=False)
        else:
            with contextlib.suppress(ProcessLookupError):
                os.killpg(process.pid, signal.SIGKILL)
        process.kill()
        try:
            output, _ = process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            output = "(output unavailable: a process outside the group holds the pipe)"
        pytest.fail(f"{snippet.name} did not finish within {TIMEOUT_SECONDS} s\n{output}", pytrace=False)
    return subprocess.CompletedProcess(process.args, process.returncode, output)


def check_requirements(names: list[str], strict: set[str], unavailable: frozenset[str] = frozenset()) -> str | None:
    """Return why a snippet must be skipped, or None when it can run.

    Args:
        names: Requirements that the snippet declares.
        strict: Requirements whose absence is a failure.
        unavailable: Requirements to treat as missing without probing them.

    Returns:
        Skip reason, or None.

    Raises:
        ValueError: A strict or unavailable name is unknown, or a requirement is both.
    """
    for variable, given in (("REQUIRE", strict), ("SKIP", unavailable)):
        unknown = sorted(given - REQUIREMENTS.keys())
        if unknown:
            raise ValueError(f"Unknown ISAACSIM_DOC_SNIPPETS_{variable} names {unknown}; use {sorted(REQUIREMENTS)}")
    if strict & unavailable:
        raise ValueError(f"{sorted(strict & unavailable)} cannot be both required and skipped")
    missing = [requirement for requirement in names if requirement in unavailable or not REQUIREMENTS[requirement]()]
    for requirement in missing:
        if requirement in strict:
            pytest.fail(f"requires {requirement}, and ISAACSIM_DOC_SNIPPETS_REQUIRE makes it mandatory")
    return f"requires {missing[0]}" if missing else None


# A standalone libraries tree has no repository root and can be mounted directly under /.
_INLINE = os.environ.get("ISAACSIM_DOC_SNIPPETS_INLINE") == "1" and not os.environ.get("ISAACSIM_DOC_SNIPPETS_DIR")
_ROOT = Path(__file__).resolve().parents[4] if _INLINE else None


def _programs() -> dict[str, dict]:
    """Collect reviewed page examples only in their dedicated CTest."""
    if _ROOT is None:
        return {}
    # Only the pytest parent imports tooling. Keep the checkout out of the child program's search path.
    sys.path.insert(0, str(_ROOT))
    from tools.isaacsim_libraries.docs import page_code

    return page_code.read_registry(_ROOT)[0]


_PROGRAMS = _programs()
_CASES = list(_PROGRAMS)
if "ISAACSIM_DOC_SNIPPETS_DIR" in os.environ:
    _CASES = _snippets()


@pytest.mark.parametrize("snippet", _CASES, ids=lambda case: case if isinstance(case, str) else case.name)
def test_snippet_runs(snippet: Path | str, tmp_path: Path) -> None:
    """The snippet program exits with status 0 in a fresh interpreter."""
    completion = None
    if isinstance(snippet, str):
        from tools.isaacsim_libraries.docs import inline_snippets

        entry = _PROGRAMS[snippet]
        source, scene = inline_snippets.program(_ROOT, entry)
        if scene:
            (tmp_path / "scene.usda").write_text(scene, encoding="utf-8")
        if any(parse_directives(source).values()):
            raise ValueError("Declare inline example requirements and locks in the registry")
        directives = "".join(
            f"# doc-snippet: {key}={','.join(entry[key])}\n" for key in ("requires", "locks") if entry.get(key)
        )
        snippet = tmp_path / f"{snippet}.py"
        # A successful early exit can skip subsequent steps and assertions.
        completion = tmp_path / f"{secrets.token_hex(16)}.complete"
        source += f"\nwith open({str(completion)!r}, 'xb'):\n    pass\n"
        snippet.write_text(directives + source, encoding="utf-8")
    strict = set(filter(None, os.environ.get("ISAACSIM_DOC_SNIPPETS_REQUIRE", "").split(",")))
    unavailable = frozenset(filter(None, os.environ.get("ISAACSIM_DOC_SNIPPETS_SKIP", "").split(",")))
    reason = check_requirements(parse_directives(snippet.read_text(encoding="utf-8"))["requires"], strict, unavailable)
    if reason:
        pytest.skip(f"{snippet.name} {reason}")
    result = _run(snippet, tmp_path)
    if result.returncode:
        pytest.fail(f"{snippet.name} exited with {result.returncode}\n{result.stdout}", pytrace=False)
    if completion is not None and not completion.is_file():
        pytest.fail(f"{snippet.name} exited before completion\n{result.stdout}", pytrace=False)
