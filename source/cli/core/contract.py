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

"""Define the example request file and the source layout that the CLI and its request worker share."""

from __future__ import annotations

import contextlib
import json
import re
import tempfile
from collections.abc import Iterator
from dataclasses import asdict, fields
from pathlib import Path

from .arguments import validate_request
from .models import ExampleRequest

REQUEST_VERSION = 1
# Exact value types of each request field annotation; string lists decode as tuples.
_REQUEST_TYPES = {
    "str": {str},
    "str | None": {str, type(None)},
    "int": {int},
    "int | None": {int, type(None)},
    "bool": {bool},
    "tuple[str, ...]": {tuple},
}
EXAMPLE_ID_PATTERN = re.compile(r"[a-z][a-z0-9_]*(\.[a-z][a-z0-9_]*)*")
NAME_PATTERN = re.compile(r"[a-z][a-z0-9_]*")
SYSTEM_REQUIREMENTS = "source/libraries/system_requirements.toml"
LFS_POINTER = b"version https://git-lfs.github.com/spec/v1"
GENERATED_DIRECTORY_NAMES = frozenset(
    {"__pycache__", ".mypy_cache", ".pytest_cache", ".ruff_cache", "_build", "build", "CMakeFiles", "dist"}
)
GENERATED_FILE_NAMES = frozenset(
    {
        "CMakeCache.txt",
        "Makefile",
        ".ninja_deps",
        ".ninja_log",
        "build.ninja",
        "cmake_install.cmake",
        "compile_commands.json",
    }
)
GENERATED_FILE_SUFFIXES = frozenset({".a", ".dll", ".dylib", ".exe", ".lib", ".o", ".obj", ".pyc", ".pyd", ".so"})


@contextlib.contextmanager
def request_file(request: ExampleRequest) -> Iterator[Path]:
    """Write a request to a private temporary file that exists until the context exits.

    Args:
        request: Validated example request.

    Yields:
        Path of the closed request file.
    """
    with tempfile.TemporaryDirectory(prefix="isaacsim-request-") as directory:
        path = Path(directory) / "request.json"
        document = asdict(request)
        if not request.standalone:
            # Collection requests also run against workers from older checkouts.
            del document["standalone"]
        path.write_text(json.dumps({"version": REQUEST_VERSION, **document}), encoding="utf-8")
        yield path


def read_request(path: Path) -> ExampleRequest:
    """Read and validate a request file.

    Args:
        path: Request file written by :func:`request_file`.

    Returns:
        Validated example request.

    Raises:
        OSError: The file cannot be read.
        ValueError: The file is not a current request, or a field has the wrong type or an invalid value.
    """
    document = json.loads(path.read_text(encoding="utf-8"))
    if (
        not isinstance(document, dict)
        or type(document.get("version")) is not int
        or document.pop("version") != REQUEST_VERSION
    ):
        raise ValueError("Unsupported examples request. Use the CLI of the same checkout or workspace.")
    types = {item.name: item.type for item in fields(ExampleRequest)}
    if set(document) - set(types) or not {"operation", "source_root"} <= set(document):
        raise ValueError("Invalid examples request fields")
    for name, value in document.items():
        if isinstance(value, list) and all(isinstance(item, str) for item in value):
            document[name] = value = tuple(value)
        if type(value) not in _REQUEST_TYPES[types[name]]:
            raise ValueError(f"Invalid examples request field: {name}")
    request = ExampleRequest(**document)
    validate_request(request)
    return request
