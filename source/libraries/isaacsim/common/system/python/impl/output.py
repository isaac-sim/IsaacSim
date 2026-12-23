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

"""Write a new set of output files without mixing it with earlier runs."""

from __future__ import annotations

import os
import shutil
import sys
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import BinaryIO

from isaacsim.common.profiling import ovpc

_MARKER = ".isaacsim-output"


@contextmanager
def output_directory(destination: Path, *, owner: str, overwrite: bool = False) -> Iterator[Path]:
    """Prepare a dedicated output directory and reserve it while the caller writes.

    A new or empty directory gets an owner marker. To reuse it, pass the same owner and
    set ``overwrite=True``. This deletes everything except the marker **before** yielding,
    including files you added. There is no backup. If a run fails, retry with overwrite
    to clear the partial output. Use a local directory without nested mounts and keep
    other tools out of the directory while writing.

    Args:
        destination: Directory for this producer's output.
        owner: Stable identifier recorded in ``.isaacsim-output``.
        overwrite: Delete previous contents of a directory marked for this owner.

    Yields:
        The reserved output directory.

    Raises:
        ValueError: The owner is empty.
        FileExistsError: The destination is unsafe, busy or contains data that cannot be cleared.
        OSError: A directory or file operation fails.

    Example:
        >>> import tempfile
        >>> from pathlib import Path
        >>> from isaacsim.common.system import output_directory
        >>>
        >>> with tempfile.TemporaryDirectory() as root:
        ...     target = Path(root) / "measurements"
        ...     with output_directory(target, owner="sensor") as folder:
        ...         _ = (folder / "samples.txt").write_text("one")
        ...     print((target / "samples.txt").read_text())
        one
    """
    if not owner:
        raise ValueError("Specify a nonempty output owner.")
    if not destination.name or destination.name == "..":
        raise FileExistsError(
            f"Choose a named output directory outside the current directory's ancestors: {destination}"
        )
    destination = destination.parent.resolve() / destination.name
    if destination.is_symlink() or destination.is_junction():
        raise FileExistsError(f"Choose an output directory that is not a link or junction: {destination}")
    destination = destination.resolve()
    current = Path.cwd()
    if destination.is_dir() and any(destination.samefile(path) for path in (current, *current.parents)):
        raise FileExistsError(f"Cannot write to the current directory or one of its parents: {destination}")

    destination.mkdir(parents=True, exist_ok=True)
    marker = destination / _MARKER
    identity = owner.encode("utf-8")
    fresh = not any(destination.iterdir())
    if not fresh and not overwrite:
        raise FileExistsError(f"Output directory is not empty: {destination}. Use --overwrite to replace it.")
    unmarked = f"Output is not marked for {owner}: {destination}. Choose a new directory."
    if not fresh and (marker.is_symlink() or not marker.is_file()):
        raise FileExistsError(unmarked)

    # Keep the marker in place. Closing its handle releases the lock even after a process crash.
    stream = marker.open("xb" if fresh else "rb")
    initialized = not fresh
    try:
        with stream:
            _lock(stream, destination)
            if fresh:
                stream.write(identity)
                stream.flush()
                initialized = True
            else:
                if stream.read(len(identity) + 1) != identity:
                    raise FileExistsError(unmarked)
                _clear(destination)
            yield destination
    finally:
        if not initialized:
            marker.unlink(missing_ok=True)


def _lock(stream: BinaryIO, destination: Path) -> None:
    """Lock the marker before reading the owner or deleting files.

    Args:
        stream: Newly opened marker file at offset zero.
        destination: Directory named in the diagnostic.

    Raises:
        FileExistsError: The marker could not be locked.
    """
    try:
        if sys.platform == "win32":
            import msvcrt

            msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl

            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as error:
        raise FileExistsError(f"Output is locked. Check for an active writer: {destination}") from error


@ovpc.profile(name="output.clear", category="isaacsim.common.system", modes=ovpc.InstrumentationMode.NVTX)
def _clear(destination: Path) -> None:
    """Remove the previous run without crossing into another mounted filesystem.

    Args:
        destination: Reserved output directory.

    Raises:
        FileExistsError: The directory contains a Linux mount.
    """
    if sys.platform == "linux":
        # Path.is_mount() misses bind mounts on the same device. Mountinfo escapes these four bytes.
        prefix = os.fsencode(destination) + b"/"
        for byte in (b"\\", b" ", b"\t", b"\n"):
            prefix = prefix.replace(byte, b"\\%03o" % byte[0])
        with Path("/proc/self/mountinfo").open("rb") as mounts:
            if any(line.split(b" ", 5)[4].startswith(prefix) for line in mounts):
                raise FileExistsError(f"Choose an output directory without nested mounts: {destination}")

    for entry in destination.iterdir():
        if entry.name == _MARKER:
            continue
        if entry.is_symlink() or not entry.is_dir():
            entry.unlink()
        elif entry.is_junction():
            entry.rmdir()
        else:
            shutil.rmtree(entry)
