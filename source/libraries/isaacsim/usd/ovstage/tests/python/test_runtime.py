# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check OVStage runtime discovery before native consumers import their bindings."""

from __future__ import annotations

import os
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest


@pytest.mark.parametrize("platform", ["linux", "win32"])
def test_import_prepares_ovstage_runtime(platform: str, tmp_path: Path) -> None:
    """Set the loader hint and Windows plugin paths before loading OVStage in dependency order."""
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            textwrap.dedent("""
                # Preload platform-sensitive standard-library imports before simulating Windows.
                import ctypes
                import importlib.metadata
                import os
                import sys
                from pathlib import Path

                from isaacsim.common import system

                root = Path(sys.argv[2])
                runtime = root / "bin"
                plugins = runtime / "plugins"
                plugin = plugins / "fabric"
                plugin.mkdir(parents=True)
                (plugins / "not-a-directory.txt").touch()
                # A C++ runtime newer than any Isaac Sim ships, which Linux loads first, as no C++ runtime is loaded.
                (runtime / "libstdc++.so.6").write_bytes(b"GLIBCXX_3.4.9999\\0")
                loaded_cxx_runtime = ctypes.CDLL

                def find_loaded(name, mode=0):
                    if name == "libstdc++.so.6" and mode & os.RTLD_NOLOAD:
                        raise OSError("not loaded")
                    return loaded_cxx_runtime(name, mode=mode)

                ctypes.CDLL = find_loaded
                events = []

                def find_package_directory(package):
                    assert package == "ovstage"
                    return root

                def load_shared_library(path):
                    assert os.environ["OVSTAGE_LIBRARY_PATH_HINT"] == str(runtime)
                    events.append(path)

                system.find_package_directory = find_package_directory
                system.load_shared_library = load_shared_library
                system.add_dll_directories = lambda paths: events.append(list(paths))
                os.environ.pop("ISAACSIM_STORAGE_AUTH_FILE", None)
                if sys.argv[1] == "linux" and not hasattr(os, "RTLD_NOLOAD"):
                    # glibc's value, which a host that is not Linux, such as Windows, does not define.
                    os.RTLD_NOLOAD = 4
                sys.platform = sys.argv[1]

                import isaacsim.usd.ovstage

                expected = [[runtime, plugins, plugin]] if sys.platform == "win32" else [runtime / "libstdc++.so.6"]
                expected.extend(runtime / system.get_shared_library_file_name(name)
                                for name in ("ovstage-dynamic", "ovstage"))
                assert events == expected, events
                assert not any(name == "pxr" or name.startswith("pxr.") for name in sys.modules)
                assert not any(name.startswith("isaacsim.physics_engines") for name in sys.modules)
                """),
            platform,
            str(tmp_path),
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, f"Child process failed.\nstdout:\n{result.stdout}\nstderr:\n{result.stderr}"


def _write_cxx_runtime(path: Path, version: int) -> None:
    """Write a stand-in for a C++ runtime that defines ``GLIBCXX_3.4.0`` through ``GLIBCXX_3.4.<version>``."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b"\x7fELF" + b"".join(b"GLIBCXX_3.4.%d\0" % minor for minor in range(version + 1)))


def _run_cxx_runtime_preload(
    isaac_directories: list[Path], bundled_directory: Path, monkeypatch: pytest.MonkeyPatch
) -> list[Path]:
    """Run the C++ runtime preload as a process that has loaded no C++ runtime, and return what it loads.

    Args:
        isaac_directories: Directories of the ``isaacsim`` package, in ``isaacsim.__path__`` order.
        bundled_directory: Directory of OVStage's libraries.
        monkeypatch: Patches the package path, the loader, and the loaded runtime lookup.

    Returns:
        The runtimes the preload loads, in order.
    """
    import isaacsim
    from isaacsim.usd.ovstage import impl

    loads: list[Path] = []
    monkeypatch.setattr(isaacsim, "__path__", [str(directory) for directory in isaac_directories])
    monkeypatch.setattr(impl, "load_shared_library", loads.append)
    real_cdll = impl.ctypes.CDLL

    def find_loaded(name: str, mode: int = 0) -> object:
        if name == "libstdc++.so.6" and mode & impl.os.RTLD_NOLOAD:
            raise OSError("not loaded")
        return real_cdll(name, mode=mode)

    monkeypatch.setattr(impl.ctypes, "CDLL", find_loaded)
    impl._load_newest_cxx_runtime(bundled_directory)
    return loads


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="loads the GNU C++ runtime")
@pytest.mark.parametrize(
    ("isaac_version", "bundled_version", "loaded"),
    [
        (36, 32, "isaac"),
        (32, 36, "bundled"),
        (32, 32, "isaac"),
        (None, 32, "bundled"),
        (36, None, "isaac"),
        (None, None, None),
        ("empty", 32, "bundled"),
        ("empty", "empty", None),
        ("unreadable", 32, "bundled"),
        ("unsearchable", 32, "bundled"),
    ],
)
def test_the_newest_cxx_runtime_loads_before_the_bundled_one(
    isaac_version: int | str | None,
    bundled_version: int | str | None,
    loaded: str | None,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Load the newer of Isaac Sim's and OVStage's C++ runtimes, Isaac Sim's on a tie.

    Each version is the newest ``GLIBCXX_3.4`` minor version that runtime defines, ``"empty"`` or ``"unreadable"``
    for such a file, ``"unsearchable"`` for a file in a directory without search permission, or None for no file;
    ``loaded`` names the runtime that loads, or is None for none.
    """
    runtimes = {
        "isaac": tmp_path / "isaacsim" / "lib" / "libstdc++.so.6",
        "bundled": tmp_path / "bin" / "libstdc++.so.6",
    }
    runtimes["bundled"].parent.mkdir(parents=True)
    versions = {"isaac": isaac_version, "bundled": bundled_version}
    if os.geteuid() == 0 and {"unreadable", "unsearchable"} & set(versions.values()):
        pytest.skip("root reads files without read or search permission")
    try:
        for name, version in versions.items():
            if version == "empty":
                runtimes[name].parent.mkdir(parents=True, exist_ok=True)
                runtimes[name].write_bytes(b"")
            elif version in ("unreadable", "unsearchable"):
                _write_cxx_runtime(runtimes[name], 99)
                if version == "unreadable":
                    runtimes[name].chmod(0)
                else:
                    # Without search permission, stating a file in the directory raises PermissionError.
                    runtimes[name].parent.chmod(0o600)
            elif version is not None:
                _write_cxx_runtime(runtimes[name], version)
        loads = _run_cxx_runtime_preload([tmp_path / "isaacsim"], runtimes["bundled"].parent, monkeypatch)
    finally:
        for name, version in versions.items():
            if version == "unsearchable":
                # Let pytest remove the temporary directory.
                runtimes[name].parent.chmod(0o700)
    assert loads == ([] if loaded is None else [runtimes[loaded]])


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="loads the GNU C++ runtime")
@pytest.mark.parametrize(
    ("first_version", "second_version", "loaded"),
    [
        (None, 36, "second"),
        (32, 36, "second"),
        (36, 32, "first"),
        (36, 36, "first"),
    ],
)
def test_the_newest_cxx_runtime_of_several_isaacsim_directories_loads(
    first_version: int | None,
    second_version: int,
    loaded: str,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Load the newest C++ runtime of the ``isaacsim`` package directories, the first in path order on a tie.

    The package spans two directories, as separately installed distributions of a namespace package do. Each version
    is the newest ``GLIBCXX_3.4`` minor version that the runtime of that directory defines, or None for no file. The
    bundled runtime is older than both.
    """
    runtimes = {
        "first": tmp_path / "first" / "isaacsim" / "lib" / "libstdc++.so.6",
        "second": tmp_path / "second" / "isaacsim" / "lib" / "libstdc++.so.6",
    }
    for name, version in (("first", first_version), ("second", second_version)):
        runtimes[name].parent.mkdir(parents=True)
        if version is not None:
            _write_cxx_runtime(runtimes[name], version)
    bundled = tmp_path / "bin" / "libstdc++.so.6"
    _write_cxx_runtime(bundled, 30)
    isaac_directories = [runtimes[name].parent.parent for name in ("first", "second")]
    assert _run_cxx_runtime_preload(isaac_directories, bundled.parent, monkeypatch) == [runtimes[loaded]]


@pytest.mark.parametrize(
    "content",
    [
        None,
        pytest.param("fifo", marks=pytest.mark.skipif(not hasattr(os, "mkfifo"), reason="needs named pipes")),
        b"",
        b"no symbol versions",
    ],
)
def test_reading_a_cxx_runtime_version_skips_files_without_one(content: bytes | str | None, tmp_path: Path) -> None:
    """Return None, without blocking or raising, for a path that holds no readable symbol versions.

    Such a path is missing, an empty file, a directory, a named pipe, or a file without versions. ``content`` is
    the content of the file, None for a directory in its place, or ``"fifo"`` for a named pipe.
    """
    from isaacsim.usd.ovstage import impl

    path = tmp_path / "libstdc++.so.6"
    if content is None:
        path.mkdir()
    elif content == "fifo":
        os.mkfifo(path)
    else:
        path.write_bytes(content)
    assert impl._read_cxx_runtime_version(path) is None
    assert impl._read_cxx_runtime_version(tmp_path / "missing") is None
    _write_cxx_runtime(path.with_name("valid"), 33)
    assert impl._read_cxx_runtime_version(path.with_name("valid")) == 33


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="loads the GNU C++ runtime")
def test_a_loaded_cxx_runtime_is_kept() -> None:
    """Load nothing when the process loaded a C++ runtime already, in a fresh process."""
    script = textwrap.dedent("""
        # Importing OVStage loads a C++ runtime.
        from isaacsim.usd.ovstage import impl

        loads = []
        impl.load_shared_library = loads.append
        impl._load_newest_cxx_runtime(impl.find_package_directory("ovstage") / "bin")
        assert loads == [], loads
        """)
    result = subprocess.run([sys.executable, "-c", script], check=False, capture_output=True, text=True)
    assert result.returncode == 0, f"Child process failed.\nstdout:\n{result.stdout}\nstderr:\n{result.stderr}"
