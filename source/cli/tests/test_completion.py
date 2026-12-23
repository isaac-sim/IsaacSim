# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise ID selection and native completion transport without preparing examples."""

from __future__ import annotations

import ctypes
import hashlib
import json
import os
import re
import select
import shlex
import shutil
import signal
import site
import subprocess
import sys
import sysconfig
import time
import types
from pathlib import Path

import pytest
from isaacsim_cli import completion, completion_install
from isaacsim_cli.core.arguments import create_parser
from isaacsim_cli.main import main

_PWSH = pytest.mark.skipif(
    not shutil.which("pwsh") or (sys.platform == "win32" and "CI" in os.environ),
    reason="PowerShell unavailable, or pwsh crashes at startup on Windows CI runners (0xC0000602)",
)


@pytest.fixture
def catalogs(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> tuple[Path, Path]:
    """Create live sources and a saved release with undownloaded IDs.

    Args:
        tmp_path: Temporary root.
        monkeypatch: Isolate source ownership and working directory.

    Returns:
        Source and workspace roots.
    """
    source = tmp_path / "source tree"
    for relative, value in (
        ("source/examples/libraries/demo/isaacsim.toml", 'id="demo.python"'),
        ("source/examples/libraries/hidden/isaacsim.toml", 'id="hidden.python"\npublished=false'),
        ("source/examples/series/demo/series.toml", 'id="demo"'),
        ("source/applications/apps/demo/isaacsim.toml", 'id="demo.app"'),
    ):
        path = source / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(value)
    workspace = tmp_path / "workspace"
    workspace.mkdir()
    (workspace / "workspace.json").write_text('{"schema_version":1}')
    catalog = {"examples": [{"id": "release.python"}], "series": [{"id": "release"}]}
    (workspace / "release.json").write_text(json.dumps(catalog))
    monkeypatch.setattr(completion, "find_checkout_root", lambda path: source)
    monkeypatch.setattr(completion, "files", lambda name: workspace)
    monkeypatch.chdir(tmp_path)
    return source, workspace


@pytest.mark.parametrize(
    "words,prefix,expected",
    [
        (["run"], "demo", ["demo.app", "demo.python"]),
        (["doctor"], "demo.", ["demo.app", "demo.python"]),
        (["doctor", "demo.python"], "demo", []),
        (["run"], "hidden", []),
        (["build", "--source-root", "SOURCE"], "demo", ["demo", "demo.app", "demo.python"]),
        (["test", "--source-root", "SOURCE", "demo.python"], "demo", ["demo", "demo.app"]),
        (["run", "demo.python"], "", []),
        (["run", "demo.python", "--"], "", []),
        (["doctor", "--"], "demo", ["demo.app", "demo.python"]),
        (["doctor", "-v"], "demo", ["demo.app", "demo.python"]),
        (["run", "--source-root"], "demo", []),
        (["run", "--unknown"], "demo", []),
        (["list"], "demo", []),
        (["download"], "release", ["release", "release.python"]),
        (["download", "release"], "release", ["release.python"]),
        (["download", "--release-url", "https://invalid.example/catalog"], "", []),
        (["download", "--all"], "", []),
    ],
)
def test_complete_command_slots(
    catalogs: tuple[Path, Path], words: list[str], prefix: str, expected: list[str]
) -> None:
    """Match only IDs valid for the command and selector position.

    Args:
        catalogs: Local fixture catalogs.
        words: Completed command words.
        prefix: Partial ID.
        expected: Matching IDs.
    """
    words = [str(catalogs[0]) if word == "SOURCE" else word for word in words]
    assert completion.complete_ids(create_parser("test"), [f"--prefix={prefix}", "--", *words]) == expected


@pytest.mark.parametrize(
    "words,prefix,expected",
    [
        (["create", "demo", "--template", "python", "--libs"], "isaacsim_c", ["isaacsim_client", "isaacsim_common"]),
        (["create", "demo", "--template", "python", "--libs", "isaacsim-client"], "isaacsim_c", ["isaacsim_common"]),
        (["create", "demo", "--libs=isaacsim-client"], "isaacsim_c", []),
        (["create", "demo", "--libs=isaacsim-client", "--lib"], "isaacsim_c", ["isaacsim_common"]),
        (["create", "demo"], "--libs=isaacsim_c", ["--libs=isaacsim_client", "--libs=isaacsim_common"]),
        (["create", "demo", "--lib", "isaacsim-client"], "--lib=isaacsim_c", ["--lib=isaacsim_common"]),
        (["create", "demo", "--template", "python"], "isaacsim_c", []),
        (["create", "demo", "--template", "python", "--libs", "isaacsim_client", "--dry-run"], "isaacsim_c", []),
    ],
)
def test_complete_create_libraries(
    catalogs: tuple[Path, Path], words: list[str], prefix: str, expected: list[str]
) -> None:
    """Offer library IDs only inside a `--lib` list, minus those already chosen.

    Args:
        catalogs: Local fixture catalogs.
        words: Completed command words.
        prefix: Partial library ID.
        expected: Matching library IDs.
    """
    packages = {f"isaacsim-{name}": {"dependencies": []} for name in ("client", "common", "usd")}
    (catalogs[1] / "release.json").write_text(json.dumps({"packages": packages}))
    words = [words[0], "--workspace", str(catalogs[1]), *words[1:]]
    assert completion.complete_ids(create_parser("test"), [f"--prefix={prefix}", "--", *words]) == expected


def test_context_selection(catalogs: tuple[Path, Path], monkeypatch: pytest.MonkeyPatch) -> None:
    """Honor explicit paths, source provenance, download destinations, and live edits.

    Args:
        catalogs: Local fixture catalogs.
        monkeypatch: Isolate catalog selection.
    """
    source, workspace = catalogs

    def query(*words: str) -> list[str]:
        return completion.complete_ids(create_parser("test"), ["--prefix=", "--", *words])

    monkeypatch.chdir(workspace)
    assert query("run") == ["release.python"]
    assert query("run", f"--source-root={source}") == ["demo.app", "demo.python"]
    assert query("build", "--workspace", str(workspace), "release.python") == []
    assert query("download", "--output", str(workspace)) == ["release", "release.python"]
    local_example = workspace / "source/examples/libraries/local/isaacsim.toml"
    local_example.parent.mkdir(parents=True)
    local_example.write_text('id="local.python"')
    assert query("run") == ["local.python", "release.python"]
    assert query("download", "--output", str(workspace)) == ["release", "release.python"]
    # Download ignores the current workspace when choosing a fresh destination.
    (workspace / "release.json").write_text('{"examples":[{"id":"changed.python"}],"series":[]}')
    monkeypatch.setattr(completion, "files", lambda name: source)
    (source / "release.json").write_text('{"examples":[{"id":"bundled.python"}],"series":[]}')
    assert query("download") == ["changed.python"]
    assert query("download", "--output", str(source / "new")) == ["bundled.python"]
    assert query("run", "--workspace", str(source / "new")) == ["bundled.python"]
    assert query("build", "--workspace", str(source / "new")) == ["bundled.python"]
    new = source / "new"
    new.mkdir()
    (new / "keep.txt").write_text("Existing content")
    assert query("run", "--workspace", str(new)) == ["bundled.python"]
    (workspace / "workspace.json").write_text(json.dumps({"source": {"kind": "local", "path": str(source)}}))
    assert query("build") == ["demo", "demo.app", "demo.python"]
    assert query("download", "--output", str(workspace)) == []
    (source / "isaacsim.toml").write_text('id = "live.python"\npublished = false', encoding="utf-8")
    (workspace / "workspace.json").write_text(
        json.dumps({"source": {"kind": "local", "path": str(source), "standalone": True}}), encoding="utf-8"
    )
    assert query("run") == ["live.python"]
    (workspace / "workspace.json").write_text("{")
    assert query("run") == []


def test_installed_cli_uses_bundled_catalog_outside_workspaces(
    catalogs: tuple[Path, Path], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Match execution: without a checkout, actions target the current directory as a new workspace.

    Args:
        catalogs: Local fixture catalogs.
        monkeypatch: Remove checkout ownership.
    """
    monkeypatch.setattr(completion, "find_checkout_root", lambda path: None)
    assert completion.complete_ids(create_parser("test"), ["--prefix=", "--", "run"]) == ["release.python"]
    assert completion.complete_ids(create_parser("test"), ["--prefix=", "--", "doctor"]) == ["release.python"]


def test_source_loader_selects_checkout_or_current_workspace(tmp_path: Path) -> None:
    """Run the launcher's source loader from a caller directory, outside and then inside a workspace.

    Args:
        tmp_path: Caller directory.
    """
    loader = Path(__file__).resolve().parents[1] / "_run.py"

    def complete() -> list[str]:
        command = [sys.executable, "-I", str(loader), "_complete", "--prefix=hello_world.", "--", "run"]
        return subprocess.run(command, cwd=tmp_path, capture_output=True, text=True, check=True).stdout.split()

    assert "hello_world.python" in complete()
    (tmp_path / "workspace.json").write_text('{"schema_version":1}')
    (tmp_path / "release.json").write_text('{"examples":[{"id":"hello_world.saved"}],"series":[]}')
    assert complete() == ["hello_world.saved"]


def test_bash_literal_line_and_quiet_lookup(catalogs: tuple[Path, Path], capsys: pytest.CaptureFixture[str]) -> None:
    """Handle Bash quotes, equals, URLs and missing values without executing commands.

    Args:
        catalogs: Local fixture catalogs.
        capsys: Capture provider output.
    """
    source, _ = catalogs
    for option in (
        f'--source-root "{source}"',
        f'--source-root="{source}"',
    ):
        assert main(["_complete", "--prefix=demo.", f"--line=isaacsim-cli run {option} demo."]) == 0
        assert capsys.readouterr().out.splitlines() == ["demo.app", "demo.python"]
    assert main(["_complete", "--prefix=", '--line=isaacsim-cli run --source-root "unfinished']) == 0
    assert capsys.readouterr() == ("", "")


@pytest.mark.parametrize("shell", ["bash", "zsh", "fish", "powershell"])
def test_generated_adapter(home: Path, capsys: pytest.CaptureFixture[str], shell: str) -> None:
    """Emit each adapter with this interpreter and dispatcher as quoted absolute literals.

    Args:
        home: Temporary home that receives the PowerShell entry point.
        capsys: Capture the generated hook.
        shell: Target shell.
    """
    assert main(["completion", shell]) == 0
    script = capsys.readouterr().out
    assert "@PYTHON@" not in script and "@DISPATCHER@" not in script
    assert completion_install._literal(shell, str(Path(sys.executable).absolute())) in script
    assert (
        completion_install._literal(shell, str(Path(completion_install.__file__).with_name("completion_dispatch.py")))
        in script
    )
    if shell in {"bash", "zsh"} and shutil.which(shell):
        subprocess.run([shell, "-n"], input=script.encode(), check=True)  # bytes keep LF on Windows hosts


@pytest.fixture
def worktrees(tmp_path: Path) -> tuple[Path, Path]:
    """Create two checkout fixtures that differ only in their example ID and share stub launchers.

    Args:
        tmp_path: Temporary root.

    Returns:
        Roots of worktrees A and B.
    """
    source = Path(__file__).resolve().parents[1]
    roots = (tmp_path / "a", tmp_path / "b")
    for root, example in zip(roots, ("only_a", "only_b"), strict=True):
        shutil.copytree(source, root / "source/cli", ignore=shutil.ignore_patterns("__pycache__", "tests"))
        (root / "source/libraries").mkdir(parents=True)
        (root / "source/libraries/VERSION").write_text("1.0.0")
        (root / "isaacsim-cli.sh").write_text('#!/bin/sh\nprintf "%s\\n" "$PWD" "$@"\nexit "${STUB_STATUS:-0}"\n')
        (root / "isaacsim-cli.sh").chmod(0o755)
        (root / "isaacsim-cli.bat").write_text("@echo off\r\n")
        (root / "tools").mkdir()
        (root / "tools/pixi_run.py").write_text(
            "import os, sys\nassert sys.argv[1:3] == ['cli', '--'], sys.argv\nprint(os.getcwd(), *sys.argv[3:], sep='\\n')\n"
            "sys.exit(int(os.environ.get('STUB_STATUS', 0)))\n"
        )
        manifest = root / f"source/examples/{example}/isaacsim.toml"
        manifest.parent.mkdir(parents=True)
        manifest.write_text(f'id="{example}"')
        (root / "nested").mkdir()
    return roots


@pytest.fixture
def home(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """Point every installation and startup-file root at a temporary home.

    Args:
        tmp_path: Temporary root.
        monkeypatch: Replace the user environment.

    Returns:
        The temporary home.
    """
    home = tmp_path / "home"
    home.mkdir()
    for name in ("XDG_DATA_HOME", "XDG_CONFIG_HOME", "ZDOTDIR", "LOCALAPPDATA"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setenv("HOME", str(home))
    monkeypatch.setenv("USERPROFILE", str(home))
    if os.name == "nt":  # a failed lookup falls back to the temporary home, never the real Documents folder
        shell32 = types.SimpleNamespace(SHGetFolderPathW=lambda *_: 1)
        monkeypatch.setattr(ctypes, "windll", types.SimpleNamespace(shell32=shell32))
    return home


def _installed(home: Path) -> Path:
    return home / ".local/share/isaacsim-cli/completion"


_ENTRY_FILES = ["isaacsim-cli.exe", "isaacsim-cli-script.py"] if os.name == "nt" else ["isaacsim-cli"]


def test_install_without_placement_edits_no_startup_file(home: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Install neutral files and print the source lines without creating any profile.

    Args:
        home: Temporary home.
        capsys: Capture the printed instructions.
    """
    assert main(["completion", "install"]) == 0
    root = _installed(home)
    assert sorted(path.name for path in root.iterdir()) == sorted(
        [
            "completion_dispatch.py",
            "entrypoint.sha256",
            "isaacsim-cli.bash",
            "isaacsim-cli.fish",
            "isaacsim-cli.ps1",
            "isaacsim-cli.zsh",
            *_ENTRY_FILES,
        ]
    )
    assert completion_install._source_line("bash", root / "isaacsim-cli.bash") in capsys.readouterr().out
    assert [path.name for path in home.iterdir()] == [".local"]
    assert str(Path(sys.executable).absolute()) in (root / "isaacsim-cli.bash").read_text()


def test_install_profile_blocks_preserve_content_and_repeat(home: Path) -> None:
    """Append, update, and remove one block while keeping encoding, newlines and unrelated lines.

    Args:
        home: Temporary home.
    """
    profile = home / ".bashrc"
    original = "\ufeffalias keep='x'\r\nexport A=é".encode()
    profile.write_bytes(original)
    assert main(["completion", "install", "--shell", "bash"]) == 0
    installed = profile.read_bytes()
    profile.write_bytes(installed + b"export B=2\r\n")
    assert main(["completion", "uninstall"]) == 0
    assert profile.read_bytes() == original + b"\r\nexport B=2\r\n"
    profile.write_bytes(original)
    assert main(["completion", "install", "--shell", "bash"]) == 0
    assert installed.startswith(original + b"\r\n# >>> isaacsim-cli completion sha256=")
    assert installed.count(b"\r\n") == 5 and installed.count(b"\n") == 5
    assert main(["completion", "install", "--shell-profile", str(profile)]) == 0
    assert profile.read_bytes() == installed
    assert main(["completion", "uninstall"]) == 0
    assert profile.read_bytes() == original
    assert not _installed(home).exists()


@pytest.mark.parametrize(
    ("option", "name"),
    [("--shell", "zsh"), ("--shell", "fish"), ("--shell", "powershell")],
)
def test_install_standard_profiles(home: Path, option: str, name: str) -> None:
    """Edit only the standard startup file of the selected shell.

    Args:
        home: Temporary home.
        option: Placement option.
        name: Shell to select.
    """
    assert main(["completion", "install", option, name]) == 0
    edited = [
        path for path in home.rglob("*") if path.is_file() and path.is_relative_to(home) and ".local" not in path.parts
    ]
    assert len(edited) == 1
    assert edited[0].name in {".zshrc", "config.fish", "Microsoft.PowerShell_profile.ps1"}
    assert "isaacsim-cli completion" in edited[0].read_text()


def test_install_powershell_profile_follows_redirected_documents(
    home: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Write the PowerShell profile under the Documents folder that Windows reports, not under the home folder.

    Args:
        home: Temporary home.
        tmp_path: Temporary root.
        monkeypatch: Replace the Windows folder lookup.
    """
    documents = tmp_path / "OneDrive/Documents"

    def folder(_window: None, csidl: int, _token: None, _flags: int, buffer: ctypes.Array[ctypes.c_wchar]) -> int:
        assert csidl == 5
        buffer.value = str(documents)
        return 0

    shell32 = types.SimpleNamespace(SHGetFolderPathW=folder)
    monkeypatch.setattr(ctypes, "windll", types.SimpleNamespace(shell32=shell32), raising=False)
    assert main(["completion", "install", "--shell", "powershell"]) == 0
    assert (documents / "PowerShell/Microsoft.PowerShell_profile.ps1").is_file()
    assert not (home / "Documents").exists()


def test_install_refuses_edits_ambiguity_and_conflicting_options(
    home: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Change nothing when a profile is ambiguous, an owned file was edited, or options conflict.

    Args:
        home: Temporary home.
        capsys: Capture error output.
    """
    for arguments in (
        ["install", "--shell-profile", str(home / ".profile")],
        ["install", "--shell", "bash", "--shell-profile", str(home / ".bashrc")],
        ["uninstall", "--shell", "bash"],
        ["bash", "--shell", "bash"],
    ):
        with pytest.raises(SystemExit) as error:
            main(["completion", *arguments])
        assert error.value.code == 2
    assert list(home.iterdir()) == []
    assert main(["completion", "install", "--shell", "bash"]) == 0
    profile, adapter = home / ".bashrc", _installed(home) / "isaacsim-cli.zsh"
    block = profile.read_text()
    profile.write_text(block.replace("[ ! -r", "[ ! -e"))
    adapter.write_text(adapter.read_text() + "# mine\n")
    capsys.readouterr()
    assert main(["completion", "install", "--shell", "bash"]) == 1
    assert "edited" in capsys.readouterr().err
    assert adapter.read_text().endswith("# mine\n") and "[ ! -e" in profile.read_text()
    profile.write_text(block)
    assert main(["completion", "install", "--shell", "bash"]) == 1
    assert "not an unmodified" in capsys.readouterr().err
    assert main(["completion", "uninstall"]) == 1
    assert profile.read_text() == ""
    assert [path.name for path in _installed(home).iterdir()] == ["isaacsim-cli.zsh"]
    assert adapter.read_text().endswith("# mine\n")
    adapter.unlink()
    assert main(["completion", "install", "--shell", "bash"]) == 0
    profile.write_text(profile.read_text().replace("[ ! -r", "[ ! -e"))
    capsys.readouterr()
    assert main(["completion", "uninstall"]) == 1
    assert "edited" in capsys.readouterr().err
    assert "[ ! -e" in profile.read_text()
    profile.write_text(block)
    assert main(["completion", "uninstall"]) == 0
    assert profile.read_text() == "" and not _installed(home).exists()


def test_install_entrypoint_ownership(home: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Replace unchanged entry point files on update and keep edited or foreign ones.

    Args:
        home: Temporary home.
        capsys: Capture error output.
    """
    root, entry = _installed(home), _installed(home) / _ENTRY_FILES[0]
    assert main(["completion", "install"]) == 0
    assert main(["completion", "install"]) == 0
    assert {line.split()[1] for line in (root / "entrypoint.sha256").read_text().splitlines()} == set(_ENTRY_FILES)
    original = entry.read_bytes()
    entry.write_bytes(original + b"\n")
    capsys.readouterr()
    assert main(["completion", "install"]) == 1
    assert "not an unmodified" in capsys.readouterr().err
    assert main(["completion", "powershell"]) == 1
    assert main(["completion", "uninstall"]) == 1
    assert entry.read_bytes() == original + b"\n"
    assert sorted(path.name for path in root.iterdir()) == sorted([entry.name, "entrypoint.sha256"])
    entry.write_bytes(original)
    assert main(["completion", "uninstall"]) == 0
    assert not root.exists()
    entry.parent.mkdir(parents=True)
    entry.write_bytes(b"foreign")
    assert main(["completion", "install"]) == 1
    assert [path.name for path in root.iterdir()] == [entry.name] and entry.read_bytes() == b"foreign"
    assert main(["completion", "uninstall"]) == 0
    assert entry.read_bytes() == b"foreign"


@pytest.mark.skipif(os.name == "nt", reason="Windows symbolic links need a privilege")
def test_dangling_symlink_is_foreign(home: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Keep a dangling symbolic link at an owned path, refuse install, and report it on uninstall.

    Args:
        home: Temporary home.
        capsys: Capture error output.
    """
    link = _installed(home) / "isaacsim-cli.bash"
    link.parent.mkdir(parents=True)
    link.symlink_to(home / "missing")
    assert main(["completion", "install"]) == 1
    assert "not an unmodified" in capsys.readouterr().err
    assert [path.name for path in link.parent.iterdir()] == [link.name] and link.is_symlink()
    assert main(["completion", "uninstall"]) == 1
    assert link.is_symlink()


def _tree(root: Path) -> dict[str, bytes | None]:
    """Snapshot every file (bytes) and folder (None) below a root, including temporary files."""
    return {p.relative_to(root).as_posix(): p.read_bytes() if p.is_file() else None for p in root.rglob("*")}


@pytest.mark.parametrize(
    "kind", ["traversal", "absolute", "unknown name", "duplicate", "short digest", "blank line", "not utf-8"]
)
def test_invalid_manifest_changes_nothing(kind: str, home: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Refuse an entry point manifest that names anything but an entry point file, before any change.

    Args:
        kind: Way in which the manifest is invalid.
        home: Temporary home.
        capsys: Capture error output.
    """
    assert main(["completion", "install", "--shell", "bash"]) == 0
    root, entry = _installed(home), _ENTRY_FILES[0]
    victim = root.parent / "victim"
    victim.write_bytes(b"mine")
    digest, valid = hashlib.sha256(b"mine").hexdigest(), hashlib.sha256(b"entry").hexdigest()
    manifest = {
        "traversal": f"{digest} ../victim\n".encode(),
        "absolute": f"{digest} {victim}\n".encode(),
        "unknown name": f"{valid} profiles.txt\n".encode(),
        "duplicate": f"{valid} {entry}\n{valid} {entry}\n".encode(),
        "short digest": f"{valid[:-1]} {entry}\n".encode(),
        "blank line": f"{valid} {entry}\n\n".encode(),
        "not utf-8": b"\xff\n",
    }[kind]
    (root / "entrypoint.sha256").write_bytes(manifest)
    before = _tree(home)
    for arguments in (["uninstall"], ["install", "--shell", "bash"]):
        capsys.readouterr()
        assert main(["completion", *arguments]) == 1
        assert str(root / "entrypoint.sha256") in capsys.readouterr().err
        assert _tree(home) == before


def test_unreadable_profile_or_registry_changes_nothing(home: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Read and edit every planned input before the first write, so a failure leaves all files as they were.

    Args:
        home: Temporary home.
        capsys: Capture error output.
    """
    ancestor = home / "not-a-directory"
    ancestor.write_text("keep")
    before = _tree(home)
    for target in (ancestor / ".bashrc", ancestor / "missing" / ".bashrc"):
        assert main(["completion", "install", "--shell-profile", str(target)]) == 1
        assert "Cannot read" in capsys.readouterr().err
        assert _tree(home) == before
    ancestor.unlink()
    profile = home / ".bashrc"
    for bad in (profile.mkdir, lambda: profile.write_bytes(b"\xff")):
        bad()
        assert main(["completion", "install", "--shell", "bash"]) == 1
        assert "Cannot read" in capsys.readouterr().err
        assert [path.name for path in home.iterdir()] == [".bashrc"]
        shutil.rmtree(profile) if profile.is_dir() else profile.unlink()
    assert main(["completion", "install", "--shell", "bash"]) == 0
    registry = _installed(home) / "profiles.txt"
    for bad in (lambda: registry.write_bytes(b"\xff"), lambda: (registry.unlink(), registry.mkdir())):
        bad()
        before = _tree(home)
        for arguments in (["uninstall"], ["install", "--shell", "bash"]):
            capsys.readouterr()
            assert main(["completion", *arguments]) == 1
            assert "Cannot read" in capsys.readouterr().err
            assert _tree(home) == before
        shutil.rmtree(registry) if registry.is_dir() else registry.unlink()
        registry.write_text(f"{profile.resolve()}\n")


def test_failed_replace_leaves_no_temporary_file(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep the old file and leave no temporary file when writing or replacing fails.

    Args:
        tmp_path: Temporary root.
        monkeypatch: Make the replacement fail.
    """
    target = tmp_path / "target"
    target.write_text("keep")

    def refuse(*_: object) -> None:
        raise PermissionError(13, "Access is denied")

    monkeypatch.setattr(os, "replace", refuse)
    with pytest.raises(PermissionError):
        completion_install._write(target, "new")
    assert _tree(tmp_path) == {"target": b"keep"}


def _recovery(error: str) -> list[str]:
    """Split the PowerShell recovery command that an error message prints into its words."""
    return shlex.split(error.split("run this instead: & ")[1])


def test_running_entry_program_stops_update_and_uninstall_before_other_changes(
    home: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Fail with a recovery command that needs no checkout, and change no file, when Windows locks the entry program.

    Args:
        home: Temporary home.
        monkeypatch: Refuse to replace or delete the entry program, as Windows does for a running program.
        capsys: Capture error output.
    """
    assert main(["completion", "install", "--shell", "bash"]) == 0
    root = _installed(home)
    entry = root / _ENTRY_FILES[0]
    old = entry.read_bytes() + b"# older program\n"
    entry.write_bytes(old)
    (root / "entrypoint.sha256").write_text(
        "".join(
            f"{hashlib.sha256(old if name == entry.name else (root / name).read_bytes()).hexdigest()} {name}\n"
            for name in _ENTRY_FILES
        )
    )
    before = _tree(home)
    replace, unlink = os.replace, Path.unlink

    def locked_replace(source: str, destination: Path) -> None:
        if Path(destination) == entry:
            raise PermissionError(13, "Access is denied")
        replace(source, destination)

    def locked_unlink(path: Path, *arguments: object, **options: object) -> None:
        if path == entry:
            raise PermissionError(13, "Access is denied")
        unlink(path, *arguments, **options)

    monkeypatch.setattr(os, "replace", locked_replace)
    monkeypatch.setattr(Path, "unlink", locked_unlink)
    loader = Path(completion_install.__file__).with_name("_run.py")
    for arguments, action in ((["install", "--shell", "bash"], "replace"), (["uninstall"], "remove")):
        capsys.readouterr()
        assert main(["completion", *arguments]) == 1
        error = capsys.readouterr().err
        assert f"Cannot {action} {entry}" in error and "isaacsim-cli.bat" not in error
        assert _recovery(error) == [sys.executable, str(loader), "completion", *arguments]
        assert _tree(home) == before


@pytest.mark.skipif(os.name != "nt", reason="Only Windows refuses to replace or delete a running program")
def test_running_alias_program_stops_its_own_uninstall_and_update(
    home: Path, worktrees: tuple[Path, Path], tmp_path: Path
) -> None:
    """Run the generated program on Windows and let its child CLI try to remove or replace that running program.

    Args:
        home: Temporary home.
        worktrees: Two checkout fixtures; the first one runs the real CLI instead of the Pixi driver.
        tmp_path: Temporary root; it is no checkout and runs the printed recovery commands.
    """
    root, installed = worktrees[0], _installed(home)
    (root / "tools/pixi_run.py").write_text(
        "import runpy, sys\nfrom pathlib import Path\n"
        "sys.argv[:] = [str(Path(__file__).parents[1] / 'source/cli/_run.py'), *sys.argv[3:]]\n"
        "runpy.run_path(sys.argv[0], run_name='__main__')\n"
    )
    assert main(["completion", "install", "--shell", "bash"]) == 0
    entry = installed / "isaacsim-cli.exe"

    def through_alias(*arguments: str) -> subprocess.CompletedProcess:
        return subprocess.run([str(entry), *arguments], cwd=root / "nested", capture_output=True, text=True)

    assert through_alias("completion", "install", "--shell", "bash").returncode == 0  # identical program: no replace
    before = _tree(home)
    result = through_alias("completion", "uninstall")
    assert result.returncode == 1, result.stdout + result.stderr
    assert f"Cannot remove {entry}" in result.stderr and "isaacsim-cli.bat" not in result.stderr
    assert _tree(home) == before
    recovery = subprocess.run(_recovery(result.stderr), cwd=tmp_path, capture_output=True, text=True)
    assert recovery.returncode == 0, recovery.stderr  # the printed command removes the files without the alias
    assert not installed.exists() and (home / ".bashrc").read_text() == ""
    assert main(["completion", "install", "--shell", "bash"]) == 0
    older = entry.read_bytes() + b"\0"  # a program from an older install: an update must replace it
    entry.write_bytes(older)
    (installed / "entrypoint.sha256").write_text(
        f"{hashlib.sha256(older).hexdigest()} {entry.name}\n"
        f"{hashlib.sha256((installed / 'isaacsim-cli-script.py').read_bytes()).hexdigest()} isaacsim-cli-script.py\n"
    )
    before = _tree(home)
    result = through_alias("completion", "install", "--shell", "bash")
    assert result.returncode == 1, result.stdout + result.stderr
    assert f"Cannot replace {entry}" in result.stderr and "isaacsim-cli.bat" not in result.stderr
    assert _tree(home) == before
    recovery = subprocess.run(_recovery(result.stderr), cwd=tmp_path, capture_output=True, text=True)
    assert recovery.returncode == 0 and entry.read_bytes() != older, recovery.stderr
    assert main(["completion", "uninstall"]) == 0
    assert not installed.exists() and (home / ".bashrc").read_text() == ""


def _windows_interpreter(monkeypatch: pytest.MonkeyPatch, tmp_path: Path, launcher: str | None) -> Path:
    """Pose as Windows with an interpreter whose Scripts folder may hold a console launcher."""
    scripts = tmp_path / "environment/Scripts"
    scripts.mkdir(parents=True)
    if launcher:
        (scripts / launcher).write_bytes(b"MZ console launcher")
    python = tmp_path / "environment/python.exe"
    python.write_bytes(b"")
    monkeypatch.setattr(completion_install, "WINDOWS", True)
    monkeypatch.setattr(sys, "executable", str(python))
    monkeypatch.setattr(sysconfig, "get_path", lambda *_: str(scripts))
    return python


@pytest.mark.parametrize("launcher", ["2to3.exe", "pydoc.exe"])
def test_install_windows_entrypoint_copies_console_launcher(
    launcher: str, home: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Copy a console launcher next to a script that runs the installed dispatcher for the captured interpreter.

    This checks the generated files on any host; the native test runs them.

    Args:
        launcher: Launcher that the interpreter provides.
        home: Temporary home.
        tmp_path: Temporary root.
        monkeypatch: Pose as Windows.
    """
    python = _windows_interpreter(monkeypatch, tmp_path, launcher)
    assert main(["completion", "install", "--shell", "powershell"]) == 0
    root = _installed(home)
    assert (root / "isaacsim-cli.exe").read_bytes() == b"MZ console launcher"
    script = (root / "isaacsim-cli-script.py").read_text().splitlines()
    assert script[0] == f'#!"{python}" -I -S -B'
    assert f'["run", {str(python)!r}, ""]' in script[2]
    assert repr(str(root / "completion_dispatch.py")) in script[3]
    compile("\n".join(script[1:]), "script", "exec")
    adapter = (root / "isaacsim-cli.ps1").read_text()
    assert f"$global:IsaacSimCliEntrypoint = '{root / 'isaacsim-cli.exe'}'" in adapter
    assert main(["completion", "uninstall"]) == 0
    assert not root.exists()


def test_install_windows_entrypoint_requires_console_launcher(
    home: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Change nothing for PowerShell, and name the repair steps, when the interpreter has no program to use.

    Other shells install without the PowerShell adapter, so they gain no PowerShell prerequisite.

    Args:
        home: Temporary home.
        tmp_path: Temporary root.
        monkeypatch: Pose as Windows.
        capsys: Capture error output.
    """
    _windows_interpreter(monkeypatch, tmp_path, None)
    for arguments in (
        ["install", "--shell", "powershell"],
        ["install", "--shell-profile", str(home / "profile.ps1")],
        ["powershell"],
    ):
        assert main(["completion", *arguments]) == 1
        error = capsys.readouterr().err
        assert "isaacsim-cli-completion.exe" in error and "isaacsim-cli.bat" not in error
        assert list(home.iterdir()) == []
    for arguments in (["install"], ["install", "--shell", "bash"]):
        assert main(["completion", *arguments]) == 0
        output = capsys.readouterr()
        assert "Skipped the PowerShell adapter" in output.err and "powershell:" not in output.out
    assert sorted(path.name for path in _installed(home).iterdir()) == [
        "completion_dispatch.py",
        "isaacsim-cli.bash",
        "isaacsim-cli.fish",
        "isaacsim-cli.zsh",
        "profiles.txt",
    ]
    assert main(["completion", "bash"]) == 0


def test_install_windows_uses_the_wheel_program(
    home: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Alias the console script that the captured interpreter's wheel installed, not a copied program or another's.

    Args:
        home: Temporary home.
        tmp_path: Temporary root.
        monkeypatch: Pose as Windows.
        capsys: Capture error output.
    """
    python = _windows_interpreter(monkeypatch, tmp_path, "2to3.exe")
    program = python.parent / "Scripts/isaacsim-cli-completion.exe"
    root, adapter = _installed(home), _installed(home) / "isaacsim-cli.ps1"
    assert main(["completion", "install", "--shell", "powershell"]) == 0
    assert (root / "isaacsim-cli.exe").is_file()  # no wheel yet: the console launcher is copied
    program.write_bytes(b"MZ wheel program #!" + str(python).upper().encode())  # pip embeds the interpreter
    assert main(["completion", "install", "--shell", "powershell"]) == 0
    assert f"$global:IsaacSimCliEntrypoint = '{program}'" in adapter.read_text()
    recorded = {line.split()[1] for line in (root / "entrypoint.sha256").read_text().splitlines()}
    assert recorded == {"isaacsim-cli.exe", "isaacsim-cli-script.py"}  # the earlier copy stays owned
    assert main(["completion", "uninstall"]) == 0
    assert not root.exists() and program.exists()
    assert main(["completion", "install", "--shell", "powershell"]) == 0
    assert f"'{program}'" in adapter.read_text()
    user = tmp_path / "user/Scripts"  # pip install --user puts the console script in the user scheme
    user.mkdir(parents=True)
    (user / program.name).write_bytes(b'MZ program of another interpreter #!"C:\\Other\\python.exe"')
    program.unlink()
    (program.parent / "2to3.exe").unlink()
    monkeypatch.setattr(site, "ENABLE_USER_SITE", True)
    monkeypatch.setattr(sysconfig, "get_path", lambda name, scheme=None: str(user if scheme else program.parent))
    assert main(["completion", "install", "--shell", "powershell"]) == 1
    assert "isaacsim-cli-completion.exe" in capsys.readouterr().err
    (user / program.name).write_bytes(b"MZ user wheel program #!" + str(python).encode())
    assert main(["completion", "install", "--shell", "powershell"]) == 0
    assert f"'{user / program.name}'" in adapter.read_text()
    assert sorted(path.name for path in root.iterdir()) == sorted(
        [
            "completion_dispatch.py",
            "isaacsim-cli.bash",
            "isaacsim-cli.fish",
            "isaacsim-cli.ps1",
            "isaacsim-cli.zsh",
            "profiles.txt",
        ]
    )


def _drive(shell: list[str], env: dict[str, str], cwd: Path, steps: list[str]) -> list[str]:
    """Type lines into an interactive shell on a pseudo-terminal and return its output.

    Each step is a line that prints a unique marker after it ends; the step is complete when the marker appears.
    Tab characters in a step reach the shell's own line editor.

    Args:
        shell: Shell command line.
        env: Shell environment.
        cwd: Starting directory.
        steps: Lines to type; the final text of each must print its marker as ``MARK-n``.

    Returns:
        The text that the shell wrote during each step.
    """
    import pty

    pid, descriptor = pty.fork()
    if pid == 0:
        os.chdir(cwd)
        os.execvpe(shell[0], shell, env)
    output = b""
    outputs = []
    try:
        for index, line in enumerate(steps):
            start = len(output)
            os.write(descriptor, f"{line}; printf '%s-%s\\n' MARK {index}\r".encode())
            deadline = time.monotonic() + 30
            while f"MARK-{index}".encode() not in output[start:]:
                remaining = deadline - time.monotonic()
                assert remaining > 0 and select.select([descriptor], [], [], remaining)[0], output.decode(
                    errors="replace"
                )
                chunk = os.read(descriptor, 65536)
                assert chunk, output.decode(errors="replace")
                output += chunk
            outputs.append(output[start:].decode(errors="replace"))
    finally:
        os.close(descriptor)
        os.kill(pid, signal.SIGKILL)
        os.waitpid(pid, 0)
    return outputs


_NATIVE = {
    "bash": {
        "shell": ["bash", "--noprofile", "--norc", "-i"],
        "profile": ".bashrc",
        "other": "complete -W 'x y' othercmd",
        "registered": "$(complete -p | grep -c _isaacsim_cli_complete)",
        "registrations": "4",
        "unrelated": "$(complete -p othercmd)",
        "unrelated_value": "complete -W 'x y' othercmd",
        "functions": "$(declare -F keep isaacsim-cli | wc -l)",
    },
    "zsh": {
        "shell": ["zsh", "-f", "-i"],
        "profile": ".zshrc",
        "other": "compdef _files othercmd",
        "registered": "$(print -rl -- ${(M)${(v)_comps}:#_isaacsim_cli_complete} "
        "${(M)${(v)_patcomps}:#_isaacsim_cli_complete} | grep -c .)",
        "registrations": "3",
        "unrelated": "${_comps[othercmd]}",
        "unrelated_value": "_files",
        "functions": "$(( $+functions[keep] + $+functions[isaacsim-cli] ))",
    },
}


@pytest.mark.skipif(os.name == "nt", reason="Native Bash and Zsh run on POSIX hosts")
@pytest.mark.parametrize("shell", ["bash", "zsh"])
def test_native_shell_routing_and_current_shell_toggle(shell: str, home: Path, worktrees: tuple[Path, Path]) -> None:
    """Check installed completion routing and toggling, plus eval activation in a fresh native shell."""
    if not shutil.which(shell):
        pytest.skip(f"{shell} unavailable")
    a, b = worktrees
    native = _NATIVE[shell]
    loader = Path(completion_install.__file__).with_name("_run.py")
    evaluate = f"eval \"$('{sys.executable}' '{loader}' completion {shell})\""
    assert main(["completion", "install", "--shell", shell]) == 0
    enable = f"source ~/{native['profile']}"
    env = {"HOME": str(home), "PATH": "/usr/bin:/bin", "TERM": "xterm", "PS1": "", "PROMPT": ""}
    tab = "isaacsim-cli run only_\t"
    spaced = home / "tree a"
    spaced.symlink_to(a, target_is_directory=True)

    def listing(name: str, value: str) -> str:
        return f"printf '%s=%s\\n' {name} \"{value}\""

    outputs = _drive(
        native["shell"],
        env,
        home,
        [
            enable,
            f"cd {a}/nested",
            tab,
            f"cd {b}/nested",
            tab,
            f"{a}/isaacsim-cli.sh run only_\t",
            f"keep() {{ :; }}; {native['other']}",
            listing("REGISTERED", native["registered"]),
            "isaacsim_cli_completion_off",
            listing("REGISTERED", native["registered"]),
            listing("UNRELATED", native["unrelated"]),
            listing("FUNCTIONS", native["functions"]),
            tab,
            f"{enable}; {enable}",
            listing("REGISTERED", native["registered"]),
            "isaacsim_cli_completion_off; isaacsim_cli_completion_on",
            listing("REGISTERED", native["registered"]),
            tab,
            f'"{spaced}/isaacsim-cli.sh" run only_\t',
            f"{str(spaced).replace(' ', chr(92) + ' ')}/isaacsim-cli.sh run only_\t",
        ],
    )

    def printed(index: int, name: str) -> str | None:
        found = re.search(rf"{name}=(.*?)\r?\n", outputs[index])
        return found[1] if found else None

    def arguments(index: int) -> list[str]:
        return re.findall(r"^(?:.*\x1b\[[0-9;?]*[a-zA-Z])*(run|only_\S*)\r?$", outputs[index], re.MULTILINE)

    assert arguments(2) == ["run", "only_a"]
    assert arguments(4) == ["run", "only_b"]
    assert arguments(5) == ["run", "only_a"]
    assert printed(7, "REGISTERED") == native["registrations"]
    assert printed(9, "REGISTERED") == "0"
    assert printed(10, "UNRELATED") == native["unrelated_value"]
    assert printed(11, "FUNCTIONS") == "2"
    assert arguments(12) == ["run", "only_"]
    assert printed(14, "REGISTERED") == native["registrations"]
    assert printed(16, "REGISTERED") == native["registrations"]
    assert arguments(17) == ["run", "only_b"]
    assert arguments(18) == ["run", "only_a"], outputs[18]
    assert arguments(19) == ["run", "only_a"]

    outputs = _drive(native["shell"], env, a / "nested", [f"{evaluate}; {evaluate}", tab])
    assert arguments(1) == ["run", "only_a"]


_FOREIGN = {
    "bash": {
        "shell": ["bash", "--noprofile", "--norc", "-i"],
        "completer": ("complete -W 'x y' isaacsim-cli", "complete -r isaacsim-cli", "$(complete -p isaacsim-cli)"),
        "completer_value": "complete -W 'x y' isaacsim-cli",
        "registered": _NATIVE["bash"]["registered"],
        "enabler": "$(declare -F isaacsim_cli_completion_on | wc -l)",
    },
    "zsh": {
        "shell": ["zsh", "-f", "-i"],
        "completer": (
            "autoload -Uz compinit; compinit; compdef _files isaacsim-cli",
            "compdef -d isaacsim-cli",
            "${_comps[isaacsim-cli]}",
        ),
        "completer_value": "_files",
        "registered": _NATIVE["zsh"]["registered"],
        "enabler": "$+functions[isaacsim_cli_completion_on]",
    },
}


@pytest.mark.skipif(os.name == "nt", reason="Native Bash and Zsh run on POSIX hosts")
@pytest.mark.parametrize("kind", ["alias", "function", "completer", "completer registered after off"])
@pytest.mark.parametrize("shell", ["bash", "zsh"])
def test_native_shell_keeps_existing_isaacsim_cli_definitions(shell: str, kind: str, home: Path) -> None:
    """Refuse activation without replacing an existing same-name alias, function or completer.

    Args:
        shell: Shell under test.
        kind: Existing definition, or a completer registered after a first activation was turned off.
        home: Temporary home.
    """
    if not shutil.which(shell):
        pytest.skip(f"{shell} unavailable")
    native = _FOREIGN[shell]
    loader = Path(completion_install.__file__).with_name("_run.py")
    enable = f"eval \"$('{sys.executable}' '{loader}' completion {shell})\""
    define, remove, probe = {
        "alias": ("alias isaacsim-cli='echo foreign'", "unalias isaacsim-cli", '"$(isaacsim-cli)"'),
        "function": ("isaacsim-cli() { echo foreign; }", "unset -f isaacsim-cli", '"$(isaacsim-cli)"'),
    }.get(kind, native["completer"])
    value = "foreign" if kind in {"alias", "function"} else native["completer_value"]
    env = {"HOME": str(home), "PATH": "/usr/bin:/bin", "TERM": "xterm", "PS1": "", "PROMPT": ""}

    def show(name: str, text: str) -> str:
        return f"printf '%s=%s\\n' {name} \"{text}\""

    late = kind.endswith("after off")
    outputs = _drive(
        native["shell"],
        env,
        home,
        [
            enable if late else define,
            "isaacsim_cli_completion_off" if late else enable,
            define if late else "true",
            "isaacsim_cli_completion_on" if late else "true",
            show("FOREIGN", probe),
            show("REGISTERED", native["registered"]),
            show("ENABLER", native["enabler"]),
            remove,
            enable,
            show("REGISTERED", native["registered"]),
        ],
    )

    def printed(index: int, name: str) -> str | None:
        found = re.search(rf"{name}=(.*?)\r?\n", outputs[index])
        return found[1] if found else None

    assert "completion not enabled" in outputs[3 if late else 1]
    assert printed(4, "FOREIGN") == value
    assert printed(5, "REGISTERED") == "0"
    assert printed(6, "ENABLER") == ("1" if late else "0")
    assert printed(9, "REGISTERED") == _NATIVE[shell]["registrations"]


@_PWSH
@pytest.mark.parametrize("option", ["-v", "--", "expression", "flag_expression"])
def test_powershell_hook_literal_arguments(
    home: Path, catalogs: tuple[Path, Path], tmp_path: Path, option: str
) -> None:
    """Pass literal flags through the native parser while rejecting expressions.

    Args:
        home: Temporary home that receives the PowerShell entry point.
        catalogs: Local source catalog.
        tmp_path: Temporary marker location.
        option: Completed flag or expression before the partial ID.
    """
    source, _ = catalogs
    marker = tmp_path / "evaluated"
    argument = f"$(New-Item '{marker}' -ItemType File)" if "expression" in option else option
    if option == "flag_expression":
        argument = f"-v:{argument}"
    line = f"isaacsim-cli doctor --source-root '{source}' {argument} demo."
    script = completion_install.emit("powershell")
    script += f"""
$line = '{line.replace("'", "''")}'
[System.Management.Automation.CommandCompletion]::CompleteInput($line, $line.Length, $null).CompletionMatches |
    ForEach-Object {{ $_.CompletionText }}
"""
    result = subprocess.run(
        ["pwsh", "-NoLogo", "-NoProfile", "-NonInteractive", "-Command", script],
        cwd=Path(__file__).resolve().parents[3],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    expected = [] if "expression" in option else ["demo.app", "demo.python"]
    assert result.stdout.splitlines() == expected
    assert not result.stderr
    assert not marker.exists()


def _run_powershell(script: str, cwd: Path) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["pwsh", "-NoLogo", "-NoProfile", "-NonInteractive", "-Command", script],
        cwd=cwd,
        capture_output=True,
        text=True,
        check=True,
    )


def _quote_powershell(text: str) -> str:
    return "'" + text.replace("'", "''") + "'"


@_PWSH
@pytest.mark.parametrize("kind", ["foreign before", "foreign after activation", "repeated source on off"])
def test_powershell_completer_ownership(kind: str, home: Path, catalogs: tuple[Path, Path], tmp_path: Path) -> None:
    """Complete through the real completion engine while foreign completers and repeated activation come and go.

    Args:
        kind: Foreign completer before activation, after activation, or repeated source/on/off.
        home: Temporary home that receives the PowerShell entry point.
        catalogs: Local source catalog.
        tmp_path: Temporary adapter and warning files.
    """
    source, _ = catalogs
    repository = Path(__file__).resolve().parents[3]
    launcher = repository / ("isaacsim-cli.bat" if os.name == "nt" else "isaacsim-cli.sh")
    adapter, warnings = tmp_path / "adapter.ps1", tmp_path / "warnings.txt"
    adapter.write_text(completion_install.emit("powershell"))
    arguments = f"doctor --source-root '{source}' demo."
    foreign = (
        "Register-ArgumentCompleter -Native -CommandName isaacsim-cli -ScriptBlock "
        "{ [System.Management.Automation.CompletionResult]::new('foreign', 'foreign', 'ParameterValue', 'foreign') }"
    )
    load = f". {_quote_powershell(str(adapter))} 3>{_quote_powershell(str(warnings))}"

    def show(label: str, explicit: bool = False, program: bool = False) -> str:
        entry = _installed(home) / _ENTRY_FILES[0]
        line = (
            f"& '{launcher}' {arguments}"
            if explicit
            else f"& '{entry}' {arguments}" if program else f"isaacsim-cli {arguments}"
        )
        return f"Show {label} {_quote_powershell(line)}"

    steps, expected = {
        "foreign before": (
            [
                foreign,
                load,
                show("bare"),
                'Write-Output "function=$([bool](Get-Command isaacsim-cli -CommandType Function -EA 0))"',
            ],
            {"bare": "foreign", "function": "False"},
        ),
        "foreign after activation": (
            [
                load,
                show("on"),
                show("explicit", True),
                foreign,
                "isaacsim_cli_completion_off",
                show("off"),
                "isaacsim_cli_completion_on",
                show("again"),
            ],
            {"on": "ids", "explicit": "ids", "off": "foreign", "again": "foreign"},
        ),
        "repeated source on off": (
            [
                load,
                load,
                "isaacsim_cli_completion_on",
                show("on"),
                show("explicit", True),
                show("program", program=True),
                "isaacsim_cli_completion_off",
                show("off"),
                show("off_explicit", True),
                show("off_program", program=True),
                "isaacsim_cli_completion_on",
                show("back"),
            ],
            {
                "on": "ids",
                "explicit": "ids",
                "program": "ids",
                "off": "none",
                "off_explicit": "none",
                "off_program": "none",
                "back": "ids",
            },
        ),
    }[kind]
    script = (
        "function Complete($line) { [System.Management.Automation.CommandCompletion]::CompleteInput($line, $line.Length, $null)"
        ".CompletionMatches | ForEach-Object CompletionText }\n"
        "function Show($label, $line) { Write-Output \"$label=$((@(Complete $line) | Sort-Object) -join ',')\" }\n"
        + "\n".join(steps)
    )
    output = _run_powershell(script, repository).stdout
    results = dict(re.findall(r"^(\w+)=(.*)$", output, re.MULTILINE))
    for label, value in expected.items():
        if value == "none":
            assert "demo.app" not in results[label], output
        else:
            assert results[label] == {"ids": "demo.app,demo.python"}.get(value, value), output
    if kind == "foreign before":
        assert "completer for isaacsim-cli already exists" in warnings.read_text()


_ENTRY_ARGUMENTS = ["run", "", "two words", 'say "hi"', "it's", "50% !x!", "a&b|c", "-h", "-v:x", "--", "-h"]


def test_powershell_entrypoint_forwards_literal_arguments(
    home: Path, worktrees: tuple[Path, Path], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Run the generated alias target with literal arguments, exit status and the caller's directory.

    This runs the production-generated native program directly. Only a Windows host also exercises the console
    launcher; POSIX hosts exercise the shell script that PowerShell on POSIX aliases.

    Args:
        home: Temporary home that receives the entry point.
        worktrees: Two checkout fixtures.
        monkeypatch: Request a nonzero stub exit status.
    """
    nested = worktrees[0] / "nested"
    entry = Path(re.search(r"IsaacSimCliEntrypoint = '(.*)'", completion_install.emit("powershell"))[1])
    assert entry.parent == _installed(home)
    monkeypatch.setenv("STUB_STATUS", "7")
    monkeypatch.setenv("PYTHONIOENCODING", "utf-8")
    arguments = [*_ENTRY_ARGUMENTS, "é€"]
    result = subprocess.run([str(entry), *arguments], cwd=nested, capture_output=True, text=True, encoding="utf-8")
    assert result.returncode == 7, result.stderr
    first, *forwarded = result.stdout.splitlines()
    assert Path(first).samefile(nested)
    assert forwarded == arguments


@_PWSH
def test_powershell_alias_forwards_literal_arguments(
    home: Path, tmp_path: Path, worktrees: tuple[Path, Path], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Pass an unquoted separator, flags, empty, quoted and Unicode arguments through the bare alias.

    Args:
        home: Temporary home that receives the entry point.
        tmp_path: Temporary adapter location.
        worktrees: Two checkout fixtures.
        monkeypatch: Request a nonzero stub exit status.
    """
    adapter = tmp_path / "adapter.ps1"
    adapter.write_text(completion_install.emit("powershell"), encoding="utf-8-sig")
    quoted = {"-h", "--", "-v:x"}
    call = " ".join(("isaacsim-cli", *(a if a in quoted else _quote_powershell(a) for a in _ENTRY_ARGUMENTS)))
    monkeypatch.setenv("STUB_STATUS", "7")
    script = f'. {_quote_powershell(str(adapter))}\n{call}\nWrite-Output "status=$LASTEXITCODE"'
    result = _run_powershell(script, worktrees[0] / "nested")
    first, *forwarded = result.stdout.splitlines()
    assert Path(first).samefile(worktrees[0] / "nested")
    assert forwarded == [*_ENTRY_ARGUMENTS, "status=7"]


@_PWSH
@pytest.mark.parametrize("kind", ["alias", "function", "repeated"])
def test_powershell_alias_ownership(kind: str, home: Path, tmp_path: Path) -> None:
    """Keep a foreign alias or function and replace only the alias that the adapter defined.

    Args:
        kind: Foreign alias, foreign function, or repeated sourcing.
        home: Temporary home that receives the entry point.
        tmp_path: Temporary adapter and warning files.
    """
    adapter, warnings = tmp_path / "adapter.ps1", tmp_path / "warnings.txt"
    adapter.write_text(completion_install.emit("powershell"), encoding="utf-8-sig")
    load = f". {_quote_powershell(str(adapter))} 3>{_quote_powershell(str(warnings))}"
    foreign = {"alias": "Set-Alias isaacsim-cli Get-Date", "function": "function isaacsim-cli { 'mine' }"}.get(kind, "")
    show = "(Get-Command isaacsim-cli -CommandType Alias, Function).Definition"
    output = _run_powershell(f"{foreign}\n{load}\n{load if kind == 'repeated' else ''}\n{show}", tmp_path).stdout
    if kind == "repeated":
        assert Path(output.strip()) == _installed(home) / _ENTRY_FILES[0]
        assert not warnings.exists() or not warnings.read_text()
    else:
        assert output.strip() == {"alias": "Get-Date", "function": "'mine'"}[kind]
        assert f"an isaacsim-cli {kind} already exists" in warnings.read_text()


def test_library_ids_without_site_packages() -> None:
    loader = Path(__file__).resolve().parents[1] / "_run.py"
    code = (
        "import runpy; "
        f"runpy.run_path({str(loader)!r})['load_package'](); "
        "from isaacsim_cli.core.selection import library_id; "
        "assert library_id('ISAACSIM...Client--USD') == 'isaacsim_client_usd'"
    )
    subprocess.run([sys.executable, "-I", "-S", "-B", "-c", code], check=True)


def test_parser_completion(catalogs: tuple[Path, Path]) -> None:
    parser = create_parser("test")

    def query(words: list[str], prefix: str = "") -> list[str]:
        return completion.complete_ids(parser, [f"--prefix={prefix}", "--", *words])

    assert "run" in query([], "r")
    assert "requirements" not in query([])
    assert "--source-root" in query(["run"], "--sou")
    assert query(["run", "--config"], "D") == ["Debug"]
    assert query(["run"], "--config=R") == ["--config=Release"]
    assert query(["create", "name", "--template"], "p") == ["python"]
    assert query(["completion"], "b") == ["bash"]
    assert "--source-root" in query(["run", "demo.python"], "--sou")
    assert "--no-build" not in query(["run", "demo.python"], "--no")
    assert query(["run", "demo.python", "--"], "--") == []
    assert query(["run", "nsys", "--scope"], "f") == ["full"]
    assert query(["run", "nsys"], "--scope=f") == ["--scope=full"]
    assert query(["run", "nsys"], "demo.") == ["demo.app", "demo.python"]
    assert query(["run", "nsys", "demo.python", "--"], "demo") == []


def test_missing_saved_catalog_keeps_local_ids(catalogs: tuple[Path, Path]) -> None:
    source, workspace = catalogs
    path = workspace / "source/examples/example/isaacsim.toml"
    path.parent.mkdir(parents=True)
    path.write_text('id="local.python"')
    (workspace / "release.json").unlink()
    assert completion.complete_ids(
        create_parser("test"), ["--prefix=", "--", "run", "--workspace", str(workspace)]
    ) == ["local.python"]


_DISPATCH_AS_WINDOWS = [
    "-c",
    "import sys; sys.path.append(sys.argv.pop(1)); import completion_dispatch; "
    "completion_dispatch.WINDOWS = True; raise SystemExit(completion_dispatch.main())",
    str(Path(__file__).resolve().parents[1]),
]


def test_dispatch_worktree_ownership(tmp_path: Path, worktrees: tuple[Path, Path]) -> None:
    """Route completion and commands by launcher or current directory without bootstrapping.

    Args:
        tmp_path: Temporary root.
        worktrees: Two checkout fixtures.
    """
    dispatcher = Path(__file__).resolve().parents[1] / "completion_dispatch.py"
    roots = list(worktrees)
    nested = roots[1] / "nested"

    def dispatch(
        mode: str, launcher: str, *args: str, interpreter: str = sys.executable
    ) -> subprocess.CompletedProcess:
        return subprocess.run(
            [
                sys.executable,
                "-I",
                "-S",
                "-B",
                str(dispatcher),
                mode,
                interpreter,
                launcher,
                *args,
            ],
            cwd=nested,
            capture_output=True,
            text=True,
            check=True,
        )

    assert dispatch("complete", "", "--prefix=only_", "--", "run").stdout.splitlines() == ["only_b"]
    quoted = f'"{(roots[0] / "isaacsim-cli.sh").as_posix()}" run only_'
    assert dispatch("complete", "", "--prefix=only_", f"--line={quoted}").stdout.splitlines() == ["only_a"]
    assert dispatch(
        "complete", str(roots[0] / "isaacsim-cli.sh"), "--prefix=only_", "--", "run"
    ).stdout.splitlines() == ["only_a"]
    assert dispatch(
        "complete",
        str(roots[0] / "isaacsim-cli.sh"),
        "--prefix=only_",
        "--",
        "run",
        "--source-root",
        str(roots[1]),
    ).stdout.splitlines() == ["only_b"]
    assert dispatch("run", "", "--source-root", str(roots[0])).stdout.splitlines() == [
        str(nested),
        "--source-root",
        str(roots[0]),
    ]
    assert dispatch("run", "", "run", "", "two words", "--", "-x").stdout.splitlines() == [
        str(nested),
        "run",
        "",
        "two words",
        "--",
        "-x",
    ]
    missing = dispatch("complete", "", "--prefix=", "--", "run", interpreter=str(tmp_path / "missing"))
    assert missing.stdout == missing.stderr == ""


def test_dispatch_windows_runs_pixi_driver_with_captured_interpreter(
    tmp_path: Path, worktrees: tuple[Path, Path]
) -> None:
    """Run the repository driver as a child of the dispatcher with literal arguments, streams and exit status.

    On a POSIX host this exercises driver selection, forwarding, environment defaults and exit status with a real
    child interpreter; only a Windows host also exercises Windows command-line quoting.

    Args:
        tmp_path: Temporary root.
        worktrees: Two checkout fixtures.
    """
    checkout = tmp_path / "spaced checkout"
    shutil.copytree(worktrees[0], checkout)
    (checkout / "tools/pixi_run.py").write_text(
        "import json, os, sys\n"
        "keys = ['PYTHONDONTWRITEBYTECODE', 'PYTHONNOUSERSITE', 'PYTHONUNBUFFERED']\n"
        "json.dump([sys.argv[1:], os.getcwd(), sys.stdin.read(), [os.environ.get(key) for key in keys]], sys.stdout)\n"
        "print('stderr', file=sys.stderr)\n"
        "sys.exit(23)\n"
    )
    arguments = [
        "",
        "two words",
        'say "hi"',
        "it's",
        "50% !x! $HOME",
        "a&b|c<d>e^f(g)",
        "line\nbreak",
        "back\\",
        "--",
        "-h",
        "--source-root",
        "run",
    ]
    environment = {key: value for key, value in os.environ.items() if key != "PYTHONNOUSERSITE"}
    environment["PYTHONUNBUFFERED"] = "0"
    result = subprocess.run(
        [sys.executable, "-I", "-S", "-B", *_DISPATCH_AS_WINDOWS, "run", sys.executable, "", *arguments],
        cwd=checkout / "nested",
        env=environment,
        input="input\n",
        capture_output=True,
        text=True,
    )
    assert result.returncode == 23
    assert result.stderr.strip() == "stderr"
    forwarded, cwd, stdin, defaults = json.loads(result.stdout)
    assert forwarded == ["cli", "--", *arguments]
    assert Path(cwd).samefile(checkout / "nested")
    assert stdin == "input\n"
    assert defaults == ["1", "1", "0"]


@pytest.mark.skipif(os.name == "nt", reason="Native Bash and Zsh run on POSIX hosts")
@pytest.mark.parametrize("shell", ["bash", "zsh"])
def test_missing_interpreter_is_quiet_on_tab_and_actionable_on_command(shell: str, tmp_path: Path) -> None:
    """Keep Tab silent and make the command name the repair step when the captured interpreter is gone.

    Args:
        shell: Shell under test.
        tmp_path: Temporary home and missing interpreter location.
    """
    if not shutil.which(shell):
        pytest.skip(f"{shell} unavailable")
    dispatcher = Path(completion_install.__file__).with_name("completion_dispatch.py")
    script = completion_install.render(shell, tmp_path / "gone/python", dispatcher)
    script += "\nisaacsim-cli run; echo status=$?\n"
    if shell == "bash":
        script += "COMP_WORDS=(isaacsim-cli run); COMP_CWORD=2; COMP_LINE='isaacsim-cli run '; COMP_POINT=17\n"
        script += "_isaacsim_cli_complete; echo replies=${#COMPREPLY[@]}\n"
    result = subprocess.run(
        [shell, "-c", script],
        env={"HOME": str(tmp_path), "PATH": "/usr/bin:/bin"},
        capture_output=True,
        text=True,
        check=True,
    )
    assert "status=1" in result.stdout
    assert f"{tmp_path / 'gone/python'} is missing; run './isaacsim-cli.sh completion install'" in result.stderr
    assert result.stderr.count("\n") == 1
    assert shell == "zsh" or "replies=0" in result.stdout


def test_dispatch_installed_package_in_user_site(tmp_path: Path) -> None:
    """Find a `pip install --user` package, which isolated mode would hide, with the captured interpreter.

    Args:
        tmp_path: Temporary root that becomes the user's home.
    """
    environment = {k: v for k, v in os.environ.items() if k not in ("PYTHONNOUSERSITE", "PYTHONUSERBASE")}
    environment |= {"HOME": str(tmp_path), "USERPROFILE": str(tmp_path), "APPDATA": str(tmp_path / "AppData")}
    site_packages = subprocess.check_output(
        [sys.executable, "-c", "import site; print(site.getusersitepackages())"], env=environment, text=True
    ).strip()
    command = [sys.executable, "-I", "-S", "-B", completion.__file__.replace("completion.py", "completion_dispatch.py")]
    command += ["run", sys.executable, "", "--help"]
    absent = subprocess.run(command, cwd=tmp_path, env=environment, capture_output=True, text=True)
    assert absent.returncode == 1 and "has no isaacsim_cli package" in absent.stderr
    package = Path(site_packages) / "isaacsim_cli"
    shutil.copytree(Path(completion.__file__).parent, package, ignore=shutil.ignore_patterns("__pycache__", "tests"))
    (package / "VERSION").write_text("1.0.0")
    result = subprocess.run(command, cwd=tmp_path, env=environment, capture_output=True, text=True)
    assert result.returncode == 0 and "doctor" in result.stdout, result.stderr


@pytest.mark.parametrize("windows", [False, True])
def test_dispatch_installed_package_outside_checkout(tmp_path: Path, windows: bool) -> None:
    """Use only the captured interpreter's installed package outside a checkout, not PATH.

    Args:
        tmp_path: Temporary root.
        windows: Run the Windows child-process path instead of replacing the dispatcher process.
    """
    import venv

    environment = tmp_path / "environment"
    venv.create(environment, system_site_packages=False, with_pip=False)
    python = environment / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
    site = subprocess.check_output(
        [str(python), "-c", "import sysconfig; print(sysconfig.get_path('purelib'))"], text=True
    ).strip()
    package = Path(site) / "isaacsim_cli"
    dispatcher = Path(completion.__file__).with_name("completion_dispatch.py")
    base = [str(python), "-I", "-S", "-B", *(_DISPATCH_AS_WINDOWS if windows else [str(dispatcher)])]
    absent = subprocess.run([*base, "run", str(python), "", "--help"], cwd=tmp_path, capture_output=True, text=True)
    assert absent.returncode == 1 and "has no isaacsim_cli package" in absent.stderr
    assert "Traceback" not in absent.stderr and "No module named" not in absent.stderr
    quiet = subprocess.run(
        [*base, "complete", str(python), "", "--prefix=do", "--"], cwd=tmp_path, capture_output=True, text=True
    )
    assert quiet.returncode == 0 and quiet.stdout == quiet.stderr == ""
    shutil.copytree(Path(completion.__file__).parent, package, ignore=shutil.ignore_patterns("__pycache__", "tests"))
    (package / "VERSION").write_text("1.0.0")
    result = subprocess.run(
        [*base, "complete", str(python), "", "--prefix=do", "--"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "doctor" in result.stdout.splitlines()
    result = subprocess.run(
        [*base, "run", str(python), "", "--help"], cwd=tmp_path, capture_output=True, text=True, check=True
    )
    assert "doctor" in result.stdout
    result = subprocess.run(
        [*base, "run", str(python), str(tmp_path / "missing/isaacsim-cli.sh"), "--help"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 1 and "no compatible checkout" in result.stderr
