# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Render, install, and remove the shell completion adapters and the startup-file blocks that source them."""

from __future__ import annotations

import contextlib
import hashlib
import os
import re
import shlex
import shutil
import site
import sys
import sysconfig
import tempfile
from importlib.resources import files
from pathlib import Path

from isaacsim_cli.core.models import BackendError

_ADAPTERS = {
    "bash": "isaacsim-cli.bash",
    "zsh": "isaacsim-cli.zsh",
    "fish": "isaacsim-cli.fish",
    "powershell": "isaacsim-cli.ps1",
}
_DISPATCHER = "completion_dispatch.py"
_REGISTRY = "profiles.txt"
_MANIFEST = "entrypoint.sha256"
_SHA256 = re.compile(r"[0-9a-f]{64}")
WINDOWS = os.name == "nt"
# The console script that the installed wheel provides for completion_dispatch.entrypoint.
_WHEEL_PROGRAM = "isaacsim-cli-completion.exe"
# Console launchers in a Python environment's Scripts folder that run the sibling NAME-script.py.
_LAUNCHERS = ("2to3.exe", "pydoc.exe")
_PROGRAMS = ("isaacsim-cli", "isaacsim-cli.exe", "isaacsim-cli-script.py")
_HEADER = "# isaacsim-cli completion sha256="
_PROFILE_NAMES = {
    ".bashrc": "bash",
    ".bash_profile": "bash",
    ".bash_login": "bash",
    ".zshrc": "zsh",
    ".zprofile": "zsh",
    "config.fish": "fish",
}
_PROFILE_SUFFIXES = {
    ".bash": "bash",
    ".zsh": "zsh",
    ".fish": "fish",
    ".ps1": "powershell",
}
_BLOCK = re.compile(
    r"^# >>> isaacsim-cli completion sha256=([0-9a-f]{64})( separator)? >>>\r?\n(.*?)\r?\n# <<< isaacsim-cli completion <<<(?:\r?\n|\Z)",
    re.MULTILINE | re.DOTALL,
)
_MARKER = ">>> isaacsim-cli completion"


def _digest(data: str | bytes) -> str:
    return hashlib.sha256(data.encode("utf-8") if isinstance(data, str) else data).hexdigest()


def _literal(shell: str, value: str) -> str:
    """Quote a path as one literal word of the target shell."""
    if shell == "powershell":
        return "'" + value.replace("'", "''") + "'"
    if shell == "fish":
        return "'" + value.replace("\\", "\\\\").replace("'", "\\'") + "'"
    return shlex.quote(value)


def render(shell: str, python: Path, dispatcher: Path, entrypoint: Path | None = None) -> str:
    """Fill the adapter template with the absolute interpreter, dispatcher and entry point paths.

    Args:
        shell: Target shell.
        python: Interpreter that completion runs directly.
        dispatcher: Stdlib dispatcher script.
        entrypoint: Native program that PowerShell aliases as the bare command, or None for other shells.

    Returns:
        The adapter script.
    """
    values = {
        "PYTHON": _literal(shell, str(python)),
        "DISPATCHER": _literal(shell, str(dispatcher)),
    }
    if entrypoint is not None:
        values["ENTRYPOINT"] = _literal(shell, str(entrypoint))
    template = files("isaacsim_cli").joinpath("completions", shell).read_text(encoding="utf-8")
    return re.sub(r"@(PYTHON|DISPATCHER|ENTRYPOINT)@", lambda match: values[match[1]], template)


def _bypass(arguments: tuple[str, ...]) -> str:
    """Name the PowerShell command that runs this CLI without the copied program, which Windows locks while it runs."""
    words = (sys.executable, str(Path(__file__).with_name("_run.py").absolute()), "completion", *arguments)
    return "If it is the running isaacsim-cli command, run this instead: & " + " ".join(
        _literal("powershell", word) for word in words
    )


def _root() -> Path:
    base = os.environ.get("LOCALAPPDATA" if WINDOWS else "XDG_DATA_HOME")
    return Path(base or Path.home() / ".local/share") / "isaacsim-cli/completion"


def _runs(program: Path, python: Path) -> bool:
    """Report whether a pip-generated program names this interpreter in its embedded shebang."""
    return str(python).casefold() in program.read_bytes().decode("utf-8", "replace").casefold()


def _entrypoint(python: Path) -> tuple[Path, dict[Path, bytes]]:
    """Find or build the native program that PowerShell aliases as the bare command.

    A PowerShell function removes an unquoted ``--`` before it runs; a native program receives every argument.

    Args:
        python: Interpreter that runs the installed dispatcher.

    Returns:
        The program path, and the files to write for it. An installed wheel already provides its program.

    Raises:
        BackendError: On Windows, the interpreter has neither the wheel program nor a console launcher to copy.
    """
    root = _root()
    dispatcher, program = root / _DISPATCHER, root / "isaacsim-cli"
    if not WINDOWS:
        command = " ".join(map(shlex.quote, (str(python), "-I", "-S", "-B", str(dispatcher), "run", str(python), "")))
        return program, {program: f'#!/bin/sh\nexec {command} "$@"\n'.encode()}
    scripts = Path(sysconfig.get_path("scripts"))
    folders = [scripts]
    if site.ENABLE_USER_SITE:  # pip install --user puts the console scripts in the user scheme
        folders.append(Path(sysconfig.get_path("scripts", sysconfig.get_preferred_scheme("user"))))
    # pip embeds its interpreter in the program, and the user Scripts folder is shared by interpreters of one version
    if installed := next((p for f in folders if (p := f / _WHEEL_PROGRAM).is_file() and _runs(p, python)), None):
        return installed, {}
    launcher = next((p for n in _LAUNCHERS if (p := scripts / n).is_file()), None)
    if launcher is None:
        raise BackendError(
            f"{scripts} has neither {_WHEEL_PROGRAM} (installed with the isaacsim-cli wheel for this interpreter) nor "
            f"{' or '.join(_LAUNCHERS)} to copy as the PowerShell command; install the wheel in {python}"
        )
    script = (
        f'#!"{python}" -I -S -B\nimport runpy, sys\nsys.argv[1:1] = ["run", {str(python)!r}, ""]\n'
        f'runpy.run_path({str(dispatcher)!r}, run_name="__main__")\n'
    )
    program = program.with_suffix(".exe")
    return program, {program: launcher.read_bytes(), root / "isaacsim-cli-script.py": script.encode()}


def _config_home() -> Path:
    return Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")


def _powershell_home() -> Path:
    """Find the folder of the PowerShell profile, following a redirected Documents folder on Windows."""
    import ctypes

    windll = getattr(ctypes, "windll", None)
    if windll is None:
        return _config_home() / "powershell"
    buffer = ctypes.create_unicode_buffer(260)
    failed = windll.shell32.SHGetFolderPathW(None, 5, None, 0, buffer)  # 5 is CSIDL_PERSONAL, the Documents folder
    return (Path.home() / "Documents" if failed else Path(buffer.value)) / "PowerShell"


def _standard_profile(shell: str) -> Path:
    powershell = _powershell_home()
    return {
        "bash": Path.home() / ".bashrc",
        "zsh": Path(os.environ.get("ZDOTDIR") or Path.home()) / ".zshrc",
        "fish": _config_home() / "fish/config.fish",
        "powershell": powershell / "Microsoft.PowerShell_profile.ps1",
    }[shell]


def _profile_shell(profile: Path) -> str:
    """Name the shell that reads this profile.

    Args:
        profile: Startup file whose name identifies the shell.

    Returns:
        The shell name.

    Raises:
        ValueError: The file name does not say which shell reads it.
    """
    name = profile.name.lower()
    shell = _PROFILE_NAMES.get(name) or _PROFILE_SUFFIXES.get(Path(name).suffix)
    if shell is None:
        raise ValueError(
            f"Cannot tell which shell reads {profile}; name it .bashrc, .zshrc, config.fish or *.ps1, "
            "or use --shell SHELL"
        )
    return shell


def _source_line(shell: str, adapter: Path) -> str:
    path = _literal(shell, str(adapter))
    if shell == "fish":
        return f"test -r {path}; and source {path}"
    if shell == "powershell":
        return f"if (Test-Path -LiteralPath {path}) {{ . {path} }}"
    return f"[ ! -r {path} ] || . {path}"


def _read(path: Path) -> str:
    """Read a file as UTF-8 text, keeping its newlines and any byte-order mark.

    Args:
        path: File to read; an absent file reads as empty.

    Returns:
        The decoded text.

    Raises:
        BackendError: The path is not a readable UTF-8 file.
    """
    try:
        parent = next((parent for parent in path.parents if parent.exists()), path)
        if not parent.is_dir():
            raise BackendError(f"Cannot read {path}: {parent} is not a directory; fix or move it by hand")
        return path.read_bytes().decode("utf-8")
    except FileNotFoundError:
        return ""
    except (OSError, UnicodeDecodeError) as error:
        raise BackendError(f"Cannot read {path} as UTF-8 text ({error}); fix or move it by hand") from error


def _write(path: Path, data: str | bytes) -> None:
    """Replace a file atomically, keeping the permissions of an existing file and leaving no temporary file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    handle, temporary = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.")
    try:
        with os.fdopen(handle, "wb") as stream:
            stream.write(data.encode("utf-8") if isinstance(data, str) else data)
        if path.exists():
            shutil.copymode(path, temporary)
        os.replace(temporary, path)
    except BaseException:
        Path(temporary).unlink(missing_ok=True)
        raise


def _owned(path: Path) -> bool:
    """Report whether an installed file still carries the unmodified content that this tool wrote."""
    header, _, body = path.read_bytes().decode("utf-8", "replace").partition("\n")
    return header == f"{_HEADER}{_digest(body)}"


def _recorded() -> dict[str, str]:
    """Read the checksums of the entry point files that this tool wrote, by file name.

    Returns:
        Checksum by file name.

    Raises:
        BackendError: The manifest is unreadable, repeats a file, or names anything but an entry point file.
    """
    manifest = _root() / _MANIFEST
    records = {}
    for line in _read(manifest).splitlines():
        digest, _, name = line.partition(" ")
        if name not in _PROGRAMS or name in records or not _SHA256.fullmatch(digest):
            raise BackendError(f"{manifest} is not a manifest of this tool; move it, then run again")
        records[name] = digest
    return records


def _write_owned(text: dict[Path, str], entry: dict[Path, bytes], retry: tuple[str, ...]) -> None:
    """Write owned files, changing nothing when an existing one is foreign or edited.

    Args:
        text: Header-stamped text files by path.
        entry: Entry point files by path; each is recorded by checksum.
        retry: Arguments of the completion command to repeat when the running program is locked.

    Raises:
        BackendError: An existing file is not an unmodified file of this tool, or a running program cannot be replaced.
    """
    recorded = _recorded()
    for path in (*text, *entry):
        if os.path.lexists(path) and not (
            path.is_file() and (_owned(path) if path in text else recorded.get(path.name) == _digest(path.read_bytes()))
        ):
            raise BackendError(f"{path} is not an unmodified isaacsim-cli file; move it, then run again")
    for path, data in entry.items():  # first, so that a locked program fails before anything else changes
        if not path.is_file() or path.read_bytes() != data:  # an identical running program is left alone
            try:
                _write(path, data)
            except OSError as error:
                raise BackendError(f"Cannot replace {path}: {error}. {_bypass(retry)}") from error
            path.chmod(0o755)
    for path, body in text.items():
        _write(path, f"{_HEADER}{_digest(body)}\n{body}")
    records = recorded | {path.name: _digest(data) for path, data in entry.items()}
    if records:
        _write(_root() / _MANIFEST, "".join(f"{digest} {name}\n" for name, digest in records.items()))


def emit(shell: str) -> str:
    """Render the adapter for direct evaluation, using this interpreter and this checkout's dispatcher.

    PowerShell also needs its owned entry point and dispatcher copy in the shared directory; this writes them.

    Args:
        shell: Target shell.

    Returns:
        The adapter script.

    Raises:
        BackendError: The shared directory holds a foreign file or the interpreter has no PowerShell program.
    """
    python = Path(sys.executable).absolute()
    source = Path(__file__).with_name(_DISPATCHER).absolute()
    program, entry = _entrypoint(python) if shell == "powershell" else (None, {})
    if entry:
        _write_owned({_root() / _DISPATCHER: source.read_text(encoding="utf-8")}, entry, (shell,))
    return render(shell, python, source, program)


def _edit_profile(text: str, line: str | None) -> str:
    """Add, replace, or (without a line) remove the owned block.

    Args:
        text: Existing profile contents.
        line: Source command, or None to remove the block.

    Returns:
        The updated profile contents.

    Raises:
        BackendError: The block was edited, damaged, or repeated.
    """
    blocks = list(_BLOCK.finditer(text))
    if len(blocks) != text.count(_MARKER) or len(blocks) > 1:
        raise BackendError("The profile has damaged or repeated isaacsim-cli completion markers; fix them by hand")
    newline = "\r\n" if "\r\n" in text else "\n"
    block = ""
    separator = bool(blocks and blocks[0][2]) or (not blocks and bool(text) and not text.endswith("\n"))
    if line is not None:
        marker = " separator" if separator else ""
        block = f"# {_MARKER} sha256={_digest(line + marker)}{marker} >>>\n{line}\n# <<< isaacsim-cli completion <<<\n"
        block = block.replace("\n", newline)
    if not blocks:
        return text if line is None else text + (newline if text and not text.endswith("\n") else "") + block
    (match,) = blocks
    if _digest(match[3] + (match[2] or "")) != match[1]:
        raise BackendError("The isaacsim-cli completion block in the profile was edited; remove or restore it by hand")
    start = match.start()
    if match[2] and line is None and match.end() == len(text) and text[:start].endswith(newline):
        start -= len(newline)
    return text[:start] + block + text[match.end() :]


def install(shell: str | None, profile: Path | None) -> int:
    """Install the adapters and optionally one startup-file block; change nothing when any target is not ours.

    Args:
        shell: Shell whose standard startup file receives the block, or None.
        profile: Startup file that receives the block, or None.

    Returns:
        Process exit code.

    Raises:
        BackendError: An installed file or profile block was edited or cannot be read.
    """
    root = _root()
    dispatcher = root / _DISPATCHER
    python = Path(sys.executable).absolute()
    retry = ("install", *(("--shell", shell) if shell else ()), *(("--shell-profile", str(profile)) if profile else ()))
    if profile is not None:
        shell = _profile_shell(profile)
    adapters = dict(_ADAPTERS)
    try:
        program, entry = _entrypoint(python)
    except BackendError as error:
        if shell == "powershell":
            raise
        program, entry = None, {}
        del adapters["powershell"]
        print(f"Skipped the PowerShell adapter: {error}", file=sys.stderr)
    owned = {dispatcher: Path(__file__).with_name(_DISPATCHER).read_text(encoding="utf-8")}
    owned.update({root / name: render(kind, python, dispatcher, program) for kind, name in adapters.items()})
    target = registry = None
    if shell is not None:  # read and edit every file before the first write
        target = (profile or _standard_profile(shell)).expanduser().resolve()
        edited = _edit_profile(_read(target), _source_line(shell, root / _ADAPTERS[shell]))
        registry = root / _REGISTRY
        known = _read(registry).splitlines()
    _write_owned(owned, entry, retry)
    print(f"Installed completion files in {root} for {python}")
    if target is None:
        print("Edited no startup file. Add one line to your startup file, or use --shell or --shell-profile:")
        for kind, name in adapters.items():
            print(f"  {kind}: {_source_line(kind, root / name)}")
    else:
        _write(target, edited)
        if str(target) not in known:
            _write(registry, "".join(f"{item}\n" for item in [*known, str(target)]))
        print(f"Updated {target}; open a new shell or source it.")
    print(
        "In a running shell, isaacsim_cli_completion_off disables completion and isaacsim_cli_completion_on enables it."
    )
    return 0


def uninstall() -> int:
    """Remove the installed files and startup-file blocks that are still unmodified.

    Returns:
        0 when everything was removed, 1 when an edited file or block was left in place.

    Raises:
        BackendError: The manifest or registry is invalid, or a running program cannot be removed; nothing else changed.
    """
    root = _root()
    registry = root / _REGISTRY
    recorded, profiles = _recorded(), _read(registry).splitlines()
    kept = {}
    for name, digest in recorded.items():  # first, so that a running program stops the removal before other changes
        path = root / name
        if path.is_file() and _digest(path.read_bytes()) == digest:
            try:
                path.unlink()
            except OSError as error:
                raise BackendError(f"Cannot remove {path}: {error}. {_bypass(('uninstall',))}") from error
        elif os.path.lexists(path):
            print(f"Left {path}: it is not an unmodified isaacsim-cli file", file=sys.stderr)
            kept[name] = digest
    left = []
    skipped = bool(kept)
    for name in profiles:
        profile = Path(name)
        try:
            text = _read(profile)
            if (stripped := _edit_profile(text, None)) != text:
                _write(profile, stripped)
        except (OSError, BackendError) as error:
            print(f"Left {profile}: {error}", file=sys.stderr)
            left.append(name)
    for name in (_DISPATCHER, *_ADAPTERS.values()):
        path = root / name
        if path.is_file() and _owned(path):
            path.unlink()
        elif os.path.lexists(path):
            print(f"Left {path}: it is not an unmodified isaacsim-cli file", file=sys.stderr)
            skipped = True
    if kept:
        _write(root / _MANIFEST, "".join(f"{digest} {name}\n" for name, digest in kept.items()))
    else:
        (root / _MANIFEST).unlink(missing_ok=True)
    if left:
        _write(registry, "".join(f"{item}\n" for item in left))
    else:
        registry.unlink(missing_ok=True)
    with contextlib.suppress(OSError):
        root.rmdir()
    print("Removed the installed completion files. A running shell keeps its hooks until isaacsim_cli_completion_off.")
    return int(bool(left) or skipped)
