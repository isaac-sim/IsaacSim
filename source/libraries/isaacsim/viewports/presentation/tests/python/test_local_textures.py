# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Exercise OS descriptor transfer, malformed input, and broker shutdown."""

import array
import json
import os
import re
import socket
import sys
import threading
import time
from collections.abc import Iterator
from pathlib import Path
from tempfile import TemporaryDirectory

import pytest
from isaacsim.viewports.presentation import LocalTextureServer

pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="Linux SCM_RIGHTS presentation")


@pytest.fixture(autouse=True)
def private_runtime(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    """Use short, private socket storage independently of the runner's account setup."""
    with TemporaryDirectory(prefix="gpu-") as runtime:
        monkeypatch.setenv("XDG_RUNTIME_DIR", runtime)
        yield


def test_descriptor_is_duplicated_and_private_directory_is_removed(tmp_path: Path) -> None:
    """The consumer owns an independent descriptor after the producer closes.

    Args:
        tmp_path: Temporary directory for the source allocation stand-in.
    """
    path = tmp_path / "image"
    path.write_bytes(b"immutable image")
    descriptor = os.open(path, os.O_RDONLY)
    server = LocalTextureServer(lambda request: ({"frame": request["frame"]}, [descriptor], None))
    directory = Path(server.path).parent
    assert directory.stat().st_mode & 0o777 == 0o700
    received = array.array("i")
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as client:
            client.settimeout(2)
            client.connect(server.path)
            client.send(b'{"frame": 42}')
            data, ancillary, flags, _ = client.recvmsg(8192, socket.CMSG_SPACE(received.itemsize))
        assert not flags
        assert json.loads(data) == {"frame": 42}
        received.frombytes(ancillary[0][2])
        os.close(descriptor)
        descriptor = -1
        assert os.read(received[0], 100) == b"immutable image"
    finally:
        if descriptor >= 0:
            os.close(descriptor)
        for fd in received:
            os.close(fd)
        server.close()
    assert not directory.exists()


def test_malformed_request_does_not_kill_server() -> None:
    """A broken peer must not prevent the next authorized texture request."""
    server = LocalTextureServer(lambda request: ({"ok": True}, [], None))
    try:
        for request, success in ((b"{", False), (b"{}", True)):
            with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as client:
                client.settimeout(2)
                client.connect(server.path)
                client.send(request)
                reply = json.loads(client.recv(8192))
                assert ("ok" in reply) is success
    finally:
        server.close()


def test_failed_accept_does_not_stop_server() -> None:
    """Descriptor exhaustion fails one accept; the server serves the client once descriptors are available."""
    import resource  # POSIX only; this module is skipped on other platforms.

    server = LocalTextureServer(lambda request: ({"ok": True}, [], None))
    limits = resource.getrlimit(resource.RLIMIT_NOFILE)
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as client:
            client.settimeout(2)
            # Descriptors are allocated lowest first, so a limit at the lowest free one fails the server's accept.
            free = os.open(os.devnull, os.O_RDONLY)
            os.close(free)
            resource.setrlimit(resource.RLIMIT_NOFILE, (free, limits[1]))
            try:
                client.connect(server.path)
                time.sleep(0.5)
            finally:
                resource.setrlimit(resource.RLIMIT_NOFILE, limits)
            client.send(b"{}")
            assert json.loads(client.recv(8192)) == {"ok": True}
    finally:
        resource.setrlimit(resource.RLIMIT_NOFILE, limits)
        server.close()


@pytest.mark.parametrize("kind", ["shared", "symlink"])
def test_rejects_untrusted_socket_directory(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, kind: str) -> None:
    """Reject preexisting socket roots that permit another user to replace endpoints."""
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    root = tmp_path / ".isaacsim-gpu"
    if kind == "shared":
        root.mkdir(mode=0o700)
        root.chmod(0o777)
    else:
        target = tmp_path / "target"
        target.mkdir(mode=0o700)
        root.symlink_to(target, target_is_directory=True)
    with pytest.raises(RuntimeError, match="private, owned socket directory"):
        LocalTextureServer(lambda request: ({}, [], None))


def test_home_fallback_uses_private_per_user_root(monkeypatch: pytest.MonkeyPatch) -> None:
    """Headless users without an XDG runtime directory retain local texture support."""
    monkeypatch.delenv("XDG_RUNTIME_DIR", raising=False)
    # Unix socket addresses are limited to 108 bytes; pytest's nested paths can exceed that.
    with TemporaryDirectory(prefix="gpu-") as home:
        monkeypatch.setenv("HOME", home)
        server = LocalTextureServer(lambda request: ({}, [], None))
        path = Path(server.path)
        try:
            assert path.parent.parent == Path(home) / ".isaacsim-gpu"
            assert path.parent.stat().st_mode & 0o777 == 0o700
            assert path.parent.parent.stat().st_mode & 0o777 == 0o700
        finally:
            server.close()
        assert not path.parent.exists()


def _ask(path: str, request: bytes) -> bytes:
    """Send one request and return the reply, or b"" when the server closes without one.

    Args:
        path: Socket path of the server.
        request: Raw request packet.

    Returns:
        The reply packet.
    """
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as client:
        client.settimeout(2)
        client.connect(path)
        client.send(request)
        return client.recv(16384)


@pytest.mark.parametrize(
    "result, error",
    [
        (({"a": "x" * 9000}, [], None), "limited to 8192 bytes of metadata and 4 descriptors, got 90"),
        (({}, [0, 1, 2, 3, 4], None), "got 2 bytes and 5 descriptors"),
        (({}, []), "tuple, got 2 items"),
        ([{}, [], None], "tuple, got list"),
    ],
)
def test_invalid_reader_results_are_reported_to_the_client(result: object, error: str) -> None:
    """Send an error reply for a result outside the transfer limits or of the wrong shape.

    Args:
        result: Reader result to reject.
        error: Expected part of the error reply.
    """
    server = LocalTextureServer(lambda request: result if "probe" in request else ({}, [], None))
    try:
        assert error in json.loads(_ask(server.path, b'{"probe": 1}'))["error"]
        assert json.loads(_ask(server.path, b"{}")) == {}
    finally:
        server.close()


def test_malformed_requests_are_rejected_without_stopping_the_server() -> None:
    """Reject oversized and non-object requests and reader errors, then serve the next request."""
    calls: list[dict] = []

    def read(request: dict) -> tuple:
        calls.append(request)
        if request.get("fail"):
            raise KeyError("unknown session")
        return ({"ok": True}, [], None)

    server = LocalTextureServer(read)
    try:
        assert _ask(server.path, b"{" + b" " * 5000 + b"}") == b""
        assert "JSON objects, got array" in json.loads(_ask(server.path, b"[1]"))["error"]
        assert "unknown session" in json.loads(_ask(server.path, b'{"fail": true}'))["error"]
        assert json.loads(_ask(server.path, b"{}")) == {"ok": True}
        assert calls == [{"fail": True}, {}]
    finally:
        server.close()


def test_concurrent_clients_receive_their_own_replies() -> None:
    """Answer every client of one server, and of a second server, with the reply to its own request."""
    servers = [LocalTextureServer(lambda request, name=name: ({"server": name, **request}, [], None)) for name in "ab"]
    replies: dict[tuple[int, int], dict] = {}
    errors: list[BaseException] = []

    def client(index: int, number: int) -> None:
        try:
            reply = _ask(servers[index].path, json.dumps({"client": number}).encode())
            replies[index, number] = json.loads(reply)
        except BaseException as error:  # noqa: BLE001 - reported by the assertion below
            errors.append(error)

    threads = [threading.Thread(target=client, args=(index, number)) for index in (0, 1) for number in range(8)]
    try:
        assert servers[0].path != servers[1].path
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(10)
        assert not errors
        assert replies == {
            (index, number): {"server": "ab"[index], "client": number} for index in (0, 1) for number in range(8)
        }
    finally:
        for server in servers:
            server.close()


@pytest.mark.parametrize("read", [None, "reader", 5])
def test_reader_must_be_callable(read: object) -> None:
    """Reject a reader that is not callable before creating any socket.

    Args:
        read: Value that is not callable.
    """
    with pytest.raises(TypeError):
        LocalTextureServer(read)


@pytest.mark.parametrize("mode", [0o770, 0o707])
def test_rejects_a_writable_runtime_directory(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mode: int) -> None:
    """Reject a base directory that the group or other users can write.

    Args:
        tmp_path: Directory to use as the runtime directory.
        monkeypatch: Fixture for isolated environment overrides.
        mode: Permissions that allow another user to write.
    """
    tmp_path.chmod(mode)
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    with pytest.raises(RuntimeError, match=f"cannot write, got {re.escape(str(tmp_path))}"):
        LocalTextureServer(lambda request: ({}, [], None))
    assert not (tmp_path / ".isaacsim-gpu").exists()


def test_rejects_a_relative_runtime_directory(monkeypatch: pytest.MonkeyPatch) -> None:
    """Reject a runtime directory that is not an absolute path.

    Args:
        monkeypatch: Fixture for isolated environment overrides.
    """
    monkeypatch.setenv("XDG_RUNTIME_DIR", "relative/runtime")
    with pytest.raises(RuntimeError, match="got relative/runtime"):
        LocalTextureServer(lambda request: ({}, [], None))


def test_rejects_a_socket_path_beyond_the_platform_limit(monkeypatch: pytest.MonkeyPatch) -> None:
    """Reject a runtime directory too deep for a Unix socket address and remove the private directory.

    Args:
        monkeypatch: Fixture for isolated environment overrides.
    """
    with TemporaryDirectory(prefix="gpu-") as runtime:
        deep = Path(runtime, "d" * 90)
        deep.mkdir(mode=0o700)
        monkeypatch.setenv("XDG_RUNTIME_DIR", str(deep))
        with pytest.raises(ValueError, match="platform limit of 107 bytes"):
            LocalTextureServer(lambda request: ({}, [], None))
        assert list((deep / ".isaacsim-gpu").iterdir()) == []
