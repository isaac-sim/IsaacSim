# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The launch contract with the Electron shell: shared options, loopback-only binding and the launch token."""

from __future__ import annotations

import argparse
import errno
import socket
import sys
from pathlib import Path

import pytest
from isaacsim.application.host import LAUNCH_TOKEN_VARIABLE, AppHost, add_host_arguments
from isaacsim.application.host.impl.host_launch import is_loopback_address
from isaacsim.application.host.impl.session import Capabilities, SessionRegistry
from isaacsim.application.host.impl.transport import HttpServer, Router


def _parse(argv: list[str], *, default_port: int = 0) -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    add_host_arguments(parser, default_port=default_port)
    return parser.parse_args(argv)


def test_host_arguments_accept_the_shell_launch_vector() -> None:
    """The flags the Electron shell passes parse, and the defaults open a window on the default port."""
    defaults = _parse([], default_port=8214)
    assert (defaults.serve, defaults.host, defaults.port, defaults.ui_backend, defaults.seconds) == (
        False,
        "127.0.0.1",
        8214,
        "native",
        0.0,
    )
    launched = _parse(["--serve", "--port", "9000", "--ui-backend", "web", "--host", "localhost", "--seconds", "2.5"])
    assert (launched.serve, launched.host, launched.port, launched.ui_backend, launched.seconds) == (
        True,
        "localhost",
        9000,
        "web",
        2.5,
    )


@pytest.mark.parametrize(
    "argv",
    [
        ["--host", "0.0.0.0"],
        ["--host", "::1"],
        ["--host", "example.com"],
        ["--port", "-1"],
        ["--port", "65536"],
        ["--port", "http"],
        ["--seconds", "-1"],
        ["--seconds", "nan"],
        ["--seconds", "inf"],
        ["--seconds", "soon"],
        ["--ui-backend", "tui"],
    ],
)
def test_host_arguments_reject_invalid_values(argv: list[str]) -> None:
    """Invalid shared options exit through the parser.

    Args:
        argv: Invalid arguments.
    """
    with pytest.raises(SystemExit):
        _parse(argv)


@pytest.mark.parametrize(
    ("host", "loopback"),
    [
        ("127.0.0.1", True),
        ("127.1.2.3", True),
        ("LocalHost", True),
        ("::1", False),
        ("0.0.0.0", False),
        ("10.0.0.1", False),
        ("example.com", False),
    ],
)
def test_only_ipv4_loopback_addresses_are_bindable(host: str, loopback: bool) -> None:
    """Verify the bindable address check.

    Args:
        host: Address or name.
        loopback: Whether the server may bind it.
    """
    assert is_loopback_address(host) is loopback


@pytest.mark.parametrize("host", ["0.0.0.0", "10.0.0.1", "::1"])
def test_the_server_refuses_a_non_loopback_interface(host: str) -> None:
    """The server itself, not only an application parser, refuses to serve unauthenticated sessions remotely.

    Args:
        host: Interface that must be refused.
    """
    with pytest.raises(ValueError, match="loopback"):
        HttpServer(Router(), SessionRegistry(Capabilities), host=host)


def test_a_busy_port_reports_address_in_use() -> None:
    """Binding an occupied port raises ``EADDRINUSE`` with the port in the message."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as busy:
        busy.bind(("127.0.0.1", 0))
        busy.listen()
        port = busy.getsockname()[1]
        with pytest.raises(OSError, match=f"Port {port} on 127.0.0.1 is already in use") as raised:
            HttpServer(Router(), SessionRegistry(Capabilities), port=port)
    assert raised.value.errno == errno.EADDRINUSE


def _unopened(scene: str, wake: object) -> None:
    raise AssertionError("constructing a host must not open a world")


def test_the_host_takes_the_launch_token_from_the_shell(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """A host started by an Electron window accepts that window's token; an explicit token still wins.

    Args:
        monkeypatch: Environment patcher.
        tmp_path: Temporary directory for this test.
    """
    scene = str(tmp_path / "scene.usda")
    monkeypatch.setenv(LAUNCH_TOKEN_VARIABLE, "s" * 32)
    assert AppHost(open_world=_unopened, scene=scene).token == "s" * 32
    assert AppHost(open_world=_unopened, scene=scene, token="t" * 32).token == "t" * 32
    monkeypatch.delenv(LAUNCH_TOKEN_VARIABLE)
    generated = AppHost(open_world=_unopened, scene=scene).token
    assert generated and generated != "s" * 32


@pytest.mark.skipif(sys.platform != "win32", reason="Windows lets a specific address share a wildcard-held port")
def test_a_port_held_on_the_wildcard_address_is_busy_on_windows() -> None:
    """A loopback server refuses a port another socket holds for every interface instead of sharing it."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as busy:
        busy.bind(("0.0.0.0", 0))
        busy.listen()
        port = busy.getsockname()[1]
        with pytest.raises(OSError) as raised:
            HttpServer(Router(), SessionRegistry(Capabilities), port=port)
    assert raised.value.errno == errno.EADDRINUSE


def test_the_host_rejects_a_non_loopback_interface_before_creating_resources(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The host refuses a remote interface when constructed, before it builds a native frame encoder.

    Args:
        tmp_path: Temporary directory for this test.
        monkeypatch: Makes encoder creation fail the test.
    """
    from isaacsim.application.host.impl import service

    def unexpected(*args: object) -> None:
        raise AssertionError("the encoder was created before the interface was validated")

    monkeypatch.setattr(service, "FrameEncoder", unexpected)
    with pytest.raises(ValueError, match="loopback"):
        AppHost(
            open_world=_unopened,
            scene=str(tmp_path / "scene.usda"),
            host="0.0.0.0",
            viewport_factory=lambda index: None,
        )


def test_a_stopped_server_port_can_be_served_again_at_once() -> None:
    """A restart on the same fixed port succeeds while the previous server's closed connection is in TIME_WAIT."""
    first = HttpServer(Router(), SessionRegistry(Capabilities)).start()
    port = first.port
    with socket.create_connection(("127.0.0.1", port), timeout=5) as client:
        client.sendall(b"GET /missing HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n")
        # Read to EOF: the server closes first, so the TIME_WAIT entry is on the server's port.
        while client.recv(4096):
            pass
    first.stop()
    second = HttpServer(Router(), SessionRegistry(Capabilities), port=port).start()
    try:
        assert second.port == port
    finally:
        second.stop()


def test_a_reserved_windows_port_reports_address_in_use(monkeypatch: pytest.MonkeyPatch) -> None:
    """Windows' WSAEACCES, which Python reports as EACCES, becomes EADDRINUSE; a POSIX EACCES stays as is.

    Args:
        monkeypatch: Makes binding fail like Windows or POSIX.
    """
    from isaacsim.application.host.impl import transport

    class WindowsError(OSError):
        winerror = 10013

    def refuse(error: OSError) -> None:
        def bind(*args: object, **kwargs: object) -> None:
            raise error

        monkeypatch.setattr(transport, "_RequestServer", bind)

    refuse(WindowsError(errno.EACCES, "An attempt was made to access a socket in a way forbidden"))
    with pytest.raises(OSError, match="Port 8214 on 127.0.0.1 is in use or reserved") as raised:
        HttpServer(Router(), SessionRegistry(Capabilities), port=8214)
    assert raised.value.errno == errno.EADDRINUSE
    refuse(OSError(errno.EACCES, "Permission denied"))
    with pytest.raises(OSError) as raised:
        HttpServer(Router(), SessionRegistry(Capabilities), port=80)
    assert raised.value.errno == errno.EACCES
