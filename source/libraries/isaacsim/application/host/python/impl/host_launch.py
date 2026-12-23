# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""The launch contract between the Electron shell and a host it starts: shared options and the launch token.

The shell starts a host with ``--serve --port N --ui-backend web`` followed by the application's own arguments, and
passes the constructor credential in ``LAUNCH_TOKEN_VARIABLE``. Imports no simulation module.
"""

from __future__ import annotations

import argparse
import ipaddress
import math

__all__ = ["LAUNCH_TOKEN_VARIABLE", "add_host_arguments", "is_loopback_address", "require_loopback_address"]

#: Environment variable carrying the launch token from an Electron window that starts the host.
LAUNCH_TOKEN_VARIABLE = "ISAACSIM_APP_TOKEN"


def is_loopback_address(host: str) -> bool:
    """Check whether ``host`` names an IPv4 loopback interface the server can bind.

    Args:
        host: Address or name.

    Returns:
        Whether it is ``localhost`` or an address in 127.0.0.0/8.
    """
    if host.lower() == "localhost":
        return True
    try:
        address = ipaddress.ip_address(host)
    except ValueError:
        return False
    return address.version == 4 and address.is_loopback


def require_loopback_address(host: str) -> None:
    """Refuse an interface other than IPv4 loopback: observer sessions are unauthenticated.

    Args:
        host: Interface a host was asked to bind.

    Raises:
        ValueError: ``host`` is not an IPv4 loopback address or ``localhost``.
    """
    if not is_loopback_address(host):
        raise ValueError(
            f"Cannot serve on {host!r}: observer sessions are unauthenticated, so the host binds only an IPv4"
            " loopback address or localhost"
        )


def _loopback_address(text: str) -> str:
    if not is_loopback_address(text):
        raise argparse.ArgumentTypeError(
            f"{text!r} is not an IPv4 loopback address or localhost; the host does not serve elsewhere"
        )
    return text


def _port(text: str) -> int:
    try:
        port = int(text)
    except ValueError:
        port = -1
    if not 0 <= port <= 65535:
        raise argparse.ArgumentTypeError(f"{text!r} is not a port number from 0 to 65535")
    return port


def _seconds(text: str) -> float:
    try:
        seconds = float(text)
    except ValueError:
        seconds = math.nan
    if not math.isfinite(seconds) or seconds < 0:
        raise argparse.ArgumentTypeError(f"{text!r} is not a finite, nonnegative number of seconds")
    return seconds


def add_host_arguments(parser: argparse.ArgumentParser, *, default_port: int = 0) -> None:
    """Add the options every host started by the Electron shell must accept.

    Adds ``--serve``, ``--host``, ``--port``, ``--ui-backend`` and ``--seconds``. ``--ui-backend`` is ``native`` by
    default: the application opens its own window. The shell passes ``web`` because its window is already the client.

    Args:
        parser: Application parser to extend.
        default_port: Port used without ``--port``; zero picks an available one.

    Example:

        .. code-block:: python

            parser = argparse.ArgumentParser()
            add_host_arguments(parser, default_port=8214)
            arguments = parser.parse_args(["--serve", "--ui-backend", "web"])
    """
    parser.add_argument("--serve", action="store_true", help="Serve the HTTP API until stopped.")
    parser.add_argument(
        "--host",
        type=_loopback_address,
        default="127.0.0.1",
        help="Loopback interface to bind (default: 127.0.0.1). Observer sessions are not authenticated.",
    )
    parser.add_argument(
        "--port", type=_port, default=default_port, help=f"HTTP port (default: {default_port}; 0 picks one)."
    )
    parser.add_argument(
        "--ui-backend",
        choices=("native", "web"),
        default="native",
        help="native opens the Electron window; web serves the browser client and opens no window.",
    )
    parser.add_argument(
        "--seconds", type=_seconds, default=0.0, help="Exit after N seconds; zero serves until interrupted."
    )
