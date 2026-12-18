#!/usr/bin/env python3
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

"""Validate ISAACSIM_HOST and WebRTC ports before they reach Docker ARG/ENV."""

from __future__ import annotations

import argparse
import ipaddress
import json
import re
import sys
from urllib.parse import urlsplit

_HOSTNAME_RE = re.compile(
    r"^(?=.{1,253}$)"
    r"[A-Za-z0-9](?:[A-Za-z0-9-]{0,61}[A-Za-z0-9])?"
    r"(?:\.[A-Za-z0-9](?:[A-Za-z0-9-]{0,61}[A-Za-z0-9])?)*$"
)
_UNSAFE_HOST_CHARS = re.compile(r"""[\s"'\\;`$|&<>(){}\[\]#]""")


def is_valid_bind_host(host: str) -> bool:
    """Return True if host is a single IPv4 or DNS name safe to bind and bake."""
    if not host or _UNSAFE_HOST_CHARS.search(host) or "\n" in host or "\r" in host:
        return False
    if host in {"0.0.0.0", "*", "::", "[::]", "localhost"}:
        return False
    try:
        addr = ipaddress.IPv4Address(host)
    except ValueError:
        return bool(_HOSTNAME_RE.fullmatch(host))
    return not addr.is_unspecified and not addr.is_multicast


def is_valid_host_port(value: str) -> bool:
    """Return True if value is an integer TCP/UDP port in 1..65535."""
    if not re.fullmatch(r"[1-9][0-9]{0,4}", value or ""):
        return False
    return 1 <= int(value) <= 65535


def parse_public_https_url(value: str) -> tuple[str, int]:
    """Parse an origin-only HTTPS URL used by the remote TLS proxy.

    Args:
        value: HTTPS origin without a non-root path, query, fragment, or user info.

    Returns:
        Hostname and TLS port parsed from the URL.

    Raises:
        ValueError: If the URL is not a valid HTTPS origin.

    Example:

        .. code-block:: python

            host, port = parse_public_https_url("https://viewer.example.com")
    """
    try:
        parsed = urlsplit(value)
        host = parsed.hostname or ""
        parsed_port = parsed.port
        port = 443 if parsed_port is None else parsed_port
    except ValueError as error:
        raise ValueError("URL must be an HTTPS origin with a valid host and port") from error
    try:
        is_loopback = ipaddress.ip_address(host).is_loopback
    except ValueError:
        is_loopback = False
    if (
        parsed.scheme != "https"
        or not host
        or parsed.username is not None
        or parsed.password is not None
        or parsed.path not in ("", "/")
        or parsed.query
        or parsed.fragment
        or not is_valid_bind_host(host)
        or is_loopback
        or not 1 <= port <= 65535
    ):
        raise ValueError("URL must be an HTTPS origin with a valid host and port")
    return host, port


def signaling_replacement(
    host: str,
    signal_port: int,
    stream_port: int,
    signaling_host: str | None = None,
    wss_port: int | None = None,
    force_wss: bool = False,
) -> str:
    """Return the viewer signaling and media endpoint fields.

    Args:
        host: Hostname or IPv4 address for media traffic.
        signal_port: Signaling port to use when ``wss_port`` is omitted.
        stream_port: Media port for WebRTC traffic.
        signaling_host: Signaling hostname, or None to use ``host``.
        wss_port: TLS proxy signaling port, or None to use ``signal_port``.
        force_wss: Whether the viewer must use secure WebSocket signaling.

    Returns:
        TypeScript object fields containing the endpoint hosts, ports, and secure signaling flag.

    Example:

        .. code-block:: python

            >>> print(signaling_replacement("127.0.0.1", 49100, 47998))
            signalingServer: "127.0.0.1",
                signalingPort: 49100,
                mediaServer: "127.0.0.1",
                mediaPort: 47998,
                forceWSS: false,
    """
    host_lit = json.dumps(host)
    signaling_host_lit = json.dumps(signaling_host or host)
    return (
        f"signalingServer: {signaling_host_lit},\n"
        f"    signalingPort: {wss_port or signal_port},\n"
        f"    mediaServer: {host_lit},\n"
        f"    mediaPort: {stream_port},\n"
        f"    forceWSS: {str(force_wss).lower()},"
    )


def main(argv: list[str] | None = None) -> int:
    """CLI: exit 0 if --host / ports are bind-safe."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="", help="ISAACSIM_HOST after normalize")
    parser.add_argument("--signal-port", default="", help="ISAACSIM_SIGNAL_PORT")
    parser.add_argument("--stream-port", default="", help="ISAACSIM_STREAM_PORT")
    parser.add_argument("--public-url", default="", help="Remote HTTPS URL exposed by the TLS proxy")
    parser.add_argument("--print-public-endpoint", action="store_true", help="Print the hostname and TLS port")
    args = parser.parse_args(argv)
    if args.host and not is_valid_bind_host(args.host):
        print("ASK_USER_HOST: ISAACSIM_HOST must be a single IPv4 or DNS name (not 0.0.0.0).", file=sys.stderr)
        return 2
    if args.signal_port and not is_valid_host_port(args.signal_port):
        print("ASK_USER_PORT: ISAACSIM_SIGNAL_PORT is not a TCP port in 1..65535.", file=sys.stderr)
        return 2
    if args.stream_port and not is_valid_host_port(args.stream_port):
        print("ASK_USER_PORT: ISAACSIM_STREAM_PORT is not a UDP port in 1..65535.", file=sys.stderr)
        return 2
    if args.public_url:
        try:
            public_host, public_port = parse_public_https_url(args.public_url)
        except ValueError as error:
            print(f"ASK_USER_TLS_URL: {error}.", file=sys.stderr)
            return 2
        if args.print_public_endpoint:
            print(f"{public_host}\n{public_port}")
            return 0
    if not (args.host or args.signal_port or args.stream_port or args.public_url):
        print("FAIL: pass --host, --public-url, and/or a stream port", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
