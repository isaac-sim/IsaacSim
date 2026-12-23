#!/bin/sh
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

# Run the Pixi release pinned in source/cli/core/pixi-bootstrap.json on this repository.
# Usage: tools/pixi.sh <pixi subcommand> [arguments...] | tools/pixi.sh --path

set -eu

root="$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)"
metadata="$root/source/cli/core/pixi-bootstrap.json"

case "$(uname -s)-$(uname -m)" in
Linux-x86_64) platform=linux-x86_64 ;;
Linux-aarch64 | Linux-arm64) platform=linux-aarch64 ;;
*)
    echo "Error: Pixi bootstrap does not support $(uname -s)-$(uname -m)" >&2
    exit 1
    ;;
esac

# Read "<key>": "<value>" from the metadata, inside the platform block when one is given.
field() {
    awk -v block="\"$2\":" -v key="\"$1\":" '
        block == "\"\":" || $1 == block { inside = 1 }
        inside && $1 == key { gsub(/[",]/, "", $2); print $2; exit }
    ' "$metadata"
}

version="$(field version "")"
url="$(field url "$platform")"
sha256="$(field sha256 "$platform")"
if [ -z "$version" ] || [ -z "$url" ] || [ -z "$sha256" ]; then
    echo "Error: $metadata has no Pixi release for $platform" >&2
    exit 1
fi

pixi="$root/_build/cache/pixi/$version/$platform/pixi"
verified() {
    [ -f "$1" ] && [ "$(sha256sum "$1" | cut -d ' ' -f 1)" = "$sha256" ]
}

if ! verified "$pixi"; then
    mkdir -p "$(dirname -- "$pixi")"
    download="$(mktemp "$pixi.XXXXXX")"
    trap 'rm -f "$download"' EXIT
    echo "Downloading Pixi $version from $url" >&2
    if command -v curl >/dev/null 2>&1; then
        curl --fail --silent --show-error --location --retry 3 --output "$download" "$url"
    else
        wget --quiet --tries=3 --output-document="$download" "$url"
    fi
    if ! verified "$download"; then
        echo "Error: the Pixi download from $url does not match its pinned SHA-256" >&2
        exit 1
    fi
    chmod u+x "$download"
    # Replacing a running Pixi makes /proc/self/exe point to "pixi (deleted)".
    # Serialize publication and keep any verified copy installed during this download.
    (
        flock -x 9
        if verified "$pixi"; then
            rm -f "$download"
        else
            mv -f "$download" "$pixi"
        fi
    ) 9<"${pixi%/*}"
    trap - EXIT
fi
# A preseeded cache can pass the digest check without the execute bit.
[ -x "$pixi" ] || chmod u+x "$pixi"

if [ "${1:-}" = "--path" ]; then
    printf '%s\n' "$pixi"
    exit 0
fi
if [ "$#" -eq 0 ]; then
    echo "Usage: $0 <pixi subcommand> [arguments...] | $0 --path" >&2
    exit 2
fi

# Caller build and Python variables must not leak into locked environments.
unset CC CXX CUDAHOSTCXX CMAKE_PREFIX_PATH CPATH CPLUS_INCLUDE_PATH INCLUDE LD_LIBRARY_PATH LIB LIBPATH \
    LIBRARY_PATH PKG_CONFIG_PATH PYTHONHOME PYTHONPATH
export PIXI_NO_CONFIG=1 PIXI_TLS_ROOT_CERTS=webpki PYTHONDONTWRITEBYTECODE=1

command="$1"
shift
exec "$pixi" "$command" --manifest-path "$root/pixi.toml" "$@"
