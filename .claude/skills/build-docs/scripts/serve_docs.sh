#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Walk up to the checkout root so the helper also works from a copied or linked skill directory.
REPO_ROOT="$SCRIPT_DIR"
while [[ ! -f "$REPO_ROOT/source/libraries/VERSION" ]]; do
    if [[ "$REPO_ROOT" == "/" ]]; then
        echo "ERROR: Run this helper from inside an Isaac Sim source checkout." >&2
        exit 1
    fi
    REPO_ROOT="$(dirname "$REPO_ROOT")"
done
DOCS_DIR="$(python3 "$REPO_ROOT/tools/isaacsim_libraries/docs/isaacsim_libraries_versions.py")"
if [[ "${1:-}" == "libraries" ]]; then
    shift
fi
PORT="${1:-8000}"
if [[ $# -gt 1 || ! "$PORT" =~ ^[0-9]+$ ]]; then
    echo "Usage: $0 [libraries] [port]" >&2
    exit 2
fi
if [[ ! -f "$DOCS_DIR/index.html" ]]; then
    echo "ERROR: Library docs not found at $DOCS_DIR/index.html" >&2
    echo "Run ./tools/build_docs.sh first." >&2
    exit 1
fi

echo "Serving library docs at http://localhost:$PORT"
echo "Press Ctrl+C to stop."
exec python3 -m http.server "$PORT" --directory "$DOCS_DIR"
