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

"""Optional host services for remote assets. Local processing needs no provider."""

from __future__ import annotations

from typing import Protocol


class RemoteAssetClient(Protocol):
    """Host-supplied remote I/O, using only Python values at the library boundary."""

    def exists(self, path: str) -> bool:
        """Return whether a remote asset exists.

        Args:
            path: Remote asset or directory URL.

        Returns:
            Whether the asset exists.
        """
        ...

    def read_file(self, path: str) -> bytes:
        """Read an asset, raising OSError when it cannot be read.

        Args:
            path: Remote asset or directory URL.

        Returns:
            The asset content.
        """
        ...

    def list_directory(self, path: str) -> list[str]:
        """Return relative entry names, raising OSError on failure.

        Args:
            path: Remote asset or directory URL.

        Returns:
            Entry names relative to the remote directory.
        """
        ...


_remote_asset_client: RemoteAssetClient | None = None


def set_remote_asset_client(client: RemoteAssetClient | None) -> None:
    """Set the process-wide remote I/O provider.

    Args:
        client: Provider used by subsequent operations, or None to release host services.
    """
    global _remote_asset_client
    _remote_asset_client = client


def get_remote_asset_client() -> RemoteAssetClient | None:
    """Return the configured remote I/O provider.

    Returns:
        The current provider, or None when none is configured.
    """
    return _remote_asset_client
