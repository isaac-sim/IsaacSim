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

"""Verify a repaired h5py wheel's version and compressed data support."""

import hashlib
import importlib.metadata
import json
import sys
import tempfile
from pathlib import Path

import h5py
import numpy as np


def main() -> None:
    """Check the wheel manifest, imported versions, and compressed file I/O.

    Raises:
        RuntimeError: A wheel checksum, version, or compressed data check fails.
    """
    manifest_path = Path(sys.argv[1])
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    wheel = manifest_path.parent / manifest["wheel"]
    with wheel.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != manifest["sha256"] or not manifest["repaired"]:
            raise RuntimeError("Expected the repaired wheel from the build manifest")

    expected_hdf5 = tuple(map(int, manifest["hdf5"].split(".")))
    if not h5py.__version__ == importlib.metadata.version("h5py") == manifest["h5py"]:
        raise RuntimeError("Wrong h5py version")
    if not h5py.h5.get_libversion() == h5py.version.hdf5_built_version_tuple == expected_hdf5:
        raise RuntimeError("Wrong HDF5 compile-time or runtime version")

    data = np.arange(36, dtype=np.float32).reshape(12, 3)
    with tempfile.TemporaryDirectory(prefix="isim-hdf5-check-") as directory:
        path = Path(directory) / "episode.h5"
        with h5py.File(path, "w") as file:
            file.create_dataset("episode/observations", data=data, compression="gzip")
        with h5py.File(path, "r") as file:
            dataset = file["episode/observations"]
            if dataset.compression != "gzip" or not np.array_equal(dataset[:], data):
                raise RuntimeError("Compressed HDF5 round trip failed")

    print(h5py.version.info)
    print("Repaired wheel checksum and compressed HDF5 round trip verified.")


if __name__ == "__main__":
    main()
