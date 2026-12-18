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

"""Repo tool that lets omni.kit.asset_converter load on Ubuntu 26.04.

The extension bundles libxml2.so.16, but its libfbxsdk.so still needs the soname libxml2.so.2, which Ubuntu 26.04
does not ship. This tool points libxml2.so.2 at the bundled library; libfbxsdk.so finds it through its RPATH.
Remove it once a pinned asset_converter build no longer needs libxml2.so.2.
"""

import argparse
import glob
import os
from typing import Callable, Dict

_LIBS_GLOB = "omni.kit.asset_converter-*/asset_converter_native_bindings/libs"


def setup_repo_tool(parser: argparse.ArgumentParser, config: Dict) -> Callable:
    """Configure the argument parser and return the tool entry point.

    Args:
        parser: The argument parser to configure with tool-specific options.
        config: Configuration dictionary containing tool settings.

    Returns:
        A callable that links libxml2.so.2 to the bundled libxml2.so.16.
    """
    parser.description = "Link libxml2.so.2 to the libxml2.so.16 bundled with omni.kit.asset_converter."
    parser.add_argument("--extscache-dir", required=True, help="Extension cache directory to update.")

    def run_repo_tool(options: Dict, config: Dict) -> None:
        for libs in glob.glob(os.path.join(options.extscache_dir, _LIBS_GLOB)):
            if os.path.isfile(os.path.join(libs, "libxml2.so.16")):
                link = os.path.join(libs, "libxml2.so.2")
                if os.path.lexists(link):
                    os.remove(link)
                os.symlink("libxml2.so.16", link)
                print(f"Linked {link} -> libxml2.so.16")

    return run_repo_tool
