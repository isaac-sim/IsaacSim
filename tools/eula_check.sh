#!/bin/bash
# SPDX-FileCopyrightText: Copyright (c) 2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

# Get script directory and repository root
SCRIPT_DIR="$( cd "$(dirname "$0")" ; pwd -P )"
REPO_ROOT="$( cd "${SCRIPT_DIR}/.." ; pwd -P )"

# Check if EULA has already been accepted (either in current dir or repo root)
if [ -f ".eula_accepted" ] || [ -f "${REPO_ROOT}/.eula_accepted" ]; then
    exit 0
fi

echo "=== END USER LICENSE AGREEMENT ==="
echo "Omniverse Kit SDK:"
echo "NVIDIA Software License Agreement"
echo "https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/"
echo "Product-Specific Terms for NVIDIA AI Products"
echo "https://www.nvidia.com/en-us/agreements/enterprise-software/product-specific-terms-for-ai-products/"
echo ""
echo "NVIDIA Isaac Sim Asset License"
echo "https://docs.isaacsim.omniverse.nvidia.com/6.3.0/common/license-isaac-sim-asset.html"
echo ""
echo "================================"
echo ""
echo "Do you accept the governing terms? (yes/No):"

# Read user input
read response
response=${response,,}

# Check response
if [[ "$response" == "yes" || "$response" == "y" ]]; then
    # Create the acceptance file in the repository root to persist it
    touch "${REPO_ROOT}/.eula_accepted"
    exit 0
else
    exit 1
fi
