#!/bin/bash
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

echo ''
echo 'Review the governing terms before starting Isaac Sim:'
echo ''
echo 'Omniverse Kit SDK:'
echo 'NVIDIA Software License Agreement'
echo 'https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/'
echo 'Product-Specific Terms for NVIDIA AI Products'
echo 'https://www.nvidia.com/en-us/agreements/enterprise-software/product-specific-terms-for-ai-products/'
echo ''
echo 'NVIDIA Isaac Sim Asset License'
echo 'https://docs.isaacsim.omniverse.nvidia.com/6.3.0/common/license-isaac-sim-asset.html'
echo ''
if [ -z "$ACCEPT_EULA" ]
then
    echo 'Accept the governing terms by setting the ACCEPT_EULA environment variable.'
    echo 'e.g.: -e "ACCEPT_EULA=Y"'
    echo
    exit 1
fi
