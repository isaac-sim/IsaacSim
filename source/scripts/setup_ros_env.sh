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

# Script to check ROS environment and source internal libraries if needed

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
ISAAC_SIM_ROOT="$SCRIPT_DIR"

DEFAULT_ROS_DISTRO="lyrical"

if [ -f /etc/os-release ]; then
    . /etc/os-release
    if [ "${ID:-}" = "ubuntu" ] && [[ "${VERSION_ID%%.*}" =~ ^[0-9]+$ ]] \
        && (( ${VERSION_ID%%.*} < 26 )); then
        DEFAULT_ROS_DISTRO="jazzy"
    fi
fi

if [ -z "${ROS_DISTRO:-}" ]; then
    export ROS_DISTRO="$DEFAULT_ROS_DISTRO"
fi

# Use bundled libraries only when no ROS installation is sourced.
if [ -n "${ROS_DISTRO:-}" ] && [ -z "${AMENT_PREFIX_PATH:-}" ] && [ -z "${COLCON_PREFIX_PATH:-}" ]; then
    INTERNAL_ROS_PREFIX="$ISAAC_SIM_ROOT/exts/isaacsim.ros2.core/$ROS_DISTRO"
    if [ -d "$INTERNAL_ROS_PREFIX/lib" ]; then
        case ":${LD_LIBRARY_PATH:-}:" in
            *":$INTERNAL_ROS_PREFIX/lib:"*) ;;
            *) export LD_LIBRARY_PATH="$INTERNAL_ROS_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
        esac
        export AMENT_PREFIX_PATH="$INTERNAL_ROS_PREFIX"
    fi
fi

if [ -z "${RMW_IMPLEMENTATION:-}" ]; then
    export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
fi
