#! /bin/sh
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

# Select the backend in the standard streaming app, with PhysX as the default.
ISAACSIM_LAUNCHER="/isaac-sim/isaac-sim.streaming.sh"
case "${ISAACSIM_PHYSICS_ENGINE:-physx}" in
    physx) ISAACSIM_NEWTON_AUTO_SWITCH=false ;;
    newton) ISAACSIM_NEWTON_AUTO_SWITCH=true ;;
    *)
        printf '%s\n' "Unsupported ISAACSIM_PHYSICS_ENGINE: ${ISAACSIM_PHYSICS_ENGINE}. Expected physx or newton." >&2
        exit 2
        ;;
esac

if [ ! -x "$ISAACSIM_LAUNCHER" ]; then
    printf '%s\n' "Streaming launcher is missing or not executable: ${ISAACSIM_LAUNCHER}" >&2
    exit 1
fi

# Optional flags from env (only add each if set); pass before "$@" so docker run args can override
EXTRA_FLAGS="--/exts/isaacsim.physics.newton/auto_switch_on_startup=${ISAACSIM_NEWTON_AUTO_SWITCH}"
[ -n "${OMNI_SERVER}" ] && EXTRA_FLAGS="${EXTRA_FLAGS} --/persistent/isaac/asset_root/default=${OMNI_SERVER}"
[ -n "${ISAACSIM_HOST}" ] && EXTRA_FLAGS="${EXTRA_FLAGS} --/exts/omni.kit.livestream.app/primaryStream/publicIp=${ISAACSIM_HOST}"
[ -n "${ISAACSIM_SIGNAL_PORT}" ] && EXTRA_FLAGS="${EXTRA_FLAGS} --/exts/omni.kit.livestream.app/primaryStream/signalPort=${ISAACSIM_SIGNAL_PORT}"
[ -n "${ISAACSIM_STREAM_PORT}" ] && EXTRA_FLAGS="${EXTRA_FLAGS} --/exts/omni.kit.livestream.app/primaryStream/streamPort=${ISAACSIM_STREAM_PORT}"

/isaac-sim/license.sh && /isaac-sim/privacy.sh && "$ISAACSIM_LAUNCHER" \
    --merge-config="/isaac-sim/config/open_endpoint.toml" \
    $EXTRA_FLAGS \
    "$@"
