#!/bin/bash -p
# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail

# Keep the wrapper's privileged shell options out of application shells.
export -n SHELLOPTS BASHOPTS

runtime_path=${PATH-/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin}
export PATH=/usr/sbin:/usr/bin:/sbin:/bin

fail() {
    printf 'Isaac Sim runtime user: %s\n' "$*" >&2
    exit 2
}

validate_id() {
    local name=$1 value=$2
    [[ "$value" =~ ^[0-9]{1,10}$ ]] || fail "$name must be a positive numeric ID."
    (( 10#$value > 0 && 10#$value < 4294967295 )) || fail "$name is outside the supported ID range."
}

if [[ $# -eq 0 || "$1" == -* ]]; then
    set -- /isaac-sim/runheadless.sh "$@"
fi

has_mapping=false
if [[ -n "${LOCAL_UID:-}" || -n "${LOCAL_GID:-}" ]]; then
    [[ -n "${LOCAL_UID:-}" && -n "${LOCAL_GID:-}" ]] || fail "Set both LOCAL_UID and LOCAL_GID."
    validate_id LOCAL_UID "$LOCAL_UID"
    validate_id LOCAL_GID "$LOCAL_GID"
    runtime_uid=$((10#$LOCAL_UID))
    runtime_gid=$((10#$LOCAL_GID))
    has_mapping=true
fi

if [[ $(id -u) != 0 ]]; then
    if "$has_mapping"; then
        [[ $(id -u) == "$runtime_uid" && $(id -g) == "$runtime_gid" ]] || \
            fail "UID mapping requires --user 0:0 so setup can drop to LOCAL_UID:LOCAL_GID."
        account=$(getent passwd "$runtime_uid") || fail "Unknown runtime UID; use --user 0:0 for setup."
        runtime_user=${account%%:*}
        export HOME=/isaac-sim USER="$runtime_user" LOGNAME="$runtime_user"
    fi
    exec /usr/bin/env PATH="$runtime_path" "$@"
fi

if ! "$has_mapping"; then
    runtime_uid=$(id -u isaac-sim)
    runtime_gid=$(id -g isaac-sim)
fi
install_gid=$(id -g isaac-sim)
started=$SECONDS

# Keep installation ancestors image-owned. Only the listed state directories
# may be bind-mounted during UID setup.
private_parents=(
    /isaac-sim /isaac-sim/kit /isaac-sim/.nv
    /isaac-sim/.local /isaac-sim/.local/share /isaac-sim/.local/share/ov /var /var/cache /tmp
)
runtime_dirs=(
    /isaac-sim/.cache /isaac-sim/.config /isaac-sim/.ros
    /isaac-sim/.nv/ComputeCache /isaac-sim/kit/cache
    /isaac-sim/.nvidia-omniverse /isaac-sim/.nvidia-omniverse/config /isaac-sim/.nvidia-omniverse/logs
    /isaac-sim/.local/share/ov/data /isaac-sim/.local/share/ov/pkg /isaac-sim/Documents /var/cache/hub
)
lock=/tmp/hub-isaac-sim.lock

for path in "${private_parents[@]}" "${runtime_dirs[@]}"; do
    [[ ! -L "$path" && ( ! -e "$path" || -d "$path" ) ]] || fail "Expected a real directory: $path"
done
[[ ! -L "$lock" && ( ! -e "$lock" || -f "$lock" ) ]] || fail "Expected a regular Hub lock file."
[[ ! -e "$lock" || $(stat -c %h "$lock") == 1 ]] || fail "The Hub lock file must not have hard links."

mounts=$(awk '{print $5}' /proc/self/mountinfo) || fail "Cannot inspect runtime mounts."
while read -r mount_path; do
    for path in "${private_parents[@]}"; do
        [[ "$mount_path" != "$path" ]] || fail "UID setup does not support a mount over $path"
    done
    for path in "${runtime_dirs[@]}"; do
        if [[ "$mount_path" == "$path/"* ]]; then
            allowed=false
            for state in "${runtime_dirs[@]}"; do
                [[ "$mount_path" != "$state" ]] || allowed=true
            done
            "$allowed" || fail "UID setup does not support nested mounts under $path"
        fi
    done
done <<< "$mounts"

for path in "${runtime_dirs[@]}"; do
    [[ -d "$path" ]] || continue
    linked=$(find -P "$path" -xdev -type f -links +1 \
        \( ! -uid "$runtime_uid" -o ! -gid "$runtime_gid" \) -print -quit)
    [[ -z "$linked" ]] || fail "Use a dedicated cache without hard-linked files of different ownership: $path"
done

# A separate passwd entry avoids usermod's recursive ownership changes to HOME,
# which also contains the installation. Existing UID/GID entries are reused.
if ! getent group "$runtime_gid" >/dev/null; then
    groupadd --gid "$runtime_gid" "isaac-sim-gid-$runtime_gid"
fi
if ! account=$(getent passwd "$runtime_uid"); then
    useradd --uid "$runtime_uid" --gid "$runtime_gid" --no-create-home --no-log-init \
        --home-dir /isaac-sim --shell /bin/bash "isaac-sim-uid-$runtime_uid"
    account=$(getent passwd "$runtime_uid")
fi
runtime_user=${account%%:*}

mkdir -p "${runtime_dirs[@]}"
for path in "${runtime_dirs[@]}"; do
    # GNU find anchors each command in the containing directory; chown never
    # follows a final symlink. Do not recurse through the installation.
    find -P "$path" -xdev \( -type f -links +1 \) -prune -o \
        \( ! -uid "$runtime_uid" -o ! -gid "$runtime_gid" \) \
        -execdir /usr/bin/chown -h -- "$runtime_uid:$runtime_gid" '{}' +
done
if [[ ! -e "$lock" ]]; then
    (set -o noclobber; : > "$lock")
fi
chown -h -- "$runtime_uid:$runtime_gid" "$lock"

# Retain access to read-only installation files and explicitly added device
# groups, without inheriting the root group or another account's login groups.
groups=$install_gid
for group in $(id -G); do
    [[ "$group" != 0 && "$group" != "$install_gid" && "$group" != "$runtime_gid" ]] || continue
    groups+=,$group
done
printf 'Isaac Sim runtime user: uid=%s gid=%s; ownership setup took %ss.\n' \
    "$runtime_uid" "$runtime_gid" "$((SECONDS - started))" >&2
exec /usr/bin/setpriv --reuid "$runtime_uid" --regid "$runtime_gid" --groups "$groups" \
    --inh-caps=-all --ambient-caps=-all --no-new-privs \
    /usr/bin/env HOME=/isaac-sim USER="$runtime_user" LOGNAME="$runtime_user" PATH="$runtime_path" "$@"
