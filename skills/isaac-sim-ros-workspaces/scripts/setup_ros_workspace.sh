#!/usr/bin/env bash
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

set -euo pipefail

readonly ROS_DISTRO_LYRICAL="lyrical"

METHOD="auto"
DISTRO=""
REPO_URL="https://github.com/isaac-sim/IsaacSim-ros_workspaces.git"
REPO_PATH="${HOME}/IsaacSim-ros_workspaces"
BRANCH="main"
ROS_SETUP=""
SKIP_BUILD=false
CLEAN_RECLONE=false
YES_I_KNOW=false
ALLOW_NVIDIA_CHANGES=false
WITH_CUDA_BACKEND=false
CONTAINER_NAME="ros_ws_docker"

usage() {
    cat <<'EOF'
Usage: setup_ros_workspace.sh [options]

Options:
  --method auto|native|docker|custom|pixi   (custom = Lyrical-only build_ros.sh)
  --distro jazzy|lyrical  Default: jazzy on Ubuntu 24.04, lyrical on Ubuntu 26.04
  --repo-url URL
  --repo-path PATH
  --branch NAME
  --ros-setup PATH       Existing ROS setup.bash (native method only)
  --clean-reclone        Delete an existing Git checkout and clone it again
  --yes-i-know           Required with --clean-reclone when stdin is not a TTY
  --skip-build           Clone and prepare only
  --container-name NAME  Docker method: persistent container name (default ros_ws_docker)
  --allow-nvidia-driver-changes  Native only: proceed even if apt would change NVIDIA driver
                         packages (only after the user explicitly agreed)
  --with-cuda-buffer-backend     Lyrical native only: also install the optional CUDA buffer
                         backend. By default it is skipped (--skip-keys cuda_buffer_backend),
                         as in the install guide, because installing it can replace the
                         NVIDIA server-driver libraries
  -h, --help

Examples:
  setup_ros_workspace.sh
  setup_ros_workspace.sh --method docker --distro jazzy
  setup_ros_workspace.sh --method custom --distro lyrical
  setup_ros_workspace.sh --method pixi --distro lyrical
  setup_ros_workspace.sh --method pixi --repo-url https://git.example/repo.git
  setup_ros_workspace.sh --clean-reclone --yes-i-know
EOF
}

fail() {
    printf 'ERROR: %s\n' "$*" >&2
    exit 1
}

step() {
    printf '\n==> %s\n' "$*"
}

need_value() {
    [[ $# -ge 2 && -n "$2" ]] || fail "$1 requires a value"
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --method)
            need_value "$@"
            METHOD="$2"
            shift 2
            ;;
        --distro)
            need_value "$@"
            DISTRO="$2"
            shift 2
            ;;
        --repo-url)
            need_value "$@"
            REPO_URL="$2"
            shift 2
            ;;
        --repo-path)
            need_value "$@"
            REPO_PATH="$2"
            shift 2
            ;;
        --branch)
            need_value "$@"
            BRANCH="$2"
            shift 2
            ;;
        --ros-setup)
            need_value "$@"
            ROS_SETUP="$2"
            shift 2
            ;;
        --container-name)
            need_value "$@"
            CONTAINER_NAME="$2"
            shift 2
            ;;
        --skip-build)
            SKIP_BUILD=true
            shift
            ;;
        --clean-reclone)
            CLEAN_RECLONE=true
            shift
            ;;
        --yes-i-know)
            YES_I_KNOW=true
            shift
            ;;
        --allow-nvidia-driver-changes)
            ALLOW_NVIDIA_CHANGES=true
            shift
            ;;
        --with-cuda-buffer-backend)
            WITH_CUDA_BACKEND=true
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            fail "unknown argument: $1 (use --help)"
            ;;
    esac
done

# --yes-i-know only authorizes a clean reclone; refuse a stray flag.
if [[ "$YES_I_KNOW" == true && "$CLEAN_RECLONE" != true ]]; then
    fail "--yes-i-know is only valid together with --clean-reclone"
fi

case "$METHOD" in
    auto|native|docker|custom|pixi) ;;
    *) fail "--method must be auto, native, docker, custom, or pixi" ;;
esac

[[ "$(uname -s)" == "Linux" ]] || fail "this script supports Linux only; use setup_pixi_workspace.ps1 on Windows"
[[ -r /etc/os-release ]] || fail "cannot detect Ubuntu version: /etc/os-release is missing"

# shellcheck source=/dev/null
source /etc/os-release
[[ "${ID:-}" == "ubuntu" ]] || fail "supported Linux hosts are Ubuntu 24.04 and Ubuntu 26.04"

UBUNTU_VERSION="${VERSION_ID:-}"
case "$UBUNTU_VERSION" in
    24.04) DEFAULT_DISTRO="jazzy" ;;
    26.04) DEFAULT_DISTRO="$ROS_DISTRO_LYRICAL" ;;
    *) fail "unsupported Ubuntu version: ${UBUNTU_VERSION:-unknown} (supported: 24.04, 26.04)" ;;
esac

ARCH="$(uname -m)"
case "$ARCH" in
    x86_64|aarch64) ;;
    *) fail "unsupported architecture: $ARCH (expected x86_64 or aarch64)" ;;
esac

DISTRO="${DISTRO:-$DEFAULT_DISTRO}"
case "$DISTRO" in
    jazzy|lyrical) ;;
    *) fail "--distro must be jazzy or lyrical" ;;
esac

# Supported distro/host pairs: Jazzy on Ubuntu 24.04; Lyrical on Ubuntu 24.04 and 26.04.
if [[ "$DISTRO" == "jazzy" && "$UBUNTU_VERSION" != "24.04" ]]; then
    fail "ROS 2 Jazzy is not supported on Ubuntu $UBUNTU_VERSION; use Lyrical (--distro lyrical) on Ubuntu 26.04"
fi

if [[ -z "$ROS_SETUP" ]]; then
    ROS_SETUP="/opt/ros/${DISTRO}/setup.bash"
fi

if [[ "$METHOD" == "auto" ]]; then
    if [[ "$DISTRO" == "$ROS_DISTRO_LYRICAL" ]]; then
        # Lyrical's documented simulator-compatible path is Pixi (Python 3.12).
        METHOD="pixi"
    elif [[ -f "$ROS_SETUP" ]]; then
        METHOD="native"
    else
        METHOD="docker"
    fi
    step "Auto-selected method: $METHOD"
fi

# Native Lyrical is supported on Ubuntu 26.04 only (its result is Python 3.14).
# Ubuntu 24.04 Lyrical uses Pixi or Docker.
if [[ "$METHOD" == "native" && "$DISTRO" == "$ROS_DISTRO_LYRICAL" && "$UBUNTU_VERSION" != "26.04" ]]; then
    fail "native Lyrical is not supported on Ubuntu $UBUNTU_VERSION; use --method pixi or --method docker"
fi

# build_ros.sh for Jazzy on Ubuntu 24.04 would only rebuild the host-default Python 3.12
# workspace, which the native method already produces; the custom method is Lyrical-only.
if [[ "$METHOD" == "custom" && "$DISTRO" == "jazzy" ]]; then
    fail "--method custom is Lyrical-only; for Jazzy on Ubuntu 24.04 (Python 3.12) add packages to jazzy_ws/src and use --method native (or --method pixi)"
fi

if [[ "$WITH_CUDA_BACKEND" == true && ( "$DISTRO" != "$ROS_DISTRO_LYRICAL" || "$METHOD" != "native" ) ]]; then
    fail "--with-cuda-buffer-backend only applies to the native Lyrical method"
fi

# Minimum Pixi versions from the Isaac Sim 6.3 ROS installation guide.
case "$DISTRO" in
    jazzy) PIXI_MIN_VERSION="0.68.0" ;;
    lyrical) PIXI_MIN_VERSION="0.72.0" ;;
    *) fail "Unsupported ROS distro for Pixi: $DISTRO" ;;
esac

command -v git >/dev/null 2>&1 || fail "Git is required; install it before running this skill"

check_docker() {
    command -v docker >/dev/null 2>&1 || fail \
        "Docker CE is required for the '$METHOD' method. Install Docker CE, add your user to the docker group, re-login or run 'newgrp docker', then retry."

    if ! docker info >/dev/null 2>&1; then
        fail "Docker is installed but unavailable. Start the daemon and verify current-user access with 'docker info'. If permission is denied, add your user to the docker group, then re-login or run 'newgrp docker'."
    fi
}

MISSING_NATIVE_PACKAGES=()
NEED_ROSDEP_INIT=false

check_native_build_dependencies() {
    if ! dpkg-query -W -f='${Status}' build-essential 2>/dev/null | grep -q "install ok installed"; then
        MISSING_NATIVE_PACKAGES+=("build-essential")
    fi
    if ! command -v colcon >/dev/null 2>&1; then
        MISSING_NATIVE_PACKAGES+=("python3-colcon-common-extensions")
    fi
    if ! command -v rosdep >/dev/null 2>&1; then
        MISSING_NATIVE_PACKAGES+=("python3-rosdep")
    fi
    if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
        NEED_ROSDEP_INIT=true
    fi
}

ensure_sudo_for_native_dependencies() {
    if [[ ${#MISSING_NATIVE_PACKAGES[@]} -eq 0 && "$NEED_ROSDEP_INIT" == false ]]; then
        step "Native workspace build dependencies are already available; root elevation is not required"
        return
    fi

    command -v sudo >/dev/null 2>&1 || fail \
        "Native build setup requires root privileges, but sudo is not installed."

    # Reuse an existing credential cache or passwordless sudo without prompting.
    if sudo -n true 2>/dev/null; then
        return
    fi

    # A real terminal can safely display sudo's password prompt.
    if [[ -t 0 && -t 1 ]]; then
        sudo -v || fail "sudo authentication failed; install the missing prerequisites and retry"
        return
    fi

    {
        echo "ERROR: Native build prerequisites require sudo, but this session cannot prompt for a password."
        if [[ ${#MISSING_NATIVE_PACKAGES[@]} -gt 0 ]]; then
            echo "Missing packages: ${MISSING_NATIVE_PACKAGES[*]}"
            echo "Run in an interactive terminal:"
            echo "  sudo apt-get update"
            echo "  sudo apt-get install -y ${MISSING_NATIVE_PACKAGES[*]}"
        fi
        if [[ "$NEED_ROSDEP_INIT" == true ]]; then
            echo "rosdep also needs one-time initialization:"
            echo "  sudo rosdep init"
        fi
        echo "Then rerun this script. Alternatively, run 'sudo -v' in an interactive terminal before retrying."
    } >&2
    exit 1
}

install_pixi_if_needed() {
    if command -v pixi >/dev/null 2>&1; then
        return
    fi
    if [[ -x "${HOME}/.pixi/bin/pixi" ]]; then
        export PATH="${HOME}/.pixi/bin:${PATH}"
        command -v pixi >/dev/null 2>&1 && return
    fi

    command -v curl >/dev/null 2>&1 || fail "curl is required to install Pixi"
    command -v tar >/dev/null 2>&1 || fail "tar is required to install Pixi"
    command -v sha256sum >/dev/null 2>&1 || fail "sha256sum is required to verify the Pixi download"

    local arch target archive_url checksum_url workdir https_protocol
    arch="$(uname -m)"
    case "$arch" in
        x86_64 | amd64) target="x86_64-unknown-linux-musl" ;;
        aarch64 | arm64) target="aarch64-unknown-linux-musl" ;;
        *) fail "unsupported architecture for automated Pixi install: $arch (install Pixi from https://pixi.sh and retry)" ;;
    esac

    # Official GitHub release binary + sidecar checksum (not the install.sh bootstrap).
    archive_url="https://github.com/prefix-dev/pixi/releases/latest/download/pixi-${target}.tar.gz"
    checksum_url="${archive_url}.sha256"

    step "Downloading Pixi (${target}) from the official GitHub release"
    workdir="$(mktemp -d)"

    # Restrict redirects to HTTPS (SonarQube S5332) while keeping the
    # checksum-verified GitHub release path from this branch.
    https_protocol='=https'
    if ! curl --proto "$https_protocol" --proto-redir "$https_protocol" -fsSL -o "${workdir}/pixi.tar.gz" "$archive_url"; then
        rm -rf "$workdir"
        fail "failed to download Pixi archive from $archive_url"
    fi
    if ! curl --proto "$https_protocol" --proto-redir "$https_protocol" -fsSL -o "${workdir}/pixi.tar.gz.sha256" "$checksum_url"; then
        rm -rf "$workdir"
        fail "failed to download Pixi checksum from $checksum_url"
    fi

    # Checksum file names the release asset; verify against the local download name.
    if ! (
        cd "$workdir"
        awk '{print $1 "  pixi.tar.gz"}' pixi.tar.gz.sha256 > pixi.tar.gz.sha256.local
        sha256sum -c pixi.tar.gz.sha256.local
    ); then
        rm -rf "$workdir"
        fail "Pixi archive checksum verification failed; refusing to install"
    fi

    mkdir -p "${HOME}/.pixi/bin"
    if ! tar -xzf "${workdir}/pixi.tar.gz" -C "${HOME}/.pixi/bin" pixi; then
        rm -rf "$workdir"
        fail "failed to extract Pixi binary"
    fi
    rm -rf "$workdir"
    chmod +x "${HOME}/.pixi/bin/pixi"
    export PATH="${HOME}/.pixi/bin:${PATH}"
    command -v pixi >/dev/null 2>&1 ||
        fail "Pixi extraction completed but pixi is not on PATH; open a new shell and retry"
    step "Pixi installed to ${HOME}/.pixi/bin/pixi ($(pixi --version 2>/dev/null || echo ok))"
}

check_pixi_version() {
    local current
    current="$(pixi --version 2>/dev/null | awk '{print $2}')"
    [[ -n "$current" ]] || fail "cannot determine the installed Pixi version"
    if [[ "$(printf '%s\n%s\n' "$PIXI_MIN_VERSION" "$current" | sort -V | head -n1)" != "$PIXI_MIN_VERSION" ]]; then
        fail "Pixi $current is older than the $PIXI_MIN_VERSION required for $DISTRO; run 'pixi self-update' or reinstall Pixi, then retry"
    fi
}

case "$METHOD" in
    native)
        if [[ ! -f "$ROS_SETUP" ]]; then
            if [[ "$DISTRO" == "$ROS_DISTRO_LYRICAL" ]]; then
                fail "ROS 2 $DISTRO was not found at $ROS_SETUP. This skill does not install ROS 2; use --method pixi (or --method docker), or pass --ros-setup for an existing install."
            fi
            fail "ROS 2 $DISTRO was not found at $ROS_SETUP. This skill does not install ROS 2; use --method docker, or pass --ros-setup for an existing install."
        fi
        if [[ "$SKIP_BUILD" == false ]]; then
            check_native_build_dependencies
            ensure_sudo_for_native_dependencies
        fi
        ;;
    docker|custom)
        check_docker
        ;;
    pixi)
        install_pixi_if_needed
        check_pixi_version
        ;;
    *)
        fail "unsupported workspace method after validation: $METHOD"
        ;;
esac

confirm_clean_reclone() {
    local path="$1"
    printf 'WARNING: About to permanently delete the Git checkout at:\n  %s\n' "$path" >&2
    printf 'Local and untracked changes will be lost.\n' >&2
    if [[ -t 0 ]]; then
        local reply=""
        printf 'Type y to confirm deletion: ' >&2
        read -r reply
        [[ "$reply" == "y" || "$reply" == "Y" ]] ||
            fail "clean reclone cancelled (did not receive y)"
    else
        [[ "$YES_I_KNOW" == true ]] ||
            fail "non-interactive --clean-reclone requires --yes-i-know (path: $path)"
        step "Non-interactive confirmation accepted via --yes-i-know"
    fi
}

clone_or_validate_repo() {
    if [[ ! -e "$REPO_PATH" ]]; then
        step "Cloning branch '$BRANCH' from $REPO_URL"
        git clone --branch "$BRANCH" "$REPO_URL" "$REPO_PATH"
        return
    fi

    [[ -d "$REPO_PATH" ]] || fail "repository path exists but is not a directory: $REPO_PATH"
    git -C "$REPO_PATH" rev-parse --is-inside-work-tree >/dev/null 2>&1 ||
        fail "existing repository path is not a Git checkout: $REPO_PATH"

    if [[ "$CLEAN_RECLONE" == true ]]; then
        [[ ! -L "$REPO_PATH" ]] ||
            fail "refusing to clean a symbolic-link repository path: $REPO_PATH"

        local resolved_path resolved_home repo_root
        resolved_path="$(realpath "$REPO_PATH")"
        resolved_home="$(realpath "$HOME")"
        repo_root="$(realpath "$(git -C "$REPO_PATH" rev-parse --show-toplevel)")"
        [[ "$resolved_path" == "$repo_root" ]] ||
            fail "refusing to clean a path inside another Git checkout: $resolved_path (root: $repo_root)"
        [[ "$resolved_path" != "/" && "$resolved_path" != "$resolved_home" ]] ||
            fail "refusing to clean unsafe repository path: $resolved_path"

        confirm_clean_reclone "$resolved_path"
        step "Removing existing checkout at $resolved_path (--clean-reclone)"
        rm -rf -- "$resolved_path"
        step "Cloning clean branch '$BRANCH' from $REPO_URL"
        git clone --branch "$BRANCH" "$REPO_URL" "$resolved_path"
        REPO_PATH="$resolved_path"
        return
    fi

    local current_branch
    current_branch="$(git -C "$REPO_PATH" branch --show-current)"
    if [[ -n "$current_branch" && "$current_branch" != "$BRANCH" ]]; then
        fail "existing checkout is on branch '$current_branch', but '$BRANCH' was requested; reuse it with --branch '$current_branch', choose another --repo-path, or use --clean-reclone only after the user confirms local changes may be deleted"
    fi

    if [[ -n "$(git -C "$REPO_PATH" status --porcelain --untracked-files=normal)" ]]; then
        printf 'WARNING: Reusing an existing checkout with local or untracked changes: %s\n' "$REPO_PATH" >&2
    fi
    step "Using existing repository at $REPO_PATH"
}

clone_or_validate_repo

WS_DIR="${REPO_PATH}/${DISTRO}_ws"
[[ -d "$WS_DIR" ]] || fail "workspace directory not found: $WS_DIR"

step "Initializing workspace submodules"
if [[ "$METHOD" == "custom" ]]; then
    # build_ros.sh initializes submodules itself; keep the repo-wide init for it.
    git -C "$REPO_PATH" submodule update --init --recursive
else
    # Same as the install guide: only this workspace's src, from inside the workspace.
    git -C "$WS_DIR" submodule update --init --recursive -- src
fi

if [[ "$SKIP_BUILD" == true ]]; then
    printf '\nWorkspace prepared at %s (build skipped).\n' "$WS_DIR"
    exit 0
fi

case "$METHOD" in
    native)
        # Keep apt/rosdep/pip non-interactive for agent sessions and PEP 668 hosts.
        export DEBIAN_FRONTEND="${DEBIAN_FRONTEND:-noninteractive}"
        export NEEDRESTART_MODE="${NEEDRESTART_MODE:-a}"
        export PIP_BREAK_SYSTEM_PACKAGES="${PIP_BREAK_SYSTEM_PACKAGES:-1}"

        if [[ ${#MISSING_NATIVE_PACKAGES[@]} -gt 0 ]]; then
            step "Installing missing native workspace build dependencies (not ROS 2)"
            sudo apt-get update
            sudo --preserve-env=DEBIAN_FRONTEND,NEEDRESTART_MODE \
                env DEBIAN_FRONTEND="$DEBIAN_FRONTEND" NEEDRESTART_MODE="$NEEDRESTART_MODE" \
                apt-get install -y "${MISSING_NATIVE_PACKAGES[@]}"
        else
            step "Skipping apt: native workspace build dependencies are already available"
        fi

        if [[ "$NEED_ROSDEP_INIT" == true ]]; then
            step "Initializing rosdep"
            sudo rosdep init
        fi
        rosdep update --rosdistro "$DISTRO"

        # ROS setup.bash reads optional unbound vars; enable nounset only after sourcing.
        set +u
        # shellcheck source=/dev/null
        source "$ROS_SETUP"
        set -u
        # GUARDRAIL: do not change NVIDIA driver packages without the user's permission.
        # rosdep runs with -y, and packages such as ros-lyrical-cuda-buffer-backend can make
        # APT replace the NVIDIA server-driver libraries (nvidia-smi then reports a
        # driver/library version mismatch). Preview the exact apt transaction first.
        # Native Lyrical defers the optional CUDA buffer backend, as the install guide does
        # (--skip-keys cuda_buffer_backend). Jazzy has no such backend and is unaffected.
        ROSDEP_EXTRA=()
        if [[ "$DISTRO" == "$ROS_DISTRO_LYRICAL" && "$WITH_CUDA_BACKEND" != true ]]; then
            ROSDEP_EXTRA=(--skip-keys cuda_buffer_backend)
        fi

        preview_nvidia_changes() {
            # Sets NVIDIA_CHANGES (empty when apt would not touch NVIDIA packages).
            local plan packages preview
            NVIDIA_CHANGES=""
            if ! plan="$(rosdep install -i --from-paths "$WS_DIR/src" \
                --rosdistro "$DISTRO" -y "${ROSDEP_EXTRA[@]}" --simulate)"; then
                fail "Could not preview ROS dependencies. Fix the rosdep error and retry."
            fi
            packages="$(sed -nE 's/.*apt-get install( -[A-Za-z-]+)* //p' <<<"$plan" | tr '\n' ' ')"
            [[ -n "${packages// /}" ]] || return 0
            # shellcheck disable=SC2086
            if ! preview="$(apt-get --simulate install $packages 2>&1)"; then
                printf '%s\n' "$preview" >&2
                fail "could not simulate the apt transaction, so NVIDIA driver safety cannot be verified. Nothing was installed. Fix the apt error above and retry."
            fi
            # Remv = removal, Inst/Conf = new install or upgrade of an NVIDIA package.
            NVIDIA_CHANGES="$(grep -E '^(Remv|Inst|Conf) (lib)?nvidia|^(Remv|Inst|Conf) (lib)?cuda-drivers' <<<"$preview" || true)"
        }

        step "Previewing apt changes for workspace dependencies (NVIDIA driver guardrail)"
        preview_nvidia_changes
        if [[ -n "$NVIDIA_CHANGES" ]]; then
            {
                echo "WARNING: installing the workspace dependencies would change NVIDIA driver packages:"
                printf '%s\n' "$NVIDIA_CHANGES" | sed 's/^/  /'
                echo "On Ubuntu 26.04 this is typical of ros-lyrical-cuda-buffer-backend (--with-cuda-buffer-backend): APT can replace the"
                echo "NVIDIA server-driver libraries, after which nvidia-smi may report"
                echo "'Failed to initialize NVML: Driver/library version mismatch' until the driver is realigned."
                echo "See 'Driver/library version mismatch after installing the Lyrical CUDA buffer backend'"
                echo "in the Isaac Sim ROS 2 troubleshooting page. --method pixi avoids this entirely."
            } >&2
            if [[ "$ALLOW_NVIDIA_CHANGES" == true ]]; then
                step "Proceeding: --allow-nvidia-driver-changes was given"
            elif [[ -t 0 && -t 1 ]]; then
                reply=""
                printf 'Choose: [i] install anyway, [a] abort (default): ' >&2
                read -r reply
                case "$reply" in
                    i|I) step "Proceeding with the NVIDIA driver changes at the user's request" ;;
                    *) fail "aborted by the user; nothing was installed" ;;
                esac
            else
                fail "NVIDIA driver changes need the user's permission and this session cannot prompt. Nothing was installed. Ask the user, then rerun with --allow-nvidia-driver-changes (install anyway), or use --method pixi. For Lyrical, omit --with-cuda-buffer-backend to skip the optional CUDA buffer backend."
            fi
        fi

        step "Resolving package dependencies for $DISTRO"
        env \
            DEBIAN_FRONTEND="$DEBIAN_FRONTEND" \
            NEEDRESTART_MODE="$NEEDRESTART_MODE" \
            PIP_BREAK_SYSTEM_PACKAGES="$PIP_BREAK_SYSTEM_PACKAGES" \
            rosdep install -i --from-paths "$WS_DIR/src" --rosdistro "$DISTRO" -y "${ROSDEP_EXTRA[@]}"

        # Reload ROS so environment hooks from the newly installed dependencies take effect.
        set +u
        # shellcheck source=/dev/null
        source "$ROS_SETUP"
        set -u

        step "Building $WS_DIR with colcon"
        (
            cd "$WS_DIR"
            colcon build
        )

        printf '\nBuild complete. Source:\n  source %q\n  source %q\n' \
            "$ROS_SETUP" "$WS_DIR/install/local_setup.bash"
        if [[ "$DISTRO" == "$ROS_DISTRO_LYRICAL" ]]; then
            printf 'Native Lyrical on Ubuntu 26.04 uses Python 3.14: do not source it in the Isaac Sim (Python 3.12) terminal; use Pixi or build_ros.sh for interfaces the simulator imports.\n'
        fi
        ;;

    docker)
        if [[ "$ARCH" == "aarch64" ]]; then
            DOCKER_IMAGE="arm64v8/ros:${DISTRO}"
        else
            DOCKER_IMAGE="osrf/ros:${DISTRO}-desktop"
        fi

        if docker image inspect "$DOCKER_IMAGE" >/dev/null 2>&1; then
            step "Using local image: $DOCKER_IMAGE"
        else
            step "Pulling architecture-appropriate image: $DOCKER_IMAGE"
            docker pull "$DOCKER_IMAGE"
        fi

        # The prebuilt Lyrical container has no GPU access; skip the optional CUDA buffer
        # backend (it requires a visible GPU even for CPU endpoints).
        ROSDEP_EXTRA_ARGS=""
        if [[ "$DISTRO" == "$ROS_DISTRO_LYRICAL" ]]; then
            ROSDEP_EXTRA_ARGS="--skip-keys cuda_buffer_backend"
        fi

        # Persistent container (as in the Isaac Sim ROS install guide): build in a named
        # container that is kept afterwards, so the installed dependencies stay available
        # when you reopen it to source and run the workspace. Network settings can only be
        # set when a container is created, so it is created with host networking and the
        # DDS environment up front.
        WS_REAL="$(realpath "$WS_DIR")"
        if docker container inspect "$CONTAINER_NAME" >/dev/null 2>&1; then
            existing_image="$(docker inspect -f '{{.Config.Image}}' "$CONTAINER_NAME")"
            existing_mount="$(docker inspect -f "{{range .Mounts}}{{if eq .Destination \"/${DISTRO}_ws\"}}{{.Source}}{{end}}{{end}}" "$CONTAINER_NAME")"
            if [[ "$existing_image" != "$DOCKER_IMAGE" || "$existing_mount" != "$WS_REAL" ]]; then
                fail "container '$CONTAINER_NAME' already exists with a different image or workspace mount (image: $existing_image, mount: ${existing_mount:-none}). Choose another name with --container-name, or remove it yourself with 'docker rm $CONTAINER_NAME' after confirming it holds nothing you need."
            fi
            step "Reusing existing container '$CONTAINER_NAME'"
            if [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER_NAME")" != "true" ]]; then
                docker start "$CONTAINER_NAME" >/dev/null
            fi
        else
            step "Creating persistent container '$CONTAINER_NAME' from $DOCKER_IMAGE (host networking)"
            docker run -dit --name "$CONTAINER_NAME" --net=host \
                --env="ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}" \
                --env="RMW_IMPLEMENTATION=rmw_fastrtps_cpp" \
                --env="PIP_BREAK_SYSTEM_PACKAGES=1" \
                --volume="${WS_REAL}:/${DISTRO}_ws" \
                "$DOCKER_IMAGE" /bin/bash >/dev/null
        fi

        step "Building the mounted workspace inside '$CONTAINER_NAME'"
        # Run as root for apt/rosdep, then restore host ownership on the bind-mounted
        # workspace so build/install/log are not left root-owned.
        docker exec \
            --env="HOST_UID=$(id -u)" \
            --env="HOST_GID=$(id -g)" \
            "$CONTAINER_NAME" \
            /bin/bash -c "
                set -eo pipefail
                export DEBIAN_FRONTEND=noninteractive
                export NEEDRESTART_MODE=a
                export PIP_BREAK_SYSTEM_PACKAGES=1
                source /opt/ros/${DISTRO}/setup.bash
                set -u
                cd /${DISTRO}_ws
                trap 'chown -R \"\$HOST_UID:\$HOST_GID\" /${DISTRO}_ws' EXIT
                apt-get update
                rosdep update --rosdistro ${DISTRO}
                rosdep install --from-paths src --ignore-src --rosdistro ${DISTRO} -y ${ROSDEP_EXTRA_ARGS}
                colcon build
            "

        printf '\nContainer workspace build complete: %s\n' "$WS_DIR/install"
        printf 'Artifacts under %s are owned by the calling user.\n' "$WS_DIR"
        printf 'The container "%s" is kept (running) with its dependencies installed. Reopen it with:\n' "$CONTAINER_NAME"
        printf '  docker start -ai %s\n' "$CONTAINER_NAME"
        printf '  docker exec -it %s /bin/bash\n' "$CONTAINER_NAME"
        printf 'In each container shell, source ROS and the workspace:\n'
        printf '  source /opt/ros/%s/setup.bash && source /%s_ws/install/local_setup.bash\n' "$DISTRO" "$DISTRO"
        printf 'Optional Fast DDS UDP profile (remote machines/containers): copy your profile into the container, then export it in each shell:\n'
        printf '  docker cp ~/.ros/fastdds.xml %s:/fastdds.xml\n' "$CONTAINER_NAME"
        printf '  export FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds.xml\n'
        printf 'Stop it with: docker stop %s\n' "$CONTAINER_NAME"
        ;;

    custom)
        BUILD_ROS="${REPO_PATH}/build_ros.sh"
        [[ -f "$BUILD_ROS" ]] || fail "custom build entrypoint not found: $BUILD_ROS"

        step "Building Python 3.12 custom-interface workspaces with repository Dockerfiles"
        (
            cd "$REPO_PATH"
            bash ./build_ros.sh -d "$DISTRO" -v "$UBUNTU_VERSION"
        )

        # Lyrical artifacts are per-Ubuntu release (build_ros.sh output layout).
        CUSTOM_OUT="$REPO_PATH/build_ws/lyrical_ubuntu_${UBUNTU_VERSION%.*}"
        printf '\nCustom-interface build complete. Source:\n'
        printf '  source %q\n' "$CUSTOM_OUT/${DISTRO}_ws/install/setup.bash"
        printf '  source %q\n' "$CUSTOM_OUT/isaac_sim_ros_ws/install/local_setup.bash"
        printf 'Before sourcing on the host, review/install native runtime prerequisites:\n'
        printf '  bash %q --print\n' "$CUSTOM_OUT/${DISTRO}_ws/install/install_runtime_dependencies.sh"
        ;;

    pixi)
        [[ -f "$WS_DIR/pixi.toml" ]] || fail \
            "Linux Pixi was requested, but $WS_DIR/pixi.toml does not exist in this repository revision"

        step "Installing Pixi dependencies in $WS_DIR"
        (
            cd "$WS_DIR"
            if [[ "$DISTRO" == "$ROS_DISTRO_LYRICAL" ]]; then
                pixi install --locked
            else
                pixi install --frozen
            fi
            pixi run build
        )
        printf '\nPixi build complete. Use commands through pixi run or pixi shell in %s.\n' "$WS_DIR"
        if [[ "$DISTRO" == "$ROS_DISTRO_LYRICAL" ]]; then
            printf 'If this checkout previously used the source-bootstrap workflow, run: pixi run clean, then pixi run build\n'
        fi
        ;;
    *)
        fail "unsupported workspace method after validation: $METHOD"
        ;;
esac
