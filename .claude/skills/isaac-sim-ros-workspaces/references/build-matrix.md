# Isaac Sim ROS Workspaces Build Matrix

This matrix contains supported workspace build paths only. It intentionally omits Ubuntu 22.04,
Humble, deprecated WSL2, and unsupported distro/platform combinations.

## Build methods

| Method | Selection | ROS source | Build command | Output |
|---|---|---|---|---|
| Pixi | Lyrical default; Windows default; explicit Linux Jazzy | Pixi/RoboStack (Python 3.12) | Lyrical: `pixi install --locked`, then `pixi run build`; Jazzy: `pixi install --frozen`, then `pixi run build` | `<distro>_ws/install` |
| Native | Jazzy on Ubuntu 24.04 with `/opt/ros/jazzy/setup.bash`; Lyrical on Ubuntu 26.04 only with explicit `--method native` | Existing host installation | `rosdep install` (Lyrical adds `--skip-keys cuda_buffer_backend`), re-source ROS, then `colcon build` | `<distro>_ws/install` |
| Docker | Jazzy without native ROS, or explicit `--method docker` | Prebuilt ROS container image (persistent container `ros_ws_docker`) | `rosdep install` and `colcon build` inside the kept container (Lyrical adds `--skip-keys cuda_buffer_backend`) | `<distro>_ws/install` |
| Custom (Lyrical only) | Lyrical custom interfaces, Python 3.12, or `build_ros.sh` | Repository Dockerfiles | `./build_ros.sh -d lyrical -v <24.04\|26.04>` | `build_ws/lyrical_ubuntu_<24\|26>/...` |

The Docker and Custom methods both require Docker, but are not interchangeable. Docker mounts
one workspace into a prebuilt ROS image. Custom builds the repository's Python 3.12 ROS image
and workspaces from its Dockerfiles.

## Platform support

Only Ubuntu 24.04, Ubuntu 26.04 (x86_64 and aarch64) and Windows 11 x64 are covered, with ROS 2
Jazzy or Lyrical. Ubuntu 22.04, Humble, and WSL2 are not supported.

| Host | Distro | Pixi | Native | Docker | Custom |
|---|---|---:|---:|---:|---:|
| Ubuntu 24.04 x86_64 / aarch64 | Jazzy (default) | Explicit only | Yes (default if installed) | Yes | No |
| Ubuntu 24.04 x86_64 / aarch64 | Lyrical | Yes (default) | No | Yes | Yes |
| Ubuntu 26.04 x86_64 / aarch64 | Lyrical (default) | Yes (default) | Yes (builds against `/opt/ros/lyrical`; Python 3.14, see note) | Yes | Yes |
| Ubuntu 26.04 x86_64 / aarch64 | Jazzy | No | No | No | No |
| Windows 11 x64 | Jazzy (default) | Yes (default) | No | No | No |
| Windows 11 x64 | Lyrical | Yes | No | No | No |

Jazzy is rejected on Ubuntu 26.04. Native Lyrical is rejected on Ubuntu 24.04. Use Pixi or
Docker there.

Native builds work the same way for Jazzy on 24.04 and Lyrical on 26.04 (`rosdep` plus `colcon`
against `/opt/ros/<distro>`). The difference is the Python version of the result: native Jazzy
is Python 3.12 and can be sourced in the Isaac Sim terminal, while native Lyrical on 26.04 is
Python 3.14 and must not be sourced there. Interfaces that Isaac Sim must import should come
from the Pixi or Docker (`build_ros.sh`) Lyrical build.

## Docker images

| Distro | x86_64 | aarch64 |
|---|---|---|
| Jazzy | `osrf/ros:jazzy-desktop` | `arm64v8/ros:jazzy` |
| Lyrical | `osrf/ros:lyrical-desktop` | `arm64v8/ros:lyrical` |

The setup script detects architecture and reuses a local image when present; it pulls only when
the selected image is missing. Lyrical images provide native Lyrical (Ubuntu 26.04) inside the
container and run on Ubuntu 24.04 hosts.

## Prerequisites by method

### Native

- Matching ROS setup file exists.
- The script checks existing workspace build tools before requesting sudo:
  - `python3-rosdep`
  - `python3-colcon-common-extensions`
  - `build-essential`
- If all tools and rosdep sources are present, apt and sudo are skipped.
- If anything is missing, an interactive terminal or pre-authenticated/passwordless sudo is
  required. A non-interactive session exits with exact remediation commands instead of hanging.
- The script initializes/updates rosdep and resolves dependencies declared in `src`.
- Native rosdep/apt runs with `DEBIAN_FRONTEND=noninteractive`, `NEEDRESTART_MODE=a`, and
  `PIP_BREAK_SYSTEM_PACKAGES=1` so agent sessions do not hit whiptail dialogs or PEP 668 pip
  blocks.

### Docker

- Docker CE is already installed.
- Docker daemon is running.
- `docker info` succeeds for the current user.
- Repository submodules are initialized on the host before the container starts.
- The container stays root for apt/rosdep/colcon, then restores the bind-mounted workspace
  ownership to the calling user so `build`/`install`/`log` do not remain root-owned.
- The build runs in a persistent container named `ros_ws_docker` (`--container-name` to change
  it), created with `--net=host`, `ROS_DOMAIN_ID` (default 0) and
  `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`. It is kept after the build so installed dependencies
  survive; reopen with `docker start -ai` or `docker exec -it`.
- An existing container with the same name is reused only if its image and workspace mount
  match; otherwise the script stops. It never removes a container.
- No Fast DDS profile is mounted; the script prints `docker cp` and
  `export FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds.xml` for the user to apply.

The skill does not install Docker. A failed Docker gate must stop before pulling an image.

### Custom interfaces

- Lyrical only, on Ubuntu 24.04 or 26.04; `-v` is taken from the host. Jazzy on Ubuntu 24.04
  already uses Python 3.12, so Jazzy custom interfaces go in `jazzy_ws/src` and use the native
  (or Pixi) build instead.
- Docker passes the same gate as the Docker method.
- The cloned repository contains executable `build_ros.sh`.
- Lyrical outputs include `install_runtime_dependencies.sh`; review it with `--print` before
  sourcing the artifacts on the host. The underlay is `<distro>_ws/install/setup.bash`; the
  overlay is `isaac_sim_ros_ws/install/local_setup.bash`.

### Windows Pixi

- Windows 11 x64, build 22000 or newer.
- `winget` available.
- MSVC Build Tools 2022 with the C++ workload already installed.
- Git and Pixi are installed by the script through `winget` when absent.
- Pixi 0.68.0 or newer for Jazzy, 0.72.0 or newer for Lyrical.
- Selected workspace (`jazzy_ws` or `lyrical_ws`) contains `pixi.toml`.
- The checkout defaults to the short path `C:\ros_ws` because longer paths (for example
  `C:\IsaacSim-ros_workspaces`) can hit the Windows object-path limit during the build. The
  script warns for `-RepoPath` values longer than 16 characters. The workspace ends up in
  `C:\ros_ws\<distro>_ws`, and the script prints that location when it finishes.
- Lyrical: build from an x64 Native Tools Command Prompt for VS 2022.

### Linux Pixi

- Default for Lyrical; explicit request for Jazzy.
- Ubuntu 24.04 selects Jazzy and Ubuntu 26.04 selects Lyrical unless `--distro` overrides it.
- Pixi 0.68.0 or newer (Jazzy) or 0.72.0 or newer (Lyrical). Official Pixi binary is downloaded
  from GitHub releases and verified with the published `.sha256` sidecar when Pixi is absent.
- Existing source-bootstrap Lyrical checkouts must run `pixi run clean` before the first build.
- Selected workspace contains `pixi.toml`.
