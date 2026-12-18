---
name: isaac-sim-ros-workspaces
description: "Clone, configure, or build IsaacSim-ros_workspaces using native ROS, Docker, custom interfaces, or Pixi. Use only for Isaac Sim ROS workspace requests, not generic workspace setup."
license: Apache-2.0
metadata:
  author: Krishna Patil <info@nvidia.com>
---

# Isaac Sim ROS Workspaces

## Purpose

Build the [IsaacSim-ros_workspaces](https://github.com/isaac-sim/IsaacSim-ros_workspaces)
repository and install its workspace dependencies. This skill never installs a public ROS 2
distribution.

Use this skill for requests to clone, configure, or build `jazzy_ws` or `lyrical_ws` (Isaac Sim 6.3 and later),
including native colcon, Docker container, Python 3.12 custom-interface, and Pixi workflows.

Require Isaac Sim context together with ROS workspace setup/build intent. A generic request such
as “set up a workspace” must not trigger this skill.

Do not use it for ROS 2 bridge graphs, topics, Nav2, or namespacing; use
`isaac-sim-ros2-bridge` for those tasks.

## Security

This skill installs build tooling and clones/builds a ROS workspace on the developer machine.
That is intentional.

- **Privilege**: native builds may call `sudo` for missing apt packages or one-time `rosdep init`
  only after dependency checks. Prefer an interactive terminal or pre-authenticated credentials.
- **Clean reclone**: `--clean-reclone` / `-CleanReclone` deletes a resolved git checkout after
  refusing unsafe paths (filesystem root, home directory, reparse points). On a TTY the script
  prints the exact path and requires typing `y` before deletion; non-interactive runs also need
  `--yes-i-know` / `-YesIKnow`. Confirm the target path before enabling clean reclone.
- **Pixi**: when missing, Linux `--method pixi` downloads the official GitHub release
  binary for the host arch and verifies its `.sha256` sidecar with `sha256sum` before
  installing to `~/.pixi/bin`. It does not run a remote shell installer.
- **Docker**: the build runs in a persistent named container (`ros_ws_docker`, override with
  `--container-name`) created with `--net=host`, `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`,
  as in the install guide. It is kept after the build; the script never removes or recreates an
  existing container.

## Prerequisites

- Ubuntu 24.04 or 26.04 on `x86_64`/`aarch64`, or Windows 11 x64.
- Git available on the host.
- Native Linux builds (Jazzy on 24.04, Lyrical on 26.04): matching ROS 2 already installed (or pass `--ros-setup`). The script
  checks build tools first and uses sudo only for missing packages or one-time `rosdep init`.
- Docker/custom builds: Docker CE installed, daemon running, and current-user access.
- Windows Pixi: MSVC Build Tools 2022 with Desktop development with C++; `winget` available.
- Pixi version: 0.68.0 or newer for Jazzy, 0.72.0 or newer for Lyrical (both scripts check).
- Linux Pixi: selected workspace must contain `pixi.toml`. Pixi is auto-installed from the
  official GitHub release (checksum-verified) when absent.

If Docker is missing or inaccessible, stop. Do not install Docker automatically. Tell the user
to install Docker CE, start its daemon, add their user to the `docker` group, then re-login or
run `newgrp docker` and retry.

## Supported configurations

| Platform | Configuration | Default method |
|---|---|---|
| Ubuntu 24.04, x86_64/aarch64 | ROS 2 Jazzy (default) | Native when installed; otherwise Docker |
| Ubuntu 24.04, x86_64/aarch64 | ROS 2 Lyrical | Pixi (Docker or `build_ros.sh` also supported; no native) |
| Ubuntu 26.04, x86_64/aarch64 | ROS 2 Lyrical (default) | Pixi (Docker, `build_ros.sh` and native also supported) |
| Ubuntu 24.04 or 26.04 | Lyrical Python 3.12 custom interfaces | Repository `build_ros.sh -d lyrical -v <ubuntu>` |
| Ubuntu 24.04 | Jazzy custom interfaces | Native build (host is already Python 3.12); add packages to `jazzy_ws/src` |
| Windows 11 x64 | ROS 2 Jazzy (default) or Lyrical | Pixi |

Only Jazzy and Lyrical are supported. Humble and Ubuntu 22.04 are not part of IsaacSim-ros_workspaces
anymore and must stop with a clear message, as must Jazzy on Ubuntu 26.04, native Lyrical on
Ubuntu 24.04, and deprecated WSL2.

Native Lyrical on Ubuntu 26.04 builds like native Jazzy on 24.04, but its result uses Python 3.14
while Isaac Sim uses Python 3.12: do not source it in the Isaac Sim terminal. Use Pixi or the
Docker `build_ros.sh` build for interfaces the simulator must import. Before `rosdep -y`, the script previews the exact apt transaction with `apt-get --simulate`
and warns, then asks the user, if APT would remove, upgrade, or newly install any NVIDIA driver
package (see [NVIDIA driver guardrail](#nvidia-driver-guardrail)). Lyrical's simulator-compatible paths are Pixi and the
Docker-built `build_ros.sh` artifacts.

Linux Pixi for Jazzy is available only when the user explicitly asks for it.

See [build matrix](references/build-matrix.md) for prerequisites, images, and outputs. See
[prompt catalog](references/prompt-catalog.md) for routing examples.

## Critical Docker distinction

There are two different Docker-backed workflows. Never substitute one for the other.

### Container workspace build

Use `scripts/setup_ros_workspace.sh --method docker`.

- Trigger: the user says Docker/container, or Jazzy was requested and Linux has no native ROS 2 and no method was given.
- Uses a prebuilt ROS image (`osrf/ros:*` or `arm64v8/ros:*`).
- Creates (or reuses) a persistent container named `ros_ws_docker`, mounts `<distro>_ws`, installs
  package dependencies with `rosdep`, and runs `colcon build` inside it. The container is kept, so
  its installed dependencies are still there when you reopen it (`docker start -ai` or
  `docker exec -it`). It never `docker rm`s an existing container; if the name is taken by a
  container with a different image or mount, it stops and asks for another `--container-name`.
- Both native and Docker builds run plain `colcon build`. Lyrical builds (native and Docker) run rosdep with `--skip-keys cuda_buffer_backend`, as in the install guide: the optional CUDA buffer backend is deferred to the native image buffer tutorial (containers also have no GPU). Jazzy is unaffected.
- Produces `<repo>/<distro>_ws/install`.
- Intended for tutorial packages and external ROS nodes.

### Lyrical custom-interface Python 3.12 build

Use `scripts/setup_ros_workspace.sh --method custom`.

- Trigger: Lyrical plus custom ROS interfaces/messages, Python 3.12, or `build_ros.sh`.
- Lyrical only. Jazzy on Ubuntu 24.04 is already Python 3.12, so `build_ros.sh` adds nothing there;
  the script rejects `--method custom --distro jazzy`. Use native (or Pixi) and put the custom
  packages in `jazzy_ws/src`.
- Calls the cloned repository's `./build_ros.sh -d lyrical -v <ubuntu>` using the host's Ubuntu version (24.04 or 26.04).
- Builds repository Dockerfiles rather than starting a prebuilt ROS desktop image.
- Produces `build_ws/lyrical_ubuntu_<24|26>/{lyrical_ws,isaac_sim_ros_ws}`.
- Intended for generated Python ROS interfaces loaded by Isaac Sim's Python 3.12 runtime.

If a Lyrical prompt mentions both Docker and custom interfaces/Python 3.12, choose `custom`. If it
only says "build the workspace in Docker", choose `docker`.

## Routing

Resolve an explicit user method before inspecting defaults:

1. Lyrical with `custom interfaces`, `custom messages`, `Python 3.12`, or `build_ros.sh` → `custom`.
   Jazzy with the same wording → `native` (or `docker`/`pixi` if requested).
2. Explicit `Docker` or `container` → `docker`.
3. Explicit `Pixi` → `pixi`.
4. Explicit `native` or `colcon using installed ROS` → `native`.
5. Windows with no method → Windows Pixi (Jazzy by default; `-Distro lyrical` for Lyrical).
6. Linux with no method:
   - Lyrical (the default on Ubuntu 26.04) → `pixi`;
   - Jazzy with matching native ROS setup → `native`;
   - Jazzy otherwise → `docker`.

Distro defaults: Ubuntu 24.04 → Jazzy, Ubuntu 26.04 → Lyrical, Windows → Jazzy. Stop on
Jazzy + Ubuntu 26.04 and on native Lyrical + Ubuntu 24.04.

On Linux, let `setup_ros_workspace.sh` perform this detection. It checks the matching
`/opt/ros/<distro>/setup.bash`, or the explicit `--ros-setup` path. Do not use `which ros2` or
`command -v ros2` to conclude ROS is absent: a clean shell can have ROS installed without its
setup file sourced, so the `ros2` command may not yet be on `PATH`.

An internal repository URL, branch, or clone path changes only the clone source—not the build
method.

## NVIDIA driver guardrail

Native builds run `rosdep install -y`. Native Lyrical skips the optional CUDA buffer backend by
default (`--skip-keys cuda_buffer_backend`, as in the install guide), because installing
`ros-lyrical-cuda-buffer-backend` on Ubuntu 26.04 can make APT replace the NVIDIA server-driver
libraries and break `nvidia-smi` with a driver/library version mismatch. Treat the host driver as
protected. The backend is installed only if the user explicitly asks for it with
`--with-cuda-buffer-backend` (native Lyrical only; the flag is rejected for Jazzy).

- Let the script's apt preview run; never bypass it or run `rosdep install -y` by hand to skip it.
- If the preview reports any NVIDIA package change, the script warns and asks. On a terminal it
  prompts: install anyway or abort (default). In an agent session it cannot prompt, so it exits
  without installing anything. Then **ask the user** whether to install anyway, show the listed
  packages, and only afterwards rerun with `--allow-nvidia-driver-changes`, or switch to
  `--method pixi`/Docker, which do not touch host APT. For Lyrical, the simplest safe answer is
  to leave out `--with-cuda-buffer-backend` (the default).
- Never pass `--allow-nvidia-driver-changes` or `--with-cuda-buffer-backend` on your own
  initiative or as a default; they must follow an explicit answer from the user.
- Never run, on your own: `apt upgrade`/`dist-upgrade`, `apt install|remove|purge` of
  `nvidia-*`, `libnvidia-*`, or `cuda-drivers*`, `nvidia-uninstall`, an NVIDIA `.run` installer,
  `apt-mark unhold`, or `--allow-change-held-packages`. Do not reboot the host.
- The documented recovery (driver 595 metapackage, reboot, `apt-get --no-remove install ...`)
  is for the user to decide on and run. Present it, link the ROS 2 troubleshooting section
  "Driver/library version mismatch after installing the Lyrical CUDA buffer backend", and wait.

## Existing checkout policy

Before running a setup script, inspect the target repository path. If a Git checkout already
exists, ask one focused question: reuse the existing checkout, or create a clean clone? State
that a clean clone permanently deletes local and untracked changes.

- If the user chooses reuse, run without a clean flag. Pass the checkout's current branch with
  `--branch` or `-Branch`, or use another repository path when the requested branch differs.
  The scripts warn about a dirty tree and never fetch, pull, switch, reset, or delete it.
- If the user explicitly chooses a clean clone, pass `--clean-reclone` on Linux or
  `-CleanReclone` on Windows. In agent or other non-interactive sessions, also pass
  `--yes-i-know` / `-YesIKnow`. These flags remove only an existing Git checkout after rejecting
  root, home, symbolic-link, and reparse-point paths, then clone the requested URL and branch.
  Interactive terminals still prompt for a typed `y` before deletion.
- If the path exists but is not a Git checkout, stop. Never delete an unrelated occupied path.
- Never infer a clean clone, pass a clean flag automatically, or ask the user to manually
  delete the git checkout.

## Instructions

1. Confirm the request is Isaac Sim ROS workspace setup/build, not bridge/Nav2 work.
2. Resolve method via [Routing](#routing); prefer letting `setup_ros_workspace.sh` auto-detect on Linux.
3. Apply [Existing checkout policy](#existing-checkout-policy) before any clone or clean flag.
4. Run the matching script below; never install public ROS 2 or Docker CE.
5. Report the produced `local_setup.bash` / Pixi workspace path and how to source it.

### Linux auto-selection

```bash
bash skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh
```

The distro defaults to Jazzy on Ubuntu 24.04 and Lyrical on Ubuntu 26.04. Lyrical selects Pixi.
Jazzy prefers native ROS; Docker is selected only when matching native ROS is absent.

### Linux explicit methods

```bash
# Native ROS already installed
bash skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh --method native

# Prebuilt ROS image and mounted workspace
bash skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh --method docker

# Explicit Linux Pixi
bash skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh --method pixi

# Lyrical Python 3.12 custom interfaces (-v taken from the host: 24.04 or 26.04)
bash skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh \
  --method custom --distro lyrical
```

Use an internal mirror or release branch:

```bash
bash skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh \
  --repo-url https://git.example.internal/robotics/IsaacSim-ros_workspaces.git \
  --branch IsaacSim-6.3.0 --repo-path "$HOME/IsaacSim-ros_workspaces"

# Only after the user explicitly chooses a clean clone
bash skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh \
  --repo-path "$HOME/IsaacSim-ros_workspaces" --branch main --clean-reclone --yes-i-know
```

Pass `--ros-setup <path>/install/setup.bash` for a source-built ROS installation.

### Windows Pixi (Jazzy default, Lyrical optional)

Run the skill script with PowerShell `-File`. Do **not** invent separate Bash-wrapped
PowerShell prerequisite one-liners for MSVC, `vswhere`, Git, or Pixi. The `.ps1` already
owns those gates and expands `${env:ProgramFiles(x86)}` correctly.

```powershell
powershell.exe -ExecutionPolicy Bypass -File skills/isaac-sim-ros-workspaces/scripts/setup_pixi_workspace.ps1

powershell.exe -ExecutionPolicy Bypass -File skills/isaac-sim-ros-workspaces/scripts/setup_pixi_workspace.ps1 `
  -RepoUrl "https://git.example.internal/robotics/IsaacSim-ros_workspaces.git" `
  -Branch "IsaacSim-6.3.0"

# Lyrical workspace
powershell.exe -ExecutionPolicy Bypass -File skills/isaac-sim-ros-workspaces/scripts/setup_pixi_workspace.ps1 -Distro lyrical

# Only after the user explicitly chooses a clean clone
powershell.exe -ExecutionPolicy Bypass -File skills/isaac-sim-ros-workspaces/scripts/setup_pixi_workspace.ps1 `
  -RepoPath "C:\ros_ws" -Branch main -CleanReclone -YesIKnow
```

On Windows the checkout defaults to the short path `C:\ros_ws` (not `C:\IsaacSim-ros_workspaces`):
longer paths can hit the Windows object-path limit during the build. Keep any custom `-RepoPath`
short. When the script finishes it prints the checkout, the workspace
(`C:\ros_ws\<distro>_ws`) and the `install` folder; always report that location to the user.

Use `-SkipBuild` when you only need the script's prerequisite and clone/prepare steps.
If a manual path probe is unavoidable, use the literal
`C:\Program Files (x86)\Microsoft Visual Studio\Installer\vswhere.exe` path. Never conclude
MSVC is missing from a single-quoted `${env:ProgramFiles(x86)}` string; PowerShell does not
expand variables inside single quotes.

## Examples

| User request | Method | Command |
|---|---|---|
| Jazzy already installed on Ubuntu 24.04 | Native | `bash skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh --method native` |
| ROS not installed; build the tutorial workspace | Docker | `bash skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh --method docker` |
| Ubuntu 26.04, no method given | Pixi (Lyrical) | `bash skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh` |
| Lyrical custom messages for Isaac Sim Python 3.12 | Custom | `bash skills/isaac-sim-ros-workspaces/scripts/setup_ros_workspace.sh --method custom --distro lyrical` |
| Set up the workspace on Windows 11 | Pixi (Jazzy; add `-Distro lyrical` for Lyrical) | `powershell.exe -ExecutionPolicy Bypass -File skills/isaac-sim-ros-workspaces/scripts/setup_pixi_workspace.ps1` |

More routing cases live in [prompt catalog](references/prompt-catalog.md).

## Source built artifacts

Native:

```bash
source /opt/ros/<distro>/setup.bash
source <repo>/<distro>_ws/install/local_setup.bash
```

Container builds are sourced inside the kept container, which already has the dependencies:

```bash
docker start -ai ros_ws_docker        # or: docker exec -it ros_ws_docker /bin/bash
source /opt/ros/<distro>/setup.bash && source /<distro>_ws/install/local_setup.bash
```

For a Fast DDS UDP profile, copy it in and export it in each shell (the script prints these):

```bash
docker cp ~/.ros/fastdds.xml ros_ws_docker:/fastdds.xml
export FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds.xml
```

Custom-interface builds use:

```bash
source <repo>/build_ws/lyrical_ubuntu_<24|26>/lyrical_ws/install/setup.bash
source <repo>/build_ws/lyrical_ubuntu_<24|26>/isaac_sim_ros_ws/install/local_setup.bash
```

Pixi commands run through `pixi run` or inside `pixi shell`.

## Limitations

- Does not install public ROS 2 distributions or Docker CE.
- Does not support deprecated WSL2 or unsupported distro/platform pairs.
- Supported hosts: Ubuntu 24.04, Ubuntu 26.04, Windows 11 x64. Distros: Jazzy and Lyrical only.
- Jazzy is not supported on Ubuntu 26.04; native Lyrical is not supported on Ubuntu 24.04.
- Native Lyrical (Ubuntu 26.04) is Python 3.14: do not source it in the Isaac Sim (Python 3.12) terminal; use Pixi or `build_ros.sh` for interfaces the simulator imports.
- Lyrical custom-interface builds require Docker; `--method custom` is Lyrical-only.
- Linux Pixi fails if the selected workspace has no `pixi.toml`; Pixi older than 0.68.0 (Jazzy) or
  0.72.0 (Lyrical) is rejected.

## Troubleshooting

| Error / symptom | Cause | Solution |
|---|---|---|
| Docker command missing | Docker CE not installed | Install Docker CE and retry |
| Cannot reach Docker daemon | Daemon stopped or broken | Start Docker and verify `docker info` |
| Docker permission denied | User not in docker group | Add user to `docker` group, re-login or run `newgrp docker` |
| `AMENT_TRACE_SETUP_FILES: unbound variable` | `set -u` was active while sourcing ROS setup | Use this skill's scripts; they source ROS with nounset disabled, then re-enable it |
| Root-owned Docker `build`/`install`/`log` | Older runs wrote artifacts as root inside the container | Rerun this skill's Docker method; it chowns the mounted workspace back to the caller even if the build fails |
| Container name `ros_ws_docker` already exists with a different image/mount | A previous run used another distro, image, or workspace path | Use `--container-name <other>`; do not `docker rm` it without the user's approval |
| `Failed to open terminal` / whiptail during rosdep | apt/debconf tried to show an interactive dialog in a non-interactive session | Use this skill's native script; it sets `DEBIAN_FRONTEND=noninteractive` and `NEEDRESTART_MODE=a` |
| rosdep pip fails with PEP 668 / `break-system-packages` | Python ≥3.11 blocks system-wide pip installs | Use this skill's scripts; they set `PIP_BREAK_SYSTEM_PACKAGES=1` for native and Docker rosdep |
| Native ROS setup missing | Matching ROS not installed | Use Docker (Jazzy), or Pixi (Lyrical), or provide `--ros-setup` for an existing source build |
| `sudo` cannot prompt | Native dependency or rosdep setup is missing in a non-interactive session | Run the printed install commands or `sudo -v` in an interactive terminal, then retry |
| Native build: warning "would change NVIDIA driver packages" | On Ubuntu 26.04 (Lyrical), `ros-lyrical-cuda-buffer-backend` can make APT replace the NVIDIA server-driver libraries (`nvidia-smi` then reports a driver/library version mismatch) | Nothing is installed until the user chooses. Keep the driver with `--method pixi` (or leave out `--with-cuda-buffer-backend` on Lyrical), or follow "Driver/library version mismatch after installing the Lyrical CUDA buffer backend" in the Isaac Sim ROS 2 troubleshooting page |
| `pixi.toml` missing | Repo revision lacks Pixi project | Use native/Docker, or select a revision with Pixi support |
| Pixi older than required | Pixi below 0.68.0 (Jazzy) or 0.72.0 (Lyrical) | `pixi self-update` (or `winget upgrade prefix-dev.pixi`), then retry |
| Lyrical Pixi: stale `build`/`install` or `.ros` from source bootstrap | Existing checkout predates the RoboStack workflow | Run `pixi run clean` from `lyrical_ws`, then `pixi run build` |
| Existing checkout branch differs | Requested branch does not match the checkout | Ask whether to reuse its branch, use another path, or clean-reclone; never switch or delete automatically |
| Existing path is not a Git checkout | Target path is occupied by unrelated content | Stop and ask for another repository path; never delete it |
| False "MSVC missing" from agent probe | Bash-wrapped PowerShell used a single-quoted `${env:ProgramFiles(x86)}` path | Ignore that probe; run `setup_pixi_workspace.ps1` with `-File`, or check the literal `C:\Program Files (x86)\...` path |
| Windows MSVC check fails | C++ Build Tools missing | Install VS 2022 Build Tools with Desktop development with C++ |
| `colcon` finds no packages | Submodules not initialized | Ensure repository submodules initialized successfully |

## Available Scripts

| Script | Purpose | Arguments |
|---|---|---|
| `scripts/setup_ros_workspace.sh` | Clone and build IsaacSim-ros_workspaces on Linux (native, docker, custom, or pixi) | `--method`, `--distro`, `--repo-url`, `--repo-path`, `--branch`, `--ros-setup`, `--clean-reclone`, `--yes-i-know`, `--skip-build`, `--container-name`, `--allow-nvidia-driver-changes`, `--with-cuda-buffer-backend` |
| `scripts/setup_pixi_workspace.ps1` | Clone (default `C:\ros_ws`) and build the Jazzy (default) or Lyrical workspace with Pixi on Windows 11 x64 | `-RepoUrl`, `-RepoPath`, `-Branch`, `-Distro`, `-CleanReclone`, `-YesIKnow`, `-SkipBuild` |

## Running scripts

From agent runtimes that expose skill execution helpers, invoke helpers with `run_script()`:

```python
run_script("scripts/setup_ros_workspace.sh", args=["--help"])
```

```python
run_script("scripts/setup_pixi_workspace.ps1", args=[])
```

From a shell, run the helpers directly with `bash` (Linux) or PowerShell (Windows). These scripts
do not require a built Isaac Sim tree.
