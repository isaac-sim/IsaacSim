# Testing Docker Compose (Isaac Sim + Web Viewer)

Manual test procedures for verifying the Docker Compose deployment and web viewer functionality.

## Tested Configurations

**Isaac Sim host (server):**

| Platform | GPU |
| -------- | --- |
| Ubuntu 24.04 (x86_64) | NVIDIA RTX 6000 Ada |
| DGX Spark | NVIDIA Blackwell |

**Web viewer client (browser):**

| OS | Browser |
| -- | ------- |
| Windows 11 | Chrome |
| Ubuntu 24.04 | Chrome |
| macOS | Chrome |

## Prerequisites

- Docker and NVIDIA Container Toolkit installed on the host
- Isaac Sim Docker image available (locally built or prebuilt NGC image)
- Google Chrome on the client machine

## 1. Deploy the stack

```bash
cd tools/docker
docker compose -p isim -f docker-compose.yml up --build -d
```

- **First run**: builds the `web-viewer` image (Node/Vite), then starts Isaac Sim and the web viewer.
- The Isaac Sim health check waits for the `App is loaded.` message in the logs before starting the web viewer. The health check has a 180-second startup grace period; this is not a maximum application startup time.

To use a prebuilt NGC image instead of building locally:

```bash
ISAAC_SIM_IMAGE=nvcr.io/nvidia/isaac-sim:6.3.0 docker compose -p isim -f docker-compose.yml up --build -d
```

## 2. Check status and get the web viewer URL

```bash
docker compose -p isim logs web-viewer
```

Open the local URL shown in the logs (e.g. `http://127.0.0.1:8210`) in Chromium on the Isaac Sim host. Remote access requires the HTTPS/WSS proxy described in [Cloud Deployment](README.md#cloud-deployment-aws-gcp-azure); keep the direct viewer and signaling TCP ports closed to remote clients.

## 3. Verify streaming

1. Open the web viewer URL in Chrome/Edge.
2. Wait for the stream to connect (the "WAITING FOR STREAM..." message should disappear).
3. You should see the Isaac Sim viewport with the default stage.
4. Verify you can interact with the viewport (mouse orbit, pan, zoom).

### Newton streaming check

Using an image that supports `ISAACSIM_PHYSICS_ENGINE` and contains the
standard streaming application with Newton available, start the stack with `ISAACSIM_PHYSICS_ENGINE=newton`.
Use the host IP reachable from the client for `ISAACSIM_HOST`.

Verify that the viewport physics-engine selector shows Newton, then play a
simple Newton-compatible falling-body scene and confirm motion in the stream.
Stop and play again to check that simulation resumes. Repeat with
`ISAACSIM_PHYSICS_ENGINE=physx` to verify the existing streaming mode. Use one
stack at a time when retaining the default ports.

Run the isolated entrypoint and readiness health-check tests without a GPU or container:

```bash
python3 -m unittest discover -s tools/docker/tests -v
```

### Runtime UID/GID checks

Run the opt-in container tests with a locally cached Ubuntu test base. They build
an isolated fixture without network access and exercise the production UID
entrypoint, numeric account collisions, privilege dropping, scoped ownership,
bind-mount persistence, path redirection failures, and signal propagation:

```bash
ISAACSIM_DOCKER_UID_TESTS=1 python3 -m unittest discover -s tools/docker/tests -v
```

The default fixture base is `nvcr.io/nvidia/base/ubuntu:resolute-20261024.1`.
Set `ISAACSIM_DOCKER_UID_BASE` to select another cached compatible Ubuntu base.
These tests use launcher fixtures; they do not prove that the packaged GPU
application or WebRTC stream works.

For a built candidate image, repeat the GUI and streaming procedures as a host
user whose UID differs from 1234, using the
[host-user launch instructions](README.md#run-as-your-host-user). Verify that the
application process runs with the requested UID/GID, mounted files retain host
ownership, and cache/config/log state persists after restart. Record the
entrypoint's ownership-setup time with a fresh and an existing cache. Check that
unrelated installation files retain their original ownership. The readiness
health command runs separately as Docker's configured user; a healthy result
alone does not establish the application's UID or successful streaming.

## 4. Keyboard shortcut tests

Focus the stream area (click inside the viewer), then verify each shortcut:

| Test | Windows / Linux | Mac | Expected |
| ---- | --------------- | --- | -------- |
| Copy / paste | **Ctrl+C** / **Ctrl+V** | **Ctrl+C** / **Ctrl+V** | Clipboard works between host and Isaac Sim (requires [secure context setup](README.md#troubleshooting)) |
| Refresh page | **F5** | **Fn+F5** or **Cmd+R** | Page reloads, stream reconnects |
| Maximize viewport | **F7** | **Fn+F7** | Isaac Sim viewport maximizes (no caret-browsing dialog) |
| Fullscreen | **F11** | **Shift+Fn+F11** | Browser toggles fullscreen; press again to exit |
| Open DevTools | **F12** | **Fn+F12** or **Cmd+Option+I** | DevTools panel opens |
| Open Console | **Ctrl+Shift+J** | **Cmd+Option+J** | Console panel opens |

If any shortcut is captured by the stream instead of the browser, the keyboard patch in `web-viewer/Dockerfile` may need updating. Rebuild the image after changes:

```bash
docker compose -p isim -f docker-compose.yml up --build -d
```

## 5. Multi-instance test

Deploy two instances on separate GPUs with different ports:

```bash
# Instance 1 on GPU 0
GPU_DEVICE=0 ISAACSIM_SIGNAL_PORT=49100 WEB_VIEWER_PORT=8210 \
ISAAC_SIM_DATA=~/docker/isaac-sim-1 \
  docker compose -p isim1 -f docker-compose.yml up --build -d

# Instance 2 on GPU 1
GPU_DEVICE=1 ISAACSIM_SIGNAL_PORT=49200 WEB_VIEWER_PORT=8211 \
ISAAC_SIM_DATA=~/docker/isaac-sim-2 \
  docker compose -p isim2 -f docker-compose.yml up --build -d
```

Verify each instance sees only its assigned GPU:

```bash
docker exec isim1-isaac-sim-1 nvidia-smi -L   # GPU 0 only
docker exec isim2-isaac-sim-1 nvidia-smi -L   # GPU 1 only
```

Open both URLs and confirm independent streams.

## 6. Tear down

```bash
# Single instance
docker compose -p isim -f docker-compose.yml down

# Multi-instance
docker compose -p isim1 -f docker-compose.yml down
docker compose -p isim2 -f docker-compose.yml down
```
