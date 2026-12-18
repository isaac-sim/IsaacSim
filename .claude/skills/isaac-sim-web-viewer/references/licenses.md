# Permitted downloads and licenses

This skill may fetch **only** NVIDIA-published artifacts already used by Isaac Sim Docker Compose web viewer. Do **not** download extra software on the host or into the web-viewer image.

**Allowed**

| What | Source | License |
|---|---|---|
| Isaac Sim container | `nvcr.io/nvidia/isaac-sim:<tag>` only | NVIDIA Isaac Sim EULA (not this skill's Apache-2.0) |
| Web-viewer base image | `nvcr.io/nvidia/base/ubuntu:resolute-20261024.1` (Dockerfile `FROM`) | NGC Ubuntu base, same as Isaac Sim `tools/docker/web-viewer/Dockerfile` |
| Web-viewer scaffold | NVIDIA npm `@nvidia/create-ov-web-rtc-app@2.3.1` from `edge.urm.nvidia.com` … `omniverse-client-npm` | NVIDIA Omniverse client packages |
| Web-viewer streaming library | NVIDIA npm `@nvidia/ov-web-rtc@6.8.2`, matching the product Dockerfile | NVIDIA Omniverse client packages |
| Web-viewer Node.js | NodeSource Node 22 **inside the image build only**, matching that product Dockerfile | Do not add packages beyond the product file |
| Tag lookup | NGC catalog tags page via `scripts/resolve_ngc_isaac_sim_image.py` | NVIDIA catalog HTML |

Scripts refuse any `--image` that is not `nvcr.io/nvidia/isaac-sim:<tag>`.

**Forbidden (stop; do not install a workaround)**

- Host `apt-get` / `yum` / `dnf` / `pip` / `npm` / `npx` / `conda` / `snap`
- `curl | bash` or `wget` installers on the host
- Docker Hub, GHCR, Quay, or public images (`ubuntu:`, `node:`, `nginx:`, …)
- Installing Chromium, Chrome, Node.js, git, or other tools on the host
- `git clone` of third-party software
- Extra apt/npm lines in `docker/web-viewer/Dockerfile`
- Treating Isaac Sim as Apache-2.0. This skill is Apache-2.0; the simulator is not.

**EULA (mandatory before pull)**

Present the terms for the selected image and wait for an explicit yes:

For Isaac Sim 6.3.0, present the links below. For other tags, use the license links from the matching release instead.

- [NVIDIA Software License Agreement](https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/)
- [Product-Specific Terms for NVIDIA AI Products](https://www.nvidia.com/en-us/agreements/enterprise-software/product-specific-terms-for-ai-products/)
- [NVIDIA Isaac Sim Asset License](https://docs.isaacsim.omniverse.nvidia.com/6.3.0/common/license-isaac-sim-asset.html)

> Running Isaac Sim in Docker sets `ACCEPT_EULA=Y` on your behalf. Do you accept the governing terms above? (yes/no)

If no, stop. Do not pull, build, or `compose up`. Dry-run, preflight, and NGC catalog tag lookup may run without this yes.
