# Troubleshooting

| Error / symptom | Cause | Solution |
|---|---|---|
| `pull access denied` for `nvcr.io/nvidia/isaac-sim` | Not logged in to NGC | Operator must `docker login nvcr.io` locally (do not paste the key into chat), then retry compose |
| `ASK_USER_IMAGE_TAG` / `manifest unknown` | NGC tag does not exist | Stop. Check the live NGC tags page and ask the operator for a published tag. Do not compose up. |
| Web viewer never becomes healthy | Isaac Sim still starting or GPU/EULA issue | `docker compose -p isim logs isaac-sim`; wait for `Isaac Sim Full Streaming App is loaded` |
| URL given before stream is ready | Agent printed the URL on web-viewer healthy / AppReady | Wait for `Isaac Sim Full Streaming App is loaded`, then intimate the operator with the URL |
| Browser connects but black screen / WAITING FOR STREAM | Media host or proxy endpoint does not match the baked client settings | Same-machine browser → `http://127.0.0.1:8210`. Remote browser → `--host auto --public-url https://<proxy-host>` and rebuild. Verify HTTPS page forwarding, WSS signaling forwarding, and UDP media reachability. Close extra tabs. |
| `NVST_R_BUSY` in isaac-sim logs | A second browser tab tried to connect | Close the extra tab. Only one stream client is allowed. |
| Hub warnings / compose Hub errors after a prior test | Stale Hub container | Restart the Hub container from Hub Workstation Cache, then retry Docker Compose |
| Permission errors on `~/docker/isaac-sim` | Mounts not writable by container uid 1234 | `setfacl` on `~/docker/isaac-sim` (see workflow). If `setfacl` is missing, install the `acl` package — do not `chmod a+rwX`. Do not follow `ISAAC_SIM_DATA` symlinks. Use `chown -R 1234:1234` only if that is not enough. Do not chmod `~/docker` or `~/.cache/ov`. |
| Clipboard (Ctrl+C/V) not working | The page is not a secure context or WSS proxy is missing | Open Chromium on the Isaac Sim host at `http://127.0.0.1:8210`, or use the configured remote HTTPS/WSS proxy. Do not enable Chrome insecure-origin flags. See `references/browser.md`. |
