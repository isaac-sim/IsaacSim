# Keyboard shortcuts and clipboard

| Action | Windows / Linux | Mac |
|---|---|---|
| Copy / paste | Ctrl+C / Ctrl+V | Ctrl+C / Ctrl+V |
| Refresh the browser page | F5 or Ctrl+R | Fn+F5 or Cmd+R |
| Maximize viewport in Isaac Sim | F7 | Fn+F7 |
| Toggle browser fullscreen | F11 | Shift+Fn+F11 |
| Open DevTools | F12 | Fn+F12 or Cmd+Option+I |

The browser Clipboard API requires a [secure context](https://developer.mozilla.org/en-US/docs/Web/Security/Secure_Contexts). `http://127.0.0.1:8210` on this machine is a secure context; use Chromium **on the Isaac Sim host** when clipboard forwarding matters.

Local access uses HTTP and WebSocket only on loopback. Remote access uses an operator-managed HTTPS proxy for the page and a WSS proxy for signaling. The Compose web-viewer service binds its HTTP backend to `127.0.0.1`; the proxy must forward page requests there and WebSocket upgrades to `ISAACSIM_HOST:ISAACSIM_SIGNAL_PORT` (default TCP 49100). Build the web client with `ISAACSIM_SIGNALING_HOST` set to the certificate-covered proxy hostname, `ISAACSIM_WSS_PORT` set to the proxy's TLS port, and `ISAACSIM_FORCE_WSS=true`. The launcher derives these values from `--public-url https://<proxy-host>`. Block remote access to direct viewer HTTP and Kit signaling TCP ports. WebRTC media uses `ISAACSIM_STREAM_PORT` (default UDP 47998) with DTLS/SRTP encryption. The proxy and its valid certificate are managed by the operator; this Compose stack does not provide authentication, so do not expose it to the public Internet without additional access controls.

Do not work around browser security with `chrome://flags/#unsafely-treat-insecure-origin-as-secure`; that flag treats an unauthenticated HTTP origin as secure and weakens an important browser boundary.
