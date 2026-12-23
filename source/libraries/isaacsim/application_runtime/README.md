# Isaac Sim application runtime

This package supplies the pinned Electron runtime and an optional Linux texture bridge for Isaac Sim
applications.

- [Documentation](docs/index.rst)
- [Development](docs/development.rst)

## Ubuntu sandbox setup

If Electron fails to start on Ubuntu 24.04 or later, examine the kernel log for an AppArmor denial
for `electron` under `unprivileged_userns`. An administrator can grant user namespaces for the exact
executable path printed in the launcher's error. Replace `/absolute/path/to/electron` below:

```bash
electron_executable="/absolute/path/to/electron"
cat > /tmp/isaacsim-electron.apparmor <<EOF
abi <abi/4.0>,
include <tunables/global>
profile isaacsim-electron "${electron_executable}" flags=(unconfined) {
    userns,
}
EOF
apparmor_parser --skip-kernel-load --skip-read-cache /tmp/isaacsim-electron.apparmor
sudo install -o root -g root -m 0644 /tmp/isaacsim-electron.apparmor /etc/apparmor.d/isaacsim-electron
sudo apparmor_parser --replace /etc/apparmor.d/isaacsim-electron
```

Retry the application. This profile keeps Chromium's sandbox and applies to all code run through
that Electron executable. Direct JavaScript `launch.cjs` invocations can select an alternate path
with `ISAACSIM_ELECTRON_EXECUTABLE`. Python desktop launches select the bundled runtime instead.
Always use the path printed by the failing launch. The normal build does not install system policy
or change the SUID helper's ownership.

See [Set up the Electron runtime](docs/setup.rst) for the full procedure, including how to locate
the executable in an installed wheel.
