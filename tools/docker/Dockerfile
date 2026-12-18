ARG TARGETARCH

FROM nvcr.io/nvidia/omniverse/hub_workstation_cache:2.4.0 AS hub-cache
FROM --platform=linux/amd64 nvcr.io/nvidia/omniverse/ov-base-ubuntu26-x86_64:1.0.2@sha256:5cc42af425142cc03779b4c5df7d46203990768bf05b91f0f176af6ed08861db AS base-amd64
FROM --platform=linux/arm64 nvcr.io/nvidia/omniverse/ov-base-ubuntu26-aarch64:1.0.2@sha256:7fb59577a3523b2960a52e438f3bbe9d96c1dfacec8860ff936b80a95cf79a92 AS base-arm64
FROM base-${TARGETARCH}

# MuJoCo's GLFW loader needs to spawn Python to inspect its bundled library,
# but Kit's embedded Python has no executable path. Use EGL in this headless
# container so MuJoCo and Newton do not depend on that subprocess probe.
ENV MUJOCO_GL=egl

USER root

# Update APT and its matching library from Ubuntu's signed security archive.
RUN set -eu; \
    case "$(dpkg --print-architecture)" in \
        amd64) security_archive=https://security.ubuntu.com/ubuntu ;; \
        arm64) security_archive=https://ports.ubuntu.com/ubuntu-ports ;; \
        *) exit 1 ;; \
    esac; \
    apt_dir=$(mktemp -d); \
    trap 'rm -r "$apt_dir"' EXIT; \
    chmod 755 "$apt_dir"; \
    mkdir "$apt_dir/lists"; \
    printf 'deb [signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] %s resolute-security main\n' "$security_archive" \
        > "$apt_dir/ubuntu.list"; \
    apt_security() { \
        apt-get -o Dir::Etc::sourcelist="$apt_dir/ubuntu.list" -o Dir::Etc::sourceparts=- \
            -o Dir::State::lists="$apt_dir/lists" -o Acquire::https::AllowRedirect=false "$@"; \
    }; \
    apt_version=3.2.1ubuntu0.1; \
    apt_security update --error-on=any; \
    apt_security install -y --no-install-recommends --only-upgrade "apt=$apt_version" "libapt-pkg7.0=$apt_version"; \
    for package in apt libapt-pkg7.0; do \
        test "$(dpkg-query -W -f='${Version}' "$package")" = "$apt_version"; \
    done

# Create non-root user and writable runtime state.
RUN useradd -ms /bin/bash -l --uid 1234 isaac-sim -d /isaac-sim \
    && chown -R isaac-sim /tmp \
    && mkdir -p /var/cache/hub \
    && chown isaac-sim:isaac-sim /var/cache/hub \
    && touch /tmp/hub-isaac-sim.lock \
    && chown isaac-sim:isaac-sim /tmp/hub-isaac-sim.lock
USER isaac-sim

# Copy package
WORKDIR /isaac-sim
COPY --chown=root:isaac-sim . /isaac-sim/
USER root
# Keep packaged code immutable to the runtime account while preserving the
# read and execute permissions it needs. Only explicit runtime state is writable.
# Noninteractive login shells have no console to clear on logout.
RUN rm -f /isaac-sim/.bash_logout \
    && chown -R root:isaac-sim /isaac-sim \
    && chmod -R g=u /isaac-sim \
    && chmod -R g-w,o-w /isaac-sim \
    && mkdir -p \
        /isaac-sim/.cache \
        /isaac-sim/.config \
        /isaac-sim/.ros \
        /isaac-sim/.nv/ComputeCache \
        /isaac-sim/kit/cache \
        /isaac-sim/.nvidia-omniverse/config \
        /isaac-sim/.nvidia-omniverse/logs \
        /isaac-sim/.local/share/ov/data \
        /isaac-sim/.local/share/ov/pkg \
        /isaac-sim/Documents \
        /var/cache/hub \
    && chown -R isaac-sim:isaac-sim \
        /isaac-sim/.cache \
        /isaac-sim/.config \
        /isaac-sim/.ros \
        /isaac-sim/.nv/ComputeCache \
        /isaac-sim/kit/cache \
        /isaac-sim/.nvidia-omniverse \
        /isaac-sim/.local/share/ov/data \
        /isaac-sim/.local/share/ov/pkg \
        /isaac-sim/Documents \
        /var/cache/hub

# Copy /app from hub_workstation_cache
COPY --from=hub-cache --chmod=755 /app/hub /usr/local/bin/hub

ENV MIN_DRIVER_VERSION=570.169
ENV HUB__CACHE__PATH=/var/cache/hub
ENV HUB__ARGS__DETECT_ONLY=true
ENV OMNICLIENT_HUB_EXE=/usr/local/bin/hub

# Add symlink
RUN ln -s exts/isaacsim.examples.interactive/isaacsim/examples/interactive extension_examples

# Update .bashrc
RUN echo 'alias runapp=/isaac-sim/runapp.sh' >> /isaac-sim/.bashrc && \
    echo 'alias runheadless=/isaac-sim/runheadless.sh' >> /isaac-sim/.bashrc

USER isaac-sim

# Wait for the loaded message emitted after viewport readiness, not an AppReady delay notice.
HEALTHCHECK --interval=30s --timeout=10s --start-period=180s --retries=3 \
  CMD ["/bin/bash", "-p", "-c", "logdir=\"/isaac-sim/.nvidia-omniverse/logs/Kit\"; [ -d \"$logdir\" ] && latest=$(/usr/bin/ls -t \"$logdir\"/*/*/kit_*.log 2>/dev/null | /usr/bin/head -1) && [ -n \"$latest\" ] && /usr/bin/grep -Eq \" App is loaded[.]$\" \"$latest\" && exit 0; exit 1"]

# Keep setup outside the writable installation, and retain the non-root default.
RUN test -x /usr/bin/setpriv && find --version | grep -Fq 'O_NOFOLLOW(enabled)'
COPY --chown=root:root --chmod=755 entrypoint.sh /usr/local/bin/isaac-sim-entrypoint

# Default to headless streaming; explicit commands also pass through UID setup.
ENTRYPOINT ["/usr/local/bin/isaac-sim-entrypoint"]
