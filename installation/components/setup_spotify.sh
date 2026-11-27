#!/usr/bin/env bash

# Setup script for the optional Spotify playback backend.
#
# The Spotify backend plays through a local Spotify Connect *engine* the Jukebox controls:
#
#   soloist       Spotify Soloist (default), Spotify's official headless Connect client.
#                 Downloaded from Spotify on the box (Spotify does not allow redistributing
#                 it) and refreshed every 30 days, because its builds expire after 90 days.
#   go_librespot  go-librespot (https://github.com/devgianlu/go-librespot), an unofficial
#                 open source client. For boards Soloist does not support (ARMv6: Pi Zero W,
#                 Pi 1) and older systems (glibc < 2.38, e.g. Bookworm).
#
# It is a *standalone* component script, run directly by the user after the main
# installation - much like `setup_hifiberry.sh`:
#
#   cd ~/RPi-Jukebox-RFID/installation/components
#   ./setup_spotify.sh                        # Spotify Soloist
#   ./setup_spotify.sh --engine go_librespot  # go-librespot
#
# What it does (idempotent - safe to re-run, also to switch engines):
#   Soloist:
#     1. Checks the system (CPU, glibc, PipeWire) and asks you to accept Spotify's terms.
#     2. Downloads Soloist into ~/.local/lib/soloist (src/jukebox/run_update_soloist.py).
#     3. Installs the systemd *user* units soloist.service, soloist-update.timer,
#        soloist-update.service and soloist-update-now.service.
#   go-librespot:
#     1. Downloads a pinned go-librespot release binary to ~/.local/bin/go-librespot.
#     2. Writes its config.yml and installs the systemd *user* service go-librespot.service.
#   Both:
#     - Disables the other engine's services, so only one Spotify Connect device appears.
#     - Installs the backend's Python requirements (spotipy) into the Jukebox venv.
#     - Enables the Spotify backend with the engine in the Jukebox configuration, asks for
#       the Soloist API key and optionally connects the Spotify Web API
#       (src/jukebox/run_register_spotify.py).
#     - Explains the one-time pairing from the Spotify app.
#
# NOTE: A Spotify *Premium* account is required.
#
# For the full user guide see documentation/builders/components/spotify.md

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

# Source shared helpers (get_architecture, download_from_url, is_service_enabled, ...)
# We deliberately reuse the installer helpers instead of duplicating arch detection.
source "${PROJECT_ROOT}/installation/includes/02_helpers.sh"

# -----------------------------------------------------------------------------
# Pinned versions / locations  (bump GO_LIBRESPOT_VERSION here to update)
# -----------------------------------------------------------------------------
# go-librespot release to install. Verified asset naming against
# https://github.com/devgianlu/go-librespot/releases/tag/v0.7.4
GO_LIBRESPOT_VERSION="v0.7.4"
GO_LIBRESPOT_REPO="https://github.com/devgianlu/go-librespot"

# go-librespot REST API: host and port the Jukebox Spotify player backend talks to.
# Keep in sync with the `spotify:` block in jukebox.yaml (host/port).
GO_LIBRESPOT_API_HOST="localhost"
GO_LIBRESPOT_API_PORT="3678"

# Spotify Connect device name shown in the Spotify apps during Zeroconf login.
GO_LIBRESPOT_DEVICE_NAME="Phoniebox"

# Install locations (all in the current user's home - go-librespot runs as a user service).
INSTALL_BIN_DIR="${HOME}/.local/bin"
INSTALL_BIN_PATH="${INSTALL_BIN_DIR}/go-librespot"
# go-librespot has no --version flag, so the installed release is recorded here.
INSTALL_VERSION_PATH="${INSTALL_BIN_DIR}/.go-librespot.version"
CONFIG_DIR="${HOME}/.config/go-librespot"
CONFIG_PATH="${CONFIG_DIR}/config.yml"
SYSTEMD_USER_DIR="${HOME}/.config/systemd/user"
SERVICE_NAME="go-librespot.service"
SERVICE_PATH="${SYSTEMD_USER_DIR}/${SERVICE_NAME}"

# -----------------------------------------------------------------------------
# Spotify Soloist (keep in sync with the spotify.soloist block in jukebox.yaml)
# -----------------------------------------------------------------------------
ENGINE="soloist"
DEVICE_NAME="Phoniebox"
ACCEPT_SPOTIFY_TERMS=false
SOLOIST_WS_PORT="9090"
SOLOIST_INSTALL_DIR="${HOME}/.local/lib/soloist"
SOLOIST_API_KEY_FILE="${PROJECT_ROOT}/shared/settings/soloist.env"
SOLOIST_SERVICE="soloist.service"
SOLOIST_UNITS="soloist.service soloist-update.service soloist-update-now.service soloist-update.timer"
SOLOIST_MIN_GLIBC="2.38"
VENV_PYTHON="${PROJECT_ROOT}/.venv/bin/python"
REGISTER_ARGS=()

script_name=$(basename "$0")

# -----------------------------------------------------------------------------
# Lightweight logging (this script runs standalone, outside the installer's
# logging framework, so we use plain echo like setup_hifiberry.sh does).
# -----------------------------------------------------------------------------
log_info() { echo "[setup_spotify] $1"; }
log_err() { echo "[setup_spotify] ERROR: $1" >&2; }
die() { log_err "$1"; exit 1; }
# Used by the shared helpers (e.g. download_from_url)
exit_on_error() { die "$1"; }

# -----------------------------------------------------------------------------
# Map the project architecture name to a go-librespot release asset.
# Asset names (verified for v0.7.4):
#   go-librespot_linux_arm64.tar.gz       64-bit Pi OS (aarch64)
#   go-librespot_linux_armv6.tar.gz       generic 32-bit ARM (also used for armv7)
#   go-librespot_linux_armv6_rpi.tar.gz   Raspberry Pi specific armv6 build
#   go-librespot_linux_x86_64.tar.gz      desktop / 64-bit dev machines
# There is no dedicated armv7 asset; the armv6 build runs on armv7 hardware.
# -----------------------------------------------------------------------------
get_asset_name() {
    local arch
    arch=$(get_architecture)
    case "${arch}" in
        arm64)
            echo "go-librespot_linux_arm64.tar.gz" ;;
        armv7)
            # 32-bit Pi OS on Pi 2/3 (armv7l). No armv7 asset -> use armv6 (compatible).
            echo "go-librespot_linux_armv6.tar.gz" ;;
        armv6)
            # Pi Zero / Pi 1. Use the Raspberry-Pi-specific build.
            echo "go-librespot_linux_armv6_rpi.tar.gz" ;;
        x86_64 | amd64)
            echo "go-librespot_linux_x86_64.tar.gz" ;;
        *)
            die "Unsupported architecture '${arch}'. No go-librespot binary available." ;;
    esac
}

# -----------------------------------------------------------------------------
# Download and install the pinned go-librespot binary (idempotent: skips if the
# requested version is already installed).
# -----------------------------------------------------------------------------
install_go_librespot_binary() {
    local asset download_url tmp_dir

    if [ -x "${INSTALL_BIN_PATH}" ]; then
        local installed_version
        installed_version=$(cat "${INSTALL_VERSION_PATH}" 2>/dev/null)
        if [ "${installed_version}" = "${GO_LIBRESPOT_VERSION}" ]; then
            log_info "go-librespot ${GO_LIBRESPOT_VERSION} already installed - skipping download."
            return 0
        fi
        log_info "Replacing go-librespot ${installed_version:-unknown} with ${GO_LIBRESPOT_VERSION}."
    fi

    # die only leaves the command substitution, so stop here on an unsupported architecture
    asset=$(get_asset_name) || exit 1
    download_url="${GO_LIBRESPOT_REPO}/releases/download/${GO_LIBRESPOT_VERSION}/${asset}"
    tmp_dir=$(mktemp -d)

    log_info "Downloading ${asset} (${GO_LIBRESPOT_VERSION}) for $(get_architecture) ..."
    download_from_url "${download_url}" "${tmp_dir}/${asset}"

    log_info "Extracting and installing to ${INSTALL_BIN_PATH} ..."
    tar -xzf "${tmp_dir}/${asset}" -C "${tmp_dir}" || die "Failed to extract ${asset}"

    # The binary inside the tarball is named `go-librespot`.
    local extracted_bin="${tmp_dir}/go-librespot"
    [ -f "${extracted_bin}" ] || die "Expected 'go-librespot' binary not found in archive."

    mkdir -p "${INSTALL_BIN_DIR}"
    install -m 755 "${extracted_bin}" "${INSTALL_BIN_PATH}"
    echo "${GO_LIBRESPOT_VERSION}" > "${INSTALL_VERSION_PATH}"
    rm -rf "${tmp_dir}"

    log_info "Installed go-librespot ${GO_LIBRESPOT_VERSION}."
}

# -----------------------------------------------------------------------------
# Write the go-librespot config.yml.
#
# Config keys verified against go-librespot's config_schema.json / README:
#   - audio_backend: alsa + audio_device: default -> pipewire-alsa routes ALSA's
#       default device into the user's PipeWire session, the same path the
#       Jukebox uses for jingles (alsawave.device: default). Spotify therefore
#       plays out of the same sink/speakers as the local MPD library and respects
#       the jukebox volume control. The native 'pulseaudio' backend is NOT used:
#       the release binary ships without libpulse, so it hangs on play.
#   - server.enabled/address/port -> the local REST API the Jukebox drives.
#   - credentials.type: zeroconf -> headless-friendly login: pick the box from
#       the Spotify app's device list (Spotify Connect). persist_credentials
#       stores the login so it survives reboots. Switch to `interactive` for
#       OAuth (see the auth section / docs).
#
# Idempotent: only writes the file if it does not already exist, so a user's
# manually tweaked config and (more importantly) their stored credentials are
# never clobbered on re-run.
# -----------------------------------------------------------------------------
write_go_librespot_config() {
    mkdir -p "${CONFIG_DIR}"

    if [ -f "${CONFIG_PATH}" ]; then
        log_info "Config already exists at ${CONFIG_PATH} - leaving it untouched."
        return 0
    fi

    log_info "Writing go-librespot config to ${CONFIG_PATH} ..."
    cat > "${CONFIG_PATH}" <<EOF
# go-librespot configuration for RPi-Jukebox-RFID
# Generated by installation/components/setup_spotify.sh
# Reference: https://github.com/devgianlu/go-librespot

# Spotify Connect device name (shown in the Spotify app device list).
device_name: ${GO_LIBRESPOT_DEVICE_NAME}
device_type: speaker

# Route audio through ALSA's default device, which pipewire-alsa maps into the
# PipeWire session -- the same sink and volume as the rest of the Jukebox.
# The go-librespot release binary is built WITHOUT libpulse, so its native
# 'pulseaudio' backend cannot connect and hangs on the first play.
audio_backend: alsa
audio_device: default

# Local REST API the Jukebox Spotify player backend controls.
server:
  enabled: true
  address: ${GO_LIBRESPOT_API_HOST}
  port: ${GO_LIBRESPOT_API_PORT}

# Login method. 'zeroconf' lets you log in from the Spotify app (Spotify Connect)
# without typing credentials on the Pi - ideal for a headless box. Credentials are
# persisted so the box reconnects automatically after a reboot.
# For headless OAuth instead, set type to 'interactive' (see the docs).
credentials:
  type: zeroconf
  zeroconf:
    persist_credentials: true
EOF
    chmod 600 "${CONFIG_PATH}"
    log_info "Config written. Credentials will be stored under ${CONFIG_DIR}."
}

# -----------------------------------------------------------------------------
# Install and enable the systemd *user* service.
# A user service (rather than a system service) is used on purpose: that is how
# the Jukebox runs MPD and the core daemon, and it ensures go-librespot runs
# inside the user's PipeWire session.
# Idempotent: overwriting the unit file and re-enabling is harmless.
# -----------------------------------------------------------------------------
install_go_librespot_service() {
    log_info "Installing systemd user service ${SERVICE_NAME} ..."
    mkdir -p "${SYSTEMD_USER_DIR}"

    cat > "${SERVICE_PATH}" <<EOF
[Unit]
Description=go-librespot Spotify backend for RPi-Jukebox-RFID
# PipeWire provides the audio sink we route Spotify into.
After=network-online.target pipewire.service pipewire-pulse.service sound.target
Wants=network-online.target

[Service]
# Without an RTC the clock is wrong until NTP syncs. go-librespot then fails the
# TLS connection to Spotify and its API stops responding, so wait for the sync
# (bounded, so an offline box still starts).
ExecStartPre=-/bin/sh -c 'for i in \$\$(seq 60); do [ "\$\$(timedatectl show -p NTPSynchronized --value)" = yes ] && exit 0; sleep 2; done'
TimeoutStartSec=180
ExecStart=${INSTALL_BIN_PATH} --config_dir ${CONFIG_DIR}
Restart=always
RestartSec=5

[Install]
WantedBy=default.target
EOF
    chmod 644 "${SERVICE_PATH}"

    systemctl --user daemon-reload
    systemctl --user enable "${SERVICE_NAME}"
    # (Re)start so the API is up for the auth step below.
    systemctl --user restart "${SERVICE_NAME}"

    enable_linger

    log_info "Service ${SERVICE_NAME} enabled and started."
}

# -----------------------------------------------------------------------------
# Spotify Soloist
# -----------------------------------------------------------------------------
version_at_least() {
    [ "$(printf '%s\n%s\n' "$2" "$1" | sort -V | head -n1)" = "$2" ]
}

check_soloist_system() {
    local platform glibc
    platform=$("${VENV_PYTHON}" "${PROJECT_ROOT}/src/jukebox/run_update_soloist.py" --check-platform) \
        || die "Spotify Soloist cannot run here. Re-run with --engine go_librespot."
    log_info "Soloist build for this system: ${platform}"

    glibc=$(getconf GNU_LIBC_VERSION 2>/dev/null | awk '{print $2}')
    if [ -n "${glibc}" ] && ! version_at_least "${glibc}" "${SOLOIST_MIN_GLIBC}"; then
        die "Soloist needs glibc ${SOLOIST_MIN_GLIBC} or newer, this system has ${glibc}. Upgrade to Raspberry Pi OS Trixie, or re-run with --engine go_librespot."
    fi

    if ! systemctl --user is-active --quiet pipewire.service pipewire-pulse.service; then
        log_info "WARNING: PipeWire does not seem to run for $(whoami). Soloist plays through PipeWire;"
        log_info "         check the audio setup (documentation/builders/audio.md) if Spotify stays silent."
    fi
}

confirm_spotify_terms() {
    if [ "${ACCEPT_SPOTIFY_TERMS}" = true ]; then
        return 0
    fi
    cat <<EOF

------------------------------------------------------------------------
 Spotify Soloist
------------------------------------------------------------------------
Spotify Soloist is Spotify's own software. It is downloaded from Spotify
(soloist-builds.spotifycdn.com) onto this box, and a fresh build is
downloaded every 30 days, because Spotify builds expire after 90 days.
Spotify does not publish checksums or signatures for these downloads.

Its use is subject to the Spotify Terms and Conditions of Use, and
Spotify does not allow redistributing it - never share the downloaded
files or include them in images of this box.

EOF
    local answer
    read -r -p "Download Spotify Soloist and accept these terms? [y/N] " answer
    case "${answer}" in
        [yY] | [yY][eE][sS]) ;;
        *) die "Not accepted. Nothing was downloaded." ;;
    esac
}

validate_device_name() {
    # The name goes into a systemd unit: keep it free of quotes, '$', '%' and '\'
    if ! [[ "${DEVICE_NAME}" =~ ^[A-Za-z0-9][A-Za-z0-9\ ._-]{0,62}$ ]]; then
        die "Invalid device name '${DEVICE_NAME}'. Use letters, digits, spaces, '.', '_' and '-' (max. 63)."
    fi
}

install_soloist_binary() {
    log_info "Downloading Spotify Soloist into ${SOLOIST_INSTALL_DIR} ..."
    # Downloads only if no build is installed or an update is due
    "${VENV_PYTHON}" "${PROJECT_ROOT}/src/jukebox/run_update_soloist.py" --no-restart \
        || die "Downloading Soloist failed. Check the network and re-run this script."
    [ -x "${SOLOIST_INSTALL_DIR}/soloist" ] || die "Soloist missing at ${SOLOIST_INSTALL_DIR}/soloist"
    log_info "Installed: $("${SOLOIST_INSTALL_DIR}/soloist" --version 2>/dev/null)"
}

# Wait (bounded) for the clock to be synced: without an RTC TLS fails until NTP syncs
NTP_WAIT='for i in $$(seq 60); do [ "$$(timedatectl show -p NTPSynchronized --value)" = yes ] && exit 0; sleep 2; done'

install_soloist_services() {
    log_info "Installing systemd user units: ${SOLOIST_UNITS} ..."
    mkdir -p "${SYSTEMD_USER_DIR}"
    local updater="${VENV_PYTHON} ${PROJECT_ROOT}/src/jukebox/run_update_soloist.py"

    cat > "${SYSTEMD_USER_DIR}/soloist.service" <<EOF
# Generated by installation/components/setup_spotify.sh - re-run it to change this unit
[Unit]
Description=Spotify Soloist for RPi-Jukebox-RFID
Documentation=file://${PROJECT_ROOT}/documentation/builders/components/spotify.md
After=network-online.target pipewire.service pipewire-pulse.service sound.target
Wants=network-online.target
ConditionPathExists=${SOLOIST_INSTALL_DIR}/soloist

[Service]
# SOLOIST_API_KEY=... (mode 600), written by the Web App settings or this script
EnvironmentFile=-${SOLOIST_API_KEY_FILE}
# Without an API key Soloist cannot start: skip it instead of failing
ExecCondition=/bin/sh -c '[ -n "\$\${SOLOIST_API_KEY}" ]'
ExecStartPre=-/bin/sh -c '${NTP_WAIT}'
TimeoutStartSec=180
# The WebSocket API has no authentication: it must only listen on loopback
ExecStart=${SOLOIST_INSTALL_DIR}/soloist --device-name "${DEVICE_NAME}" --api-key \${SOLOIST_API_KEY} --ws 127.0.0.1:${SOLOIST_WS_PORT} --initial-volume 100 --cache-size 200
Restart=on-failure
RestartSec=5
# Exit code 10: the build expired. Do not restart it, download a fresh one instead.
RestartPreventExitStatus=10
ExecStopPost=/bin/sh -c '[ "\$\$EXIT_STATUS" != 10 ] || systemctl --user start --no-block soloist-update-now.service'

[Install]
WantedBy=default.target
EOF

    cat > "${SYSTEMD_USER_DIR}/soloist-update.service" <<EOF
# Generated by installation/components/setup_spotify.sh - re-run it to change this unit
[Unit]
Description=Download a fresh Spotify Soloist build when one is due
After=network-online.target
Wants=network-online.target

[Service]
Type=oneshot
ExecStartPre=-/bin/sh -c '${NTP_WAIT}'
ExecStart=${updater}
EOF

    cat > "${SYSTEMD_USER_DIR}/soloist-update-now.service" <<EOF
# Generated by installation/components/setup_spotify.sh - re-run it to change this unit
[Unit]
Description=Download a fresh Spotify Soloist build now
After=network-online.target
Wants=network-online.target

[Service]
Type=oneshot
ExecStartPre=-/bin/sh -c '${NTP_WAIT}'
ExecStart=${updater} --force
EOF

    cat > "${SYSTEMD_USER_DIR}/soloist-update.timer" <<EOF
# Generated by installation/components/setup_spotify.sh - re-run it to change this unit
[Unit]
Description=Check daily whether Spotify Soloist needs a fresh build

[Timer]
OnBootSec=15min
OnCalendar=daily
RandomizedDelaySec=2h
# Catch up after the box was switched off
Persistent=true

[Install]
WantedBy=timers.target
EOF

    systemctl --user daemon-reload
    systemctl --user enable "${SOLOIST_SERVICE}"
    systemctl --user enable --now soloist-update.timer
    enable_linger
}

start_soloist() {
    log_info "Starting ${SOLOIST_SERVICE} ..."
    systemctl --user restart "${SOLOIST_SERVICE}" || log_err "Could not start ${SOLOIST_SERVICE}"
    local i
    for i in $(seq 15); do
        if (exec 3<>/dev/tcp/127.0.0.1/${SOLOIST_WS_PORT}) 2>/dev/null; then
            log_info "Soloist is running."
            return 0
        fi
        sleep 1
    done
    if ! grep -q '^SOLOIST_API_KEY=.' "${SOLOIST_API_KEY_FILE}" 2>/dev/null; then
        log_info "Soloist waits for its API key: save it in the Web App settings (Spotify)."
    else
        log_err "Soloist did not start. Check: journalctl --user-unit ${SOLOIST_SERVICE}"
    fi
}

disable_soloist() {
    local unit
    for unit in soloist-update.timer ${SOLOIST_SERVICE}; do
        if [ -f "${SYSTEMD_USER_DIR}/${unit}" ]; then
            log_info "Disabling ${unit} (switching to go-librespot) ..."
            systemctl --user disable --now "${unit}" 2>/dev/null
        fi
    done
}

disable_go_librespot() {
    if [ -f "${SERVICE_PATH}" ]; then
        log_info "Disabling ${SERVICE_NAME} (switching to Spotify Soloist) ..."
        systemctl --user disable --now "${SERVICE_NAME}" 2>/dev/null
    fi
}

enable_linger() {
    # Keep the user services running when the user is not logged in (otherwise systemd
    # stops them at logout, which would stop Spotify on a headless box)
    sudo loginctl enable-linger "$(whoami)" 2>/dev/null || \
        log_info "Could not enable linger automatically - run 'sudo loginctl enable-linger \$USER' if Spotify stops when you log out."
}

verify_soloist_install() {
    log_info "Verifying installation ..."
    [ -x "${SOLOIST_INSTALL_DIR}/soloist" ] || die "Soloist binary missing at ${SOLOIST_INSTALL_DIR}/soloist"
    local unit
    for unit in ${SOLOIST_UNITS}; do
        [ -f "${SYSTEMD_USER_DIR}/${unit}" ] || die "Unit missing: ${SYSTEMD_USER_DIR}/${unit}"
    done
    [ "$(is_service_enabled "${SOLOIST_SERVICE}" --user)" = true ] || die "${SOLOIST_SERVICE} is not enabled."
    [ "$(is_service_enabled soloist-update.timer --user)" = true ] || die "soloist-update.timer is not enabled."
    log_info "Verification OK."
}

print_soloist_instructions() {
    cat <<EOF

------------------------------------------------------------------------
 One-time pairing with your Spotify account
------------------------------------------------------------------------
Spotify Soloist appears on your network as a Spotify Connect device:

    ${DEVICE_NAME}

  1. Open the Spotify app on your phone or computer (signed in to your
     Spotify *Premium* account, on the same Wi-Fi as the box).
  2. Tap the devices icon and select "${DEVICE_NAME}".
  3. Audio switches to the box. The pairing is stored and survives
     reboots - you only do this once.

The Web App settings (Spotify) show whether the box is paired, the API
key, and when Soloist was last updated.

Check the services / logs:
    systemctl --user status ${SOLOIST_SERVICE} soloist-update.timer
    journalctl --user-unit ${SOLOIST_SERVICE} -f
    journalctl --user-unit soloist-update.service --user-unit soloist-update-now.service

See documentation/builders/components/spotify.md
------------------------------------------------------------------------
EOF
}

# -----------------------------------------------------------------------------
# Install the backend's Python requirements (spotipy for the Web API) into the
# Jukebox virtual environment.
# -----------------------------------------------------------------------------
install_python_requirements() {
    log_info "Installing Python requirements of the Spotify backend ..."
    # shellcheck disable=SC1091
    source "${PROJECT_ROOT}/.venv/bin/activate" || die "Failed to activate the Jukebox virtual environment."
    pip install --no-cache-dir -r "${PROJECT_ROOT}/src/jukebox/components/player/backends/spotify/requirements.txt" \
        || die "Failed to install the Python requirements."
}

# -----------------------------------------------------------------------------
# Enable the backend in jukebox.yaml and optionally connect the Spotify Web API.
# The Jukebox daemon must not run while its configuration is changed, so it is
# stopped here and started again afterwards if it was running.
# -----------------------------------------------------------------------------
register_backend() {
    local daemon_was_active=false
    if systemctl --user is-active --quiet jukebox-daemon; then
        daemon_was_active=true
        log_info "Stopping jukebox-daemon to update its configuration ..."
        systemctl --user stop jukebox-daemon
    fi

    (cd "${PROJECT_ROOT}/src/jukebox" && "${VENV_PYTHON}" run_register_spotify.py --engine "${ENGINE}" "$@") \
        || log_err "Registering the Spotify backend failed. Re-run: cd src/jukebox && python run_register_spotify.py"

    if [ "${daemon_was_active}" = true ]; then
        log_info "Starting jukebox-daemon ..."
        systemctl --user start jukebox-daemon
    fi
}

# -----------------------------------------------------------------------------
# One-time authentication guidance.
# With the default 'zeroconf' credentials type the user logs in from the Spotify
# app, so there is nothing to type on the Pi. We just tell them how.
# (For 'interactive'/OAuth the daemon logs an auth URL; complete it on a headless
# box with `curl http://127.0.0.1:<callback_port>/login?code=...` - see the docs.)
# -----------------------------------------------------------------------------
print_go_librespot_instructions() {
    cat <<EOF

------------------------------------------------------------------------
 One-time Spotify authentication
------------------------------------------------------------------------
go-librespot is running and advertised on your network as a Spotify
Connect device named:

    ${GO_LIBRESPOT_DEVICE_NAME}

To complete the one-time login:
  1. Open the Spotify app on your phone/computer (signed in to your
     Spotify *Premium* account, on the same network as the Pi).
  2. Start playing any track, then open the "Connect to a device" menu.
  3. Select "${GO_LIBRESPOT_DEVICE_NAME}" from the device list.
  4. Audio should switch to the Phoniebox. Credentials are now stored and
     reused after every reboot - you only do this once.

Verify the REST API is up:
    curl http://${GO_LIBRESPOT_API_HOST}:${GO_LIBRESPOT_API_PORT}/status

Check the service / logs:
    systemctl --user status ${SERVICE_NAME}
    journalctl --user-unit ${SERVICE_NAME} -f

Spotify playlists and albums appear in the Web App library once the
Spotify Web API is connected (here or in the Web App settings).
See documentation/builders/components/spotify.md
------------------------------------------------------------------------
EOF
}

# -----------------------------------------------------------------------------
# Basic verification.
# -----------------------------------------------------------------------------
verify_go_librespot_install() {
    log_info "Verifying installation ..."
    [ -x "${INSTALL_BIN_PATH}" ] || die "go-librespot binary missing at ${INSTALL_BIN_PATH}"
    [ -f "${CONFIG_PATH}" ] || die "Config missing at ${CONFIG_PATH}"
    [ -f "${SERVICE_PATH}" ] || die "Service unit missing at ${SERVICE_PATH}"

    if [ "$(is_service_enabled "${SERVICE_NAME}" --user)" != true ]; then
        die "Service ${SERVICE_NAME} is not enabled."
    fi
    log_info "Verification OK."
}

usage() {
    cat <<EOF
Usage: ./${script_name} [options] [run_register_spotify.py options]

Installs and configures the Spotify backend and enables it in the Jukebox configuration.
The script is idempotent: re-run it to repair, update or switch engines.

Options:
  --engine ENGINE           soloist (default, Spotify Soloist) or go_librespot
  --device-name NAME        Spotify Connect name of the box [default: ${DEVICE_NAME}]
                            (Soloist only; go-librespot reads it from its config.yml)
  --accept-spotify-terms    Do not ask before downloading Spotify Soloist
  -h, --help                Show this help

Options such as --client-id, --skip-web-api, --skip-api-key or --replace-api-key are
passed to src/jukebox/run_register_spotify.py.
EOF
}

parse_args() {
    while [ $# -gt 0 ]; do
        case "$1" in
            -h | --help) usage; exit 0 ;;
            --engine) ENGINE="$2"; shift 2 ;;
            --engine=*) ENGINE="${1#*=}"; shift ;;
            --device-name) DEVICE_NAME="$2"; shift 2 ;;
            --device-name=*) DEVICE_NAME="${1#*=}"; shift ;;
            --accept-spotify-terms) ACCEPT_SPOTIFY_TERMS=true; shift ;;
            *) REGISTER_ARGS+=("$1"); shift ;;
        esac
    done
    case "${ENGINE}" in
        soloist | go_librespot) ;;
        go-librespot) ENGINE="go_librespot" ;;
        *) die "Unknown engine '${ENGINE}'. Use soloist or go_librespot." ;;
    esac
}

setup_soloist() {
    log_info "Setting up the Spotify backend with Spotify Soloist ..."
    validate_device_name
    check_soloist_system
    confirm_spotify_terms
    install_python_requirements
    disable_go_librespot
    install_soloist_binary
    install_soloist_services
    register_backend "${REGISTER_ARGS[@]}"
    start_soloist
    verify_soloist_install
    print_soloist_instructions
}

setup_go_librespot() {
    log_info "Setting up the Spotify backend with go-librespot ${GO_LIBRESPOT_VERSION} ..."
    disable_soloist
    install_go_librespot_binary
    write_go_librespot_config
    install_go_librespot_service
    install_python_requirements
    register_backend "${REGISTER_ARGS[@]}"
    verify_go_librespot_install
    print_go_librespot_instructions
}

main() {
    parse_args "$@"
    if [ "${ENGINE}" = soloist ]; then
        setup_soloist
    else
        setup_go_librespot
    fi
    log_info "Done."
}

main "$@"
