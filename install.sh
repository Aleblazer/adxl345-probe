#!/usr/bin/env bash
# Install (or uninstall) the adxl345_probe Klipper extra.
#
# Links adxl345_probe.py from this repository into Klipper's klippy/extras,
# hides the link from Klipper's git status (so Moonraker doesn't report the
# Klipper repo as having untracked files), checks the link, and restarts
# Klipper unless a print is running.
#
# usage: ./install.sh [-k KLIPPER_DIR] [-s SERVICE] [--no-restart] [--uninstall]
set -Eeuo pipefail

MODULE="adxl345_probe.py"
# Links left by other versions of this plugin (LynxCrew master). They load
# under a different section name and can't coexist with this one.
LEGACY_MODULES=("accelerometer_endstop.py" "accelerometer-endstop.py")

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
KLIPPER_DIR="${KLIPPER_PATH:-${HOME}/klipper}"
SERVICE="klipper"
MOONRAKER_URL="${MOONRAKER_URL:-http://localhost:7125}"
RESTART=1
UNINSTALL=0

info() { printf '[adxl345_probe] %s\n' "$*"; }
warn() { printf '[adxl345_probe] WARNING: %s\n' "$*" >&2; }
die()  { printf '[adxl345_probe] ERROR: %s\n' "$*" >&2; exit 1; }

usage() {
    sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    cat <<EOF

options:
  -k, --klipper DIR   Klipper checkout (default: \$KLIPPER_PATH or ~/klipper)
  -s, --service NAME  systemd service to restart (default: klipper)
      --no-restart    don't restart Klipper
      --uninstall     remove the link and the git exclude entry
  -h, --help          show this help
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        -k|--klipper) KLIPPER_DIR="${2:?missing directory}"; shift 2 ;;
        -s|--service) SERVICE="${2:?missing service name}"; shift 2 ;;
        --no-restart) RESTART=0; shift ;;
        --uninstall) UNINSTALL=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; die "unknown option: $1" ;;
    esac
done

[ "${EUID}" -ne 0 ] || die "run this as the user that runs Klipper, not as root"

KLIPPER_DIR="${KLIPPER_DIR/#\~/${HOME}}"
EXTRAS_DIR="${KLIPPER_DIR}/klippy/extras"
TARGET="${EXTRAS_DIR}/${MODULE}"
SOURCE="${SRC_DIR}/${MODULE}"
EXCLUDE_LINE="klippy/extras/${MODULE}"

[ -f "${KLIPPER_DIR}/klippy/klippy.py" ] \
    || die "no Klipper checkout at ${KLIPPER_DIR} (use -k DIR)"
[ -d "${EXTRAS_DIR}" ] || die "missing ${EXTRAS_DIR}"
[ -f "${SOURCE}" ] || die "missing ${SOURCE}; run this from the repository"

# Klipper's git dir, if it is a git checkout. --git-path also handles
# worktrees and submodules, where .git is a file.
exclude_file() {
    local path top
    # Only Klipper's own repository, not some repository it sits inside
    top="$(git -C "${KLIPPER_DIR}" rev-parse --show-toplevel 2>/dev/null)" \
        || return 1
    [ "$(readlink -f "${top}")" = "$(readlink -f "${KLIPPER_DIR}")" ] || return 1
    path="$(git -C "${KLIPPER_DIR}" rev-parse --git-path info/exclude 2>/dev/null)" \
        || return 1
    case "${path}" in
        /*) printf '%s\n' "${path}" ;;
        *) printf '%s\n' "${KLIPPER_DIR}/${path}" ;;
    esac
}

add_git_exclude() {
    local file
    file="$(exclude_file)" || true
    if [ -z "${file}" ]; then
        warn "${KLIPPER_DIR} is not a git checkout; skipping git exclude"
        return
    fi
    mkdir -p "$(dirname "${file}")"
    touch "${file}"
    if grep -qxF "${EXCLUDE_LINE}" "${file}"; then
        info "git exclude entry already present"
    else
        printf '%s\n' "${EXCLUDE_LINE}" >> "${file}"
        info "added ${EXCLUDE_LINE} to ${file}"
    fi
    if git -C "${KLIPPER_DIR}" status --porcelain -- "klippy/extras/${MODULE}" \
            | grep -q .; then
        die "git still reports ${EXCLUDE_LINE} as untracked"
    fi
}

remove_git_exclude() {
    local file
    file="$(exclude_file)" || true
    if [ -n "${file}" ] && [ -f "${file}" ] \
            && grep -qxF "${EXCLUDE_LINE}" "${file}"; then
        grep -vxF "${EXCLUDE_LINE}" "${file}" > "${file}.tmp" || true
        mv "${file}.tmp" "${file}"
        info "removed git exclude entry"
    fi
}

remove_legacy_links() {
    local name path
    for name in "${LEGACY_MODULES[@]}"; do
        path="${EXTRAS_DIR}/${name}"
        if [ -L "${path}" ]; then
            rm -f "${path}"
            info "removed old link ${path} (from another version of this plugin)"
        elif [ -e "${path}" ]; then
            warn "${path} exists and is not a link; leaving it alone"
        fi
    done
}

link_module() {
    if [ -e "${TARGET}" ] && [ ! -L "${TARGET}" ]; then
        die "${TARGET} is a regular file, not a link. Move it away and re-run."
    fi
    ln -sfn "${SOURCE}" "${TARGET}"
    [ -L "${TARGET}" ] || die "failed to create link ${TARGET}"
    [ "$(readlink -f "${TARGET}")" = "$(readlink -f "${SOURCE}")" ] \
        || die "${TARGET} does not point at ${SOURCE}"
    info "linked ${TARGET} -> ${SOURCE}"
}

check_syntax() {
    # Parse with Klipper's own interpreter, without writing .pyc files
    local py="${HOME}/klippy-env/bin/python"
    [ -x "${py}" ] || py="$(command -v python3 || true)"
    [ -n "${py}" ] || { warn "no python found; skipping syntax check"; return; }
    "${py}" - "${SOURCE}" <<'EOF' || die "syntax check of ${SOURCE} failed"
import ast, sys
ast.parse(open(sys.argv[1]).read(), sys.argv[1])
EOF
}

printer_busy() {
    # True if Moonraker reports a print in progress
    command -v curl >/dev/null || return 1
    local state
    state="$(curl -fsS -m 3 \
        "${MOONRAKER_URL}/printer/objects/query?print_stats=state" 2>/dev/null \
        | grep -o '"state": *"[a-z]*"' | grep -o '[a-z]*"$' | tr -d '"')" \
        || return 1
    [ "${state}" = "printing" ] || [ "${state}" = "paused" ]
}

restart_klipper() {
    if [ "${RESTART}" -eq 0 ]; then
        info "not restarting Klipper (--no-restart). Restart the ${SERVICE} service before use:"
        info "RESTART and FIRMWARE_RESTART don't reload the plugin's Python code."
        return
    fi
    if ! command -v systemctl >/dev/null \
            || ! systemctl list-unit-files "${SERVICE}.service" 2>/dev/null \
                | grep -q "^${SERVICE}.service"; then
        warn "no ${SERVICE}.service found; restart Klipper yourself (-s NAME to pick a service)"
        return
    fi
    if printer_busy; then
        warn "a print is in progress; not restarting. When it ends, run: sudo systemctl restart ${SERVICE}"
        warn "(RESTART and FIRMWARE_RESTART don't reload the plugin's Python code)"
        return
    fi
    info "restarting ${SERVICE}"
    sudo systemctl restart "${SERVICE}"
}

if [ "${UNINSTALL}" -eq 1 ]; then
    if [ -L "${TARGET}" ]; then
        rm -f "${TARGET}"
        info "removed ${TARGET}"
    elif [ -e "${TARGET}" ]; then
        die "${TARGET} is not a link; not removing it"
    else
        info "${TARGET} not installed"
    fi
    remove_git_exclude
    info "remove [adxl345_probe] and adxl_probe_* endstop pins from printer.cfg"
    restart_klipper
    exit 0
fi

check_syntax
remove_legacy_links
link_module
add_git_exclude
restart_klipper

cat <<EOF

Installed. For updates through Moonraker, add this to moonraker.conf:

[update_manager adxl345_probe]
type: git_repo
path: ${SRC_DIR/#${HOME}/\~}
origin: $(git -C "${SRC_DIR}" remote get-url origin 2>/dev/null || echo "<your fork URL>")
primary_branch: $(git -C "${SRC_DIR}" symbolic-ref --short HEAD 2>/dev/null || echo "main")
is_system_service: False
managed_services: klipper
EOF
