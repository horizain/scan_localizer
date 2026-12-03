#!/usr/bin/env bash
# Copyright 2026 horizain
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# One-click cgroup v2 setup/check helper for scan_slam ResourceGovernor on RK3399 / Linux robots.

set -euo pipefail

CGROUP_ROOT="${SLOC_CGROUP_ROOT:-/sys/fs/cgroup}"
GOV_GROUP="${SLOC_GOV_GROUP:-${CGROUP_ROOT}/robot_governor}"

usage() {
  cat <<'EOF'
Usage:
  setup_cgroup_v2.sh --check
  sudo setup_cgroup_v2.sh --user <username>
  sudo setup_cgroup_v2.sh --service <systemd-unit-name>

Options:
  --check              Read-only check of cgroup v2 mount, controllers, and permissions.
  --user <username>    Create /sys/fs/cgroup/robot_governor, enable cpu/cpuset controllers,
                       and delegate ownership to <username>.
  --service <unit>     Install systemd drop-in (/etc/systemd/system/<unit>.d/10-governor.conf)
                       with Delegate=cpu cpuset memory so the service can manage cgroup v2.
EOF
}

do_check() {
  echo "=== scan_slam cgroup v2 check ==="
  if [[ ! -f "${CGROUP_ROOT}/cgroup.controllers" ]]; then
    echo "[WARN] cgroup v2 unified hierarchy not detected at ${CGROUP_ROOT}"
    echo "       ResourceGovernor will automatically fall back to sched_setaffinity + setpriority."
    return 0
  fi
  local ctrls
  ctrls="$(cat "${CGROUP_ROOT}/cgroup.controllers" 2>/dev/null || true)"
  echo "[OK]   cgroup v2 mounted at ${CGROUP_ROOT}"
  echo "[INFO] available root controllers: ${ctrls}"
  if [[ -d "${GOV_GROUP}" ]]; then
    if [[ -w "${GOV_GROUP}" ]]; then
      echo "[OK]   ${GOV_GROUP} exists and is writable by $(id -un)"
    else
      echo "[WARN] ${GOV_GROUP} exists but is NOT writable by $(id -un)"
    fi
  else
    echo "[INFO] ${GOV_GROUP} does not exist yet (run with --user or --service to enable)"
  fi
}

do_user() {
  local target_user="$1"
  if [[ "$(id -u)" -ne 0 ]]; then
    echo "[ERROR] --user requires root privileges (use sudo)." >&2
    exit 1
  fi
  if [[ ! -f "${CGROUP_ROOT}/cgroup.controllers" ]]; then
    echo "[ERROR] cgroup v2 not mounted at ${CGROUP_ROOT}." >&2
    exit 1
  fi
  mkdir -p "${GOV_GROUP}"
  # Enable cpu and cpuset controllers on root subtree if available
  for ctrl in cpu cpuset; do
    if grep -qw "${ctrl}" "${CGROUP_ROOT}/cgroup.controllers"; then
      echo "+${ctrl}" > "${CGROUP_ROOT}/cgroup.subtree_control" 2>/dev/null || true
    fi
  done
  chown -R "${target_user}:${target_user}" "${GOV_GROUP}"
  echo "[OK] Delegated ${GOV_GROUP} to ${target_user}"
}

do_service() {
  local unit="$1"
  if [[ "$(id -u)" -ne 0 ]]; then
    echo "[ERROR] --service requires root privileges (use sudo)." >&2
    exit 1
  fi
  if [[ "${unit}" != *.service ]]; then
    unit="${unit}.service"
  fi
  local dropin_dir="/etc/systemd/system/${unit}.d"
  local dropin_file="${dropin_dir}/10-scan-slam-governor.conf"
  mkdir -p "${dropin_dir}"
  cat > "${dropin_file}" <<'EOF'
[Service]
Delegate=cpu cpuset memory
EOF
  if command -v systemctl >/dev/null 2>&1; then
    systemctl daemon-reload
  fi
  echo "[OK] Installed systemd cgroup v2 delegation drop-in: ${dropin_file}"
}

if [[ $# -lt 1 ]]; then
  usage
  exit 1
fi

case "$1" in
  --check)
    do_check
    ;;
  --user)
    [[ $# -ge 2 ]] || { usage; exit 1; }
    do_user "$2"
    ;;
  --service)
    [[ $# -ge 2 ]] || { usage; exit 1; }
    do_service "$2"
    ;;
  -h|--help)
    usage
    ;;
  *)
    echo "[ERROR] Unknown argument: $1" >&2
    usage
    exit 1
    ;;
esac
