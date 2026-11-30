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

# Local pre-push formatting and ROS 2 ament lint check script.
# Usage:
#   ./tools/check_lint.sh             # Run all available ament lint checks
#   ./tools/check_lint.sh --format    # Format modified C++ files with clang-format, then lint
#   ./tools/check_lint.sh --format --all  # Format all C++ files with clang-format, then lint

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${REPO_ROOT}"

DO_FORMAT=false
FORMAT_ALL=false

for arg in "$@"; do
  case "${arg}" in
    --format)
      DO_FORMAT=true
      ;;
    --all)
      FORMAT_ALL=true
      ;;
    -h|--help)
      echo "Usage: $0 [--format] [--all]"
      echo "  --format  Run clang-format on modified C++ files before linting"
      echo "  --all     With --format, format all C++ files under include/, src/, test/"
      exit 0
      ;;
    *)
      echo "Unknown option: ${arg}" >&2
      exit 2
      ;;
  esac
done

if "${DO_FORMAT}"; then
  if ! command -v clang-format >/dev/null 2>&1; then
    echo "[ERROR] clang-format not found. Install it via: sudo apt-get install -y clang-format" >&2
    exit 1
  fi

  CPP_FILES=()
  if "${FORMAT_ALL}"; then
    while IFS= read -r f; do
      CPP_FILES+=("${f}")
    done < <(find include src test -type f \( -name '*.hpp' -o -name '*.cpp' -o -name '*.h' \) | sort)
  else
    while IFS= read -r f; do
      [[ -f "${f}" ]] && CPP_FILES+=("${f}")
    done < <(git diff --name-only --diff-filter=ACMRTUXB HEAD -- '*.hpp' '*.cpp' '*.h' || true)
    while IFS= read -r f; do
      [[ -f "${f}" ]] && CPP_FILES+=("${f}")
    done < <(git ls-files --others --exclude-standard -- '*.hpp' '*.cpp' '*.h' || true)
  fi

  if [[ "${#CPP_FILES[@]}" -gt 0 ]]; then
    echo "[FORMAT] Running clang-format on ${#CPP_FILES[@]} file(s)..."
    clang-format -i -style=file "${CPP_FILES[@]}"
  else
    echo "[FORMAT] No modified C++ files to format."
  fi
fi

# Auto-source ROS 2 Jazzy if installed and not yet in PATH
if ! command -v ament_cpplint >/dev/null 2>&1 && [[ -f /opt/ros/jazzy/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
fi

FAILED=0
RAN_ANY=false

run_linter() {
  local name="$1"
  shift
  if command -v "${name}" >/dev/null 2>&1; then
    RAN_ANY=true
    echo "[LINT] Running ${name}..."
    if ! "${name}" "$@"; then
      echo "[FAIL] ${name} reported issues." >&2
      FAILED=1
    fi
  else
    echo "[SKIP] ${name} not installed in current environment."
  fi
}

run_linter ament_cpplint
run_linter ament_flake8
run_linter ament_pep257
run_linter ament_lint_cmake
run_linter ament_copyright
run_linter ament_xmllint

if ! "${RAN_ANY}"; then
  echo "[WARN] No ament linters found. Run inside ROS 2 Jazzy (e.g. source /opt/ros/jazzy/setup.bash)." >&2
  exit 0
fi

if [[ "${FAILED}" -ne 0 ]]; then
  echo "[RESULT] Lint check FAILED. Fix the issues above before pushing." >&2
  exit 1
fi

echo "[RESULT] All available lint checks PASSED."
