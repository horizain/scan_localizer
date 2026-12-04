#!/bin/bash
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

# Local pre-push formatting and lint check script (works with or without ROS 2).
# Usage:
#   ./tools/check_lint.sh                 # Run all available lint checks
#   ./tools/check_lint.sh --format        # Format modified C++ files with clang-format, then lint
#   ./tools/check_lint.sh --format --all  # Format all C++ files with clang-format, then lint
#   ./tools/check_lint.sh --install-hook  # Install .git/hooks/pre-push to run lint before push

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${REPO_ROOT}"

DO_FORMAT=false
FORMAT_ALL=false
INSTALL_HOOK=false

for arg in "$@"; do
  case "${arg}" in
    --format)
      DO_FORMAT=true
      ;;
    --all)
      FORMAT_ALL=true
      ;;
    --install-hook)
      INSTALL_HOOK=true
      ;;
    -h|--help)
      echo "Usage: $0 [--format] [--all] [--install-hook]"
      echo "  --format        Run clang-format on modified C++ files before linting"
      echo "  --all           With --format, format all C++ files under include/, src/, test/"
      echo "  --install-hook  Install a local git pre-push hook running this script"
      exit 0
      ;;
    *)
      echo "Unknown option: ${arg}" >&2
      exit 2
      ;;
  esac
done

if "${INSTALL_HOOK}"; then
  HOOK_PATH="${REPO_ROOT}/.git/hooks/pre-push"
  if [[ ! -d "${REPO_ROOT}/.git/hooks" ]]; then
    echo "[ERROR] .git/hooks directory not found." >&2
    exit 1
  fi
  cat > "${HOOK_PATH}" << 'HOOK_EOF'
#!/bin/bash
set -euo pipefail
REPO_ROOT="$(git rev-parse --show-toplevel)"
exec bash "${REPO_ROOT}/tools/check_lint.sh"
HOOK_EOF
  chmod +x "${HOOK_PATH}"
  echo "[HOOK] Installed git pre-push hook at ${HOOK_PATH}"
  exit 0
fi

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
RAN_AMENT=false

run_linter() {
  local name="$1"
  shift
  if command -v "${name}" >/dev/null 2>&1; then
    RAN_AMENT=true
    echo "[LINT] Running ${name}..."
    if ! "${name}" "$@"; then
      echo "[FAIL] ${name} reported issues." >&2
      FAILED=1
    fi
  else
    echo "[SKIP] ${name} not installed in current environment."
  fi
}

run_linter ament_cpplint --linelength=120
run_linter ament_flake8
run_linter ament_pep257
run_linter ament_lint_cmake
run_linter ament_copyright
run_linter ament_xmllint

# Zero-ROS fallback: always run fast Python static checks (matching ament_cpplint East Asian width)
if ! "${RAN_AMENT}"; then
  echo "[LINT] Running zero-ROS fast lint fallback (CJK display width, whitespace, copyright, Python syntax)..."
  if ! python3 - << 'PY_EOF'
import os
import py_compile
import sys
import unicodedata

CPP_MAX_COLS = 120
PY_MAX_COLS = 99
errors = []

def display_width(line: str) -> int:
    return sum(2 if unicodedata.east_asian_width(ch) in ('F', 'W') else 1 for ch in line)

def check_files(roots, exts, max_cols, check_copyright=True, is_python=False):
    for root in roots:
        if not os.path.isdir(root):
            continue
        for dirpath, _, filenames in os.walk(root):
            for fn in sorted(filenames):
                if not any(fn.endswith(e) for e in exts):
                    continue
                path = os.path.join(dirpath, fn)
                with open(path, 'r', encoding='utf-8') as f:
                    lines = f.readlines()
                if check_copyright:
                    head = ''.join(lines[:15])
                    if 'Copyright' not in head:
                        errors.append(f'{path}:1: missing Copyright header')
                for idx, raw in enumerate(lines, 1):
                    line = raw.rstrip('\r\n')
                    if line.endswith(' ') or line.endswith('\t'):
                        errors.append(f'{path}:{idx}: trailing whitespace')
                    w = len(line) if is_python else display_width(line)
                    if w > max_cols:
                        errors.append(f'{path}:{idx}: line width {w} > {max_cols}')
                if not is_python and path.endswith('.cpp') and not path.startswith('test/'):
                    ns_depths = set()
                    depth = 0
                    fn_depth = None
                    fn_start = 0
                    fn_non_comment = 0
                    prev_sig = ''
                    for idx, raw in enumerate(lines, 1):
                        s = raw.strip()
                        in_code = bool(s) and not s.startswith('//')
                        code_part = raw.split('//', 1)[0]
                        opens = code_part.count('{')
                        closes = code_part.count('}')
                        if opens > 0 and fn_depth is None:
                            sig = (prev_sig + ' ' + code_part).strip()
                            if sig.startswith('namespace') or ' namespace ' in f' {sig} ':
                                ns_depths.add(depth + 1)
                            elif '(' in sig and not sig.startswith(('struct ', 'class ', 'enum ')):
                                fn_depth = depth + 1
                                fn_start = idx
                                fn_non_comment = 0
                        depth += opens - closes
                        if fn_depth is not None:
                            if in_code:
                                fn_non_comment += 1
                            if depth < fn_depth:
                                if fn_non_comment > 500:
                                    errors.append(
                                        f'{path}:{fn_start}: function body {fn_non_comment} '
                                        f'non-comment lines > 500 (cpplint fn_size limit)')
                                fn_depth = None
                                fn_non_comment = 0
                        ns_depths = {d for d in ns_depths if d <= depth}
                        if in_code and opens == 0 and closes == 0:
                            prev_sig = s
                        elif opens > 0 or closes > 0:
                            prev_sig = ''
                if is_python:
                    try:
                        py_compile.compile(path, doraise=True)
                    except py_compile.PyCompileError as exc:
                        errors.append(f'{path}: syntax error: {exc}')

check_files(['include', 'src', 'test'], ('.hpp', '.cpp', '.h'), CPP_MAX_COLS, check_copyright=True)
check_files(['tools', 'launch', 'test'], ('.py',), PY_MAX_COLS, check_copyright=True, is_python=True)

if errors:
    for err in errors[:50]:
        print(f'[FAIL] {err}', file=sys.stderr)
    if len(errors) > 50:
        print(f'[FAIL] ... and {len(errors) - 50} more issue(s).', file=sys.stderr)
    sys.exit(1)
print('[PASS] Zero-ROS fast lint fallback passed.')
PY_EOF
  then
    FAILED=1
  fi
fi

if [[ "${FAILED}" -ne 0 ]]; then
  echo "[RESULT] Lint check FAILED. Fix the issues above before pushing." >&2
  exit 1
fi

echo "[RESULT] All lint checks PASSED."
