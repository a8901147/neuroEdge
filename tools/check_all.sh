#!/usr/bin/env bash
# Runs the checks of .github/workflows/ci.yml on a clean clone of the current commit, plus the ThreadSanitizer tests
# that CI does not run. Only committed files are tested, so a file that was never added to the commit fails here as it
# would in CI. The working tree is not touched.
#
# Usage: tools/check_all.sh [--quick] [--keep]
#   --quick  skip the ASan/UBSan and TSan builds
#   --keep   keep the clone and the logs even when every check passes
#
# Needs git, cmake, python3.12 and the Arm GNU toolchain in ~/.local/arm-toolchain (firmware/README.md). The Python
# environment and the mujoco_menagerie checkout are cached in $NEUROEDGE_CHECK_CACHE (default ~/.cache/neuroedge-check)
# and reused while requirements.txt and the commit pinned in ci.yml stay the same.

set -u -o pipefail

quick=0
keep=0
for arg in "$@"; do
    case "$arg" in
        --quick) quick=1 ;;
        --keep) keep=1 ;;
        -h | --help) sed -n '2,12p' "$0"; exit 0 ;;
        *) echo "unknown option: $arg (see --help)" >&2; exit 2 ;;
    esac
done

repo=$(git -C "$(dirname "$0")" rev-parse --show-toplevel) || exit 2
sha=$(git -C "$repo" rev-parse HEAD) || exit 2
cache=${NEUROEDGE_CHECK_CACHE:-${XDG_CACHE_HOME:-$HOME/.cache}/neuroedge-check}
work=$(mktemp -d "${TMPDIR:-/tmp}/neuroedge-check.XXXXXX") || exit 2
src=$work/src
logs=$work/logs
jobs=$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)
py=$cache/venv/bin/python
toolchain=$HOME/.local/arm-toolchain/bin
mkdir -p "$src" "$logs" "$cache" || exit 2
if command -v ninja >/dev/null 2>&1; then
    export CMAKE_GENERATOR=Ninja
fi

trap 'echo; echo "Interrupted. Clone and logs kept in $work"; exit 130' INT TERM

results=()
failed=0
started=$SECONDS

# run <name> <log name> <command...>: runs the command inside the clone and records PASS or FAIL with its duration.
run() {
    local name=$1 log=$logs/$2.log
    shift 2
    local t0=$SECONDS
    printf '%-46s ' "$name"
    if (cd "$src" && "$@") >"$log" 2>&1; then
        echo "PASS ($((SECONDS - t0)) s)"
        results+=("PASS  $name")
    else
        echo "FAIL ($((SECONDS - t0)) s)  $log"
        results+=("FAIL  $name  ($log)")
        failed=1
    fi
}

skip() {
    printf '%-46s skipped (--quick)\n' "$1"
    results+=("skip  $1")
}

# into the empty directory run() starts in
clone() {
    git clone --quiet "$repo" . && git checkout --quiet --detach "$sha"
}

# configure, build and test one CMake preset
host_preset() {
    cmake --preset "$1" && cmake --build --preset "$1" -j "$jobs" && ctest --preset "$1" -j "$jobs"
}

firmware_all_targets() {
    if [ ! -x "$toolchain/arm-none-eabi-gcc" ]; then
        echo "Arm GNU toolchain not found in $toolchain (see firmware/README.md)"
        return 1
    fi
    cmake -S firmware -B firmware/build && cmake --build firmware/build -j "$jobs"
}

# The servo outputs of phase3_control_loop must be compiled out by default and present when enabled; checked on the
# machine code: references to TIM3's base address (0x40000400), as in ci.yml.
firmware_servo_outputs() {
    cmake -S firmware -B firmware/build-servos -DEDGENEURO_DRIVE_SERVOS=ON &&
        cmake --build firmware/build-servos --target phase3_control_loop -j "$jobs" || return 1
    local off on
    off=$("$toolchain/arm-none-eabi-objdump" -d firmware/build/phase3_control_loop | grep -c 40000400)
    on=$("$toolchain/arm-none-eabi-objdump" -d firmware/build-servos/phase3_control_loop | grep -c 40000400)
    echo "TIM3 base references: default=$off, servos-on=$on"
    "$toolchain/arm-none-eabi-size" firmware/build-servos/phase3_control_loop
    [ "$off" -eq 0 ] && [ "$on" -gt 0 ]
}

# A virtual environment with requirements.txt installed, rebuilt when the interpreter or the file changes.
python_env() {
    local base stamp
    base=$(command -v python3.12 || command -v python3) || return 1
    stamp="$("$base" --version 2>&1) $(git hash-object tools/mujoco_bridge/requirements.txt)"
    if [ -x "$py" ] && [ "$(cat "$cache/venv/.stamp" 2>/dev/null)" = "$stamp" ]; then
        echo "reusing $cache/venv ($stamp)"
        return 0
    fi
    rm -rf "$cache/venv" &&
        "$base" -m venv "$cache/venv" &&
        "$py" -m pip install --quiet -r tools/mujoco_bridge/requirements.txt &&
        echo "$stamp" >"$cache/venv/.stamp"
}

# The unitree_g1 model from mujoco_menagerie at the commit ci.yml pins, linked into the clone where the scenes expect it.
menagerie() {
    local commit dir
    commit=$(grep -oE 'git checkout [0-9a-f]{40}' .github/workflows/ci.yml | head -n 1 | cut -d ' ' -f 3)
    if [ -z "$commit" ]; then
        echo "no pinned mujoco_menagerie commit found in ci.yml"
        return 1
    fi
    dir=$cache/mujoco_menagerie-$commit
    if [ ! -d "$dir/unitree_g1" ]; then
        rm -rf "$dir" &&
            git clone --quiet --no-checkout --depth 1 --filter=blob:none \
                https://github.com/google-deepmind/mujoco_menagerie.git "$dir" &&
            git -C "$dir" sparse-checkout init --cone &&
            git -C "$dir" sparse-checkout set unitree_g1 &&
            git -C "$dir" checkout --quiet "$commit" || return 1
    fi
    ln -s "$dir" mujoco_menagerie
}

# "<working-directory><TAB><arguments>" for every `python3 test_*.py` line of ci.yml, so this script runs exactly the
# list CI runs.
ci_python_tests() {
    "$py" - .github/workflows/ci.yml <<'PY'
import re
import sys

workdir = "."
for line in open(sys.argv[1]):
    s = line.strip()
    if s.startswith("- name:") or s.startswith("- uses:"):
        workdir = "."
    m = re.match(r"working-directory:\s*(\S+)", s)
    if m:
        workdir = m.group(1)
    m = re.match(r"python3 (test_\S+\.py.*)$", s)
    if m:
        print(f"{workdir}\t{m.group(1)}")
PY
}

python_tests() {
    local wd args total=0 failures=0 out
    while IFS=$'\t' read -r wd args; do
        total=$((total + 1))
        echo "=== $wd: python3 $args"
        # args is the script name followed by its flags, so it is split on purpose; stdin is closed so that a test
        # waiting for input fails instead of reading the rest of this list
        # shellcheck disable=SC2086
        if ! (cd "$wd" && "$py" $args </dev/null); then
            echo "FAILED: $wd/$args"
            failures=$((failures + 1))
        fi
    done < <(ci_python_tests)
    # As in ci.yml: test_grasp_coverage.py exits 1 for its known DROPPED poses, so only a crash fails.
    echo "=== tools/mujoco_bridge: python3 test_grasp_coverage.py (a crash fails, a DROPPED result does not)"
    out=$(cd tools/mujoco_bridge && "$py" test_grasp_coverage.py </dev/null 2>&1)
    echo "$out"
    if grep -q "Traceback (most recent call last)" <<<"$out"; then
        echo "FAILED: test_grasp_coverage.py crashed"
        failures=$((failures + 1))
    fi
    echo "$total test files from ci.yml, $failures failed"
    [ "$total" -gt 0 ] && [ "$failures" -eq 0 ]
}

# test_*.py files that ci.yml never mentions (reported, not failed: some need a display or the hardware)
not_in_ci() {
    local f
    for f in "$src"/tools/test_*.py "$src"/tools/mujoco_bridge/test_*.py; do
        grep -qF "$(basename "$f")" "$src/.github/workflows/ci.yml" || echo "${f#"$src"/}"
    done
}

echo "Commit $(git -C "$repo" log -1 --format='%h %s')"
if [ -n "$(git -C "$repo" status --porcelain)" ]; then
    echo "Note: uncommitted and untracked files are not tested."
fi
echo

run "Clone the commit" clone clone
if [ "$failed" -ne 0 ]; then
    echo "Could not clone $repo; see $logs/clone.log"
    exit 1
fi
run "C++ tests (debug-heapguard)" host_debug host_preset debug-heapguard
run "Python environment (cached)" python_env python_env
run "mujoco_menagerie (cached)" menagerie menagerie
run "Python tests (the list in ci.yml)" python_tests python_tests
run "Firmware build (all targets)" firmware_all firmware_all_targets
run "Firmware servo outputs off by default" firmware_servos firmware_servo_outputs
if [ "$quick" -eq 1 ]; then
    skip "C++ tests (ASan + UBSan)"
    skip "C++ tests (TSan, not run by CI)"
else
    run "C++ tests (ASan + UBSan)" host_asan host_preset sanitize-asan-ubsan
    run "C++ tests (TSan, not run by CI)" host_tsan host_preset sanitize-tsan
fi

echo
untested=$(not_in_ci | tr '\n' ' ')
if [ -n "$untested" ]; then
    echo "Not run by ci.yml: $untested"
fi
echo "Total: $((SECONDS - started)) s"
if [ "$failed" -eq 0 ]; then
    echo "All checks passed for ${sha:0:7}."
    if [ "$keep" -eq 1 ]; then
        echo "Clone and logs kept in $work"
    else
        rm -rf "$work"
    fi
    exit 0
fi
echo "Some checks failed:"
for r in "${results[@]}"; do
    case "$r" in FAIL*) echo "  $r" ;; esac
done
echo "Clone and logs kept in $work"
exit 1
