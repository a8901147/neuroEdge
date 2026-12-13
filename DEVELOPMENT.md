# Development notes

How to build, flash and test this repository, and the rules its code and documents follow.
Design and requirements are in [PRD.md](PRD.md); dated findings are in [SESSION_LOG.md](SESSION_LOG.md).
The hardware, its wiring and how to start the app after an SWD flash are in [firmware/README.md](firmware/README.md).

## Build and test

```sh
# Everything CI runs, plus the ThreadSanitizer tests, on a clean clone of the current commit
tools/check_all.sh            # --quick skips the sanitizer builds; --help for details

# Host C++ tests (Debug + malloc_count==0 heap guard)
cmake --preset debug-heapguard && cmake --build --preset debug-heapguard -j
ctest --preset debug-heapguard --output-on-failure

# Host C++ tests (ASan + UBSan)
cmake --preset sanitize-asan-ubsan && cmake --build --preset sanitize-asan-ubsan -j
ctest --preset sanitize-asan-ubsan --output-on-failure

# Firmware (arm-none-eabi cross-compile)
cd firmware && cmake -S . -B build && cmake --build build --target <name>
cmake --build build --target flash_<name>   # needs ST-Link attached

# Python tests (tools/, tools/mujoco_bridge/): .github/workflows/ci.yml lists what CI runs.
```

## Rules

- **No unverified STM32 register values.** Every register field written in `firmware/` is checked against RM0368 or
  the vendored CMSIS header before it is written. If it cannot be verified, the code comment says so. Pin and
  alternate-function mappings cite where they were checked (ST's pin-data XML).
- **Tests on recorded hardware data assert properties, not pinned values.** A test that embeds captured sensor data
  asserts an invariant with headroom (e.g. "spread shrinks by at least 5x"), so it fails when something breaks, not
  when an algorithm is legitimately retuned.
- **Raw data settles disputes.** A threshold, filter or register value is judged against raw data captured on the
  hardware, not against an algorithm's own output or a remembered value.
- **Zero allocation serves the goal, not the reverse.** The goal is smooth, low-cost arm control; trade-offs are judged
  against that.
- **Grip control is uniform-curl, not per-finger.** Per-finger control was tried and dropped: a coverage sweep showed the
  grasp worked at only one pose either way.
- **Documentation claims are checked against the code.** README, PRD and firmware/README state only what the code or a
  dated measurement supports; `tools/test_docs_match_code.py` checks the numbers in CI.
