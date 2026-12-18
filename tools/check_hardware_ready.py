#!/usr/bin/env python3
"""Pre-flight check of the ST-Link, the USB-serial adapter and the STM32 board.

Run this BEFORE flashing/reading UART, instead of discovering mid-task
that the USB-TTL adapter silently dropped: the /dev/tty.usbserial-*
device node can exist while the port is still unusable (opening it
raises a termios EINVAL), so a bare `ls` or even `system_profiler` alone
is NOT enough to confirm the adapter is really ready -- this script
actually opens and configures the port, which is the same operation
flashing/reading will need to do.

Usage:
    python3 tools/check_hardware_ready.py
    python3 tools/check_hardware_ready.py --i2c-scan
    python3 tools/check_hardware_ready.py --live-check

--i2c-scan additionally flashes firmware/src/i2c_bus_scan_main.c (a
permanent diagnostic target, not a bring-up step) and reads its results
back over SWD via OpenOCD. This automates the exact manual process used
when an MPU6050/GY-521 stopped responding after repeated breadboard
handling: it took a long, mostly-manual SWD session (BUSY-bit checks,
address/pin/peripheral swaps, a full 128-address scan cross-tested
against a known-good LCD1602 module) to prove the STM32 side was healthy
and the sensor module itself was at fault (SESSION_LOG.md, 08-17 to
08-18). This flag exists so that process doesn't have to be reinvented
by hand next time an I2C device goes quiet: it flashes the scanner,
waits for it to finish, and reports which addresses (if any) ACKed, plus
whether the bus was already stuck BUSY before the scan even started.

--live-check flashes the product firmware (phase3_control_loop, not
the scanner) and checks the actual thing the MuJoCo bridge depends on:
both MPU6050 wake-up writes succeeding (g_wake_result_shoulder/elbow via
`mdw`), and a few live seconds of real UART output actually containing
changing raw accelerometer readings from both IMUs, with reads
completing on both -- not just "the address ACKed" (--i2c-scan) or
"the port opens" (the basic checks), which both passed multiple times
during phase3_control_loop's bring-up while the arm was still completely
frozen in the MuJoCo viewer, either because the I2C bus was stuck in a
way that only shows up once the real control loop is running, or because
of an unrelated bug (a zero-offset/clamp mismatch between the real
sensors' absolute mounting angle and the simulated joint ranges) that no
I2C-level check could ever catch. This flag automates the exact
multi-step manual sequence (reflash, `mdw` the wake results, capture and
parse raw serial lines) that kept getting re-typed by hand during that
debugging session.
"""
import argparse
import glob
import re
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
FIRMWARE_DIR = REPO_ROOT / "firmware"
BUILD_DIR = FIRMWARE_DIR / "build"
OPENOCD_CFG = FIRMWARE_DIR / "openocd.cfg"
SCAN_TARGET = "i2c_bus_scan"
LIVE_TARGET = "phase3_control_loop"

# firmware/CMakeLists.txt's APP_FLASH_ADDRESS -- every real target (scanner
# or phase3) links here. The first 16KB below it (0x08000000-0x08003fff) is
# the WeAct HID bootloader's own flash, and 0x1fff0000+ is the STM32's
# factory ROM bootloader -- three completely different "why is there no
# UART output" causes that all look identical from a UART capture alone,
# see check_boot_reached_app()'s own comment.
APP_FLASH_ADDRESS = 0x08004000
ROM_BOOTLOADER_BASE = 0x1FFF0000

# One number as the firmware prints it, then a space or the end of the line: the same pattern as NUM in
# tools/mujoco_bridge/run_demo_live.py (test_constants_consistency.py checks they match), so a line broken mid-number
# (0.0000.0) is refused here as it is there.
NUM = r"[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?(?=\s|$)"

# The fields run_demo_live.py parses from the tick line, kept in sync by hand: the firmware's own usart2 print
# statements are the authoritative copy. A format drift shows up as "0 valid lines" below, not a silent false-pass.
LIVE_LINE_RE = re.compile(
    rf"tick=(?P<tick>\d+) grip=(?P<grip>{NUM}) gripping=(?P<gripping>\d) "
    rf"elbow=(?P<elbow>{NUM}) .*?"
    rf"elbow_raw_ax=(?P<elbow_raw_ax>{NUM}) elbow_raw_ay=(?P<elbow_raw_ay>{NUM}) "
    rf"elbow_raw_az=(?P<elbow_raw_az>{NUM}) "
    rf"shoulder_raw_ax=(?P<shoulder_raw_ax>{NUM}) shoulder_raw_ay=(?P<shoulder_raw_ay>{NUM}) "
    rf"shoulder_raw_az=(?P<shoulder_raw_az>{NUM})"
)

# The tick line of firmware older than this tool: it still has shoulder_pitch= between gripping= and elbow=.
OLD_TICK_RE = re.compile(r"tick=\d+ .*\bshoulder_pitch=")

# `elbow` above is not a per-IMU reading: it is the angle (radians) between
# the two IMUs' gravity vectors, computed from both, and 0.0 while either
# has no reading yet. A frozen or odd `elbow` cannot say which IMU is at
# fault. The diag line's completions/nacks/timeouts are counted per IMU at
# the I2C level, so --live-check judges each IMU's health from them below;
# `elbow` is parsed but not checked.
DIAG_LINE_RE = re.compile(
    r"diag shoulder_completions=(?P<shoulder_completions>\d+) "
    r"elbow_completions=(?P<elbow_completions>\d+) "
    r"shoulder_nacks=(?P<shoulder_nacks>\d+) shoulder_timeouts=(?P<shoulder_timeouts>\d+) "
    r"elbow_nacks=(?P<elbow_nacks>\d+) elbow_timeouts=(?P<elbow_timeouts>\d+)"
)


def check_usb_device(*vendor_substrs: str) -> bool:
    try:
        out = subprocess.run(
            ["system_profiler", "SPUSBDataType"], capture_output=True, text=True, timeout=15
        ).stdout
    except Exception:
        return False
    out = out.lower()
    return any(v.lower() in out for v in vendor_substrs)


def check_serial_port():
    """Returns (ok, port_or_None, error_or_None)."""
    candidates = glob.glob("/dev/tty.usbserial-*")
    if not candidates:
        return False, None, "no /dev/tty.usbserial-* device node found"
    port = candidates[0]
    try:
        import serial
    except ImportError:
        return False, port, "pyserial not installed (pip3 install pyserial)"
    try:
        # 115200 matches phase3_control_loop's USART2 rate (usart2_init() in
        # firmware/src/phase3/host_link.hpp). Opening at the "wrong" baud
        # wouldn't actually fail this check either way (baud is a local
        # config, not negotiated with the device), but keep it matching the
        # product firmware.
        ser = serial.Serial(port, 115200, timeout=1)
        ser.close()
        return True, port, None
    except Exception as e:
        return False, port, str(e)


def run_basic_checks() -> tuple:
    """Returns (all_ok, stlink_ok) -- stlink_ok is exposed separately since
    the I2C scan only needs SWD (ST-Link), not the USB-TTL/UART checks."""
    all_ok = True

    stlink_ok = check_usb_device("STMicroelectronics")
    print(f"[{'OK  ' if stlink_ok else 'FAIL'}] ST-Link enumerated over USB")
    all_ok = all_ok and stlink_ok

    # Passes with the FT232RL (FTDI) that firmware/README.md lists, or with
    # a CP2102 (Silicon Labs), which tools/usb_serial_port.py also accepts
    # despite its known lockup (SESSION_LOG.md, 09-08 to 09-11).
    ttl_ok = check_usb_device("Silicon Labs", "FTDI")
    print(f"[{'OK  ' if ttl_ok else 'FAIL'}] USB-TTL (FT232RL/FTDI or CP2102/Silicon Labs) enumerated over USB")
    all_ok = all_ok and ttl_ok

    port_ok, port, err = check_serial_port()
    label = port or "/dev/tty.usbserial-*"
    suffix = f" -- {err}" if err else ""
    print(f"[{'OK  ' if port_ok else 'FAIL'}] {label} opens and configures cleanly{suffix}")
    all_ok = all_ok and port_ok

    if not all_ok:
        print(
            "\nNot ready. If the USB-TTL checks failed: fully unplug the adapter, wait "
            "~10 real seconds, then plug it back in ONCE -- rapid unplug/replug cycles "
            "have repeatedly left the port in this exact stuck state during development, "
            "while one deliberate slow cycle has always fixed it. Re-run this script after."
        )
    return all_ok, stlink_ok


def _nm_addresses(binary: Path) -> dict:
    out = subprocess.run(
        ["arm-none-eabi-nm", str(binary)], capture_output=True, text=True, timeout=15
    ).stdout
    addrs = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3:
            addr, _type, name = parts
            addrs[name] = int(addr, 16)
    return addrs


def _mdw_read(addr: int, count: int = 1) -> list:
    result = subprocess.run(
        [
            "openocd", "-f", str(OPENOCD_CFG),
            "-c", "init", "-c", "halt",
            "-c", f"mdw 0x{addr:08x} {count}",
            "-c", "resume", "-c", "shutdown",
        ],
        capture_output=True, text=True, timeout=30,
    )
    text = result.stdout + result.stderr
    m = re.search(rf"0x{addr:08x}:((?:\s+[0-9a-f]{{8}})+)", text)
    if not m:
        raise RuntimeError(f"could not parse mdw output for 0x{addr:08x}:\n{text}")
    return [int(w, 16) for w in m.group(1).split()]


def _read_pc() -> int:
    result = subprocess.run(
        [
            "openocd", "-f", str(OPENOCD_CFG),
            "-c", "init", "-c", "halt", "-c", "reg pc", "-c", "resume", "-c", "shutdown",
        ],
        capture_output=True, text=True, timeout=30,
    )
    text = result.stdout + result.stderr
    m = re.search(r"pc:\s*0x([0-9a-fA-F]+)", text)
    if not m:
        raise RuntimeError(f"could not parse `reg pc` output:\n{text}")
    return int(m.group(1), 16)


def check_boot_reached_app(poll_seconds: float = 25.0) -> bool:
    """Ground-truth, application-independent check: does execution actually
    reach the flashed app at all? Found 2026-09-10 the hard way -- both
    run_i2c_scan()'s "scan did not complete" and run_live_check()'s "0
    valid lines parsed" look identical whether the real cause is (a) a UART/
    CP2102 problem, (b) an I2C device (e.g. MPU6050) not answering and the
    app's own fail-safe hanging in blink_code() before ever reaching the
    UART prints, or (c) execution never reaching the app's main() at all --
    three unrelated failure classes that all present as "no output". This
    function isolates (c) via SWD alone, with no dependency on anything the
    app itself does, so it can't be masked by an earlier app-level failure.

    Right after an SWD flash the WeAct bootloader often does not jump to the
    app (2026-09-10: only a physical replug worked; by 2026-10-03 even that
    and `reset run` were unreliable; its mechanism is unknown -- the binary
    is closed source). The reliable start since 2026-10-03 is the SWD jump
    straight to the app's Reset_Handler (START_APP_CMD, firmware/README.md). This
    polls for up to poll_seconds, so a start or replug done meanwhile is
    seen, and on failure prints that command.
    """
    print("\n--- Boot sanity check (does execution actually reach the app?) ---")
    print(
        f"    If this was just flashed, start the app with the SWD jump (firmware/README.md):\n"
        f"    {START_APP_CMD}\n"
        f"    Polling for up to {poll_seconds:.0f}s..."
    )
    import time
    deadline = time.time() + poll_seconds
    last_pc = None
    while True:
        pc = _read_pc()
        last_pc = pc
        # ROM bootloader (0x1fff0000+) checked BEFORE the app-region check
        # below, not after -- 0x1fff0000 is numerically >= APP_FLASH_ADDRESS
        # (0x08004000), so `pc >= APP_FLASH_ADDRESS` alone also matches the
        # ROM bootloader range. Checking that first used to make the ROM-
        # bootloader branch below unreachable dead code: a chip genuinely
        # stuck in the ROM bootloader (BOOT0 read high) was misreported as
        # "[OK] ... execution reached main()". Never seen on hardware: every
        # bootloader-stuck case so far was the WeAct HID bootloader
        # (0x08000000-0x08003fff), below APP_FLASH_ADDRESS, which that
        # ordering never affected.
        if ROM_BOOTLOADER_BASE <= pc < ROM_BOOTLOADER_BASE + 0x8000:
            print(
                f"[FAIL] PC=0x{pc:08x} is in the STM32's factory ROM bootloader (0x{ROM_BOOTLOADER_BASE:08x}+) -- "
                "BOOT0 was read high at the last reset. Check the BOOT0 pin/jumper is low, then "
                "power-cycle again."
            )
            return False
        if pc >= APP_FLASH_ADDRESS:
            print(f"[OK  ] PC=0x{pc:08x} is inside the app (>= 0x{APP_FLASH_ADDRESS:08x}) -- execution reached main()")
            return True
        if time.time() >= deadline:
            break
        time.sleep(1.5)

    pc = last_pc
    print(
        f"[FAIL] PC=0x{pc:08x} is still inside the WeAct HID bootloader (0x08000000-0x08003fff) "
        f"after {poll_seconds:.0f}s -- the bootloader did not jump to the app (replug and `reset run` are "
        f"unreliable). Jump to the app directly over SWD:\n       {START_APP_CMD}"
    )
    return False


# Starting the app after an SWD flash: jump straight to its Reset_Handler, bypassing the WeAct bootloader. This
# needs firmware from v1.2.0 on, whose startup.c enables the FPU (see firmware/README.md).
START_APP_CMD = ('openocd -f firmware/openocd.cfg -c "init; reset halt; reg msp [read_memory 0x08004000 32 1]; '
                 'reg pc [expr {[read_memory 0x08004004 32 1] & ~1}]; reg xPSR 0x01000000; resume; exit"')


def run_i2c_scan() -> bool:
    print("\n--- I2C1 bus scan (flashes firmware/src/i2c_bus_scan_main.c) ---")
    if not BUILD_DIR.exists():
        print(f"[FAIL] {BUILD_DIR} does not exist -- run cmake configure first")
        return False

    build = subprocess.run(
        ["cmake", "--build", str(BUILD_DIR), "--target", SCAN_TARGET],
        capture_output=True, text=True, timeout=120,
    )
    if build.returncode != 0:
        print("[FAIL] build failed:\n" + build.stdout[-2000:] + build.stderr[-2000:])
        return False

    binary = BUILD_DIR / SCAN_TARGET
    addrs = _nm_addresses(binary)
    required = ["g_scan_bitmap", "g_scan_done", "g_bus_busy_before_scan"]
    missing = [n for n in required if n not in addrs]
    if missing:
        print(f"[FAIL] symbols missing from binary (rebuild stale?): {missing}")
        return False

    flash = subprocess.run(
        ["cmake", "--build", str(BUILD_DIR), "--target", f"flash_{SCAN_TARGET}"],
        capture_output=True, text=True, timeout=60,
    )
    flash_out = flash.stdout + flash.stderr
    # Not gating on returncode: OpenOCD's `shutdown` command commonly exits
    # non-zero even after a clean, verified flash -- the text markers are
    # the reliable signal.
    if "** Programming Finished **" not in flash_out or "** Verified OK **" not in flash_out:
        print("[FAIL] flash failed:\n" + flash_out[-2000:])
        return False
    print("[OK  ] flashed i2c_bus_scan")

    if not check_boot_reached_app():
        return False

    import time
    time.sleep(1.5)  # 126-address scan completes well within this

    busy_before = _mdw_read(addrs["g_bus_busy_before_scan"])[0]
    scan_done = _mdw_read(addrs["g_scan_done"])[0]
    bitmap = _mdw_read(addrs["g_scan_bitmap"], 4)

    # g_bus_busy_before_scan holds I2C1->SR2 & I2C_SR2_BUSY -- the raw
    # masked bit value (0x2 for the BUSY bit, not a normalized 0/1), so
    # "busy" is "nonzero", not "== 1". (Found this the hard way: it
    # mis-reported a real stuck-BUSY case as an "unexpected" value instead
    # of the proper FAIL below.)
    if busy_before == 0:
        print("[OK  ] I2C1 bus was not BUSY before the scan")
    else:
        print(
            f"[FAIL] I2C1 bus was already BUSY (stuck) before the scan even started (raw=0x{busy_before:08x}) -- "
            "a device is holding SDA or SCL low, or the peripheral's internal state is "
            "wedged. Check module seating, then re-run (SWRST in i2c1_init() should "
            "clear a wedged peripheral state, but not a genuinely shorted/held line)."
        )

    if scan_done != 1:
        print(f"[FAIL] scan did not complete (g_scan_done=0x{scan_done:08x}) -- target may be halted/crashed")
        return False

    found = []
    for word_idx, word in enumerate(bitmap):
        for bit in range(32):
            if word & (1 << bit):
                found.append(word_idx * 32 + bit)

    ok, lines = evaluate_scan(found, busy_before, scan_done)
    for l in lines:
        print(l)
    return ok


# This project needs BOTH MPU6050s (SESSION_LOG 2026-09-27: the scan once printed "All checks passed" with only 0x69
# answering, which is how a loose upper-arm sensor went unnoticed).
EXPECTED_ADDRESSES = {0x68: "upper arm MPU6050 (AD0 open)", 0x69: "forearm MPU6050 (AD0 to 3.3V)"}


def evaluate_scan(found, busy_before, scan_done):
    """(ok, printable lines) for a finished scan: every expected address must ACK, the bus must not have been BUSY."""
    if scan_done != 1:
        return False, [f"[FAIL] scan did not complete (g_scan_done=0x{scan_done:08x}) -- target may be halted/crashed"]
    lines = []
    ok = busy_before == 0
    if not found:
        lines.append(
            "[FAIL] scan complete -- no address ACKed. If a device is definitely "
            "connected: re-check power (measure VCC-GND directly, don't trust an "
            "onboard LED alone), then SCL/SDA continuity end-to-end. If those are "
            "all fine, suspect the connected module itself -- cross-test with a "
            "known-good I2C device (any different chip with a known address) "
            "before assuming the STM32 side is at fault.")
        return False, lines
    lines.append("[OK  ] scan complete -- ACK from: " + ", ".join(f"0x{a:02x}" for a in found))
    for addr, what in EXPECTED_ADDRESSES.items():
        if addr in found:
            lines.append(f"[OK  ] 0x{addr:02x} {what} answers")
        else:
            ok = False
            lines.append(f"[FAIL] 0x{addr:02x} {what} does not answer -- check its Vin/GND/SCL/SDA wiring "
                         f"(if it drops out whenever the arm moves, a contact is loose)")
    extra = [a for a in found if a not in EXPECTED_ADDRESSES]
    if extra:
        lines.append("[NOTE] other addresses that answered (not this project's MPU6050s): " + ", ".join(f"0x{a:02x}" for a in extra))
    return ok, lines


def parse_tick_raw(text):
    """(upper_arm, forearm) raw accel vectors from one firmware tick line, each None if absent. Parsed separately:
    the real firmware sends elbow_raw BEFORE shoulder_raw (a first version assumed the opposite and saw no data)."""
    import re
    out = []
    for name in ("shoulder", "elbow"):
        m = re.search(rf"{name}_raw_ax=(\S+) {name}_raw_ay=(\S+) {name}_raw_az=(\S+)", text)
        out.append(tuple(float(x) for x in m.groups()) if m else None)
    return out[0], out[1]


def run_sensor_check(read_line, clock, seconds=3.0, max_seconds=8.0):
    """Reads the running phase3_control_loop's UART for `seconds` (nothing is flashed) and judges both IMUs with
    sensor_health. Returns (ok, printable lines)."""
    import re
    import sensor_health as sh
    diag_re = re.compile(r"shoulder_completions=(\d+) elbow_completions=(\d+)")
    mon = sh.HealthMonitor()
    start = clock()
    got_any = False
    got_diag = False
    # at least `seconds`; if no diag line has arrived yet, keep going up to `max_seconds` -- a failing sensor slows the
    # firmware's own clock, so its once-a-second diag line can arrive only every few real seconds (2026-09-28)
    while clock() - start < seconds or (not got_diag and clock() - start < max_seconds):
        text = read_line()
        up, fore = parse_tick_raw(text)
        if up is not None or fore is not None:
            got_any = True
            mon.add_sample(clock(), up, fore)
        d = diag_re.search(text)
        if d:
            got_diag = True
            mon.add_diag(clock(), int(d.group(1)), int(d.group(2)))
            mon.add_hardware(clock(), sh.parse_diag_line(text))
    if not got_any:
        return False, ["[FAIL] no sensor data received -- is the board running phase3_control_loop, and did the app actually "
                       "start after flashing? (check with --boot-check)"]
    rep = mon.report(clock())
    if sh.passes_pre_use_check(rep):         # the data is right (option A, 2026-09-28: flaky-but-recovering passes)
        lines = ["[OK  ] both MPU6050s read correctly (noisy, about 1 g, not frozen or stuck at full scale)"]
        for w in rep.warnings:
            if w.kind == "slow_data":
                continue
            label, addr = sh.SENSORS[w.sensor]
            lines.append(f"[NOTE] {label} MPU6050 ({addr}): {sh.KIND_TEXT[w.kind]}  [{w.detail}]"
                         f" -- the data is still correct, but the contact is unstable; secure this sensor's wiring")
        slow = [w for w in rep.warnings if w.kind == "slow_data"]
        if slow:
            lines.append(f"[NOTE] slow data rate ({slow[0].detail}; normally 38-49/s) -- fine for the demo, motion is "
                         f"just slightly less smooth")
        return True, lines
    # only what CAUSED the failure (the data cannot be trusted), not the incidental notes
    return False, ["[FAIL] " + sh.format_warning(sh.Report(False, rep.problems, []))]


def check_sensors(port, seconds=3.0):
    import serial
    import time as _time
    ser = serial.Serial(port, 115200, timeout=0.2)
    try:
        ok, lines = run_sensor_check(lambda: ser.readline().decode(errors="ignore"), _time.monotonic, seconds)
    except serial.SerialException as exc:
        ok, lines = False, [f"[FAIL] could not read the serial port: {exc}\n"
                            f"       Most common cause: another program (run_demo_live.py, watch_imu_raw.py, miniterm) "
                            f"has the port open -- close it (Ctrl+C) and retry; or the USB-serial adapter was unplugged."]
    finally:
        ser.close()
    print("\n--- Sensor health (reads the running firmware, nothing is flashed) ---")
    for l in lines:
        print(l)
    return ok


def servos_enabled(build_dir: Path):
    """EDGENEURO_DRIVE_SERVOS in build_dir's CMakeCache.txt: True or False, None if the cache has no such entry."""
    cache = build_dir / "CMakeCache.txt"
    if not cache.exists():
        return None
    for line in cache.read_text(errors="replace").splitlines():
        if line.startswith("EDGENEURO_DRIVE_SERVOS:"):
            return line.split("=", 1)[1].strip().upper() in ("ON", "TRUE", "1", "YES", "Y")
    return None


def run_live_check(port: str, build_dir: Path = BUILD_DIR) -> bool:
    print(f"\n--- Live check (flashes firmware/src/{LIVE_TARGET}_main.cpp) ---")
    if not build_dir.exists():
        print(f"[FAIL] {build_dir} does not exist -- run cmake configure first")
        return False

    build = subprocess.run(
        ["cmake", "--build", str(build_dir), "--target", LIVE_TARGET],
        capture_output=True, text=True, timeout=120,
    )
    if build.returncode != 0:
        print("[FAIL] build failed:\n" + build.stdout[-2000:] + build.stderr[-2000:])
        return False

    binary = build_dir / LIVE_TARGET
    addrs = _nm_addresses(binary)
    required = ["g_wake_result_shoulder", "g_wake_result_elbow"]
    missing = [n for n in required if n not in addrs]
    if missing:
        print(f"[FAIL] symbols missing from binary (rebuild stale?): {missing}")
        return False

    flash = subprocess.run(
        ["cmake", "--build", str(build_dir), "--target", f"flash_{LIVE_TARGET}"],
        capture_output=True, text=True, timeout=60,
    )
    flash_out = flash.stdout + flash.stderr
    if "** Programming Finished **" not in flash_out or "** Verified OK **" not in flash_out:
        print("[FAIL] flash failed:\n" + flash_out[-2000:])
        return False
    print(f"[OK  ] flashed {LIVE_TARGET} from {build_dir}")
    if not servos_enabled(build_dir):
        print("[NOTE] this build does not drive the servos (EDGENEURO_DRIVE_SERVOS is not ON), so the arm stays still "
              f"until a servo build is flashed, e.g. with --build-dir {FIRMWARE_DIR / 'build-servos'}")

    if not check_boot_reached_app():
        return False

    try:
        import serial
    except ImportError:
        print("[FAIL] pyserial not installed (pip3 install pyserial) -- can't capture live data")
        return False
    ser = serial.Serial(port, 115200, timeout=1)
    # check_boot_reached_app() above can spend up to ~25s polling while the
    # OS-level receive buffer keeps silently filling with whatever the board
    # streams during that wait (nothing has read the port yet) -- on top of
    # that, this port may not be freshly opened at the OS level either, so
    # bytes from BEFORE this flash can still be sitting in the buffer too.
    # Without clearing it, the first bytes read here can be stale/pre-flash
    # data ahead of fresh post-flash data in the same read, which looks like
    # the tick counter running backward (observed 2026-09-12: ticks[0]
    # =218990, a leftover high count from the previous boot, then ticks[-1]
    # =1100 from the fresh one) and fails a perfectly healthy board.
    ser.reset_input_buffer()

    import time
    time.sleep(1.0)  # let both wake-up writes (each blocking, at boot) complete

    wake_shoulder = _mdw_read(addrs["g_wake_result_shoulder"])[0]
    wake_elbow = _mdw_read(addrs["g_wake_result_elbow"])[0]
    # Both are `int`, so a nonzero mdw word IS the failure code already
    # (no BUSY-style raw-vs-normalized bit-mask gotcha here, unlike
    # g_bus_busy_before_scan above). 0xffffffff (still the linker's -1
    # initializer) means this specific write was never even attempted --
    # e.g. the shoulder write NACKed and, if required, the app is now
    # hanging in blink_code() before ever reaching the elbow write. Each
    # code is mpu6050_write_reg_blocking()'s own return value: 1/2/3/4 =
    # timed out waiting for SB/ADDR-or-NACK/TXE-or-BTF/BTF respectively.
    wake_ok = wake_shoulder == 0 and wake_elbow == 0
    if wake_ok:
        print("[OK  ] both MPU6050 wake-up writes succeeded (g_wake_result_shoulder/elbow == 0)")
    else:
        def _describe(name, code):
            if code == 0xFFFFFFFF or code == -1:
                return f"{name}: never attempted (an earlier required sensor likely hung the boot in blink_code())"
            if code == 0:
                return f"{name}: OK"
            return f"{name}: FAILED, code={code} (1/2=NACK/timeout on I2C address phase, 3/4=timeout writing register/value)"
        print(
            "[FAIL] wake-up write failed -- "
            f"{_describe('shoulder', wake_shoulder)}; {_describe('elbow', wake_elbow)}. "
            "This is a per-device I2C result, independent of UART -- check that specific "
            "sensor's VCC/GND/SDA/SCL wiring. Use --i2c-scan to test both devices' presence "
            "without depending on either one's wake write succeeding first."
        )

    samples = []
    diag_samples = []
    old_tick_lines = 0
    try:
        print(f"capturing ~3s of live UART data on {port} @ 115200 baud...")
        buf = b""
        deadline = time.time() + 3.0
        while time.time() < deadline:
            chunk = ser.read(256)
            if not chunk:
                continue
            buf += chunk
            while b"\r\n" in buf:
                raw, buf = buf.split(b"\r\n", 1)
                line = raw.decode("utf-8", errors="ignore")
                match = LIVE_LINE_RE.search(line)
                if not match and OLD_TICK_RE.search(line):
                    old_tick_lines += 1
                if match:
                    samples.append({k: float(v) if k != "tick" and k != "gripping" else int(v)
                                     for k, v in match.groupdict().items()})
                    continue
                diag_match = DIAG_LINE_RE.search(line)
                if diag_match:
                    diag_samples.append({k: int(v) for k, v in diag_match.groupdict().items()})
    except Exception as e:
        print(f"[FAIL] could not read {port}: {e}")
        return False
    finally:
        ser.close()

    if not samples:
        print(
            "[FAIL] 0 valid lines parsed in 3s -- either nothing is being transmitted "
            "(firmware stuck, e.g. retrying a wedged I2C bus after boot) or the line "
            "format drifted from LIVE_LINE_RE above. Try `python3 -m serial.tools.miniterm "
            f"{port} 115200` to see the raw output directly."
        )
        if old_tick_lines:
            print(f"[HINT] {old_tick_lines} lines are the tick line of firmware older than this tool (they have "
                  f"shoulder_pitch=): rebuild {build_dir} from this checkout (cmake --build {build_dir}) and re-run.")
        return False
    print(f"[OK  ] {len(samples)} lines parsed")

    ticks = [s["tick"] for s in samples]
    # tick_count is a plain free-running uint32_t in firmware, never reset --
    # any decrease within one capture is necessarily a bad sample, not the
    # counter itself going backward. A single corrupted/reordered line right
    # at the start or end of the capture (the buffer-boundary right after
    # check_boot_reached_app()'s own SWD access, or the general dropped-byte
    # class test_serial_parsing.py's LineRegexRobustnessTest documents) can
    # make a naive ticks[0] vs ticks[-1] comparison fail on an otherwise
    # perfectly healthy board (observed 2026-09-12). Trim one sample off
    # each end before comparing -- cheap insurance against exactly that,
    # without hiding a real problem (a genuinely stuck/restarting board
    # would still fail this over dozens of interior samples too).
    trimmed = ticks[1:-1] if len(ticks) > 4 else ticks
    tick_alive = trimmed[-1] > trimmed[0] if len(trimmed) > 1 else False
    print(f"[{'OK  ' if tick_alive else 'FAIL'}] tick counter advancing "
          f"({ticks[0]} -> {ticks[-1]})" if ticks else "[FAIL] no tick values")
    if not tick_alive:
        print(
            "    NOTE: this exact symptom was investigated 2026-09-12/13 -- a suspected "
            "cause (the _mdw_read() calls just above this, each opening its own openocd "
            "session, disturbing sample ordering) was tested three separate ways "
            "(an isolated repeated-halt/resume test, a long-no-read buffer-overflow test, "
            "and a full faithful replay of this exact function's remaining logic) and never "
            "reproduced. Most likely already fixed by this function's own "
            "ser.reset_input_buffer() call, or was an artifact of concurrent manual SWD "
            "commands during the original debugging session, not something this script does "
            "to itself when run alone. If this reappears, it's a genuinely new occurrence, "
            "not the same still-open issue -- try `python3 -m serial.tools.miniterm` "
            "directly (no SWD at all) to isolate this run's actual cause fresh."
        )

    # Each IMU's raw accelerometer vector must change during the capture: a
    # live sensor's readings change from line to line (sensor_health.py's
    # FROZEN_RUN treats 30 identical ones in a row as frozen), while a sensor
    # whose reads never complete leaves the firmware's 0.0 in place with the
    # tick counter still advancing.
    data_ok = True
    for name, prefix in (("shoulder IMU (0x68)", "shoulder_raw_"), ("elbow IMU (0x69)", "elbow_raw_")):
        vectors = [tuple(s[prefix + axis] for axis in ("ax", "ay", "az")) for s in samples]
        spread = max(max(v[i] for v in vectors) - min(v[i] for v in vectors) for i in range(3))
        stuck = spread < 1e-6
        if stuck:
            data_ok = False
        print(f"[{'FAIL' if stuck else 'OK  '}] {name} raw accel: "
              f"{'frozen at ' + str(vectors[0]) if stuck else f'varying (spread={spread:.4f} g)'}")

    # Per-IMU health via the diag line's completions/nacks/timeouts, not
    # `elbow`'s spread: `elbow` combines both IMUs (see DIAG_LINE_RE's
    # comment above), so it cannot say which one is at fault.
    # run_demo_live.py's imu_liveness() uses the same completion counters.
    if not diag_samples:
        print(
            "[FAIL] no diag line (shoulder/elbow_completions) seen in 3s -- the firmware "
            "emits one about once a second, so this capture window should have caught one; "
            "re-run, or check for a LIVE_LINE_RE/DIAG_LINE_RE format drift."
        )
        data_ok = False
    else:
        last_diag = diag_samples[-1]
        for name, addr, completions_key, nacks_key, timeouts_key in [
            ("shoulder IMU (0x68)", "shoulder", "shoulder_completions", "shoulder_nacks", "shoulder_timeouts"),
            ("elbow IMU (0x69)", "elbow", "elbow_completions", "elbow_nacks", "elbow_timeouts"),
        ]:
            completions = last_diag[completions_key]
            imu_ok = completions > 0
            if not imu_ok:
                data_ok = False
                nacks, timeouts = last_diag[nacks_key], last_diag[timeouts_key]
                cause = (f"timing out (bus wedged, timeouts={timeouts})" if timeouts > 0
                         else f"NACKing (device not answering, nacks={nacks})" if nacks > 0
                         else "not completing (cause unclear from this window)")
                print(f"[FAIL] {name}: 0 completions in the last ~1s window -- {cause}")
            else:
                print(f"[OK  ] {name}: {completions} completions in the last ~1s window")

    if not data_ok:
        print(
            "\nAn IMU with a frozen raw accel vector or 0 completions above "
            "means that IMU's reads have never completed successfully since boot, even "
            "though the port is open and other fields are updating -- re-check that "
            "specific sensor's wiring, not the STM32 side, which the "
            "above wake/tick checks already confirmed is healthy."
        )

    return wake_ok and tick_alive and data_ok


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--i2c-scan", action="store_true",
        help="also flash the I2C1 bus scanner and report which addresses ACK",
    )
    parser.add_argument(
        "--live-check", action="store_true",
        help="flash phase3_control_loop, then check that both IMUs woke up and are read and the shoulder data changes",
    )
    parser.add_argument(
        "--build-dir", type=Path, default=BUILD_DIR,
        help="the build --live-check flashes (default: firmware/build); only a build configured with "
             "-DEDGENEURO_DRIVE_SERVOS=ON, such as firmware/build-servos, drives the arm",
    )
    parser.add_argument(
        "--sensors", action="store_true",
        help="read the running phase3_control_loop for 3 s (nothing is flashed) and check both MPU6050s are healthy",
    )
    parser.add_argument(
        "--boot-check", action="store_true",
        help="standalone: poll (no reflash) for execution to reach whatever is currently "
             "flashed -- run this right after you've manually power-cycled the board",
    )
    args = parser.parse_args()

    if args.boot_check:
        sys.exit(0 if check_boot_reached_app() else 1)

    basic_ok, stlink_ok = run_basic_checks()

    i2c_ok = True
    if args.i2c_scan:
        if not stlink_ok:
            print("\n[SKIP] I2C scan needs a working ST-Link -- fix the above first")
            i2c_ok = False
        else:
            i2c_ok = run_i2c_scan()

    sensors_ok = True
    if args.sensors:
        _, port, _ = check_serial_port()
        if not port:
            print("\n[SKIP] sensor check needs the USB-TTL port -- fix the above first")
            sensors_ok = False
        else:
            sensors_ok = check_sensors(port)

    live_ok = True
    if args.live_check:
        _, port, _ = check_serial_port()
        if not stlink_ok or not port:
            print("\n[SKIP] live check needs both a working ST-Link and USB-TTL port -- fix the above first")
            live_ok = False
        else:
            live_ok = run_live_check(port, args.build_dir)

    if not (basic_ok and i2c_ok and live_ok and sensors_ok):
        sys.exit(1)

    print("\nAll checks passed -- safe to flash/read.")
    sys.exit(0)


if __name__ == "__main__":
    main()
