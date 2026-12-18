# Changelog

All notable changes to this project. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and
versions follow [Semantic Versioning](https://semver.org/). What was verified on the real hardware (STM32F401 Black Pill,
2× MPU6050, MyoWare 2.0, MeArm) for each release is in its GitHub Release notes; the full story behind each item is in
[`SESSION_LOG.md`](SESSION_LOG.md).

## [Unreleased]

### Added
- `docs/EVALUATION.md`: planned experiments with conditions and metrics (task success rate, motion-triggered grips,
  grip latency, elbow-bend accuracy, calibration across days).
- `tools/analyze_elbow_bend.py`: the elbow-bend reading against upper-arm tilt in recorded raises (−7.2° to +4.2°
  from hanging to horizontal); its tests pin when the gravity-vector angle equals the elbow angle.
- README: a video of the MuJoCo Unitree G1 model driven by the live sensors (`docs/demo_mujoco_g1.gif`, `.mp4`).
- README: two short recordings of the EMG envelope (relaxed, grip), `docs/emg_relaxed.gif`, `docs/emg_grip.gif`.
- `tools/check_all.sh`: runs the CI checks, plus the ThreadSanitizer tests, on a clean clone of the current commit, so
  a file missing from the commit fails locally as it would in CI.

### Changed
- README and PRD no longer state the number of tests, which every new test changed; they say what CI runs.
- `DEVELOPMENT.md` rewritten: build and test commands and the rules the code and documents follow. For the hardware
  and for starting the app after an SWD flash it points to `firmware/README.md`, as `check_hardware_ready.py` now
  does too. `firmware/README.md` also says that this start, a jump straight to the app's reset handler, needs
  firmware from v1.2.0 on.
- The EMG calibration refuses a result whose grip the board could not detect, sends nothing, and offers to record
  again; the check uses each window's midpoint, close to what the firmware's EMA compares.
- The `--mearm` preview and `calibrate_mearm_alignment.py` redraw the MuJoCo window every 20 physics steps (20 ms), as
  the humanoid loop does, instead of after every 1 ms step. The preview no longer computes the old rescale mapping that
  `mearm_pathb` overwrote on every step, and its periodic print, docstring and `--mearm` help describe what drives the
  model now. Comments no longer mention a `--humanoid` flag, which does not exist.
- The documents name the project neuroEdge, as the repository is named (`EdgeNeuro<>` stays the pipeline template).
- PRD §7 lists the EMG level's dependence on posture, re-attached electrodes and wear time, as seen on the live
  readings (not recorded); E5 in docs/EVALUATION.md plans the recordings.
- `phase3_control_loop_main.cpp` is split into hardware modules under `firmware/src/phase3/`, and its comments no
  longer carry the development history. The generated code is unchanged.
- Comments, a test name, the host demos' titles and two messages of `check_hardware_ready.py` no longer use the Phase
  and Stage numbers of the original bring-up plan, which no document defines; they name the firmware target or file,
  as `firmware/README.md` does, and call the pipeline template `EdgeNeuro<>`, not "Pipeline". The comments rewritten
  for this were checked against the code: planned work described as still to come (a PLL setup, DMA, interrupts,
  `Stm32AdcProvider`) is replaced by what the code does, pointers to a README section, file or `SESSION_LOG.md` entry
  that does not say what was cited are corrected or removed, and the `EdgeNeuro<>` example in `pipeline.hpp` follows
  the template's parameters. The firmware images are unchanged.
- `run_demo.py`, the scripted demo, curls the fingers to 0.57 of their range, as the live demo and the grasp tests
  do; with its 0.6 the object slipped after 6–10 s in the 2026-09-07 sweep.
- `summarize_emg_calibration_logs.py` lists the grip level the calibration compares with the threshold (the mean
  window midpoint), not the clench's mean `emg_max`.
- `measure_servo_angles.py` reports how much of the model's shoulder travel the measured envelope's shoulder range
  covers (1500–2100 µs, about 67 % with the committed angle data), not a fixed 1500–1800.
- `emg_percentile` and `apply_anchor_map`, two helpers in `run_demo_live.py` that nothing called, are removed with
  their tests.
- `docs/demo.mp4` re-encoded from the original recording at 1920×1080 (was 1280×720).
- The EMG motion artifact is attributed to what was observed: tugging the sensor cable with the arm still reproduces the
  spikes, and crosstalk from the arm-lifting muscles is not ruled out (it was stated as electrode placement). The next
  step is securing the cable.
- The documents describe the EMG input as the MyoWare's hardware envelope (`ENV`, rectified EMG low-passed at 3.6 Hz),
  and give 1 kHz as the control loop's rate.
- README and PRD report the generic pipeline's on-target latency for the wearable configuration (1 EMG + 6 IMU
  channels) only. The 32-channel stress configuration stays in the benchmark code (`latency_configs.hpp`).
- README: the demo video comes first, right after the tagline, with a caption saying what it shows. The three
  recordings (physical arm, MuJoCo humanoid, EMG envelope) are under one heading, and the system diagram opens
  "What it does". The latency table states that the LDA's weights are placeholders, so it measures computation time
  only.
- The tick line no longer carries `shoulder_pitch`, `shoulder_roll` or the upper-arm gyro (`shoulder_raw_g{x,y,z}`),
  which nothing used for control. The servo build adds what the servos get: `p=` (the four pulse widths in TIM3, µs),
  `hold=` (1 while a failed IMU holds them) and, with a valid calibration, the Path B `tilt=` and `az=`. A servo-build
  line is about 270 bytes (at most 282) instead of about 346, so about 38 lines/s get through at 115200 baud instead
  of 31, and 49 from a build without servos, whose lines are about 219 bytes.
  `check_hardware_ready.py --live-check` looks for a frozen reading in each IMU's raw accelerometer vector instead of
  in `shoulder_pitch/roll`, refuses a number broken mid-line as `run_demo_live.py` does, and says when the flashed
  firmware still sends the old line; `run_demo_live.py` no longer parses or prints the removed fields, and its exit
  summary gives the elbow range only.

### Fixed
- `firmware/README.md` and PRD R3 no longer say the main loop never blocks: after a read stuck for more than 50 ms,
  the I2C bus clear and the sensor wake-up block it (PRD §7).
- PRD and `mearm_drive.hpp` no longer call the start pose known-safe. It was picked by eye; its shoulder/elbow pair is
  inside the measured envelope, which `mearm_servo_maps.hpp` now says.
- PRD's reason for dropping a gyro-based base (gyro noise while gripping ~100× the noise at rest) was measured before
  the 5 Hz DLPF; it now says so, and that the comparison needs repeating.
- `run_demo_live.py`'s serial reader no longer stops on a line broken mid-number (`0.0000.0`): such a line does not
  match and is printed as `[FW]`; before, `float()` raised in the reader thread and the app then reported no data
  from the board.
- A pose or EMG recording during which the board stopped sending is discarded; the link's last sample, repeated,
  looked like valid data, and an EMG threshold from it had no spread. The pose is recorded again once the sensors
  recover; the EMG calibration sends nothing and offers to record again. A failed serial port ends either recording
  at once. Both recordings also take each line once, where they took it on every poll (about 1.5 times per line for
  a pose, three for EMG).
- `run_demo_live_grip_only.py --no-imu` sends `O3` while it waits for data, so a board with no IMU wired starts after
  a reset instead of halting at boot; without the flag, a timeout says to use it. Not by default: `O3` turns off the
  firmware's IMU fault stop until the next reset.
- The serial reader keeps at most 4096 bytes without a line end, and `calibrate_mearm_alignment.py` closes its port
  when its window is closed.
- A sensor that keeps reporting 0 completed I2C reads stays a `no_response` fault; before, the fault faded out
  2.5 s after the first such diag line, because the health check only took counts that changed.
- The firmware's multi-byte I2C reads made the sensor send one byte past the read: ACK was cleared one byte late in
  RM0368's N > 2 receive, so the 3-byte power check also read the undocumented register 0x6D it is meant to avoid.
  The bytes stored were right.
- `run_demo_live.py` no longer calls RIGHT_TWIST a check outside the calibration: both paths send the calibration to
  the board, where it sets the base's right swing, and a calibration whose RIGHT_TWIST is not to the right of FORWARD
  is refused.
- The MeArm base no longer jumps when a raise ends: not raising, it follows at up to 2000 µs/s instead of passing
  the target straight through. Replayed on `data/base_raise_20261004.csv`, the largest 10 ms step drops from 365 µs
  to 20 µs, and the base still reaches the target within 0.3 s of the arm stopping.
- `--skip-emg-calibration`'s help said a saved threshold goes stale only if the MyoWare gain is turned; the relaxed
  level also moves with posture, re-attached electrodes and wear time (PRD §7, E5).
- After an I2C NACK or timeout, the firmware woke the IMU again but did not set its 5 Hz DLPF, which a reset
  returns to 260 Hz; the once-a-second power check then saw an awake sensor and left the DLPF as it was until reboot.
  The wake now sets the DLPF too, and the first read after the NACK, which may come from a sleeping sensor, is dropped
  instead of going into the readings and the shoulder filter. When either wake write fails, here or after the power
  check, both are tried again after the next completed read, as is a DLPF write that failed at boot.
- `run_demo_live.py` waits for the board's first diag line before sending the arm calibration, so a calibration the
  board applied earlier in the same boot no longer reads as confirming the new one. Without a diag line it does not
  send.
- `run_demo_live.py --mearm` with a saved `mearm_alignment` sent the board the calibration at the top of the file,
  while the preview mapped with the poses the alignment captured, possibly on another day or mount. The board now gets
  the alignment's poses too, without a base reach from the top of the file, which belongs to that other capture.
- A fresh arm calibration in `run_demo_live.py` removes a saved `mearm_alignment` from the file. Before, `--mearm`
  ignored it for that run only, and the next `--skip-calibration` run used it again.
- `--mearm` with `--log-file` or `--optional-sensors` stops with an error; before, both were ignored without a word.
- The firmware refuses EMG threshold lines that would grip at rest, never grip or never release (a 0 or above-ADC
  threshold, a 0 release, or a release above the grip threshold); the thresholds in use stay.
- Once its START is out, a blocking I2C write in the firmware ends with STOP on any failure; before, a NACK on a data
  byte used up the whole guard, and a timeout left the transfer open. A START now waits until the previous STOP is
  done (RM0368 forbids writing `CR1` while one is pending); a request that stays pending, or a START that never goes
  out, resets the peripheral instead of staying set. The bus recovery skips waking the sensors unless both SDA and
  SCL are released, also after its STOP, since those writes could only fail. A read timeout no longer requests a
  STOP just before the recovery, which sends its own on the pins.
- After the once-a-second power-register read, the I2C turn passed twice (back to the same sensor), so that sensor
  read twice in a row.
- The firmware queues a tick line only while at most 115 bytes (10 ms at 115200 baud) wait ahead of it. Gated on free
  space alone, a tick line could wait behind up to 896 bytes (78 ms), and the queue stayed near that limit because the
  loop offers a tick line every 10 ms, more bytes than the UART sends. A tick line now starts going out within 10 ms
  of being queued; the UART still limits how many lines per second get through.
- The EMG threshold (`T`) and homing (`R`) commands are sent one byte every 2 ms, as the calibration is, and checked
  against the diag line, which now reports the thresholds in use (`thr_on=`, `thr_rel=`) and counts `R` lines
  (`home_requests=`); a line that did not arrive whole is sent again. A lost byte could drop a threshold line, leaving
  the boot threshold (2800, above every grip in the README's recordings), or shorten its release value, unnoticed.
  `R` counts only as a whole line, so a stray `R` byte no longer starts homing. An overrun flag left set with nothing
  to read was counted again on every loop pass until the next byte arrived; it is now counted once. A non-finite float
  prints as `nan` or `inf` instead of digits. The diag line's size bound grows from 640 to 768 bytes: with its counters
  grown over a long session, the line could exceed 640.
- Descriptions that no longer matched the code:
  - `check_hardware_ready.py` described the streamed `elbow` value as shoulder pitch minus elbow pitch; it is the angle
    between the two IMUs' gravity vectors, and `--live-check` judges each IMU by its I2C read counters, not by `elbow`.
  - `docs/EVALUATION.md` named the generic pipeline `Pipeline`; it is `EdgeNeuro<>`.
  - `CMakeLists.txt` called the CSV-replay demo a twin of the firmware loop; its `shoulder_pitch`/`shoulder_roll` and
    grip are an older version of the control logic (its elbow angle matches the firmware's).
  - The README's tools table did not list `check_hardware_ready.py --live-check`.
  - `check_hardware_ready.py`'s USB-TTL comment pointed to a note outside the repository and to a SESSION_LOG entry
    that does not exist; it now cites the 09-08 to 09-11 entry.
  - `run_demo_live.py`'s serial reader comment said reading raw bytes copes better with a disconnect and reconnect; a
    disconnect stops the reader (`SerialException`), and the MuJoCo viewer loop then ends the demo. The comment now
    says what `split_lines()` does.
  - `sensor_health.py` gave `FROZEN_RUN` (30 identical readings) as ~0.3 s; at the ~34 lines/s the board sends, it is
    ~0.9 s.
  - `capture_arm_motion.py` said its speed estimate is computed exactly as `Vec3OneEuro` computes it; it
    differentiates consecutive samples as the PC receives them, while `Vec3OneEuro` differentiates each 100 Hz reading
    against its own previous output.
  - `run_demo_live.py` pointed to a constant that no longer exists (`SHOULDER_PITCH_FORWARD_OFFSET`), to
    `GripStateMachine::set_threshold()` (now `set_thresholds()`), and to `phase3_control_loop_main.cpp` for code now
    in `firmware/src/phase3/host_link.hpp`.
  - `summarize_emg_calibration_logs.py` described a SUSPECT entry as one whose clench mean missed the threshold; the
    flag compares the clench's mean window midpoint.
  - `calibrate_mearm_alignment.py` said `run_demo_live.py`'s capture function is a closure inside `main()` that cannot
    be imported; it has been a module-level function since 2026-10-03.
  - `gen_mearm_envelope.py` said the envelope comes from three runs; `SOURCES` lists five.
  - `mearm_real.py` listed two modes and a pipeline through the link-angle map; the default mode, `height_reach`, uses
    no such map. It also said the real arm reaches ~1/3 of the model's shoulder travel, true of the 1500–1800 range
    the angle report used; the envelope's range covers about 2/3.
  - Five places in comments pointed to `tools/mujoco_bridge/raw_imu_calibration.json`, which is not in the
    repository. The shoulder calibration basis in `src/mujoco_bridge_demo.cpp` is the normalized REST, FORWARD_RAISE
    and ABDUCTION_LEFT upper-arm averages in `test_imu_to_mujoco.py`'s `POSES`, and the comments now say so.
  - `test_imu_to_mujoco.py` quoted numbers that did not match its `POSES` (upper-arm drift during ELBOW_FLEXION 6.4°,
    not ~16°; elbow swing 129°, not ~110°) and said it catches a wrong shoulder axis remap, which feeds only the
    `shoulder_pitch=`/`shoulder_roll=` fields it does not check.
  - `src/mujoco_bridge_demo.cpp` said its ComplementaryFilter was kept only for an `[OLD]` comparison output, which
    does not exist (`run_demo.py` drives the model from that filter's `shoulder_pitch=`/`shoulder_roll=`), and that
    the angle between the two IMUs' gravity vectors does not depend on the sensor frames; as the firmware's comment
    says, that angle equals the elbow angle only when the two frames coincide with the arm straight and the elbow's
    axis is horizontal.
  - The shoulder decode comments in `tilt_azimuth.hpp`, `test_tilt_azimuth.cpp` and `run_demo_live.py` cited
    SESSION_LOG for 2026-09-04 measurements that its 09-01 → 09-05 entry does not record; they and
    `test_run_demo_live_math.py` quoted numbers that the committed data do not support. The numbers now come from that
    data: the two calibration directions are 36° apart in `test_imu_to_mujoco.py`'s `POSES` and 28° apart in
    `data/shoulder_calibration_golden_2026-09-13.json`, not ~29°; on the ELBOW_FLEXION reading in `POSES`, scaling the
    coefficients by the calibration tilts gives 10.8° for a 6.4° tilt, not ~35° for ~16°. The `tilt_azimuth.hpp`
    header no longer says that ISB's Y-X-Y shoulder sequence locks at 90° elevation (a Y-X-Y sequence is singular at
    0° and 180°).
  - `mearm_real.hpp` and `mearm_drive.hpp` described the shoulder and elbow as driven in `mearm_real.py`'s stretch mode
    through the measured link-angle lines; `real::pulses` is the height_reach mode, which uses neither.
  - `phase3_control_loop_main.cpp` said the PC decodes the streamed raw vectors the same way as the board; the humanoid
    path uses its own oblique decode, and `--mearm` runs Path B without the board's input filter. Its boot EMG
    threshold, 2800, was said to sit below a sustained contraction; a grip in the README's recordings reached about
    1,000–1,550.
  - `servo_startup_ramp.hpp` called the rest pulse and rates placeholders and reasoned from a 1 kHz step; the caller
    sets them, and the firmware steps the ramps at 100 Hz.
  - `mearm_scene.xml` said there is no measured pulse-to-angle conversion and pointed to a comment that no longer
    exists; the link angles were measured on 2026-09-27, though the scene's joint ranges were not converted from them.
  - `complementary_filter.hpp` pointed to `accel_roll_angle` "below"; it is above.
  - `firmware/README.md` gave 450–2500 µs as the bare servo's measured limits; they are 400–2550, and
    `servo_pwm_test` stays 50 µs inside them. The servo limits now give the envelope's shoulder range, 1500–2100.
  - `tilt_azimuth.hpp` and `test_tilt_azimuth.cpp` called the reading opposite REST (tilt 180°) physically
    unreachable; with REST hanging down it is the upper arm straight overhead, at the end of a shoulder's range.
    `tilt_azimuth.hpp` also said the azimuth is undefined only at tilt 0 and is returned as 0 there; it is also
    undefined at 180°, and `atan2` returns an arbitrary angle at both. A vector in `test_tilt_azimuth.cpp` said to
    lie on the unit sphere has length 1.38.
  - `test_imu_to_mujoco.py` said it catches a wrong sign in `run_demo_live.py`'s ctrl mapping, which its `to_ctrl()`
    copies rather than calls; described both kinematics tests as working the same way (`test_arm_kinematics.py` sets
    ctrl and steps the model, `test_arm_workspace.py` sets joint angles); and gave the ComplementaryFilter a
    ~500-tick time constant (about 50 ticks at alpha 0.98 and 1 kHz). Two of its docstrings called the rows it checks
    settled filter output; the fields it checks do not go through the filter.
  - `test_run_demo_live_integration.py` said real calibration data is gitignored
    (`data/shoulder_calibration_golden_2026-09-13.json` is committed), that its synthetic FORWARD and LEFT_TWIST are
    ~55° apart (they are 39° apart), and that it exercises what actually runs live (it calls the real functions but
    copies the loop that wires them). It also listed the EMA smoothing after the decode; it runs before.
- `check_hardware_ready.py --live-check` flashed `firmware/build`, which does not drive the servos, so after the check
  the arm stayed still. It now names the build it flashed and says when that build does not drive the servos, and
  `--build-dir firmware/build-servos` flashes the servo build.

## [1.4.1] — 2026-10-10

The parameters, rates and design statements in README, PRD and firmware/README are now checked against the code in CI,
and the numbers taken from the committed recordings are recomputed from them. No change to what the firmware or the PC
tools do.

### Added
- `tools/test_docs_match_code.py` (CI): stated parameters, rates, design statements and test counts are compared
  with the code; numbers taken from the recordings in `data/` are recomputed. Numbers that come from hardware runs or
  builds (loop rate, latency, firmware size, coverage) are not part of it.

### Changed
- The documents state:
  - Servo commands are computed at 100 Hz and applied at the 50 Hz PWM frame (TIM3 preload).
  - Accelerometer-only direction is a known limitation, with |a| measured on both IMUs during the demo motions (upper
    arm 0.06–0.09 g, forearm 0.10–0.18 g, 95th percentile).
  - `R` homing runs even during an IMU fault (the start pose is known-safe).
  - The base reaches its ends at 1.2× the calibrated LEFT/RIGHT azimuth; the firmware also accepts a measured
    comfortable reach, which no tool captures yet.
  - CPU figures are the generic pipeline's; each run drives one of the two MuJoCo models; an optional sensor is not
    health-checked.
- Code comments describe the current design.

## [1.4.0] — 2026-10-10

Documentation that describes the system as it is implemented, a demo video of the physical arm, on-target latency
numbers, and a fix for a race in the live bridge.

### Added
- **Demo run on the physical arm** (2026-10-09, on video): from hanging, forward, left, the claw hooked a roll
  of tape, lifted it, carried it to the right and released it there (it dropped from claw height). A lowered set-down
  is not yet shown.
- **Pipeline latency measured on the STM32F401**: the host benchmark's two configurations now live in a shared
  header, and the new `pipeline_latency` firmware times them with the DWT cycle counter. At 16 MHz: `<1,6>` 15 µs per
  sample on average (317 µs on the classify tick); `<32,0>` 134 µs on average, but its 1.54 ms classify tick overruns a
  1 ms sample period.

### Changed
- Documentation rewritten to match the current code: README, firmware README, PRD (now a design and
  requirements document) and a condensed development log. Stale references in code comments were updated.
- **Design descriptions corrected to match the implementation**: the MuJoCo MeArm model is driven by a
  different (joint-to-joint) mapping than the physical arm, so it is no longer called a digital twin; control uses
  only the IMUs' accelerometers (the gyroscopes are read but unused, and the complementary filter is diagnostic only);
  servo commands are updated at 100 Hz in a 1 kHz control loop; the measured on-target latency is the generic
  pipeline's, which the arm does not use; only the IMUs are health-checked. PRD §5 gained the sensor-to-DOF mapping, and
  every concrete claim in the documents was checked against the code.

### Fixed
- A live control step could use a sensor sample that never passed the health check: the reader thread stored a
  UART line in several separate updates, and the loops checked one read but computed the pose from another. Each line
  is now stored atomically and each step checks and uses one snapshot. Found while investigating an intermittent CI
  failure.

## [1.3.0] — 2026-10-08

A stable point for the MeArm demo task (hang → forward → left → grip a tape roll → lift → right → place): the EMG grip
holds while the arm moves, and the hardware is documented as it is now wired. This code was verified on the real
arm on 2026-10-07.

### Changed
- **EMG grip uses two thresholds (hysteresis)**. The grip still needs the calibrated threshold, but letting go
  needs falling below a lower release threshold, halfway between the relaxed level and the grip threshold. A gentler
  grip held while the arm moves no longer lets go.
  - The UART `T` command accepts `T<on>,<release>` as well as the old `T<on>`. A malformed line is dropped whole.
  - The calibration computes, sends and saves the release threshold. `--skip-emg-calibration` sends a saved one.

### Added
- **EMG recorded alongside arm motion**: `capture_arm_motion.py --set emg` records relaxed and gripping, still
  and during the demo motion, and replays the board's grip decision to count false grips and false releases.
- **Black Pill pin map and wiring notes** in the README: every pin and what it connects to, the sensor-side WAGO
  wiring, and what a blinking LED at boot means.
- **Recorded data and reference photo**: the EMG motion recording behind the analysis in `SESSION_LOG.md`, and
  the photo that shows which MeArm link to measure.

### Fixed
- Sensor wiring moved from a breadboard to WAGO lever connectors. With the loose contact found by a wiggle test, the
  upper-arm IMU went from about 15 dropouts a second (2026-09-28) to 1 in 28 s of arm movement (hardware change,
  documented in the README).

## [1.2.0] — 2026-10-04

The physical MeArm follows the operator's arm, computed on the STM32 itself from the two IMUs and the EMG sensor.

### Added
- Base driven by upper-arm twist; shoulder and elbow set the claw's height and reach (`height_reach`), always inside the
  measured linkage envelope, including intermediate poses.
- Claw follows the EMG grip. `--mearm` sends the calibrated EMG threshold.
- 1-euro filter on both IMUs, hysteresis on the base, and slow base follow while the arm is being raised.
- Calibration sent to the board over UART at startup (checksummed, validated, resent on a lost byte), so recalibrating
  needs no reflash.
- `R` command: every servo walks back to the start pose.
- Tools for measuring the linkage envelope, servo angles and servo response, and an interactive arm-motion capture.

### Fixed
- The FPU was never enabled in `Reset_Handler` (the apps only ran because the bootloader left it on). The SWD direct
  jump now starts the app reliably.
- UART output is queued instead of busy-waiting, which had slowed the 1 kHz main loop 3.4×.

## [1.1.0] — 2026-09-28

Automatic IMU health checks, so a hardware fault cannot pass for a wrong model.

### Added
- `run_demo_live.py` refuses to start on faulty IMU data (no data, frozen, stuck at full scale, |a| not ≈ 1 g, asleep),
  holds the arm on a fault mid-session, and names a flaky-but-recovering sensor.
- The firmware reads each MPU6050's `PWR_MGMT_1` once a second and wakes a sensor that reset.
- `check_hardware_ready.py --sensors`; `--i2c-scan` requires both 0x68 and 0x69; `tools/watch_imu_raw.py`.
- Golden calibration `data/shoulder_calibration_golden_2026-09-13.json`.
- Servo PWM bring-up firmware for the MeArm's four servos and real arm-range logging.
- `DEVELOPMENT.md`: build commands and working rules for this repository.

## [1.0.0] — 2026-09-13

First stable release: two MPU6050s and the MyoWare EMG drive a full reach → grip → lift → hold cycle on real hardware
end to end, in the MuJoCo humanoid arm.

### Added
- Zero-heap-allocation C++ control loop on the STM32F401 (1 kHz loop reading the EMG envelope, non-blocking I2C for both IMUs).
- Live bridge into MuJoCo (`run_demo_live.py`) with pose and EMG calibration.
- DLPF and EMA tremor smoothing; EMG threshold as mean + K·std, with a long-term log of real calibration sessions.
- Sensors can be marked optional instead of crashing when absent; a firmware compile job in CI.

[Unreleased]: https://github.com/a8901147/neuroEdge/compare/v1.4.1...HEAD
[1.4.1]: https://github.com/a8901147/neuroEdge/compare/v1.4.0...v1.4.1
[1.4.0]: https://github.com/a8901147/neuroEdge/compare/v1.3.0...v1.4.0
[1.3.0]: https://github.com/a8901147/neuroEdge/compare/v1.2.0...v1.3.0
[1.2.0]: https://github.com/a8901147/neuroEdge/compare/v1.1.0...v1.2.0
[1.1.0]: https://github.com/a8901147/neuroEdge/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/a8901147/neuroEdge/releases/tag/v1.0.0
