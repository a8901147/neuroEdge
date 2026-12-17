"""IMU-signal -> MuJoCo integration test. Feeds the real arm poses in POSES as
raw MPU6050 readings through the C++ decode (src/mujoco_bridge_demo.cpp),
maps the decoded values to ctrl values with to_ctrl() below, a copy of the
formulas run_demo_live.py applies, sets those values as the model's joint
angles (qpos, mj_forward) and checks where the wrist ends up. Neither
kinematics test reads sensor data: test_arm_kinematics.py sets ctrl and
steps the model (mj_step), test_arm_workspace.py sets joint angles (qpos,
mj_forward).

It catches, before the hardware is involved, a decode that does not tell a
forward raise from an abduction, and a decoded sign that moves the model the
wrong way (for example, a forward raise that swings the model's arm behind
the shoulder instead of in front). A sign change made only in
run_demo_live.py is not caught: to_ctrl() copies its formulas instead of
calling them.

The shoulder is read from pitch_equiv= / roll_equiv=: tilt_azimuth.hpp's
oblique_decompose_scaled on the calibration basis in
src/mujoco_bridge_demo.cpp. Both are zero at REST by construction, because
the basis's reference is this capture's REST reading; only the elbow angle
is taken relative to REST. shoulder_pitch= / shoulder_roll=
(ComplementaryFilter) are run_demo.py's and are not checked here.

Poses: forward flexion, backward extension, abduction (left), adduction
(right) and elbow flexion, each against REST, within what two IMUs can sense
(shoulder yaw needs a magnetometer, see test_arm_workspace.py's docstring,
and no IMU is on the hand, so the wrist is not observed).

Fixtures: each pose in POSES is the average of five repeats captured in one
sitting with `log_raw_imu.py --repeats 5` (2026-09-05); only these averages
are in the repository. All poses come from that one sitting because the
mount shifts slightly each time the sensors are put on, and comparing poses
from different sittings adds that shift as false motion. Each pose is
written HOLD_TICKS times and read at its last tick.

Usage:
    python3 tools/mujoco_bridge/test_imu_to_mujoco.py
"""

import csv
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import mujoco

REPO_ROOT = Path(__file__).resolve().parents[2]
CPP_BINARY = REPO_ROOT / "build" / "debug-heapguard" / "edgeneuro_mujoco_bridge_demo"
SCENE_XML = REPO_ROOT / "tools" / "mujoco_bridge" / "arm_hand_scene.xml"

sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_demo_live import (  # noqa: E402
    clamp,
    SHOULDER_PITCH_RANGE,
    SHOULDER_ROLL_RANGE,
    ELBOW_OFFSET,
    ELBOW_RANGE,
)

# name -> (upper-arm IMU raw (ax, ay, az), forearm IMU raw (ax, ay, az)) in g:
# per-pose averages of one sitting (see the module docstring).
POSES = {
    "REST": ((0.989913, -0.251028, -0.061491), (0.890306, -0.448106, 0.160676)),
    "FORWARD_RAISE": ((0.240373, -0.545771, 0.824905), (-0.285723, -0.902025, 0.308659)),
    "BACKWARD_EXTENSION": ((0.624760, -0.440018, -0.649655), (0.737540, 0.220604, -0.638560)),
    "ABDUCTION_LEFT": ((0.110822, -0.917584, 0.376458), (-0.062469, -0.666840, -0.718059)),
    "ADDUCTION_RIGHT": ((0.782668, -0.391534, 0.524923), (0.406508, -0.840744, 0.353306)),
    "ELBOW_FLEXION": ((0.995489, -0.140029, -0.086466), (-0.807085, -0.192952, 0.508370)),
}
POSE_ORDER = list(POSES.keys())

# pitch_equiv=, roll_equiv= and elbow= are computed from each raw sample and
# need no settling. HOLD_TICKS is 20 times the ~50-tick time constant
# (alpha 0.98 at 1 kHz) of the ComplementaryFilter behind
# shoulder_pitch=/shoulder_roll=, which this test does not check.
HOLD_TICKS = 1000
LINE_RE = re.compile(
    r"elbow=(?P<elbow>[-\d.eE+]+) "
    r"pitch_equiv=(?P<pitch_equiv>[-\d.eE+]+) roll_equiv=(?P<roll_equiv>[-\d.eE+]+)"
)


def write_fixture_csv(path):
    """Each pose in POSE_ORDER held for HOLD_TICKS ticks back-to-back (see
    HOLD_TICKS for why the fields this test reads need no settling)."""
    with open(path, "w", newline="") as f:
        # lineterminator="\n": csv's default "\r\n" leaves a trailing \r on
        # each line that CsvSignalProvider's C++ parser (std::getline splits
        # on \n only) can't strip, which makes strtof's end-pointer check
        # fail on every row's last field and silently drops the whole file
        # as unparseable (seen: 2000 rows written, 0 decoded).
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(
            ["emg0",
             "imu1_ax", "imu1_ay", "imu1_az", "imu1_gx", "imu1_gy", "imu1_gz",
             "imu2_ax", "imu2_ay", "imu2_az", "imu2_gx", "imu2_gy", "imu2_gz"]
        )
        for name in POSE_ORDER:
            (ax, ay, az), (eax, eay, eaz) = POSES[name]
            for _ in range(HOLD_TICKS):
                writer.writerow([0.0, ax, ay, az, 0.0, 0.0, 0.0, eax, eay, eaz, 0.0, 0.0, 0.0])


def run_decode(csv_path):
    """Runs the real C++ decode binary against the fixture, returns
    {pose_name: (pitch_equiv, roll_equiv, elbow)} using the LAST line of
    each pose's HOLD_TICKS segment."""
    if not CPP_BINARY.exists():
        raise SystemExit(
            f"bridge binary not found: {CPP_BINARY}\n"
            f"build it first: cmake --build build/debug-heapguard "
            f"--target edgeneuro_mujoco_bridge_demo"
        )
    result = subprocess.run(
        [str(CPP_BINARY), str(csv_path)],
        capture_output=True, text=True, check=True,
    )
    lines = result.stdout.strip().splitlines()
    expected = len(POSE_ORDER) * HOLD_TICKS
    if len(lines) != expected:
        raise SystemExit(
            f"expected {expected} decoded lines, got {len(lines)} -- "
            f"binary/fixture mismatch, not a real assertion failure"
        )

    def parse(line):
        m = LINE_RE.search(line)
        if not m:
            raise SystemExit(f"line didn't match LINE_RE: {line!r}")
        return float(m.group("pitch_equiv")), float(m.group("roll_equiv")), float(m.group("elbow"))

    decoded = {}
    for i, name in enumerate(POSE_ORDER):
        decoded[name] = parse(lines[(i + 1) * HOLD_TICKS - 1])
    return decoded


def mujoco_wrist_position(pitch_ctrl, roll_ctrl, elbow_ctrl=1.28):
    """Real mj_forward check -- elbow defaults to 1.28, the confirmed
    hang/straight reference (see run_demo_live.py's ELBOW_OFFSET comment)."""
    model = mujoco.MjModel.from_xml_path(str(SCENE_XML))
    data = mujoco.MjData(model)
    sp_adr = model.jnt_qposadr[model.joint("left_shoulder_pitch_joint").id]
    sr_adr = model.jnt_qposadr[model.joint("left_shoulder_roll_joint").id]
    el_adr = model.jnt_qposadr[model.joint("left_elbow_joint").id]
    shoulder_body = model.body("left_shoulder_roll_link").id
    wrist_body = model.body("left_wrist_yaw_link").id

    data.qpos[sp_adr] = pitch_ctrl
    data.qpos[sr_adr] = roll_ctrl
    data.qpos[el_adr] = elbow_ctrl
    mujoco.mj_forward(model, data)
    return data.xpos[wrist_body] - data.xpos[shoulder_body]  # (front, left, up)


def to_ctrl(decoded, name, rest_elbow):
    """Maps `name`'s decoded (pitch_equiv, roll_equiv, elbow) through the
    exact same formulas run_demo_live.py's main loop uses, returning
    (pitch_ctrl, roll_ctrl, elbow_ctrl). pitch_equiv/roll_equiv need no
    zero-subtraction (already REST-referenced by the calibration basis
    baked into src/mujoco_bridge_demo.cpp); only elbow does."""
    pitch_equiv, roll_equiv, elbow = decoded[name]
    pitch_ctrl = clamp(-pitch_equiv, *SHOULDER_PITCH_RANGE)
    roll_ctrl = clamp(roll_equiv, *SHOULDER_ROLL_RANGE)
    elbow_ctrl = clamp(ELBOW_OFFSET - (elbow - rest_elbow), *ELBOW_RANGE)
    return pitch_ctrl, roll_ctrl, elbow_ctrl


def main():
    with tempfile.TemporaryDirectory() as tmpdir:
        csv_path = Path(tmpdir) / "fixture.csv"
        write_fixture_csv(csv_path)
        decoded = run_decode(csv_path)

    for name in POSE_ORDER:
        p, r, e = decoded[name]
        print(f"decoded {name:20s} pitch_equiv={p:+.4f} roll_equiv={r:+.4f} elbow={e:+.4f}")
    print()

    rest_elbow = decoded["REST"][2]

    failures = []

    def check(cond, msg):
        if not cond:
            failures.append(msg)

    # --- FORWARD_RAISE: pitch up, roll ~exactly 0 (FORWARD_RAISE is one of
    # the 2 calibration poses, so oblique_decompose_scaled recovers (its
    # own tilt, 0) exactly by construction -- a MUCH tighter roll bound
    # than any non-calibration pose can expect, see ADDUCTION_RIGHT/
    # BACKWARD_EXTENSION below), MuJoCo front > 0 ---
    pitch_equiv, roll_equiv, _ = decoded["FORWARD_RAISE"]
    pitch_ctrl, roll_ctrl, _ = to_ctrl(decoded, "FORWARD_RAISE", rest_elbow)
    rel = mujoco_wrist_position(pitch_ctrl, roll_ctrl)
    print(f"FORWARD_RAISE   pitch_equiv={pitch_equiv:+.4f} roll_equiv={roll_equiv:+.4f}  "
          f"ctrl: pitch={pitch_ctrl:+.4f} roll={roll_ctrl:+.4f}  |  "
          f"mujoco (front,left,up)=({rel[0]:+.4f},{rel[1]:+.4f},{rel[2]:+.4f})m")
    check(pitch_equiv >= 0.3,
          f"FORWARD_RAISE: pitch_equiv barely moved ({pitch_equiv:+.4f}) -- "
          f"the decode does not see the forward raise.")
    check(abs(roll_equiv) < 0.1,
          f"FORWARD_RAISE: roll_equiv={roll_equiv:+.4f}, expected ~0 (exact by "
          f"construction -- it's one of the 2 calibration poses).")
    check(rel[0] >= 0.15,
          f"FORWARD_RAISE: MuJoCo front only {rel[0]:+.4f}m, expected >= +0.15m -- "
          f"Data->MuJoCo pitch sign may be wrong.")

    # --- BACKWARD_EXTENSION: pitch down (opposite sign from forward). Not a
    # calibration pose, so roll cross-talk is expected (+0.45 rad in this
    # capture): real shoulder motion does not stay in two orthogonal
    # planes. Only the pitch sign and magnitude and the MuJoCo front
    # position are checked; roll is printed but not bounded. ---
    pitch_equiv, roll_equiv, _ = decoded["BACKWARD_EXTENSION"]
    pitch_ctrl, roll_ctrl, _ = to_ctrl(decoded, "BACKWARD_EXTENSION", rest_elbow)
    rel = mujoco_wrist_position(pitch_ctrl, roll_ctrl)
    print(f"BACKWARD_EXTENSION pitch_equiv={pitch_equiv:+.4f} roll_equiv={roll_equiv:+.4f} (cross-talk, not bounded)  "
          f"ctrl: pitch={pitch_ctrl:+.4f} roll={roll_ctrl:+.4f}  |  "
          f"mujoco (front,left,up)=({rel[0]:+.4f},{rel[1]:+.4f},{rel[2]:+.4f})m")
    check(pitch_equiv <= -0.3,
          f"BACKWARD_EXTENSION: pitch_equiv didn't drop ({pitch_equiv:+.4f}), "
          f"expected <= -0.3 (opposite sign from FORWARD_RAISE).")
    check(rel[0] <= 0.05,  # behind or near-neutral, NOT swung forward like FORWARD_RAISE
          f"BACKWARD_EXTENSION: MuJoCo front={rel[0]:+.4f}m looks like it swung forward, "
          f"not backward -- Data->MuJoCo pitch sign may be wrong for this direction.")

    # --- ABDUCTION_LEFT: roll changes, pitch ~exactly 0 (the other
    # calibration pose -- same reasoning as FORWARD_RAISE's pitch bound
    # above), MuJoCo left component clearly positive ---
    pitch_equiv, roll_equiv, _ = decoded["ABDUCTION_LEFT"]
    pitch_ctrl, roll_ctrl, _ = to_ctrl(decoded, "ABDUCTION_LEFT", rest_elbow)
    rel = mujoco_wrist_position(pitch_ctrl, roll_ctrl)
    print(f"ABDUCTION_LEFT  pitch_equiv={pitch_equiv:+.4f} roll_equiv={roll_equiv:+.4f}  "
          f"ctrl: pitch={pitch_ctrl:+.4f} roll={roll_ctrl:+.4f}  |  "
          f"mujoco (front,left,up)=({rel[0]:+.4f},{rel[1]:+.4f},{rel[2]:+.4f})m")
    check(roll_equiv >= 0.3,
          f"ABDUCTION_LEFT: roll_equiv barely moved ({roll_equiv:+.4f}), expected >= +0.3.")
    check(abs(pitch_equiv) < 0.1,
          f"ABDUCTION_LEFT: pitch_equiv={pitch_equiv:+.4f}, expected ~0 (exact by "
          f"construction -- it's the other calibration pose).")
    check(rel[1] >= 0.1,
          f"ABDUCTION_LEFT: MuJoCo left component only {rel[1]:+.4f}m, expected >= +0.1m "
          f"(positive roll should swing the wrist to the wearer's own left).")

    # --- ADDUCTION_RIGHT: roll the opposite way from abduction. Not a
    # calibration pose, and its direction leans toward FORWARD_RAISE
    # (pitch_equiv +0.61 in this capture) rather than being ABDUCTION_LEFT's
    # opposite, so roll_equiv is only modestly negative (-0.16): the check
    # is its sign. ---
    pitch_equiv, roll_equiv, _ = decoded["ADDUCTION_RIGHT"]
    pitch_ctrl, roll_ctrl, _ = to_ctrl(decoded, "ADDUCTION_RIGHT", rest_elbow)
    rel = mujoco_wrist_position(pitch_ctrl, roll_ctrl)
    print(f"ADDUCTION_RIGHT pitch_equiv={pitch_equiv:+.4f} roll_equiv={roll_equiv:+.4f}  "
          f"ctrl: pitch={pitch_ctrl:+.4f} roll={roll_ctrl:+.4f}  |  "
          f"mujoco (front,left,up)=({rel[0]:+.4f},{rel[1]:+.4f},{rel[2]:+.4f})m")
    check(roll_equiv < 0.0,
          f"ADDUCTION_RIGHT: roll_equiv={roll_equiv:+.4f}, expected clearly negative "
          f"(opposite direction from ABDUCTION_LEFT), even if only modestly so.")
    check(rel[1] <= -0.02,
          f"ADDUCTION_RIGHT: MuJoCo left component={rel[1]:+.4f}m, expected clearly negative "
          f"(toward the wearer's right).")

    # --- ELBOW_FLEXION: elbow angle up, shoulder ~unchanged, MuJoCo wrist pulls up/in ---
    pitch_equiv, roll_equiv, elbow = decoded["ELBOW_FLEXION"]
    pitch_ctrl, roll_ctrl, elbow_ctrl = to_ctrl(decoded, "ELBOW_FLEXION", rest_elbow)
    rel = mujoco_wrist_position(pitch_ctrl, roll_ctrl, elbow_ctrl)
    print(f"ELBOW_FLEXION   pitch_equiv={pitch_equiv:+.4f} roll_equiv={roll_equiv:+.4f}  "
          f"ctrl: pitch={pitch_ctrl:+.4f} roll={roll_ctrl:+.4f} elbow={elbow_ctrl:+.4f}  |  "
          f"mujoco (front,left,up)=({rel[0]:+.4f},{rel[1]:+.4f},{rel[2]:+.4f})m")
    check(elbow - rest_elbow >= 0.5,
          f"ELBOW_FLEXION: decoded elbow angle barely changed ({rest_elbow:+.4f} -> {elbow:+.4f}), "
          f"expected >= +0.5 (this capture's flexion changes it by 2.25 rad, 129deg).")
    # 0.3 rad bound: the upper arm drifted 0.111 rad (6.4deg) from REST
    # while the elbow bent, and oblique_decompose_scaled keeps the shoulder
    # output's magnitude equal to that drift (tests/test_tilt_azimuth.cpp
    # checks both components and the magnitude to within 0.002 rad).
    check(abs(pitch_equiv) < 0.3 and abs(roll_equiv) < 0.3,
          f"ELBOW_FLEXION: shoulder moved (pitch_equiv={pitch_equiv:+.4f}, roll_equiv={roll_equiv:+.4f}) "
          f"more than this capture's 0.111 rad (6.4deg) upper-arm drift explains.")
    check(elbow_ctrl < 1.28 - 0.3,
          f"ELBOW_FLEXION: elbow ctrl={elbow_ctrl:+.4f} isn't meaningfully bent away from "
          f"straight (1.28) -- Data->MuJoCo elbow mapping may be wrong.")

    if failures:
        print("\nFAILED:")
        for f in failures:
            print(f"  - {f}")
        sys.exit(1)
    print("\nPASSED: all 5 poses (forward, backward, left, right, elbow) decode "
          "and map to the expected MuJoCo direction.")


if __name__ == "__main__":
    main()
