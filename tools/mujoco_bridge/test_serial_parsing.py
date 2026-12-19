"""Tests run_demo_live.py's serial-stream parsing: split_lines()'s buffer/
chunk handling, and LINE_RE/SHOULDER_RAW_RE/ELBOW_RAW_RE/DIAG_LINE_RE's
robustness against malformed input. Real serial reads never land neatly on
line boundaries, and a real wire glitch (see SESSION_LOG.md's 2026-09-05 loose-
connection finding) can corrupt or truncate bytes -- none of that was
tested before this file. test_imu_to_mujoco.py exercises these same
regexes, but only against known-good output from a real subprocess
(`raise SystemExit` if a line doesn't match), which tests the happy path,
not resilience to a bad one.

Usage:
    python3 -m unittest tools/mujoco_bridge/test_serial_parsing.py -v
    python3 tools/mujoco_bridge/test_serial_parsing.py
"""

import contextlib
import io
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_demo_live as rdl  # noqa: E402

# A realistic well-formed line, same field set/order phase3_control_loop_main.cpp
# actually sends (see run_demo_live.py's LINE_RE/SHOULDER_RAW_RE/ELBOW_RAW_RE).
FULL_LINE = (
    "tick=12345 grip=0.500 gripping=1 shoulder_pitch=0.123 shoulder_roll=-0.045 "
    "elbow=0.678 shoulder_raw_ax=+0.020 shoulder_raw_ay=+0.050 shoulder_raw_az=+0.980 "
    "shoulder_raw_gx=+0.001 shoulder_raw_gy=-0.002 shoulder_raw_gz=+0.000 "
    "elbow_raw_ax=-0.010 elbow_raw_ay=+0.030 elbow_raw_az=+0.990"
)

DIAG_LINE = (
    "diag shoulder_completions=250 elbow_completions=248 shoulder_nacks=0 "
    "shoulder_timeouts=0 elbow_nacks=0 elbow_timeouts=2 active_reader_state=1 "
    "shoulder_wake_result=0 elbow_wake_result=0 shoulder_required=1 elbow_required=1 "
    "bus_recovery_attempts=0 bus_recovery_freed=0"
)


class SplitLinesTest(unittest.TestCase):
    def test_single_complete_line(self):
        lines, buf = rdl.split_lines(b"", b"hello\r\n")
        self.assertEqual(lines, ["hello"])
        self.assertEqual(buf, b"")

    def test_multiple_lines_in_one_chunk(self):
        lines, buf = rdl.split_lines(b"", b"one\r\ntwo\r\nthree\r\n")
        self.assertEqual(lines, ["one", "two", "three"])
        self.assertEqual(buf, b"")

    def test_no_newline_yet_stays_buffered(self):
        lines, buf = rdl.split_lines(b"", b"partial")
        self.assertEqual(lines, [])
        self.assertEqual(buf, b"partial")

    def test_line_split_across_two_chunks(self):
        # This is the realistic case: pyserial's ser.read(256) has no
        # reason to land on a \r\n boundary -- a real line WILL sometimes
        # arrive split across two reads.
        lines1, buf = rdl.split_lines(b"", b"tick=1 gr")
        self.assertEqual(lines1, [])
        lines2, buf = rdl.split_lines(buf, b"ip=0.5\r\n")
        self.assertEqual(lines2, ["tick=1 grip=0.5"])
        self.assertEqual(buf, b"")

    def test_split_across_three_chunks(self):
        buf = b""
        collected = []
        for chunk in (b"ab", b"cd", b"ef\r\n"):
            lines, buf = rdl.split_lines(buf, chunk)
            collected.extend(lines)
        self.assertEqual(collected, ["abcdef"])

    def test_trailing_partial_line_preserved_after_complete_ones(self):
        lines, buf = rdl.split_lines(b"", b"complete\r\nincomplete")
        self.assertEqual(lines, ["complete"])
        self.assertEqual(buf, b"incomplete")

    def test_corrupted_bytes_do_not_raise(self):
        # A real wire glitch can flip/drop bits mid-transmission -- this
        # produces invalid UTF-8, not necessarily readable garbage.
        # errors="ignore" must hold: no exception, some string comes out.
        garbage = b"tick=1 grip=\xff\xfe\x00garbled\r\n"
        lines, buf = rdl.split_lines(b"", garbage)
        self.assertEqual(len(lines), 1)
        self.assertEqual(buf, b"")

    def test_empty_chunk_is_a_noop(self):
        lines, buf = rdl.split_lines(b"existing", b"")
        self.assertEqual(lines, [])
        self.assertEqual(buf, b"existing")

    def test_bytes_without_a_line_end_stay_bounded(self):
        # a wrong baud rate or other firmware: no \r\n ever arrives, and the buffer must not grow without limit
        buf = b""
        for _ in range(100):
            lines, buf = rdl.split_lines(buf, b"\xaa" * 1000)
            self.assertEqual(lines, [])
        self.assertLessEqual(len(buf), rdl.MAX_LINE_BYTES)
        lines, buf = rdl.split_lines(buf, b"\r\ntick=1\r\n")
        self.assertEqual(lines[-1], "tick=1")
        self.assertEqual(buf, b"")


class LineRegexRobustnessTest(unittest.TestCase):
    """LINE_RE/SHOULDER_RAW_RE/ELBOW_RAW_RE/DIAG_LINE_RE must match a real
    well-formed line, and -- just as importantly -- correctly return None
    (not crash, not false-positive on garbage) for a truncated or
    corrupted one. reader_thread_main relies on exactly this: an
    unmatched line falls through to the `[FW] ...` passthrough print
    instead of ever reaching latest.update() with partial data."""

    def test_full_line_matches_all_four_patterns_where_expected(self):
        self.assertIsNotNone(rdl.LINE_RE.search(FULL_LINE))
        self.assertIsNotNone(rdl.SHOULDER_RAW_RE.search(FULL_LINE))
        self.assertIsNotNone(rdl.ELBOW_RAW_RE.search(FULL_LINE))
        self.assertIsNone(rdl.LINE_RE.search(DIAG_LINE))
        self.assertIsNotNone(rdl.DIAG_LINE_RE.search(DIAG_LINE))

    def test_single_dropped_digit_matches_with_a_silently_wrong_value(self):
        # A real, confirmed LIMITATION, not something this regex can be
        # expected to catch: a single dropped byte mid-number (e.g. a UART
        # glitch eating one digit) still produces a syntactically
        # valid-looking line. [-\d.eE+]+ has no checksum, so this matches
        # with a plausible-but-wrong value instead of failing -- worth
        # knowing as a known limitation rather than assuming the regex
        # would catch it. The real defense against this class of error is
        # the firmware's own [DIAG] nacks/timeouts counters (an actual
        # bus-level ACK signal), not line-level parsing.
        corrupted = FULL_LINE.replace("elbow=0.678", "elbow=0.68")  # last digit dropped
        match = rdl.LINE_RE.search(corrupted)
        self.assertIsNotNone(match)
        self.assertEqual(match.group("elbow"), "0.68")

    def test_line_missing_trailing_fields_still_matches_leading_ones(self):
        # LINE_RE only anchors the leading fields (tick/grip/gripping/
        # shoulder_pitch/shoulder_roll/elbow) -- by design (this file's own
        # LINE_RE comment: shared with the CSV-replay binary's shorter
        # output). SHOULDER_RAW_RE/ELBOW_RAW_RE must NOT match if their
        # fields were never sent.
        leading_only = FULL_LINE.split(" shoulder_raw_ax=")[0]
        self.assertIsNotNone(rdl.LINE_RE.search(leading_only))
        self.assertIsNone(rdl.SHOULDER_RAW_RE.search(leading_only))
        self.assertIsNone(rdl.ELBOW_RAW_RE.search(leading_only))

    def test_diag_line_missing_a_field_does_not_match(self):
        truncated_diag = DIAG_LINE.split(" bus_recovery_attempts=")[0]
        self.assertIsNone(rdl.DIAG_LINE_RE.search(truncated_diag))

    def test_garbled_replacement_text_does_not_false_positive(self):
        garbled = FULL_LINE.encode("utf-8")
        garbled = garbled[:20] + b"\xff\xfe\x00" + garbled[20:]
        decoded = garbled.decode("utf-8", errors="ignore")
        # Must still either not match, or (if the corruption landed outside
        # any field) match with the SAME field values as the clean line --
        # never a shifted/wrong value silently accepted as valid.
        match = rdl.LINE_RE.search(decoded)
        if match is not None:
            self.assertEqual(match.group("tick"), "12345")


class GrippingFieldTest(unittest.TestCase):
    """gripping=0/1 was parsed by LINE_RE from the start but silently
    discarded until 2026-09-12 (see GRIPPING_SMOOTHING_ALPHA's comment) --
    nothing checked it actually threads through LatestSample correctly."""

    def test_line_re_captures_gripping_1(self):
        match = rdl.LINE_RE.search(FULL_LINE)
        self.assertEqual(match.group("gripping"), "1")

    def test_line_re_captures_gripping_0(self):
        line = FULL_LINE.replace("gripping=1", "gripping=0")
        match = rdl.LINE_RE.search(line)
        self.assertEqual(match.group("gripping"), "0")

    def test_latest_sample_round_trips_gripping(self):
        latest = rdl.LatestSample()
        self.assertFalse(latest.snapshot_gripping())  # default before any update()
        latest.update(0.5, True, 0.1, 0.2, 0.3)
        self.assertTrue(latest.snapshot_gripping())
        latest.update(0.5, False, 0.1, 0.2, 0.3)
        self.assertFalse(latest.snapshot_gripping())


class MalformedNumberTest(unittest.TestCase):
    """A line broken mid-number can read 0.0000.0, or a field can run into other text. It must not match (so float() never sees it) and must not stop
    the reader thread: the next good line is still parsed."""

    def test_a_number_with_two_points_does_not_match(self):
        for field, bad in (("grip=0.500", "0.0000.0"), ("elbow=0.678", "0.0000.0"),
                           ("shoulder_raw_ax=+0.020", "0.0000.0"), ("elbow=0.678", "0.678X")):
            with self.subTest(field=field, bad=bad):
                broken = FULL_LINE.replace(field, field.split("=")[0] + "=" + bad)
                pattern = rdl.SHOULDER_RAW_RE if field.startswith("shoulder_raw") else rdl.LINE_RE
                self.assertIsNone(pattern.search(broken))

    def test_the_reader_keeps_going_after_a_malformed_line(self):
        good = OneLineOneFrameTest.line(0.1, 0.2, 0.3)
        broken = OneLineOneFrameTest.line(0.7, 0.8, 0.9).replace(b"elbow=0.9000", b"elbow=0.0000.0")
        latest = rdl.LatestSample()

        class Port:
            chunks = [broken, good]

            def read(self, _n):
                if self.chunks:
                    return self.chunks.pop(0)
                raise rdl.serial.SerialException("done")   # ends reader_thread_main (it records the error)

        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            rdl.reader_thread_main(Port(), latest)
        self.assertIn("[FW] tick=1", out.getvalue())          # the malformed line is shown, not parsed
        frame = latest.snapshot_frame()
        self.assertEqual((frame.shoulder_raw[0], frame.elbow_raw[0], frame.elbow), (0.1, 0.2, 0.3))


class OneLineOneFrameTest(unittest.TestCase):
    """2026-10-08: a control step must never see half of one UART line and half of the next. The reader thread stores a
    line's fields in several update_*() calls; snapshot_frame() must wait for the whole line. Forced deterministically:
    the reader is paused between the line's upper-arm and forearm updates while a frame is taken."""

    @staticmethod
    def line(upper_x, fore_x, elbow):
        return (f"tick=1 grip=0.000 gripping=0 shoulder_pitch=0.000 shoulder_roll=0.000 elbow={elbow:.4f} "
                f"shoulder_raw_ax={upper_x:+.4f} shoulder_raw_ay=+0.0000 shoulder_raw_az=+0.0000 "
                f"shoulder_raw_gx=+0.000 shoulder_raw_gy=+0.000 shoulder_raw_gz=+0.000 "
                f"elbow_raw_ax={fore_x:+.4f} elbow_raw_ay=+0.0000 elbow_raw_az=+0.0000\r\n").encode()

    def test_a_frame_never_mixes_two_lines(self):
        import threading
        first, second = self.line(0.1, 0.2, 0.3), self.line(0.7, 0.8, 0.9)
        latest = rdl.LatestSample()
        in_second_line, frame_taken = threading.Event(), threading.Event()
        real_update_elbow_raw = latest.update_elbow_raw

        def slow_update_elbow_raw(ax, ay, az):           # pause the 2nd line after its upper-arm fields are stored
            if ax == 0.8:
                in_second_line.set()
                frame_taken.wait(0.5)
            real_update_elbow_raw(ax, ay, az)
        latest.update_elbow_raw = slow_update_elbow_raw

        class Port:
            chunks = [first, second]

            def read(self, _n):
                if self.chunks:
                    return self.chunks.pop(0)
                raise rdl.serial.SerialException("done")   # ends reader_thread_main (it records the error)

        reader = threading.Thread(target=rdl.reader_thread_main, args=(Port(), latest), daemon=True)
        reader.start()
        self.assertTrue(in_second_line.wait(2.0))
        frames = []
        grabber = threading.Thread(target=lambda: frames.append(latest.snapshot_frame()), daemon=True)
        grabber.start()
        grabber.join(0.2)                                 # must wait for the line to finish, not read it half-stored
        frame_taken.set()
        grabber.join(2.0)
        reader.join(2.0)
        frame = frames[0]
        self.assertIn((frame.shoulder_raw[0], frame.elbow_raw[0], frame.elbow), [(0.1, 0.2, 0.3), (0.7, 0.8, 0.9)])



class QuietLink:
    """A LatestSample stand-in whose lines arrive on a script: line n (a dict of fields) is current from poll n until
    the next one; None stands for no line arriving (stale)."""

    def __init__(self, lines):
        self.lines, self.polls = lines, 0
        self.last_update_monotonic = 0

    def _current(self):
        i = min(self.polls, len(self.lines) - 1)
        return self.lines[i]

    def status(self):
        self.polls += 1
        line = self._current()
        if line is not None:
            self.last_update_monotonic = line["n"]
        return line is None, None

    def snapshot_emg_raw(self):
        line = self._current() or {}
        return line.get("emg_min"), line.get("emg_max")


class QuietLinkDuringCalibrationTest(unittest.TestCase):
    """A link that goes quiet keeps returning its last sample, which looks valid: a calibration must not record it."""

    def test_each_emg_line_is_recorded_once(self):
        # three polls per line, as the 100 Hz loop sees a ~34 lines/s stream
        lines = [{"n": n, "emg_min": 1000 + n, "emg_max": 1100 + n} for n in range(40) for _ in range(3)]
        with contextlib.redirect_stdout(io.StringIO()):
            tail = rdl.capture_emg_window(QuietLink(lines), seconds=0.6, tail_seconds=10.0, label="relaxed")
        values = [s[2] for s in tail]
        self.assertGreater(len(values), 5)
        self.assertEqual(len(values), len(set(values)))

    def test_an_emg_window_with_a_quiet_link_is_void(self):
        lines = [{"n": n, "emg_min": 1000, "emg_max": 1100} for n in range(5)] + [None]
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertIsNone(rdl.capture_emg_window(QuietLink(lines), seconds=0.6, tail_seconds=10.0,
                                                     label="relaxed"))

    def test_a_void_emg_window_sends_no_threshold(self):
        class Port:
            written = []

            def write(self, data):
                self.written.append(data)
        port = Port()
        latest = types.SimpleNamespace(snapshot_emg_raw=lambda: (1000, 1100))
        out = io.StringIO()
        with mock.patch.object(rdl, "capture_emg_window", lambda *a, **k: None), contextlib.redirect_stdout(out):
            self.assertIsNone(rdl.calibrate_emg_threshold(port, latest, interactive=False))
        self.assertEqual(port.written, [])
        self.assertIn("stopped sending", out.getvalue())

    def test_a_pose_recording_interrupted_by_a_quiet_link_is_recorded_again(self):
        class Arm:
            stale = False
            vector = (1.0, 0.0, 0.0)

            @property
            def last_update_monotonic(self):
                return rdl.time.monotonic()                         # a new line on every poll

            def status(self):
                return self.stale, None

            def snapshot_shoulder_raw(self):
                return self.vector

            def snapshot_elbow_raw(self):
                return (0.0, 0.0, 1.0)

            def snapshot(self):
                return (0.0, 0.0, 0.0, 0.5)
        arm = Arm()
        started = rdl.time.monotonic()

        def go_quiet_then_back(*_a, **_k):
            arm.stale, arm.vector = False, (0.0, 1.0, 0.0)          # the board is back, the arm in its pose

        real_sleep = rdl.time.sleep

        def sleep(s):
            if rdl.time.monotonic() - started > 0.1 and arm.vector == (1.0, 0.0, 0.0):
                arm.stale = True                                    # the link goes quiet mid-recording
            real_sleep(s)
        out = io.StringIO()
        with mock.patch.object(rdl, "wait_until_sensors_healthy", go_quiet_then_back), \
                mock.patch.object(rdl.time, "sleep", sleep), contextlib.redirect_stdout(out):
            raw_avg, _elbow = rdl.capture_window(arm, seconds=0.3, tail_seconds=0.2)
        self.assertIn("recording is discarded", out.getvalue())
        self.assertEqual(raw_avg, (0.0, 1.0, 0.0))                 # nothing from before the gap

    def test_a_port_that_fails_mid_recording_ends_the_tool_before_its_last_sample_is_used(self):
        # the link is not stale yet, but the port is gone: its last sample would be averaged into the pose
        arm = types.SimpleNamespace(status=lambda: (False, "device disconnected"), last_update_monotonic=0.0,
                                    snapshot_shoulder_raw=lambda: (1.0, 0.0, 0.0),
                                    snapshot_elbow_raw=lambda: (0.0, 0.0, 1.0),
                                    snapshot=lambda: (0.0, 0.0, 0.0, 0.5))
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(SystemExit) as cm:
            rdl.capture_window(arm, seconds=0.3, tail_seconds=0.2)
        self.assertIn("serial port failed", str(cm.exception.code))

    def test_each_pose_line_is_recorded_once(self):
        # two poses on alternate lines, the second polled three times per line: counted per poll, the average would
        # lean toward it (x ~0.27 instead of 0.5)
        class Arm:
            lines = [n for n in range(400) for _ in range(1 if n % 2 == 0 else 3)]
            i = -1

            @property
            def last_update_monotonic(self):
                self.i = min(self.i + 1, len(self.lines) - 1)
                return self.lines[self.i]

            def snapshot_shoulder_raw(self):
                return (1.0, 0.0, 0.0) if self.lines[self.i] % 2 == 0 else (0.0, 1.0, 0.0)

            def snapshot_elbow_raw(self):
                return (0.0, 0.0, 1.0)

            def status(self):
                return False, None

            def snapshot(self):
                return (0.0, 0.0, 0.0, 0.5)
        with contextlib.redirect_stdout(io.StringIO()):
            raw_avg, _elbow = rdl.capture_window(Arm(), seconds=0.3, tail_seconds=10.0)
        self.assertAlmostEqual(raw_avg[0], 0.5, delta=0.1)


class GripOnlyStartTest(unittest.TestCase):
    """run_demo_live_grip_only.py: with no IMU answering, the board halts at boot unless it reads "O3" in its first
    ~300 ms, so with --no-imu the demo keeps sending it while it waits for data. Never without the flag: on a board
    whose IMUs are wired, O3 would turn off the IMU fault stop until the next reset."""

    def setUp(self):
        import run_demo_live_grip_only
        self.demo = run_demo_live_grip_only

    def test_o3_is_sent_until_data_arrives(self):
        written = []
        snapshots = iter([(0.0, 0, None, None, False)] * 3 + [(0.0, 0, 1000, 1100, True)])
        latest = types.SimpleNamespace(snapshot=lambda: next(snapshots))
        port = types.SimpleNamespace(write=written.append)
        self.assertTrue(self.demo.wait_for_data(port, latest, timeout_s=5.0, send_o3=True))
        self.assertEqual(written, [b"O3\n"] * 3)

    def test_without_no_imu_nothing_is_sent(self):
        written = []
        snapshots = iter([(0.0, 0, None, None, False)] * 3 + [(0.0, 0, 1000, 1100, True)])
        latest = types.SimpleNamespace(snapshot=lambda: next(snapshots))
        port = types.SimpleNamespace(write=written.append)
        self.assertTrue(self.demo.wait_for_data(port, latest, timeout_s=5.0))
        self.assertEqual(written, [])

    def test_it_gives_up_without_data(self):
        written = []
        latest = types.SimpleNamespace(snapshot=lambda: (0.0, 0, None, None, False))
        port = types.SimpleNamespace(write=written.append)
        self.assertFalse(self.demo.wait_for_data(port, latest, timeout_s=0.25, send_o3=True))
        self.assertGreaterEqual(len(written), 2)


if __name__ == "__main__":
    unittest.main()
