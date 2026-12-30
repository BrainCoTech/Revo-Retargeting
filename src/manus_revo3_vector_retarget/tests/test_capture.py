"""Capture state machine and storage, with synthetic samples (no glove, no ROS)."""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from retarget_v2 import capture as cap
from retarget_v2 import reference_poses as rp
from retarget_v2.input import read_capture

FPS = 60.


def small_poses(order=("relaxed", "l_shape", "pinch_index")):
    document = rp.load(user=False).document()
    document["capture_order"] = list(order)
    return rp.parse(document)


def gesture_tips(name):
    """Distinct fingertip layouts per gesture (mm, human palm frame)."""
    base = np.array([[60., -40., 60.], [30., 90., 10.], [10., 100., 10.], [-10., 95., 10.], [-30., 80., 10.]])
    offsets = {"relaxed": [0., 0., 0.], "l_shape": [40., -10., -50.], "pinch_index": [-25., 60., 5.]}
    tips = base.copy()
    tips[0] += offsets[name]
    distances = np.linalg.norm(tips[0] - tips[1:], axis=1)
    if name == "pinch_index":
        tips[0] = tips[1] + [0., -20., 0.]
        distances = np.linalg.norm(tips[0] - tips[1:], axis=1)
    return tips, distances


class Feeder:
    def __init__(self, session, seed=0):
        self.session, self.t, self.rng = session, 0., np.random.default_rng(seed)

    def hold(self, name, seconds, noise=.3, gap=None, thumb_shift=None, wander=None):
        """``wander``: {finger index: mm} slow sinusoidal motion of other fingertips."""
        captured = []
        tips, distances = gesture_tips(name)
        if thumb_shift is not None:
            tips[0] += thumb_shift
            distances = np.linalg.norm(tips[0] - tips[1:], axis=1)
        for i in range(int(seconds * FPS)):
            self.t += 1 / FPS if gap is None or i != int(seconds * FPS) // 2 else gap
            jitter = self.rng.normal(0, noise, tips.shape)
            for finger, amplitude in (wander or {}).items():
                jitter[finger, 2] += amplitude * np.sin(2 * np.pi * .5 * self.t)
            window = self.session.feed(cap.Sample(self.t, tips + jitter, distances))
            if window is not None:
                captured.append(window)
        return captured


def test_each_gesture_is_captured_once_after_a_stable_hold():
    session = cap.CaptureSession(small_poses(), cap.CaptureSettings(rounds=1, free_s=1., free_countdown_s=2.5))
    feeder = Feeder(session)
    assert session.current == (1, "relaxed")
    first = feeder.hold("relaxed", 3.)
    assert [w.gesture for w in first] == ["relaxed"]
    window = first[0]
    assert window.t_end - window.t_start == pytest.approx(1.5, abs=.05)
    assert window.thumb_drift_mm < 5
    # Holding the same hand shape does not capture the next gesture.
    assert feeder.hold("relaxed", 2.) == []
    assert session.state == "wait_move"
    assert [w.gesture for w in feeder.hold("l_shape", 3.)] == ["l_shape"]
    assert [w.gesture for w in feeder.hold("pinch_index", 3.)] == ["pinch_index"]
    assert session.current is None and session.state == cap.PHASE_COUNTDOWN
    feeder.hold("relaxed", 3.)
    assert session.done


def test_drift_and_gaps_delay_capture():
    session = cap.CaptureSession(small_poses(), cap.CaptureSettings(rounds=1))
    feeder = Feeder(session)
    assert feeder.hold("relaxed", 1.6, noise=4.) == []          # thumb drift > 5 mm
    assert feeder.hold("relaxed", 1.2, gap=.4) == []            # gap resets the window
    assert len(feeder.hold("relaxed", 1.6)) == 1


def test_implausible_pinch_waits_for_force():
    document = rp.load(user=False).document()
    document["capture_order"] = ["pinch_index"]
    session = cap.CaptureSession(rp.parse(document), cap.CaptureSettings(rounds=1))
    feeder = Feeder(session)
    # l_shape layout keeps the thumb far from the index tip.
    assert feeder.hold("l_shape", 3.) == []
    assert session.state == "suspect" and "thumb-index" in session.message
    assert session.force()
    window = session.windows[-1]
    assert window.forced and window.warnings


def test_duplicate_gesture_is_flagged_and_back_redoes_the_previous_one():
    session = cap.CaptureSession(small_poses(), cap.CaptureSettings(rounds=1, rearm_mm=0.))
    feeder = Feeder(session)
    feeder.hold("relaxed", 2.5)
    assert feeder.hold("relaxed", 2.5) == []
    assert session.state == "suspect" and "same as relaxed" in session.message
    assert session.back()
    assert session.current == (1, "relaxed") and session.windows == []
    assert session.arm_now()
    assert len(feeder.hold("relaxed", 2.)) == 1


@pytest.mark.parametrize("shift_mm, threshold_mm, flagged", [(10., 25., False), (40., 25., True), (40., 0., False)])
def test_round_two_thumb_far_from_round_one_is_flagged(shift_mm, threshold_mm, flagged):
    settings = cap.CaptureSettings(rounds=2, round_consistency_mm=threshold_mm)
    session = cap.CaptureSession(small_poses(("relaxed", "l_shape")), settings)
    feeder = Feeder(session)
    feeder.hold("relaxed", 2.5)
    feeder.hold("l_shape", 2.5)
    assert session.current == (2, "relaxed")
    captured = feeder.hold("relaxed", 3., thumb_shift=[0., shift_mm, 0.])
    if not flagged:
        assert [w.gesture for w in captured] == ["relaxed"]
        return
    assert captured == [] and session.state == "suspect" and "from round 1" in session.message
    assert session.force()
    window = session.windows[-1]
    assert window.forced and any(w.startswith("thumb 40 mm from round 1") for w in window.warnings)


def test_pinch_ignores_the_other_fingers_but_whole_hand_gestures_do_not():
    # Ring and pinky tips wander +-15 mm while the thumb and index hold still.
    wander = {3: 15., 4: 15.}
    pinch = cap.CaptureSession(small_poses(("pinch_index",)), cap.CaptureSettings(rounds=1))
    assert [w.gesture for w in Feeder(pinch).hold("pinch_index", 3., wander=wander)] == ["pinch_index"]
    whole = cap.CaptureSession(small_poses(("relaxed",)), cap.CaptureSettings(rounds=1))
    assert Feeder(whole).hold("relaxed", 3., wander=wander) == []


def test_pause_stops_capture():
    session = cap.CaptureSession(small_poses(), cap.CaptureSettings(rounds=1))
    feeder = Feeder(session)
    session.toggle_pause()
    assert session.phase == cap.PHASE_PAUSED
    assert feeder.hold("relaxed", 3.) == []
    session.toggle_pause()
    assert len(feeder.hold("relaxed", 3.)) == 1


def test_steps_cover_every_round():
    session = cap.CaptureSession(small_poses(), cap.CaptureSettings(rounds=2))
    assert session.steps == [(1, "relaxed"), (1, "l_shape"), (1, "pinch_index"),
                             (2, "relaxed"), (2, "l_shape"), (2, "pinch_index")]


def test_time_must_increase():
    session = cap.CaptureSession(small_poses())
    tips, distances = gesture_tips("relaxed")
    session.feed(cap.Sample(1., tips, distances))
    with pytest.raises(ValueError, match="increasing"):
        session.feed(cap.Sample(1., tips, distances))


@pytest.mark.parametrize("field, value", [("rounds", 0), ("hold_s", 0.), ("min_frames", 2), ("free_s", -1.)])
def test_invalid_settings(field, value):
    with pytest.raises(ValueError):
        cap.CaptureSettings(**{field: value})


def message(t):
    from retarget_v2.virtual_operator import manus_message
    chain = np.zeros((5, 4, 3))
    for f, x in enumerate((60., 27., 9., -9., -27.)):
        chain[f] = [[x, 0, 0], [x, 40, 0], [x, 65, 0], [x, 85 + t, 0]] if f else \
                   [[30, -40, 10], [50, -30, 20], [65, -20, 25], [75, -10, 30]]
    return manus_message(chain)


def test_writer_round_trip_and_compatibility_with_evaluate_reader(tmp_path):
    directory = tmp_path / "capture"
    writer = cap.CaptureWriter(directory, dict(operator="a", hand_side="right", synthetic=False))
    assert json.loads((directory / "capture.json").read_text())["complete"] is False
    for i in range(40):
        writer.write(i / FPS, message(i * .01), cap.PHASE_CALIBRATION if i < 35 else "relaxed@1")
    window = cap.Window("relaxed", 1, 35 / FPS, 39 / FPS, 5, [[0, 0, 0]] * 5, [0] * 4, .1)
    writer.finish(True, [window], glove_id=-424242)
    meta = cap.read_meta(directory)
    assert meta["frames"] == 40 and meta["windows"][0]["gesture"] == "relaxed"
    rows = list(cap.iter_rows(directory, meta))
    assert len(rows) == 40 and rows[-1]["phase"] == "relaxed@1"
    meta_evaluate, rows_evaluate = read_capture(directory)
    assert len(rows_evaluate) == 40 and meta_evaluate["raw_file"] == cap.RAW_FILE
    raw = directory / cap.RAW_FILE
    raw.write_bytes(raw.read_bytes()[:-4] + b"0000")
    with pytest.raises(ValueError, match="checksum"):
        list(cap.iter_rows(directory))
    with pytest.raises(FileExistsError):
        cap.CaptureWriter(directory, {})


def test_standalone_capture_options():
    from retarget_v2.range_cli import parser

    capture = ["capture", "--hand-side", "left", "--operator", "test"]
    assert not parser().parse_args(capture).start_manus
    options = parser().parse_args(capture + ["--start-manus", "--remeasure-bones"])
    assert options.start_manus and options.remeasure_bones and options.format == "yaml"
    assert parser().parse_args(["fit", "some-capture"]).format == "yaml"
    assert parser().parse_args(capture + ["--format", "json"]).format == "json"


def test_capture_owns_only_its_manus_process(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock
    from retarget_v2 import range_live

    monkeypatch.setitem(sys.modules, "ament_index_python.packages",
                        SimpleNamespace(get_package_prefix=lambda package: str(tmp_path / package)))
    start = Mock()
    monkeypatch.setattr(range_live.subprocess, "Popen", start)
    with pytest.raises(SystemExit, match="MANUS SDK"):
        with range_live._manus_publisher(None):
            pytest.fail("missing publisher")
    start.assert_not_called()
    executable = tmp_path / "manus_ros2/lib/manus_ros2/manus_data_publisher"
    executable.parent.mkdir(parents=True)
    executable.touch(mode=0o755)
    start.return_value.poll.return_value = None
    with pytest.raises(RuntimeError, match="viewer"):
        with range_live._manus_publisher(11) as child:
            assert start.call_args.args[0][0] == str(executable)
            assert start.call_args.kwargs["env"]["ROS_DOMAIN_ID"] == "11"
            raise RuntimeError("viewer failed")
    child.terminate.assert_called_once()
    child.wait.assert_called_once_with(timeout=5)
