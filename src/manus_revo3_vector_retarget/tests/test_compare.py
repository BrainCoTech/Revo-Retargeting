"""A/B comparison (original Vector vs range calibration) on a virtual operator; no ROS or display."""
import json
import re
from types import SimpleNamespace
import time

import numpy as np
import pytest

from retarget_v2 import capture, compare, compare_web, reference_poses
from retarget_v2 import range_profile as rp
from retarget_v2.calibration_session import CalibrationSession
from retarget_v2.hardware_profile import HardwareProfile
from retarget_v2.input import Calibration
from retarget_v2.model import RobotModel
from retarget_v2.solver import Retargeter
from retarget_v2.virtual_operator import run_capture


@pytest.fixture(scope="module")
def sample(tmp_path_factory):
    root = tmp_path_factory.mktemp("compare")
    with RobotModel(hand_side="right") as robot:
        hardware = HardwareProfile(robot)
        limits = hardware.model_lower, hardware.model_upper
        directory, _ = run_capture(robot, reference_poses.load(user=False), limits, root / "capture",
                                   settings=capture.CaptureSettings(free_s=1.), pinch_mm=12.)
        profile = rp.fit(directory, robot, allow_synthetic=True)
        path = profile.save(root / "profile.json")
        offset = (hardware.thumb_offset_deg, hardware.thumb_offset_axis)
        data = compare.replay(robot, profile, directory, limits, offset)
        yield SimpleNamespace(robot=robot, offset=offset, limits=limits, directory=directory, profile=profile,
                              path=path, data=data)


def test_replay_matches_independent_solvers(sample):
    meta = capture.read_meta(sample.directory)
    frames = sample.data["frames"]
    assert len(frames) == meta["frames"]
    assert [w["gesture"] for w in sample.data["windows"]] == [w["gesture"] for w in meta["windows"]]
    rows = list(capture.iter_rows(sample.directory, meta))[:150]
    cal = Calibration(meta["bone_lengths_m"], meta["normal_sign"], "right")
    for key, profile in (("a", None), ("b", sample.profile)):
        solver = Retargeter(sample.robot, cal, joint_limits=sample.limits, range_profile=profile,
                            thumb_offset=sample.offset if profile is None else None)
        for row, frame in zip(rows, frames):
            q, _ = solver.solve(row["msg"])
            np.testing.assert_allclose(q, frame[key]["q"], atol=1e-7)
            np.testing.assert_allclose(solver.last["pinch_blend"], frame[key]["beta"], atol=1e-4)
    assert any(not np.allclose(f["a"]["q"], f["b"]["q"]) for f in frames)


def test_range_pinch_shell_gap_is_near_contact(sample):
    # The virtual operator stops 12 mm short; B's distal shells end within a few mm of contact
    # (negative: the convex hulls overlap slightly while the tip sites keep the 2 mm gap).
    frames = sample.data["frames"]
    for i, finger in enumerate(rp.FOUR):
        sel = [f for f in frames if f["phase"].split("@")[0] == f"pinch_{finger}"]
        b = np.median([f["b"]["gap"][i] for f in sel])
        assert abs(b) < 3., (finger, b)
    reach = [f["b"]["reach"] for f in frames]
    assert np.isfinite(reach).all()


def test_distal_gap_is_capped_and_shrinks_when_closed(sample):
    gap = compare.DistalGap(sample.robot)
    open_gaps = gap(np.zeros(21))
    assert all(0 < g <= compare.GAP_MAX_M * 1000 for g in open_gaps)
    pinch = [f["b"]["q"] for f in sample.data["frames"] if f["phase"] == "pinch_index@1"]
    assert gap(np.array(pinch[-1]))[0] < open_gaps[0]


def test_page_payload_is_safe_json(sample):
    html = '<script type="application/json" id="payload">/*DATA*/</script>'
    document = compare_web.page(html, sample.robot, sample.profile, sample.path, sample.data)
    body = re.search(r'id="payload">(.*)</script>', document, re.S).group(1)
    assert "<" not in body
    data = json.loads(body)
    assert data["side"] == "right" and data["profile"] == "profile"
    assert data["sha256"] == rp.file_sha256(sample.path)
    np.testing.assert_allclose(data["on"], sample.profile.pinch_enter_m * 1000, atol=.01)
    assert len(data["replay"]["frames"]) == len(sample.data["frames"])
    assert data["geometry"]["bodies"] and data["geometry"]["meshes"]


def test_live_recording_replays_to_the_same_frames(sample, tmp_path):
    meta = capture.read_meta(sample.directory)
    messages = [row["msg"] for row in capture.iter_rows(sample.directory, meta)][:60]
    incoming = iter(messages)

    def receive(after_sequence, timeout):
        message = next(incoming, None)
        if message is None:
            raise KeyboardInterrupt
        return SimpleNamespace(sequence=after_sequence + 1, received_monotonic=time.monotonic(), message=message)

    source = SimpleNamespace(wait_for_sample=receive, status=lambda: {})
    session = CalibrationSession(30, "right", meta["normal_sign"], cache_dir=tmp_path / "bones")
    events, record = [], tmp_path / "record"
    compare.live_frames(source, sample.robot, sample.profile, session, events.append, record, sample.limits)
    live = [e["frame"] for e in events if "frame" in e]
    assert live and any("progress" in e for e in events)
    replayed = compare.replay(sample.robot, sample.profile, record, sample.limits)["frames"]
    assert len(replayed) == len(live)
    for a, b in zip(live, replayed):
        np.testing.assert_allclose(a["b"]["q"], b["b"]["q"], atol=1e-7)


def test_compare_requires_a_range_profile(tmp_path, monkeypatch):
    monkeypatch.setenv("REVO3_VECTOR_CALIBRATION_HOME", str(tmp_path))
    args = SimpleNamespace(live=False, output=tmp_path / "x.html", record=None, domain=None, glove_id=None,
                           hand_side="right", profile=None, range_profile="latest", capture=None)
    with pytest.raises(ValueError, match="requires"):
        compare.compare(args)
