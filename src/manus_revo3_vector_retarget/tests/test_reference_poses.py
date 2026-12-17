"""Reference-pose loading, overrides and geometry checks on the current URDF."""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from retarget_v2 import reference_poses as rp
from retarget_v2.hardware_profile import HardwareProfile
from retarget_v2.model import RobotModel


@pytest.fixture(scope="module")
def robots():
    with RobotModel(hand_side="right") as right, RobotModel(hand_side="left") as left:
        yield {side: (robot, HardwareProfile(robot)) for side, robot in (("right", right), ("left", left))}


def test_default_set_is_inside_runtime_limits_and_clear_on_both_hands(robots):
    poses = rp.load(user=False)
    assert list(poses.capture_order[-4:]) == ["pinch_index", "pinch_middle", "pinch_ring", "pinch_pinky"]
    assert len(poses.with_role("thumb_map")) >= 6
    results = {}
    for side, (robot, profile) in robots.items():
        results[side] = rp.check(poses, robot, profile.model_lower, profile.model_upper)
        assert all(item["valid"] for item in results[side].values()), results[side]
    for gesture_id, right in results["right"].items():
        # The same angles mirror the palm z coordinate between hands.
        np.testing.assert_allclose(np.array(right["thumb_tip_mm"]) * [1, 1, -1],
                                   results["left"][gesture_id]["thumb_tip_mm"], atol=.5)


@pytest.mark.parametrize("side", ["right", "left"])
def test_each_finger_has_a_tip_to_tip_pinch(robots, side):
    robot, profile = robots[side]
    poses = rp.load(user=False)
    pinches = {g.pinch_finger: g.id for g in poses.with_role("pinch")}
    assert pinches == {f: f"pinch_{f}" for f in ("index", "middle", "ring", "pinky")}
    checks = rp.check(poses, robot, profile.model_lower, profile.model_upper, list(pinches.values()))
    for k, (finger, gesture_id) in enumerate(pinches.items(), start=1):
        palm = rp.palm_points(robot, poses.q(gesture_id, robot))
        thumb, other = palm[0, 3] - palm[0, 2], palm[k, 3] - palm[k, 2]
        facing = np.rad2deg(np.arccos(thumb @ other / np.linalg.norm(thumb) / np.linalg.norm(other)))
        pinch = checks[gesture_id]["pinch"]
        assert facing > 155, (finger, facing)                 # distal segments point at each other
        assert pinch["tip_gap_mm"] < 3, (finger, pinch)
        assert 74 < pinch["height_mm"] < 81, (finger, pinch)


def test_spread_gestures_order_the_lateral_angles(robots):
    robot, profile = robots["right"]
    poses = rp.load(user=False)
    checks = rp.check(poses, robot, profile.model_lower, profile.model_upper, ["fingers_together", "fingers_spread"])
    together, spread = checks["fingers_together"], checks["fingers_spread"]
    assert max(together["adjacent_tip_mm"]) < 21 < min(spread["adjacent_tip_mm"])
    assert spread["spread_deg"][0] > together["spread_deg"][0] and spread["spread_deg"][3] < together["spread_deg"][3]


def test_user_override_merges_single_joints_and_changes_the_hash(tmp_path):
    default = rp.load(user=False)
    override = tmp_path / "reference_poses.yaml"
    override.write_text("gestures:\n  pinch_index:\n    joints: {index_MCP: 30}\n"
                        "capture_order: [relaxed, l_shape, big_c, thumb_to_palm, fist, pinch_ring]\n")
    merged = rp.load(user=override)
    assert merged.gestures["pinch_index"].joints_deg["index_MCP"] == 30
    assert merged.gestures["pinch_index"].joints_deg["index_PIP"] == default.gestures["pinch_index"].joints_deg["index_PIP"]
    assert merged.capture_order[-1] == "pinch_ring"
    assert merged.sha256 != default.sha256
    assert rp.from_document(merged.document()).sha256 == merged.sha256


def test_user_file_is_found_under_the_calibration_home(tmp_path, monkeypatch):
    monkeypatch.setenv("REVO3_VECTOR_CALIBRATION_HOME", str(tmp_path))
    (tmp_path / "reference_poses.yaml").write_text("gestures:\n  relaxed:\n    joints: {thumb_CMP: 33}\n")
    poses = rp.load()
    assert poses.gestures["relaxed"].joints_deg["thumb_CMP"] == 33
    assert str(tmp_path / "reference_poses.yaml") in poses.sources


@pytest.mark.parametrize("text, match", [
    ("gestures:\n  relaxed:\n    joints: {thumb_XYZ: 3}\n", "unknown joints"),
    ("gestures:\n  relaxed:\n    joints: {thumb_CMP: .nan}\n", "finite"),
    ("gestures:\n  relaxed:\n    label: 中文\n", "ASCII"),
    ("capture_order: [relaxed, missing]\n", "capture_order"),
    ("gestures:\n  relaxed:\n    roles: [pinch]\n", "pinch_finger"),
    ("gestures:\n  relaxed: {}\n  relaxed: {}\n", "unique"),
    ("schema: other\n", "schema"),
    ("gestures:\n  pinch_middle:\n    pinch_finger: index\n", "one captured pinch"),
])
def test_invalid_overrides_are_rejected(tmp_path, text, match):
    path = tmp_path / "bad.yaml"
    path.write_text(text)
    with pytest.raises(ValueError, match=match):
        rp.load(user=path)


def test_limit_check_and_clipping(robots):
    robot, profile = robots["right"]
    document = rp.load(user=False).document()
    document["gestures"]["relaxed"]["joints"]["thumb_CMR"] = 120.
    poses = rp.parse(document)
    result = rp.check(poses, robot, profile.model_lower, profile.model_upper, ["relaxed"])["relaxed"]
    assert not result["valid"] and result["outside_limits"][0][0] == "thumb_CMR"
    q = poses.q("relaxed", robot, (profile.model_lower, profile.model_upper))
    assert np.all(q <= profile.model_upper)


def test_pinch_gestures_only_concern_the_thumb_and_the_pinching_finger():
    poses = rp.load(user=False)
    assert poses.gestures["pinch_ring"].key_fingers() == (0, 3)
    assert poses.gestures["pinch_ring"].fit_fingers() == (0, 3)
    assert poses.gestures["fist"].key_fingers() == (0, 1, 2, 3, 4)
    assert poses.gestures["fist"].fit_fingers() == (0,)
    assert poses.gestures["fingers_spread"].fit_fingers() == (0, 1, 2, 3, 4)
