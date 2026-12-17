"""Operator range calibration: profile format, fitting helpers and solver terms.

The real-capture check uses REVO3_RANGE_TEST_CAPTURE (a calibration capture
directory) and is skipped without it.
"""
from pathlib import Path
import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from retarget_v2 import range_profile as rp, reference_poses
from retarget_v2.model import RobotModel
from retarget_v2.solver import Retargeter

from test_solver import FeatureCalibration, synthetic_features


@pytest.fixture(scope="module")
def robot():
    with RobotModel() as model:
        yield model


def identity_profile(hand_side="right", **changes):
    values = dict(hand_side=hand_side, thumb_matrix=np.eye(3), thumb_offset_m=np.zeros(3),
                  pinch_enter_m=np.full(4, .02), pinch_thumb_offset_m=np.zeros((4, 3)),
                  pinch_mpr_rad=np.zeros(4), pinch_spread_rad=np.zeros(4), spread_gain=1.,
                  spread_human_rad=np.zeros(4), spread_robot_rad=np.zeros(4))
    values.update(changes)
    return rp.RangeProfile(**values)


# Reference templates from config/reference_poses (may3_v1): full open hand and big C.
FLAT = {"thumb_CMP": 5}
BIG_C = {"thumb_CMP": 95, "thumb_CMR": 70, "thumb_MCP": 5, "thumb_PIP": 10, "thumb_DIP": 10}


def open_thumb(spread=(5., 37.)):
    degrees = lambda pose: np.deg2rad([pose.get(f"thumb_{j}", 0.) for j in rp.THUMB_JOINTS])
    return rp.OpenThumbRange(np.array(spread), degrees(FLAT), degrees(BIG_C))


def with_spread(features, degrees):
    features = {k: v.copy() for k, v in features.items()}
    features["ergonomics"] = [dict(type="ThumbMCPSpread", value=float(degrees))]
    return features


PINCH_MIDDLE = reference_poses.load(user=False).gestures["pinch_middle"].joints_deg


def test_document_round_trip_and_validation(tmp_path):
    profile = identity_profile(thumb_matrix=np.diag([1.5, 1.2, 1.1]), spread_gain=1.3,
                               open_thumb=open_thumb(), pinch_thumb_rad=np.full((4, 5), .5),
                               meta=dict(operator="op"))
    path = profile.save(tmp_path / "p.json")
    loaded = rp.RangeProfile.load(path)
    np.testing.assert_array_equal(loaded.thumb_matrix, profile.thumb_matrix)
    assert loaded.spread_gain == 1.3 and loaded.meta["operator"] == "op"
    assert loaded.weights == profile.weights
    np.testing.assert_array_equal(loaded.open_thumb.big_c_rad, profile.open_thumb.big_c_rad)
    np.testing.assert_array_equal(loaded.pinch_thumb_rad, profile.pinch_thumb_rad)
    old = rp.RangeProfile.load(identity_profile().save(tmp_path / "old.json"))
    assert old.open_thumb is None and old.pinch_thumb_rad is None
    with pytest.raises(ValueError, match="pinch thumb"):
        identity_profile(pinch_thumb_rad=np.zeros((4, 4)))
    with pytest.raises(ValueError, match="differ by less"):
        open_thumb(spread=(20., 23.))
    with pytest.raises(ValueError, match="mirrored"):
        identity_profile(thumb_matrix=np.diag([1., 1., -1.]))
    with pytest.raises(ValueError, match="enter"):
        identity_profile(pinch_enter_m=np.full(4, .08))
    with pytest.raises(ValueError, match="shape"):
        identity_profile(pinch_mpr_rad=np.zeros(3))
    with pytest.raises(ValueError):
        rp.RangeWeights(pinch_rate=0.)
    document = profile.document()
    document["schema"] = "other"
    with pytest.raises(ValueError, match="Not a"):
        rp.RangeProfile.from_document(document)


def test_fit_affine_recovers_map_and_drops_outliers():
    rng = np.random.default_rng(4)
    human = rng.uniform(-.06, .1, size=(14, 3))
    matrix = np.array([[1.5, -.4, .3], [.1, 1.6, -.4], [.1, -.5, 1.5]])
    offset = np.array([-.003, -.015, .006])
    robot = human @ matrix.T + offset
    robot[3] += [.1, 0., 0.]  # one gesture done differently from its reference
    fitted, fitted_offset, error, keep = rp.fit_affine(human, robot, np.ones(14))
    np.testing.assert_allclose(fitted, matrix, atol=1e-9)
    np.testing.assert_allclose(fitted_offset, offset, atol=1e-9)
    assert not keep[3] and keep.sum() == 13 and error[3] > .09


def test_fan_spread_ignores_whole_fan_rotation_and_curled_fingers():
    def directions(angles, flex=0.):
        d = np.zeros((5, 3, 3))
        for i, a in enumerate(angles):
            d[i + 1, :] = [np.sin(a) * np.cos(flex), np.cos(a) * np.cos(flex), np.sin(flex)]
        d[0, :] = [1., 0., 0.]
        return d
    base = np.deg2rad([10., 3., -4., -15.])
    spread, _ = rp.fan_spread(directions(base))
    rotated, _ = rp.fan_spread(directions(base + .2))
    np.testing.assert_allclose(spread, rotated, atol=1e-12)
    _, weight = rp.finger_angles(directions(base, flex=np.deg2rad(85.)))
    assert np.all(weight == 0.)


def test_resolve_latest_and_paths(tmp_path):
    assert rp.resolve("", "right", home=tmp_path)[0] is None
    profile, message = rp.resolve("latest", "right", home=tmp_path)
    assert profile is None and "no latest" in message
    stored = identity_profile(meta=dict(operator="a b", name="range"))
    path = rp.save_to_library(stored, home=tmp_path)
    assert path.parent == tmp_path / "range" / "right" and " " not in path.name
    assert json.loads((path.parent / "latest.json").read_text())["file"] == path.name
    assert rp.resolve("latest", "right", home=tmp_path)[0] is not None
    assert rp.resolve(str(path), "right")[0] is not None
    with pytest.raises(ValueError, match="right hand range profile"):
        rp.resolve(str(path), "left")
    (path.parent / "latest.json").write_text(json.dumps(dict(file="missing.json")))
    with pytest.raises(FileNotFoundError):
        rp.resolve("latest", "right", home=tmp_path)


def test_yaml_library_roundtrip_and_existing_json(tmp_path):
    profile = identity_profile(meta=dict(operator="王 一"), open_thumb=open_thumb(),
                               pinch_thumb_rad=np.ones((4, 5)) * .1)
    original = rp.save_to_library(profile, home=tmp_path)
    path = rp.save_to_library(profile, home=tmp_path, file_format="yaml")
    assert path.suffix == ".yaml" and path.read_text().startswith("schema:")
    assert rp.resolve("latest", "right", home=tmp_path)[0].document() == profile.document()
    assert rp.RangeProfile.load(original).document() == profile.document()
    with pytest.raises(ValueError, match="right hand"):
        rp.resolve(str(path), "left")
    path.write_text("invalid: [")
    with pytest.raises(ValueError, match="Invalid range YAML"):
        rp.resolve("latest", "right", home=tmp_path)


def test_wrong_model_cannot_drive_may3(robot):
    profile = identity_profile(meta={"source": {"urdf_sha256": "0" * 64}})
    with pytest.raises(ValueError, match="URDF"):
        Retargeter(robot, FeatureCalibration(robot.finger_lengths), range_profile=profile)


def test_personal_gate_preserves_web_bias_and_may3_abduction(robot):
    from retarget_v2.solver import SolverConfig
    features = synthetic_features(robot, np.zeros(21))
    spread, _ = rp.fan_spread(features["directions"])
    profile = identity_profile(pinch_spread_rad=spread - np.deg2rad(5.))
    cal = FeatureCalibration(robot.finger_lengths)
    solver = Retargeter(robot, cal, SolverConfig(thumb_web_bias_deg=15.), range_profile=profile)
    neutral = Retargeter(robot, cal, range_profile=profile).targets(features)
    target = solver.targets(features)
    np.testing.assert_allclose(target["pinch_mpr_target"], -np.deg2rad(5.))
    assert not np.allclose(target["directions_world"][0], neutral["directions_world"][0])
    features["tip_distances"][0] = .019
    for _ in range(21):
        target = solver.targets(features)
    assert target["thumb_web_bias_deg"] == 0.


def test_retargeter_rejects_other_hand_profile(robot):
    with pytest.raises(ValueError, match="hand side"):
        Retargeter(robot, FeatureCalibration(robot.finger_lengths), range_profile=identity_profile("left"))


def _numeric_jacobian(retargeter, target, q, previous):
    numeric = np.empty((len(retargeter.evaluate(q, target, previous)[0]), 21))
    for column in range(21):
        step = np.zeros(21)
        step[column] = 1e-6
        numeric[:, column] = (retargeter.evaluate(q + step, target, previous)[0]
                              - retargeter.evaluate(q - step, target, previous)[0]) / 2e-6
    return numeric


@pytest.mark.parametrize("pinching", [False, True])
def test_range_residual_jacobian(robot, pinching):
    calibration = FeatureCalibration(robot.finger_lengths)
    profile = identity_profile(pinch_enter_m=np.full(4, .045 if pinching else .004),
                               spread_gain=1.4, pinch_mpr_rad=np.full(4, -.2), open_thumb=open_thumb(),
                               pinch_thumb_rad=np.full((4, 5), .6))
    retargeter = Retargeter(robot, calibration, range_profile=profile)
    if pinching:
        retargeter.range_blend[:] = .6  # mid-blend: every pinch term active
    q = rp.reference_q(robot, PINCH_MIDDLE) if pinching else robot.lower + .35 * (robot.upper - robot.lower)
    target = retargeter.targets(with_spread(synthetic_features(robot, q), 20.))
    assert (target["pinch_blend"] > 0).all() == pinching
    target["thumb_open"] = .4  # mid open-thumb hand-over: tip and joint targets both active
    q_eval = np.clip(q + .03, robot.lower, robot.upper)
    residual, analytic = retargeter.evaluate(q_eval, target, q_eval * .7)
    assert np.isfinite(residual).all()
    np.testing.assert_allclose(analytic, _numeric_jacobian(retargeter, target, q_eval, q_eval * .7),
                               atol=2e-8, rtol=3e-6)


def test_thumb_clearance_is_distance_to_nearest_finger_segment():
    chain = np.zeros((5, 4, 3))
    chain[1:, :, 1] = np.arange(4) * .02  # four fingers along +y at x = 0
    chain[0, 3] = [.05, .03, 0.]
    assert rp.thumb_clearance(chain) == pytest.approx(.05)
    chain[0, 3] = [0., .1, 0.]  # beyond the finger tips: distance to the tip point
    assert rp.thumb_clearance(chain) == pytest.approx(.04)


def test_open_thumb_follows_spread_range_map(robot):
    """Far from the fingers the thumb joints follow open hand -> big C by the operator's spread."""
    calibration = FeatureCalibration(robot.finger_lengths)
    thumb = [robot.joint_names.index(f"{robot.hand_side}_thumb_{j}_joint") for j in rp.THUMB_JOINTS]
    features = synthetic_features(robot, rp.reference_q(robot, BIG_C))
    flat_features = synthetic_features(robot, rp.reference_q(robot, FLAT))
    for value in (features, flat_features):
        assert rp.thumb_clearance(value["chain"]) > rp.RangeWeights().thumb_open_to_m

    def thumb_q(spread, offset=(0., 0., 0.), source=features):
        # A tip map pulled off by ``offset``, as an extrapolated fit would be.
        profile = identity_profile(pinch_enter_m=np.full(4, .004), thumb_offset_m=np.array(offset),
                                   open_thumb=open_thumb())
        solver = Retargeter(robot, calibration, range_profile=profile)
        for _ in range(120):
            q, _ = solver.solve(with_spread(source, spread))
        assert solver.last["thumb_open"] == 1.
        return np.rad2deg(q[thumb])

    big_c, flat = thumb_q(37.), thumb_q(5., source=flat_features)
    np.testing.assert_allclose(big_c, [95, 70, 5, 10, 10], atol=12)
    np.testing.assert_allclose(flat, [5, 0, 0, 0, 0], atol=12)
    # Same finger directions, different spread: the spread sets the thumb.
    low, half = thumb_q(5.), thumb_q(21.)
    assert low[1] < 10. < half[1] < big_c[1] - 10. and low[0] < half[0] < big_c[0]
    np.testing.assert_allclose(thumb_q(37., (0., 0., -.04)), big_c, atol=3)  # the tip map no longer matters
    # A frame without glove ergonomics keeps the last spread.
    solver = Retargeter(robot, calibration, range_profile=identity_profile(open_thumb=open_thumb()))
    solver.solve(with_spread(features, 37.))
    solver.solve({k: v.copy() for k, v in features.items()})
    assert solver.last["thumb_open_progress"] == 1.
    # Near the fingers (a pinch) the joint targets are off and the tip map is in charge.
    pinch = Retargeter(robot, calibration, range_profile=identity_profile(open_thumb=open_thumb()))
    pinch.solve(with_spread(synthetic_features(robot, rp.reference_q(robot, PINCH_MIDDLE)), 37.))
    assert pinch.last["thumb_open"] == 0.


def test_pinch_thumb_follows_reference_pinch_posture(robot):
    """Pinching, the thumb takes the reference pinch joints, not just any posture that reaches the tip."""
    calibration = FeatureCalibration(robot.finger_lengths)
    thumb = [robot.joint_names.index(f"{robot.hand_side}_thumb_{j}_joint") for j in rp.THUMB_JOINTS]
    reference = rp.reference_q(robot, PINCH_MIDDLE)[thumb]
    features = synthetic_features(robot, rp.reference_q(robot, PINCH_MIDDLE))
    enter = np.full(4, .004)
    enter[rp.FOUR.index("middle")] = .03

    def thumb_q(pinch_thumb):
        profile = identity_profile(pinch_enter_m=enter, pinch_thumb_rad=pinch_thumb)
        solver = Retargeter(robot, calibration, range_profile=profile)
        solver.q[thumb] = np.deg2rad([20., 10., 50., 10., 60.])  # start far from the reference posture
        for _ in range(60):
            q, _ = solver.solve({k: v.copy() for k, v in features.items()})
        return q[thumb], solver

    free, _ = thumb_q(None)
    posed, solver = thumb_q(np.tile(reference, (4, 1)))
    assert solver.last["pinch_thumb_weight"] == 1.
    assert np.abs(posed - reference).max() < np.deg2rad(2.)
    assert np.abs(posed - reference).max() < np.abs(free - reference).max()


def test_fit_open_thumb_from_windows():
    from retarget_v2 import reference_poses
    poses = reference_poses.load(user=False)
    windows = [dict(gesture="l_shape", thumb_spread=6.), dict(gesture="fingers_spread", thumb_spread=2.),
               dict(gesture="big_c", thumb_spread=36.), dict(gesture="big_c", thumb_spread=38.),
               dict(gesture="pinch_index", thumb_spread=35.)]
    fitted, report = rp.fit_open_thumb(windows, poses)
    np.testing.assert_allclose(fitted.human_spread_deg, [4., 37.])
    np.testing.assert_allclose(np.rad2deg(fitted.big_c_rad), poses.gestures["big_c"].thumb_deg())
    assert np.rad2deg(fitted.big_c_rad[1]) >= 60.  # big C keeps CMR raised for grasping
    assert np.rad2deg(fitted.flat_rad[1]) == 0.    # only the full open hand has CMR 0
    missing, report = rp.fit_open_thumb([dict(w, thumb_spread=None) for w in windows], poses)
    assert missing is None and "no glove thumb spread" in report["reason"]


def test_pinch_closes_to_contact_with_range_profile(robot):
    """Operator tips held 15 mm apart close to the robot tip gap within the enter distance."""
    calibration = FeatureCalibration(robot.finger_lengths)
    q_reference = rp.reference_q(robot, PINCH_MIDDLE)
    features = synthetic_features(robot, q_reference)
    i = rp.FOUR.index("middle")
    # Pull the operator's thumb tip 15 mm away from the middle tip.
    direction = features["tip_vectors"][i] / features["tip_distances"][i]
    features["chain"][0, 3] += direction * .015
    features["tip_vectors"] = features["chain"][0, 3] - features["chain"][1:, 3]
    features["tip_distances"] = np.linalg.norm(features["tip_vectors"], axis=1)
    enter = np.full(4, .004)
    enter[i] = .02
    retargeter = Retargeter(robot, calibration, range_profile=identity_profile(pinch_enter_m=enter))
    default = Retargeter(robot, calibration)
    for _ in range(40):
        q, info = retargeter.solve(features)
        q_default, _ = default.solve(features)
    assert info["accepted"]
    points = robot.points(q)
    index = {name: k for k, name in enumerate(robot.point_names)}
    gap = np.linalg.norm(points[index["thumb_tip"]] - points[index["middle_tip"]])
    default_points = robot.points(q_default)
    default_gap = np.linalg.norm(default_points[index["thumb_tip"]] - default_points[index["middle_tip"]])
    assert retargeter.range_blend[i] == 1.
    assert gap < .004 < default_gap
    metrics = retargeter.metrics(q, retargeter.last)
    assert metrics["thumb_tip_error_mm"] < 20.


def test_fit_on_real_capture(robot):
    configured = os.environ.get("REVO3_RANGE_TEST_CAPTURE")
    if not configured:
        pytest.skip("Set REVO3_RANGE_TEST_CAPTURE to a calibration capture directory")
    capture = Path(configured).expanduser()
    side = json.loads((capture / "capture.json").read_text())["hand_side"]
    with RobotModel(hand_side=side) as model:
        profile = rp.fit(capture, model)
    report = profile.meta["report"]
    assert report["thumb_rms_mm"] < 20.
    assert sum(w["used"] for w in report["thumb_windows"]) >= 12
    assert profile.open_thumb is not None, report["open_thumb"]
    np.testing.assert_array_less(profile.pinch_enter_m, .041)


def test_virtual_operator_capture_fits_and_closes_pinches(tmp_path):
    """End to end on a synthetic capture: the operator's pinches stop 12 mm short (glove error)."""
    from retarget_v2 import capture as capture_io
    from retarget_v2 import reference_poses
    from retarget_v2.hardware_profile import HardwareProfile
    from retarget_v2.input import Calibration
    from retarget_v2.virtual_operator import run_capture

    with RobotModel(hand_side="left") as model:
        hardware = HardwareProfile(model)
        poses = reference_poses.load(user=False)
        directory, session = run_capture(model, poses, (hardware.model_lower, hardware.model_upper),
                                         tmp_path / "capture", settings=capture_io.CaptureSettings(free_s=2.),
                                         pinch_mm=12.)
        assert session.done
        with pytest.raises(ValueError, match="synthetic"):
            rp.fit(directory, model)
        profile = rp.fit(directory, model, allow_synthetic=True)
        rp.RangeProfile.from_document(json.loads(json.dumps(profile.document())))
        assert profile.open_thumb is None  # the virtual glove sends no ergonomics
        thumb = [model.joint_names.index(f"left_thumb_{j}_joint") for j in rp.THUMB_JOINTS]
        np.testing.assert_allclose(profile.pinch_thumb_rad[rp.FOUR.index("middle")],
                                   rp.reference_q(model, poses.gestures["pinch_middle"].joints_deg)[thumb])
        assert any("open-thumb" in w for w in profile.input_warnings(
            Calibration(profile.meta["source"]["bone_lengths_m"], -1., "left")))
        np.testing.assert_allclose(profile.pinch_enter_m, .014, atol=.0015)
        assert profile.meta["report"]["thumb_rms_mm"] < 15.

        meta = capture_io.read_meta(directory)
        rows = list(capture_io.iter_rows(directory, meta))
        calibration = Calibration(meta["bone_lengths_m"], meta["normal_sign"], "left")
        times = np.array([row["t"] for row in rows])
        index = {name: k for k, name in enumerate(model.point_names)}
        gaps = {}
        for window in meta["windows"]:
            finger = poses.gestures[window["gesture"]].pinch_finger
            if not finger or window["round"] != 1:
                continue
            frames = np.nonzero((times >= window["t_start"] - 1.) & (times <= window["t_end"]))[0]
            for label, value in (("direction", None), ("range", profile)):
                solver = Retargeter(model, calibration, joint_limits=(hardware.model_lower, hardware.model_upper),
                                    range_profile=value)
                for k in frames:
                    q, _ = solver.solve(rows[k]["msg"])
                points = model.points(q)
                gaps[label, finger] = np.linalg.norm(points[index["thumb_tip"]] - points[index[f"{finger}_tip"]])
        for finger in rp.FOUR:
            assert gaps["range", finger] < .004 < gaps["direction", finger], (finger, gaps)
