"""DV3 FK, skeleton validity and input behavior without SDK or ROS."""
import json
import time

import numpy as np
import pytest

from retarget_v2.input import Calibration, chains, decode, palm_coordinates
from retarget_v2.model import RobotModel
from retarget_v2.revohuman_hand import NORMAL_SIGN, GloveKinematics, encoder_deg_to_q, default_description_dir
from retarget_v2.revohuman_input import RevoHumanSubscriber, ReplayFrames
from retarget_v2.solver import Retargeter

DESCRIPTION = default_description_dir()

@pytest.fixture(scope="module")
def kinematics():
    return GloveKinematics(DESCRIPTION)


FULL = (1 << 21)-1


def flexed(kinematics, angle):
    return {n: (angle if n.split("_")[-2] in ("MCP", "PIP", "DIP") and "thumb" not in n else 0.)
            for n in kinematics.joint_names}


def test_encoder_conversion_is_deg_minus_180():
    assert np.allclose(encoder_deg_to_q([180., 190., 170., 359.]), np.deg2rad([0., 10., -10., 179.]))
    assert np.isclose(encoder_deg_to_q([1.])[0], np.deg2rad(-179.))


def test_message_decodes_with_unit_metres_and_rigid_bones(kinematics):
    a, b = decode(kinematics.message(flexed(kinematics, 0.))), decode(kinematics.message(flexed(kinematics, 1.)))
    assert len(a) == 25
    la = np.linalg.norm(np.diff(chains(a), axis=1), axis=2)
    lb = np.linalg.norm(np.diff(chains(b), axis=1), axis=2)
    assert la.min() > .008 and la.max() < .1 and np.allclose(la, lb)


def test_flexion_moves_toward_positive_palm_normal_like_robot(kinematics):
    tip = chains(palm_coordinates(decode(kinematics.message(flexed(kinematics, 1.2))), NORMAL_SIGN))[1, -1]
    with RobotModel() as robot:
        q = np.array([1.2 if any(t in n for t in ("MCP", "PIP", "DIP")) and "thumb" not in n else 0.
                      for n in robot.joint_names])
        reference = robot.palm_basis.T @ (robot.points(q).reshape(5, 5, 3)[1, 3]-robot.palm_origin)
    assert tip[2] > .03 and reference[2] > .03


def test_wrist_pose_does_not_change_features(kinematics):
    message = kinematics.message(flexed(kinematics, .7))
    moved = json.loads(json.dumps(message))
    rotation = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.]])
    for node in moved["raw_nodes"]:
        p = node["pose"]["position"]
        v = rotation @ np.array([p["x"], p["y"], p["z"]])+[.3, -.2, .5]
        p.update(x=v[0], y=v[1], z=v[2])
    calibration = Calibration.from_frames([message]*30, NORMAL_SIGN)
    assert np.allclose(calibration.features(message)["directions"], calibration.features(moved)["directions"])


def test_solver_closes_robot_for_fist(kinematics):
    open_msg, fist = (kinematics.message(flexed(kinematics, a)) for a in (0., 1.4))
    with RobotModel() as robot:
        solver = Retargeter(robot, Calibration.from_frames([open_msg]*30, NORMAL_SIGN))
        for _ in range(5):
            q, _ = solver.solve(open_msg)
        for _ in range(8):
            q, _ = solver.solve(fist)
    index = {n: i for i, n in enumerate(robot.joint_names)}
    assert q[index["right_index_MCP_joint"]] > .9 and q[index["right_middle_PIP_joint"]] > .9


class Frames:
    def __init__(self, names, items):
        self.names, self._items = names, list(items)

    def open(self):
        return self

    def read(self, timeout):
        if self._items:
            return self._items.pop(0)
        time.sleep(timeout)

    def close(self):
        pass


def test_subscriber_rejects_invalid_and_keeps_latest(kinematics):
    names = list(kinematics.joint_names)
    flat = [180.]*21
    bad = [180.]*20+[float("nan")]
    with RevoHumanSubscriber(Frames(names, [(flat, FULL), (flat, FULL-1), (bad, FULL), (flat, FULL)]), kinematics) as sub:
        deadline = time.monotonic()+2
        while sub.status()["received"] < 4 and time.monotonic() < deadline:
            time.sleep(.01)
        status = sub.status()
    assert (status["accepted"], status["rejected"]) == (2, 2)
    assert sub.latest().sequence == 2 and status["thread_error"] is None


def test_subscriber_refuses_foreign_joint_table(kinematics):
    with pytest.raises(ValueError):
        RevoHumanSubscriber(Frames(["a"]*21, []), kinematics)


def test_replay_reads_hello_table_and_valid_mask(tmp_path):
    names = [f"right_j{i}" for i in range(21)]
    hello = dict(type="hello", joints=dict(right=[dict(index=i, name=n) for i, n in enumerate(names)]))
    glove = dict(type="glove", hand="right", deg=[180.]*21, valid=(1 << 21)-1)
    path = tmp_path/"raw.jsonl"
    path.write_text("\n".join(json.dumps(dict(mono_ns=t, msg=m)) for t, m in ((0, hello), (1, glove), (2, dict(glove, valid=5)))))
    frames = ReplayFrames(path).open()
    assert frames.names == tuple(names)
    assert frames.read(1.) == ([180.]*21, (1 << 21)-1)
    assert frames.read(1.) == ([180.]*21, 5)


def test_cli_rejects_replay_with_hardware_output(monkeypatch, tmp_path):
    from retarget_v2 import cli
    monkeypatch.setattr("sys.argv", ["retarget", "hardware", "--input", "revohuman",
                                     "--revohuman-replay", str(tmp_path/"raw.jsonl")])
    with pytest.raises(SystemExit):
        cli.main()


def test_tolerated_finger_holds_last_valid_angle(kinematics):
    names = list(kinematics.joint_names)
    little = [i for i, n in enumerate(names) if "_little_" in n]
    flat = [180.]*21
    moved = [200.]*21
    broken = FULL & ~sum(1 << i for i in little)
    frames = Frames(names, [(moved, FULL), (flat, broken), (flat, FULL & ~1)])
    with RevoHumanSubscriber(frames, kinematics, tolerate_invalid=("little",)) as sub:
        deadline = time.monotonic()+2
        while sub.status()["received"] < 3 and time.monotonic() < deadline:
            time.sleep(.01)
        status = sub.status()
    assert (status["accepted"], status["rejected"]) == (2, 1)
    assert "Invalid glove encoders" in status["rejected_reasons"].popitem()[0]
    assert status["substituted_joints"] == [names[i] for i in little]


def test_open_hand_zero_waits_for_stillness_then_subtracts():
    from retarget_v2.revohuman_input import OpenHandZero
    zero = OpenHandZero([20], frames=5, tolerance_deg=2.)
    frame = lambda v: [180.]*20+[v]
    for v in (150., 160., 157., 157.5, 156.5):  # still moving
        zero(frame(v))
    assert not zero.ready
    for v in (157., 157.2, 156.8, 157.1, 157.):
        out = zero(frame(v))
    assert zero.ready and abs(out[20]-180.) < .3 and out[0] == 180.
    assert abs(zero(frame(187.))[20]-210.) < .3  # later motion stays relative to the zero
    zero.request()
    zero(frame(200.))
    assert not zero.ready and abs(zero.offset[20]+23.) < .3  # old zero kept until a new one


def test_subscriber_zeroes_only_four_finger_flexion(kinematics):
    names = list(kinematics.joint_names)
    open_hand = [180.]*21
    for joint, value in (("right_middle_MCP_joint", 152.), ("right_ring_PIP_joint", 153.),
                         ("right_thumb_CMP_joint", 257.), ("right_index_MPR_joint", 190.)):
        open_hand[names.index(joint)] = value
    with RevoHumanSubscriber(Frames(names, [(open_hand, FULL)]*120), kinematics, zero_fingers=True) as sub:
        deadline = time.monotonic()+2
        while sub.status()["received"] < 120 and time.monotonic() < deadline:
            time.sleep(.01)
        status = sub.status()
    offsets = status["zero_offsets_deg"]
    assert status["zero_ready"] and status["accepted"] == 21 and status["rejected"] == 99
    assert offsets["right_middle_MCP_joint"] == -28. and offsets["right_ring_PIP_joint"] == -27.
    assert len(offsets) == 12 and "right_thumb_CMP_joint" not in offsets and "right_index_MPR_joint" not in offsets
    assert abs(sub.latest_glove_q["right_thumb_CMP_joint"]-np.deg2rad(77.)) < 1e-9


def test_open_hand_zero_refuses_a_still_bent_hand():
    from retarget_v2.revohuman_input import OpenHandZero
    zero = OpenHandZero([20], frames=5)
    for _ in range(10):
        zero([180.]*20+[235.])  # still, but 55 deg bent
    assert not zero.ready and zero.blocked == {20: ("bent", 55.)}
    for _ in range(5):
        zero([180.]*20+[200.])
    assert zero.ready and abs(zero.offset[20]-20.) < 1e-9 and not zero.blocked


def test_zero_hint_names_the_blocking_encoders():
    from retarget_v2.revohuman_input import OpenHandZero, zero_hint
    zero = OpenHandZero([18, 20], frames=5)
    for v in (180., 190., 180., 190., 180.):
        zero([180.]*18+[v, 180., 240.])
    assert zero.blocked == {18: ("moving", 10.), 20: ("bent", 60.)}
    receiver = dict(zero_ready=False, zero_blocked_by={"right_ring_PIP_joint": "moving +10.0 deg",
                                                       "right_little_MCP_joint": "bent +60.0 deg"})
    hint = zero_hint(receiver)
    assert "ring_PIP moving +10.0 deg" in hint and "little_MCP bent +60.0 deg" in hint
    assert zero_hint(dict(receiver, zero_ready=True)) is None and zero_hint({}) is None


def test_invalid_little_finger_copies_ring(kinematics):
    names = list(kinematics.joint_names)
    little = [i for i, n in enumerate(names) if "_little_" in n]
    frame = [180.]*21
    for kind, value in (("MCP", 230.), ("PIP", 240.), ("DIP", 210.)):
        frame[names.index(f"right_ring_{kind}_joint")] = value
    broken = FULL & ~sum(1 << i for i in little)
    with RevoHumanSubscriber(Frames(names, [(frame, broken)]), kinematics, tolerate_invalid=("little",),
                             little_from_ring=True) as sub:
        deadline = time.monotonic()+2
        while sub.latest() is None and time.monotonic() < deadline:
            time.sleep(.01)
    q = sub.latest_glove_q
    for kind in ("MCP", "PIP", "DIP"):
        assert q[f"right_little_{kind}_joint"] == q[f"right_ring_{kind}_joint"] != 0.
    assert q["right_little_MPR_joint"] == 0.


def test_left_glove_mirrors_right(kinematics):
    left = GloveKinematics(DESCRIPTION, hand_side="left")
    assert left.joint_names == tuple(n.replace("right_", "left_", 1) for n in kinematics.joint_names)
    pose = {n: 0. for n in kinematics.joint_names}
    pose.update({"right_index_MCP_joint": 1., "right_index_PIP_joint": 1., "right_thumb_MCP_joint": .6})
    mirrored = {n.replace("right_", "left_", 1): v for n, v in pose.items()}
    a, b = chains(decode(kinematics.message(pose))), chains(decode(left.message(mirrored), "left"))
    assert np.allclose(a*[1, -1, 1], b, atol=1e-9)  # mirror across palm Y


def test_left_subscriber_copies_ring_into_little_and_emits_left_frames():
    left = GloveKinematics(DESCRIPTION, hand_side="left")
    names = list(left.joint_names)
    little = [i for i, n in enumerate(names) if "_little_" in n]
    frame = [180.]*21
    frame[names.index("left_ring_PIP_joint")] = 240.
    broken = FULL & ~sum(1 << i for i in little)
    with RevoHumanSubscriber(Frames(names, [(frame, broken)]), left, tolerate_invalid=("little",),
                             little_from_ring=True) as sub:
        deadline = time.monotonic()+2
        while sub.latest() is None and time.monotonic() < deadline:
            time.sleep(.01)
    assert sub.latest().message["side"] == "Left"
    assert sub.latest_glove_q["left_little_PIP_joint"] == sub.latest_glove_q["left_ring_PIP_joint"] != 0.


@pytest.mark.parametrize("hand_side", ("left", "right"))
def test_dv3_to_may3_flexes_all_four_fingers_within_limits(hand_side):
    glove = GloveKinematics(DESCRIPTION, hand_side=hand_side)
    opened, bent = [glove.message(flexed(glove, a)) for a in (0., 1.4)]
    calibration = Calibration.from_frames([opened]*30, normal_sign=+1, hand_side=hand_side)
    with RobotModel(model_version="may3", hand_side=hand_side) as robot:
        solver = Retargeter(robot, calibration)
        poses = []
        for message, count in ((opened, 5), (bent, 8)):
            for _ in range(count):
                q, status = solver.solve(message)
                assert status["accepted"]
                assert np.isfinite(q).all()
                assert np.all(q >= robot.lower) and np.all(q <= robot.upper)
            poses.append(q.copy())
        index = {name: i for i, name in enumerate(robot.joint_names)}
        for finger in ("index", "middle", "ring", "little"):
            for joint in ("MCP", "PIP"):
                i = index[f"{hand_side}_{finger}_{joint}_joint"]
                assert poses[1][i] > poses[0][i]+.2, (finger, joint, poses[0][i], poses[1][i])


def test_rejected_frames_leave_sequence_time_and_held_angles_unchanged(kinematics):
    import queue

    class QueueFrames(Frames):
        def __init__(self):
            super().__init__(kinematics.joint_names, [])
            self.items = queue.Queue()

        def read(self, timeout):
            try:
                return self.items.get(timeout=timeout)
            except queue.Empty:
                return None

    frames = QueueFrames()
    with RevoHumanSubscriber(frames, kinematics) as sub:
        frames.items.put(([180.]*21, FULL))
        first = sub.buffer.wait_for_sample(timeout=2.)
        assert first is not None
        for deg, mask in (([190.]*21, FULL-1), ([190.]*20, FULL),
                          ([190.]*20+[float("nan")], FULL)):
            frames.items.put((deg, mask))
        deadline = time.monotonic()+2.
        while sub.status()["received"] < 4 and time.monotonic() < deadline:
            time.sleep(.01)
        assert sub.status()["rejected"] == 3
        assert sub.status()["thread_error"] is None
        assert sub.latest(first.sequence) is None
        assert sub.latest().received_monotonic == first.received_monotonic
        assert sub._held == [0.]*21


def test_tolerated_nan_encoder_is_replaced_before_finite_check(kinematics):
    names = kinematics.joint_names
    i = names.index("right_little_PIP_joint")
    deg = [180.]*21
    deg[i] = float("nan")
    with RevoHumanSubscriber(Frames(names, [(deg, FULL & ~(1 << i))]), kinematics,
                             tolerate_invalid=("little",)) as sub:
        assert sub.buffer.wait_for_sample(timeout=2.) is not None
        assert sub.latest_glove_q[names[i]] == 0.


def test_sdk_connects_by_port_or_hand_and_set(monkeypatch):
    import queue
    import sys
    from types import ModuleType, SimpleNamespace
    from retarget_v2.revohuman_input import SdkFrames

    calls = []
    glove = SimpleNamespace(
        subscribe=lambda: SimpleNamespace(recv=lambda timeout: SimpleNamespace(
            joints_deg=[180.]*21, joints_valid_mask=FULL)),
        close=lambda: calls.append("closed"))
    sdk, joint_map = ModuleType("revohuman"), ModuleType("revohuman.joint_map")
    sdk.GloveManager = lambda: SimpleNamespace(connect=lambda **kw: (calls.append(kw), glove)[1])
    joint_map.joint_names = lambda: [n.removeprefix("right_") for n in GloveKinematics(DESCRIPTION).joint_names]
    monkeypatch.setitem(sys.modules, "revohuman", sdk)
    monkeypatch.setitem(sys.modules, "revohuman.joint_map", joint_map)
    for kwargs, expected in ((dict(hand="left", set_name="test"), dict(handedness="left", set_name="test")),
                             (dict(hand="left", port="test-port", set_name="test"), dict(port="test-port"))):
        source = SdkFrames(**kwargs).open()
        assert calls[-1] == expected
        assert all(n.startswith("left_") for n in source.names)
        assert source.read(.1) == ([180.]*21, FULL)
        def empty(timeout):
            raise queue.Empty
        source._sub.recv = empty
        assert source.read(.1) is None
        source.close()
        assert calls[-1] == "closed"


def _run_all(sub, count):
    deadline = time.monotonic()+5
    while sub.status()["received"] < count and time.monotonic() < deadline:
        time.sleep(.01)
    return sub.status()


def test_borrowed_little_angle_uses_ring_zero(kinematics):
    names = list(kinematics.joint_names)
    ring, little = (names.index(f"right_{f}_PIP_joint") for f in ("ring", "little"))
    opened = [180.]*21
    opened[little] = 200.  # little zero is +20 deg, ring zero is 0
    bent = list(opened)
    bent[ring], bent[little] = 240., 260.
    frames = [(opened, FULL)]*100+[(bent, FULL & ~(1 << little))]
    with RevoHumanSubscriber(Frames(names, frames), kinematics, tolerate_invalid=("little",),
                             zero_fingers=True, little_from_ring=True) as sub:
        _run_all(sub, 101)
    q = sub.latest_glove_q
    assert np.rad2deg(q["right_ring_PIP_joint"]) == pytest.approx(60.)
    assert np.rad2deg(q["right_little_PIP_joint"]) == pytest.approx(60.)


@pytest.mark.parametrize("breaker", [([180.]*21, FULL & ~1), ([float("nan")]*21, FULL), ([180.]*3, FULL)])
def test_rejected_frame_restarts_open_hand_zero(kinematics, breaker):
    opened = ([180.]*21, FULL)
    names = list(kinematics.joint_names)
    with RevoHumanSubscriber(Frames(names, [opened]*99+[breaker]+[opened]*99), kinematics, zero_fingers=True) as sub:
        assert not _run_all(sub, 199)["zero_ready"]
    with RevoHumanSubscriber(Frames(names, [opened]*99+[breaker]+[opened]*100), kinematics, zero_fingers=True) as sub:
        assert _run_all(sub, 200)["zero_ready"]


def test_stream_gap_restarts_open_hand_zero(kinematics):
    class Gap(Frames):
        def read(self, timeout):
            item = super().read(timeout)
            if item == "gap":
                time.sleep(.3)
                return None
            return item
    opened = ([180.]*21, FULL)
    source = Gap(list(kinematics.joint_names), [opened]*99+["gap"]+[opened]*99)
    with RevoHumanSubscriber(source, kinematics, zero_fingers=True) as sub:
        assert not _run_all(sub, 198)["zero_ready"]


@pytest.mark.parametrize("borrow", (True, False))
def test_encoder_invalid_during_zero_stays_substituted_until_rezero(kinematics, borrow):
    names = list(kinematics.joint_names)
    little = names.index("right_little_PIP_joint")
    opened = [180.]*21
    opened[little] = 200.  # its real open-hand reading, unseen while the zero is taken
    broken = FULL & ~(1 << little)
    source = Frames(names, [(opened, broken)]*100+[(opened, FULL)]*5)
    with RevoHumanSubscriber(source, kinematics, tolerate_invalid=("little",),
                             zero_fingers=True, little_from_ring=borrow) as sub:
        status = _run_all(sub, 105)
        assert status["zero_ready"] and status["substituted_joints"] == [names[little]]
        assert np.rad2deg(sub.latest_glove_q[names[little]]) == pytest.approx(0.)
        # R with a working encoder takes its own zero and returns to its own reading.
        sub.rezero()
        source._items.extend([(opened, FULL)]*100)
        _run_all(sub, 205)
        bent = list(opened)
        bent[little] = 230.
        source._items.append((bent, FULL))
        status = _run_all(sub, 206)
    assert status["zero_ready"] and status["substituted_joints"] == []
    assert np.rad2deg(sub.latest_glove_q[names[little]]) == pytest.approx(30.)
