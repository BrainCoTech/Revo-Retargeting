"""A saved start point fixes the four-finger zero; R keeps it; wrong files are refused."""
import json
import time

import numpy as np
import pytest

from retarget_v2.revohuman_hand import GloveKinematics, default_description_dir
from retarget_v2.revohuman_input import OpenHandZero, RevoHumanSubscriber

FULL = (1 << 21)-1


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


@pytest.fixture(scope="module")
def left():
    return GloveKinematics(default_description_dir(), hand_side="left")


def zeroed_names(kinematics):
    return [n for n in kinematics.joint_names
            if n.split("_")[1] in ("index", "middle", "ring", "little") and n.split("_")[2] in ("MCP", "PIP", "DIP")]


def write_point(tmp_path, kinematics, side="left", value=12.5):
    path = tmp_path/"left_test.json"
    path.write_text(json.dumps(dict(side=side, zero_offsets_deg={n: value for n in zeroed_names(kinematics)})))
    return path


def test_preset_is_ready_and_survives_request():
    zero = OpenHandZero([1, 2, 3])
    zero.preset({1: 5., 2: -7., 3: 0.})
    zero.request()
    out = zero(np.full(21, 180.))
    assert zero.ready and out[1] == 175. and out[2] == 187. and out[0] == 180.


def test_preset_rejects_missing_or_bent_entries():
    with pytest.raises(ValueError):
        OpenHandZero([1, 2]).preset({1: 0.})
    with pytest.raises(ValueError):
        OpenHandZero([1]).preset({1: 45.})


def test_subscriber_uses_start_point_without_open_hand(left, tmp_path):
    names = list(left.joint_names)
    bent = [180.+55.]*21  # would be refused as "bent" by the open-hand zero
    sub = RevoHumanSubscriber(Frames(names, [(bent, FULL)]*3), left, zero_fingers=True)
    sub.load_start_point(write_point(tmp_path, left))
    sub.rezero()
    with sub:
        deadline = time.monotonic()+2
        while sub.status()["received"] < 3 and time.monotonic() < deadline:
            time.sleep(.01)
        status = sub.status()
    assert status["accepted"] == 3 and status["zero_ready"]
    assert status["zero_source"].startswith("start_point:")
    assert set(status["zero_offsets_deg"].values()) == {12.5}
    index = names.index("left_index_MCP_joint")
    assert np.isclose(sub.latest_glove_q["left_index_MCP_joint"], np.deg2rad(55.-12.5)) and index >= 0


def test_start_point_side_and_zero_flag_are_checked(left, tmp_path):
    names = list(left.joint_names)
    with pytest.raises(ValueError, match="right hand"):
        RevoHumanSubscriber(Frames(names, []), left, zero_fingers=True).load_start_point(
            write_point(tmp_path, left, side="right"))
    with pytest.raises(ValueError, match="zero-fingers"):
        RevoHumanSubscriber(Frames(names, []), left, zero_fingers=False).load_start_point(write_point(tmp_path, left))
