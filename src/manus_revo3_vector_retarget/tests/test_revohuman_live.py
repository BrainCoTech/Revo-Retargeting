"""Live source selection and standalone replay; all recordings are synthetic."""
import gzip
import json
import os
from pathlib import Path
from queue import SimpleQueue
import subprocess
import sys
from types import SimpleNamespace

import pytest

from retarget_v2 import cli, live
from retarget_v2.revohuman_hand import GloveKinematics, default_description_dir
from retarget_v2.revohuman_input import open_subscriber

FULL = (1 << 21)-1


def recording(tmp_path, hand_side="right", compressed=False):
    glove = GloveKinematics(default_description_dir(), hand_side=hand_side)
    names = list(reversed(glove.joint_names))  # SDK order need not match the URDF.
    hello = dict(type="hello", joints={hand_side: [dict(index=i, name=n) for i, n in enumerate(names)]})
    rows = [dict(mono_ns=0, msg=hello)]
    rows += [dict(mono_ns=i+1, msg=dict(type="glove", hand=hand_side, deg=[180.]*21, valid=FULL))
             for i in range(105)]
    text = "\n".join(map(json.dumps, rows))+"\n"
    path = tmp_path/("synthetic.jsonl.gz" if compressed else "synthetic.jsonl")
    if compressed:
        with gzip.open(path, "wt") as stream:
            stream.write(text)
    else:
        path.write_text(text)
    return path


def parsed_args(monkeypatch, *options):
    calls = []
    with monkeypatch.context() as patch:
        patch.setattr(live, "live", calls.append)
        patch.setattr(sys, "argv", ["retarget", "live", *options])
        cli.main()
    return calls[0]


@pytest.mark.parametrize("options,source,sign", (([], "manus", -1.),
                                                (["--input", "revohuman"], "revohuman", 1.)))
def test_cli_defaults_preserve_input_rules(monkeypatch, options, source, sign):
    args = parsed_args(monkeypatch, *options)
    assert args.input == source and args.normal_sign == sign
    assert args.hand_side == "right" and args.model == "may3"
    assert args.calibration_frames == 120 and args.timeout == .25
    assert args.revohuman_tolerate_invalid == []
    assert args.revohuman_zero_fingers and args.revohuman_little_from_ring
    assert args.revohuman_start_point is None


@pytest.mark.parametrize("source,sign", (("manus", 1), ("revohuman", -1)))
def test_cli_rejects_conflicting_explicit_normal_sign(monkeypatch, capsys, source, sign):
    monkeypatch.setattr(sys, "argv", ["retarget", "live", "--input", source, "--normal-sign", str(sign)])
    with pytest.raises(SystemExit) as exc:
        cli.main()
    assert exc.value.code == 2
    assert "requires --normal-sign" in capsys.readouterr().err


@pytest.mark.parametrize("source,sign", (("manus", -1), ("revohuman", 1)))
def test_cli_accepts_matching_explicit_normal_sign(monkeypatch, source, sign):
    assert parsed_args(monkeypatch, "--input", source, "--normal-sign", str(sign)).normal_sign == sign


@pytest.mark.parametrize("revohuman", (False, True))
def test_live_selects_source_and_R_recalibrates(monkeypatch, capsys, revohuman):
    args = parsed_args(monkeypatch, "--headless", *(["--input", "revohuman"] if revohuman else []))
    calls = []
    class Source:
        topics = ("test-topic",)
        def __enter__(self):
            calls.append("entered")
            return self
        def __exit__(self, *exc):
            calls.append("closed")
        def latest(self, after_sequence=None):
            assert after_sequence == -1
            return None
        def status(self):
            return dict(source="ReplayFrames")
        def rezero(self):
            calls.append("rezero")

    def manus(topic, glove_id, domain, hand_side):
        calls.append(("manus", topic, glove_id, domain, hand_side))
        assert not revohuman
        return Source()
    def glove(options):
        calls.append(("revohuman", options.hand_side))
        assert revohuman
        return Source()
    monkeypatch.setattr(live, "ManusSubscriber", manus)
    monkeypatch.setattr("retarget_v2.revohuman_input.open_subscriber", glove)
    queue = SimpleQueue()
    queue.put(ord("R"))
    queue.put(ord("Q"))
    monkeypatch.setattr(live, "SimpleQueue", lambda: queue)
    original = live.LiveController.request_calibration
    def recalibrate(self):
        calls.append("recalibrate")
        return original(self)
    monkeypatch.setattr(live.LiveController, "request_calibration", recalibrate)
    live.live(args)
    assert calls[0] == (("revohuman", "right") if revohuman else ("manus", None, None, None, "right"))
    assert ("rezero" in calls) == revohuman
    assert calls.count("recalibrate") == 1 and calls[-1] == "closed"
    output = capsys.readouterr().out
    assert ("REVOHUMAN" if revohuman else "MANUS")+" RIGHT -> MUJOCO LIVE" in output


@pytest.mark.parametrize("hand_side,compressed", (("left", False), ("right", True)))
def test_replay_constructs_outside_package_without_sdk_or_ros(tmp_path, hand_side, compressed):
    path = recording(tmp_path, hand_side, compressed)
    # A fresh interpreter cannot inherit mocks/imports from other tests. Deny even
    # attempted optional imports, while retaining the installed numerical stack.
    program = '''
import importlib.abc, sys
from types import SimpleNamespace
class DenyOptional(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in {'revohuman', 'rclpy', 'manus_ros2_msgs'}:
            raise AssertionError('Unexpected optional import: '+fullname)
sys.meta_path.insert(0, DenyOptional())
from retarget_v2.revohuman_input import open_subscriber
args = SimpleNamespace(hand_side=sys.argv[2], revohuman_description=sys.argv[3],
    revohuman_replay=sys.argv[1], revohuman_loop=False, revohuman_port=None,
    revohuman_set=None, revohuman_tolerate_invalid=[], revohuman_zero_fingers=True,
    revohuman_little_from_ring=True, revohuman_start_point=None)
with open_subscriber(args) as source:
    sample = source.buffer.wait_for_sample(timeout=3.)
    assert sample is not None and sample.message['side'].lower() == args.hand_side
    assert source.topics == () and source.latest(sample.sequence-1) is not None
    assert source.status()['thread_error'] is None
assert not any(n.split('.')[0] in {'revohuman', 'rclpy', 'manus_ros2_msgs'} for n in sys.modules)
print('standalone replay passed')
'''
    environment = dict(os.environ, PYTHONPATH=str(Path(__file__).resolve().parents[1]), PYTHONNOUSERSITE="1")
    result = subprocess.run([sys.executable, "-c", program, str(path), hand_side, str(default_description_dir())],
                            cwd=tmp_path, env=environment, capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout+result.stderr
    assert result.stdout.strip() == "standalone replay passed"


def test_open_subscriber_never_loads_implicit_start_point(monkeypatch, tmp_path):
    from retarget_v2 import paths
    args = parsed_args(monkeypatch, "--input", "revohuman", "--revohuman-replay", str(recording(tmp_path)),
                       "--revohuman-description", str(default_description_dir()))
    (tmp_path/"start_points").mkdir()
    (tmp_path/"start_points/defaults.yaml").write_text("right: nonexistent-personal-zero.json\n")
    monkeypatch.setattr(paths, "workspace_root", lambda: tmp_path)
    with open_subscriber(args) as source:
        assert source.zero_source == "open_hand"
        assert source.buffer.wait_for_sample(timeout=3.) is not None


def test_explicit_start_point_is_loaded_by_open_subscriber(monkeypatch, tmp_path):
    from test_start_point import write_point
    glove = GloveKinematics(default_description_dir(), hand_side="left")
    point = write_point(tmp_path, glove)
    args = parsed_args(monkeypatch, "--input", "revohuman", "--hand-side", "left",
                       "--revohuman-replay", str(recording(tmp_path, "left")),
                       "--revohuman-start-point", str(point))
    with open_subscriber(args) as source:
        assert source.zero_source == f"start_point:{point.resolve()}"
        source.rezero()
        assert source.buffer.wait_for_sample(timeout=3.) is not None
        assert source.zero.locked and source.zero.ready
