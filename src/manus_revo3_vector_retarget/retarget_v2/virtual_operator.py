"""Synthetic "virtual operator" for testing the calibration tool without a glove.

The operator copies each reference pose with known distortions: finger
segments follow the robot's segment directions at 1/finger_scale size, and
the thumb tip lands at a distorted copy of the robot thumb tip,

    p_human = G (t_robot - centre) + centre_human + curvature + noise   (mm)

so a good fit must recover roughly the inverse map. The operator reacts to
``CaptureSession``: it moves to the requested gesture, holds still until the
gesture is captured, then moves on, and finally moves freely.
Generated captures are marked ``synthetic: true``.
"""
from __future__ import annotations

from dataclasses import asdict

import numpy as np

from . import capture as capture_io
from . import reference_poses as rp
from .calibration_session import SKELETON_PROFILE
from .input import Calibration

_FINGER_X_MM = {"index": 27., "middle": 9., "ring": -9., "pinky": -27.}
_NAMES = {"thumb": "Thumb", "index": "Index", "middle": "Middle", "ring": "Ring", "pinky": "Pinky"}


def manus_message(chain_mm, hand_side="right", glove_id=-424242, normal_sign=-1.):
    """MANUS-shaped message whose palm coordinates equal ``chain_mm`` (5 x 4 x 3, input.chains order)."""
    sign = np.array([1., 1., normal_sign])
    nodes = []

    def add(chain, joint, point_mm, parent):
        node_id = len(nodes)
        xyz = (np.asarray(point_mm, dtype=float) / 1000) * sign
        nodes.append(dict(node_id=node_id, parent_node_id=parent, chain_type=chain, joint_type=joint,
                          pose=dict(position=dict(zip("xyz", map(float, xyz))),
                                    orientation=dict(x=0., y=0., z=0., w=1.))))
        return node_id

    wrist = add("Hand", "Invalid", [0., -80., 0.], 0)
    parent = wrist
    for joint, point in zip(("Metacarpal", "Proximal", "Distal", "Tip"), chain_mm[0]):
        parent = add("Thumb", joint, point, parent)
    for index, finger in enumerate(rp.FINGERS[1:], start=1):
        parent = add(_NAMES[finger], "Metacarpal", chain_mm[index][0] - [0., 40., 0.], wrist)
        for joint, point in zip(("Proximal", "Intermediate", "Distal", "Tip"), chain_mm[index]):
            parent = add(_NAMES[finger], joint, point, parent)
    side = hand_side.title()
    return dict(glove_id=glove_id, side=side, raw_node_count=25, raw_nodes=nodes, ergonomics_count=0, ergonomics=[],
                raw_sensor_orientation=dict(x=0., y=0., z=0., w=1.), raw_sensor_count=0, raw_sensor=[])


class VirtualOperator:
    def __init__(self, robot, poses, limits, gains=(.52, .69, .56), offset_mm=(-4., 6., 4.),
                 curvature_mm=5., noise_mm=.35, finger_scale=1.21, pinch_mm=22., seed=3):
        self.robot, self.poses = robot, poses
        self.lower, self.upper = (np.asarray(v, dtype=float) for v in limits)
        self.gains = np.asarray(gains, dtype=float)
        self.offset = np.asarray(offset_mm, dtype=float)
        self.curvature = float(curvature_mm)
        self.noise = float(noise_mm)
        self.finger_scale = float(finger_scale)
        self.pinch_mm = float(pinch_mm)
        self.rng = np.random.default_rng(seed)
        tips = [rp.palm_points(robot, poses.q(g, robot, limits))[0, 3] * 1000 for g in poses.capture_order]
        self.centre = np.mean(tips, axis=0)
        self.bases = np.array([[_FINGER_X_MM[f], 0., 0.] for f in rp.FINGERS[1:]])

    def human_thumb(self, robot_tip_mm):
        t = np.asarray(robot_tip_mm, dtype=float) - self.centre
        bend = np.array([0., 0., self.curvature * (t[0] / 60.) ** 2])
        return self.gains * t + self.offset + bend

    def chain(self, q, noise=True, pinch=None, pinch_weight=0.):
        """Human chain for robot pose q; with ``pinch`` the thumb tip moves to pinch_mm from that finger tip."""
        palm = rp.palm_points(self.robot, q)[:, :4] * 1000
        segments = np.diff(palm, axis=1) / self.finger_scale
        chain = np.empty((5, 4, 3))
        for f in range(1, 5):
            chain[f, 0] = self.bases[f - 1]
            chain[f, 1:] = self.bases[f - 1] + np.cumsum(segments[f], axis=0)
        thumb_tip = self.human_thumb(palm[0, 3])
        if pinch is not None and pinch_weight > 0:
            finger_tip = chain[rp.FINGERS.index(pinch), 3]
            away = thumb_tip - finger_tip
            touch = finger_tip + self.pinch_mm * away / max(np.linalg.norm(away), 1e-6)
            thumb_tip = (1 - pinch_weight) * thumb_tip + pinch_weight * touch
        shape = np.concatenate((np.zeros((1, 3)), np.cumsum(segments[0], axis=0)))
        chain[0] = thumb_tip + shape - shape[-1]
        if noise and self.noise:
            chain = chain + self.rng.normal(0., self.noise, chain.shape)
        return chain

    def message(self, q, noise=True, pinch=None, pinch_weight=0.):
        return manus_message(self.chain(q, noise, pinch, pinch_weight), self.robot.hand_side)


class Driver:
    """Closed-loop virtual operator: reads the session state and returns the next frame."""

    def __init__(self, person, poses, limits, transition_s=.6, free_motion=True):
        self.person, self.poses, self.limits = person, poses, limits
        self.transition_s, self.free_motion = transition_s, free_motion
        robot = person.robot
        self.relaxed = poses.q(poses.capture_order[0], robot, limits)
        self.free_targets = [poses.q(g, robot, limits) for g in poses.capture_order]
        self.current_q = self.start_q = self.relaxed
        self.goal, self.moved_at = None, 0.
        self.pinch, self.pinch_weight, self.start_weight = None, 0., 0.

    def message(self, t, session=None):
        if session is not None:
            step = session.current
            if step is not None and step[1] != self.goal:
                self.goal, self.start_q, self.moved_at, self.start_weight = step[1], self.current_q, t, self.pinch_weight
                self.pinch = self.poses.gestures[self.goal].pinch_finger or self.pinch
            if step is not None:
                target = self.poses.q(self.goal, self.person.robot, self.limits)
                alpha = min(1., (t - self.moved_at) / self.transition_s)
                self.current_q = (1 - alpha) * self.start_q + alpha * target
                wanted = 1. if self.poses.gestures[self.goal].pinch_finger else 0.
                self.pinch_weight = (1 - alpha) * self.start_weight + alpha * wanted
            elif session.state == capture_io.PHASE_FREE and self.free_motion:
                phase = (t * .35) % len(self.free_targets)
                i = int(phase)
                a = .5 - .5 * np.cos(np.pi * (phase - i))
                self.current_q = (1 - a) * self.free_targets[i] + a * self.free_targets[(i + 1) % len(self.free_targets)]
                self.pinch_weight = 0.
        return self.person.message(self.current_q, pinch=self.pinch, pinch_weight=self.pinch_weight)


def run_capture(robot, poses, limits, directory, settings=None, operator="virtual", fps=60., transition_s=.6,
                calibration_s=1., free_motion=True, **operator_options):
    """Drive a CaptureSession with a VirtualOperator and write a synthetic capture directory."""
    settings = settings or capture_io.CaptureSettings()
    person = VirtualOperator(robot, poses, limits, **operator_options)
    driver = Driver(person, poses, limits, transition_s, free_motion)
    writer = capture_io.CaptureWriter(directory, dict(
        operator=operator, hand_side=robot.hand_side, synthetic=True, normal_sign=-1.,
        skeleton_profile=SKELETON_PROFILE, settings=asdict(settings), reference_poses=poses.document(),
        reference_poses_sha256=poses.sha256, virtual_operator=dict(
            gains=person.gains.tolist(), offset_mm=person.offset.tolist(), curvature_mm=person.curvature,
            noise_mm=person.noise, finger_scale=person.finger_scale)))
    dt = 1. / fps
    t = 0.
    frames = []
    for _ in range(int(calibration_s * fps)):
        message = driver.message(t)
        writer.write(t, message, capture_io.PHASE_CALIBRATION)
        frames.append(message)
        t += dt
    calibration = Calibration.from_frames(frames, -1., robot.hand_side)
    session = capture_io.CaptureSession(poses, settings)
    limit_s = 30. * len(session.steps) + settings.free_countdown_s + settings.free_s + 10.
    while not session.done and t < limit_s:
        message = driver.message(t, session)
        writer.write(t, message, session.phase)
        session.feed(capture_io.sample_from_features(t, calibration.features(message)))
        t += dt
    writer.finish(session.done, session.windows, glove_id=-424242, bone_lengths_m=calibration.lengths.tolist(),
                  bone_source="measured")
    return writer.directory, session
