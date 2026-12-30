"""Operator range calibration: map the operator's hand range onto Revo3's.

A calibration capture pairs each gesture the operator held with a Revo3
reference pose (both stored in the capture). From those pairs this module fits,
per hand, everything in palm coordinates (origin at the four-finger knuckle
centre, x towards the index side, y along the fingers, z palm normal):

* thumb map: an affine map (3x3 matrix + offset) from the operator's thumb tip
  to the Revo3 thumb tip. It scales the operator's thumb range onto the range
  the Revo3 thumb can reach and moves it to where the reference poses put the
  thumb, which is lower than plain direction copying.
* pinch, per finger: the operator's tip distance that counts as touching, the
  thumb-tip correction, the finger abduction (MPR) and the thumb joints of the
  reference pinch.
* spread: one gain from the operator's finger fan to the Revo3 fan.
* open thumb: the glove's thumb spread at the full open hand and at the big C,
  mapped onto the Revo3 thumb joints of those two reference templates. It
  places the thumb when it is far from every finger, where the tip map has no
  samples (the big C reference is never close to what operators do).

The solver uses a profile only when one is passed in; without one it is the
unchanged direction solver.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field, fields
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re

import numpy as np
import yaml

from . import capture as capture_io
from .input import Calibration

SCHEMA = "revo3_vector_range_profile_v1"
FOUR = ("index", "middle", "ring", "pinky")
_URDF_STEM = {"pinky": "little"}
THUMB_JOINTS = ("CMP", "CMR", "MCP", "PIP", "DIP")
# A gesture window whose thumb tip misses the affine fit by more than this is
# left out of the thumb map: operator and reference pose disagree (the "big C"
# and "relaxed" references, for example, are not what operators do).
OUTLIER_M = .025
PINCH_FIT_WEIGHT = 2.
MIN_WINDOW_FRAMES = 10
# Open-thumb range map: operator thumb spread at these gestures -> Revo3 thumb
# joints of the same gestures' templates (full open hand: CMR 0; big C: CMR
# raised, ready to grasp).
OPEN_FLAT_GESTURES = ("l_shape", "fingers_spread")
OPEN_BIG_C_GESTURE = "big_c"
MIN_OPEN_SPREAD_DEG = 5.


@dataclass
class RangeWeights:
    """Solver weights used when a range profile is active. Profiles may override them."""

    thumb_tip: float = 5.            # thumb tip target, residual per 80 mm
    thumb_direction: float = .3      # scale of the thumb segment-direction terms
    thumb_smooth: float = 1.         # extra step damping on the five thumb joints
    pinch: float = 12.               # thumb-finger pair weight when fully pinching
    pinch_band_m: float = .012       # blend 0 -> 1 over this much tip distance
    pinch_gap_m: float = .0003       # robot tip-site distance when pinching (shells just touch)
    pinch_clearance_m: float = .0015 # thumb/finger tip clearance when pinching
    pinch_release: float = .9        # share of the pinching finger's direction/reach terms released
    pinch_rate: float = .05          # maximum pinch blend change per glove frame
    pinch_spread: float = 1.         # weight of the pinching finger's MPR target
    pinch_thumb_pose: float = 1.     # weight of the reference pinch thumb joints when fully pinching
    spread_limit_deg: float = 25.    # maximum fan correction per finger
    # Open thumb (big C, L shape): the fitted tip map is extrapolated far from the
    # fingers, so as the operator's thumb tip moves from thumb_open_from_m to
    # thumb_open_to_m away from the nearest finger segment, the tip target fades
    # out and the five thumb joints follow the open-thumb range map instead.
    thumb_open_from_m: float = .03
    thumb_open_to_m: float = .06
    thumb_open_rate: float = .025    # maximum open-thumb hand-over change per glove frame (~0.7 s)
    thumb_open_pose: float = 4.      # weight of the open-thumb joint targets when fully open

    def __post_init__(self):
        for item in fields(self):
            value = getattr(self, item.name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value < 0:
                raise ValueError(f"range weight {item.name} must be a finite non-negative number")
            setattr(self, item.name, float(value))
        if not (self.thumb_direction <= 1 and self.pinch_release <= 1 and 0 < self.pinch_rate <= 1):
            raise ValueError("thumb_direction and pinch_release must be <= 1, pinch_rate in (0, 1]")
        if min(self.pinch_band_m, self.pinch_gap_m, self.pinch_clearance_m) <= 0 or self.pinch_band_m > .05:
            raise ValueError("pinch band/gap/clearance must be positive; band at most 50 mm")
        if not 0 < self.thumb_open_from_m < self.thumb_open_to_m or not 0 < self.thumb_open_rate <= 1:
            raise ValueError("need 0 < thumb_open_from_m < thumb_open_to_m and thumb_open_rate in (0, 1]")


def _array(value, shape, name):
    array = np.asarray(value, dtype=float)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"range profile {name} must be a finite array of shape {shape}")
    return array


def thumb_spread_deg(message):
    """MANUS ThumbMCPSpread in degrees, or None when the message carries no ergonomics."""
    items = message.get("ergonomics", ()) if isinstance(message, dict) else ()
    for item in items or ():
        if isinstance(item, dict) and item.get("type") == "ThumbMCPSpread":
            value = float(item.get("value", np.nan))
            return value if np.isfinite(value) else None
    return None


@dataclass
class OpenThumbRange:
    """Operator thumb spread range -> Revo3 thumb joints, between two templates.

    The operator's glove thumb spread at the full open hand maps to the flat
    template, at the big C to the big C template, linearly in between and
    clamped outside. Joints are CMP, CMR, MCP, PIP, DIP.
    """

    human_spread_deg: np.ndarray  # (2,) full open hand, big C
    flat_rad: np.ndarray          # (5,) Revo3 thumb joints, full open hand
    big_c_rad: np.ndarray         # (5,) Revo3 thumb joints, big C

    def __post_init__(self):
        self.human_spread_deg = _array(self.human_spread_deg, (2,), "open thumb spread")
        self.flat_rad = _array(self.flat_rad, (5,), "open thumb flat template")
        self.big_c_rad = _array(self.big_c_rad, (5,), "open thumb big C template")
        if abs(self.human_spread_deg[1] - self.human_spread_deg[0]) < MIN_OPEN_SPREAD_DEG:
            raise ValueError(f"open thumb: operator spread at the open hand and the big C differ by "
                             f"less than {MIN_OPEN_SPREAD_DEG:g} deg")
        if np.abs(np.r_[self.flat_rad, self.big_c_rad]).max() > np.pi:
            raise ValueError("open thumb templates must be joint angles in radians")

    def progress(self, spread_deg):
        """0 at the operator's open-hand spread, 1 at their big C spread."""
        start, end = self.human_spread_deg
        return float(np.clip((spread_deg - start) / (end - start), 0., 1.))

    def target(self, progress):
        return self.flat_rad + progress * (self.big_c_rad - self.flat_rad)

    def document(self):
        return dict(human_spread_deg=self.human_spread_deg.tolist(), flat_rad=self.flat_rad.tolist(),
                    big_c_rad=self.big_c_rad.tolist())

    @classmethod
    def from_document(cls, document):
        return cls(document["human_spread_deg"], document["flat_rad"], document["big_c_rad"])


@dataclass
class RangeProfile:
    hand_side: str
    thumb_matrix: np.ndarray          # (3, 3): robot = matrix @ human + offset
    thumb_offset_m: np.ndarray        # (3,)
    pinch_enter_m: np.ndarray         # (4,) operator tip distance counted as touching
    pinch_thumb_offset_m: np.ndarray  # (4, 3) thumb target correction while pinching
    pinch_mpr_rad: np.ndarray         # (4,) reference MPR of the pinching finger
    pinch_spread_rad: np.ndarray      # (4,) operator fan spread of that finger at calibration
    spread_gain: float
    spread_human_rad: np.ndarray      # (4,) operator fan spread with fingers together
    spread_robot_rad: np.ndarray      # (4,) Revo3 finger angles with fingers together
    open_thumb: OpenThumbRange | None = None  # None: capture without glove thumb spread
    pinch_thumb_rad: np.ndarray | None = None  # (4, 5) reference pinch thumb CMP..DIP; None: old profile
    weights: RangeWeights = field(default_factory=RangeWeights)
    meta: dict = field(default_factory=dict)

    def __post_init__(self):
        if self.hand_side not in ("left", "right"):
            raise ValueError("range profile hand_side must be left or right")
        self.thumb_matrix = _array(self.thumb_matrix, (3, 3), "thumb matrix")
        self.thumb_offset_m = _array(self.thumb_offset_m, (3,), "thumb offset")
        self.pinch_enter_m = _array(self.pinch_enter_m, (4,), "pinch enter distance")
        self.pinch_thumb_offset_m = _array(self.pinch_thumb_offset_m, (4, 3), "pinch thumb offset")
        self.pinch_mpr_rad = _array(self.pinch_mpr_rad, (4,), "pinch MPR")
        self.pinch_spread_rad = _array(self.pinch_spread_rad, (4,), "pinch spread")
        self.spread_human_rad = _array(self.spread_human_rad, (4,), "human spread")
        self.spread_robot_rad = _array(self.spread_robot_rad, (4,), "robot spread")
        if isinstance(self.weights, dict):
            self.weights = RangeWeights(**self.weights)
        if isinstance(self.open_thumb, dict):
            self.open_thumb = OpenThumbRange.from_document(self.open_thumb)
        if self.pinch_thumb_rad is not None:
            self.pinch_thumb_rad = _array(self.pinch_thumb_rad, (4, 5), "pinch thumb joints")
            if np.abs(self.pinch_thumb_rad).max() > np.pi:
                raise ValueError("pinch thumb joints must be joint angles in radians")
        singular = np.linalg.svd(self.thumb_matrix, compute_uv=False)
        if singular.min() < .2 or singular.max() > 5. or np.linalg.det(self.thumb_matrix) <= 0:
            raise ValueError(f"thumb map scales {singular.round(2).tolist()} are implausible or mirrored")
        if np.abs(self.thumb_offset_m).max() > .1:
            raise ValueError("thumb map offset above 100 mm")
        if np.any(self.pinch_enter_m < .004) or np.any(self.pinch_enter_m > .045):
            raise ValueError("pinch enter distances must be 4-45 mm")
        if np.linalg.norm(self.pinch_thumb_offset_m, axis=1).max() > .03:
            raise ValueError("pinch thumb offsets above 30 mm")
        if not 1. <= float(self.spread_gain) <= 3.:
            raise ValueError("spread gain must be 1-3")
        self.spread_gain = float(self.spread_gain)

    def thumb_target(self, human_tip, blend):
        """Revo3 thumb tip target in palm coordinates (m)."""
        return self.thumb_matrix @ human_tip + self.thumb_offset_m + blend @ self.pinch_thumb_offset_m

    def document(self):
        return dict(
            schema=SCHEMA, hand_side=self.hand_side,
            thumb_map=dict(matrix=self.thumb_matrix.tolist(), offset_m=self.thumb_offset_m.tolist()),
            pinch={finger: dict(enter_distance_m=float(self.pinch_enter_m[i]),
                                thumb_offset_m=self.pinch_thumb_offset_m[i].tolist(),
                                mpr_rad=float(self.pinch_mpr_rad[i]),
                                human_spread_rad=float(self.pinch_spread_rad[i]),
                                **({} if self.pinch_thumb_rad is None
                                   else dict(thumb_rad=self.pinch_thumb_rad[i].tolist())))
                   for i, finger in enumerate(FOUR)},
            spread=dict(gain=self.spread_gain, human_together_rad=self.spread_human_rad.tolist(),
                        robot_together_rad=self.spread_robot_rad.tolist()),
            open_thumb=self.open_thumb.document() if self.open_thumb is not None else None,
            weights=asdict(self.weights), meta=self.meta)

    @classmethod
    def from_document(cls, document):
        if not isinstance(document, dict) or document.get("schema") != SCHEMA:
            raise ValueError(f"Not a {SCHEMA} document")
        try:
            pinch = [document["pinch"][finger] for finger in FOUR]
            return cls(
                hand_side=document["hand_side"],
                thumb_matrix=document["thumb_map"]["matrix"],
                thumb_offset_m=document["thumb_map"]["offset_m"],
                pinch_enter_m=[p["enter_distance_m"] for p in pinch],
                pinch_thumb_offset_m=[p["thumb_offset_m"] for p in pinch],
                pinch_mpr_rad=[p["mpr_rad"] for p in pinch],
                pinch_spread_rad=[p["human_spread_rad"] for p in pinch],
                pinch_thumb_rad=([p["thumb_rad"] for p in pinch] if all("thumb_rad" in p for p in pinch) else None),
                spread_gain=document["spread"]["gain"],
                spread_human_rad=document["spread"]["human_together_rad"],
                spread_robot_rad=document["spread"]["robot_together_rad"],
                open_thumb=(OpenThumbRange.from_document(document["open_thumb"])
                            if document.get("open_thumb") else None),
                weights=RangeWeights(**document.get("weights", {})),
                meta=document.get("meta", {}))
        except (KeyError, TypeError) as exc:
            raise ValueError(f"Incomplete range profile: {exc}") from exc

    @classmethod
    def load(cls, path):
        path = Path(path)
        text = path.read_text(encoding="utf-8")
        try:
            document = yaml.safe_load(text) if path.suffix.lower() in (".yaml", ".yml") else json.loads(text)
        except yaml.YAMLError as exc:
            raise ValueError(f"Invalid range YAML {path}: {exc}") from exc
        return cls.from_document(document)

    def save(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_name(path.name + ".tmp")
        document = self.document()
        if path.suffix.lower() in (".yaml", ".yml"):
            text = yaml.safe_dump(document, allow_unicode=True, sort_keys=False)
        else:
            text = json.dumps(document, indent=2, ensure_ascii=False) + "\n"
        temporary.write_text(text, encoding="utf-8")
        os.replace(temporary, path)
        return path

    def input_warnings(self, calibration):
        """Differences between this profile's source and the live glove calibration."""
        warnings = []
        if self.open_thumb is None:
            warnings.append("range calibration has no open-thumb map (big C): refit it with "
                            "'run.sh range fit <capture>'")
        if self.pinch_thumb_rad is None:
            warnings.append("range calibration has no pinch thumb posture: refit it with "
                            "'run.sh range fit <capture>'")
        bones = self.meta.get("source", {}).get("bone_lengths_m")
        if bones is not None:
            ratio = np.asarray(calibration.lengths) / np.asarray(bones)
            if np.abs(ratio - 1).max() > .05:
                warnings.append(f"MANUS bone lengths differ from the range calibration by up to "
                                f"{np.abs(ratio - 1).max() * 100:.0f}%: recalibrate this operator")
        return warnings


# ---------------------------------------------------------------- geometry

def palm_points(robot, points):
    return (np.asarray(points) - robot.palm_origin) @ robot.palm_basis


def finger_angles(directions):
    """Abduction angle of each finger's proximal segment in the palm plane, and its weight.

    The angle is measured from palm +y towards +x (index side). The weight
    fades out a finger whose proximal segment points out of the palm plane,
    where the angle is ill-defined.
    """
    proximal = np.asarray(directions)[1:, 0]
    angle = np.arctan2(proximal[:, 0], proximal[:, 1])
    weight = np.clip((np.hypot(proximal[:, 0], proximal[:, 1]) - .3) / .4, 0., 1.)
    return angle, weight


def thumb_clearance(chain):
    """Distance from the thumb tip to the nearest finger segment; ``chain`` (5, 4, 3) root/pip/dip/tip."""
    chain = np.asarray(chain)
    tip = chain[0, 3]
    start, end = chain[1:, :-1].reshape(-1, 3), chain[1:, 1:].reshape(-1, 3)
    segment = end - start
    t = np.clip(np.einsum("ij,ij->i", tip - start, segment)
                / np.maximum(np.einsum("ij,ij->i", segment, segment), 1e-12), 0., 1.)
    return float(np.min(np.linalg.norm(tip - start - t[:, None] * segment, axis=1)))


def fan_spread(directions):
    """Finger angles relative to the weighted fan centre: the part that is spread."""
    angle, weight = finger_angles(directions)
    total = weight.sum()
    centre = (weight @ angle) / total if total > 1e-6 else angle.mean()
    return angle - centre, weight


def reference_q(robot, joints_deg):
    """Joint vector for a reference gesture given as {stem: degrees}, e.g. {"thumb_CMP": 30}."""
    q = np.zeros(len(robot.joint_names))
    for stem, degrees in joints_deg.items():
        name = f"{robot.hand_side}_{stem}_joint"
        if name not in robot.joint_names:
            raise ValueError(f"Unknown reference joint {stem!r}")
        q[robot.joint_names.index(name)] = np.deg2rad(float(degrees))
    return q


def _robot_reference(robot, q):
    points = palm_points(robot, robot.points(q))
    index = {name: i for i, name in enumerate(robot.point_names)}
    proximal = np.array([points[index[f"{f}_pip"]] - points[index[f"{f}_root"]]
                         for f in ("thumb",) + FOUR])
    directions = (proximal / np.linalg.norm(proximal, axis=1, keepdims=True))[:, None]
    return points[index["thumb_tip"]], directions


# ---------------------------------------------------------------- fitting

def _windows(meta, rows, calibration):
    times = np.array([row["t"] for row in rows])
    windows = []
    for window in meta.get("windows", []):
        selected = np.nonzero((times >= window["t_start"]) & (times <= window["t_end"]))[0]
        features, thumb_spread = [], []
        for i in selected:
            try:
                features.append(calibration.features(rows[i]["msg"]))
            except ValueError:
                continue
            value = thumb_spread_deg(rows[i]["msg"])
            if value is not None:
                thumb_spread.append(value)
        if len(features) < MIN_WINDOW_FRAMES:
            continue
        windows.append(dict(
            gesture=window["gesture"], round=window.get("round", 1), frames=len(features),
            thumb_tip=np.median([f["chain"][0, 3] for f in features], axis=0),
            tip_distance=np.median([f["tip_distances"] for f in features], axis=0),
            spread=np.median([fan_spread(f["directions"])[0] for f in features], axis=0),
            thumb_spread=float(np.median(thumb_spread)) if len(thumb_spread) >= MIN_WINDOW_FRAMES else None))
    return windows


def fit_affine(human, robot, weight, outlier_m=OUTLIER_M):
    """Weighted least-squares robot = M @ human + b; refit without windows beyond outlier_m."""
    human, robot, weight = (np.asarray(v, dtype=float) for v in (human, robot, weight))
    keep = np.ones(len(human), dtype=bool)
    design = np.column_stack((human, np.ones(len(human))))
    for _ in range(4):
        if keep.sum() < 8:
            raise ValueError("Fewer than 8 consistent gesture windows for the thumb map")
        root = np.sqrt(weight[keep])[:, None]
        solution = np.linalg.lstsq(design[keep] * root, robot[keep] * root, rcond=None)[0]
        error = np.linalg.norm(design @ solution - robot, axis=1)
        updated = error <= outlier_m
        if np.array_equal(updated, keep):
            break
        keep = updated
    return solution[:3].T, solution[3], error, keep


def fit_open_thumb(windows, poses):
    """Open-thumb range map from capture windows and the reference templates in ``poses``.

    Returns (OpenThumbRange or None, report dict).
    """
    spread = {}
    for window in windows:
        if window.get("thumb_spread") is not None:
            spread.setdefault(window["gesture"], []).append(window["thumb_spread"])
    flat = [g for g in OPEN_FLAT_GESTURES if g in spread and g in poses.gestures]
    if not flat or OPEN_BIG_C_GESTURE not in spread or OPEN_BIG_C_GESTURE not in poses.gestures:
        return None, dict(reason="capture has no glove thumb spread for the open hand and the big C")
    human = np.array([np.mean([np.mean(spread[g]) for g in flat]), np.mean(spread[OPEN_BIG_C_GESTURE])])
    flat_deg = np.mean([poses.gestures[g].thumb_deg() for g in flat], axis=0)
    big_c_deg = poses.gestures[OPEN_BIG_C_GESTURE].thumb_deg()
    report = dict(human_spread_deg=human.round(1).tolist(), flat_deg=flat_deg.round(1).tolist(),
                  big_c_deg=big_c_deg.round(1).tolist(), templates=list(poses.sources))
    try:
        return OpenThumbRange(human, np.deg2rad(flat_deg), np.deg2rad(big_c_deg)), report
    except ValueError as exc:
        return None, dict(report, reason=str(exc))


def check_model(source, robot):
    """Reject known-incompatible templates before fitting or starting a solver."""
    expected = source.get("urdf_sha256")
    if expected and expected != file_sha256(robot.urdf_path):
        raise ValueError("Calibration URDF does not match this hand; recapture with the May3 model")


def fit(capture, robot, *, operator=None, name="range", allow_synthetic=False, pinch_weight=PINCH_FIT_WEIGHT,
        poses=None):
    """Fit a range profile from a complete calibration capture directory.

    ``poses`` supplies the Revo3 open-thumb templates; default the current
    reference set (packaged default plus the user override). The other fits use
    the reference poses stored in the capture.
    """
    meta = capture_io.read_meta(capture)
    if not meta.get("complete"):
        raise ValueError(f"{capture}: capture is incomplete")
    if meta.get("synthetic") and not allow_synthetic:
        raise ValueError(f"{capture}: synthetic capture (tests only)")
    rows = list(capture_io.iter_rows(capture, meta))
    side = robot.hand_side
    if meta.get("hand_side") != side:
        raise ValueError(f"Capture is for the {meta.get('hand_side')} hand, model is {side}")
    check_model(meta, robot)
    calibration = Calibration(meta["bone_lengths_m"], meta["normal_sign"], side)
    gestures = meta["reference_poses"]["gestures"]
    windows = _windows(meta, rows, calibration)
    if not windows:
        raise ValueError("Capture has no usable gesture windows")
    reference = {}
    for gesture in {w["gesture"] for w in windows}:
        q = reference_q(robot, gestures[gesture]["joints"])
        reference[gesture] = (q,) + _robot_reference(robot, q)

    human = np.array([w["thumb_tip"] for w in windows])
    target = np.array([reference[w["gesture"]][1] for w in windows])
    pinch_of = {g: gestures[g].get("pinch_finger") for g in reference}
    weight = np.array([pinch_weight if pinch_of[w["gesture"]] else 1. for w in windows])
    matrix, offset, error, keep = fit_affine(human, target, weight)
    mapped = human @ matrix.T + offset

    enter, thumb_offset, mpr, pinch_spread, pinch_thumb = [], [], [], [], []
    thumb_ids = [robot.joint_names.index(f"{side}_thumb_{j}_joint") for j in THUMB_JOINTS]
    for i, finger in enumerate(FOUR):
        chosen = [j for j, w in enumerate(windows) if pinch_of[w["gesture"]] == finger]
        if not chosen:
            raise ValueError(f"Capture has no {finger} pinch window")
        gesture = windows[chosen[0]]["gesture"]
        # The farthest round still counts as touching; 2 mm more for glove jitter.
        enter.append(np.clip(max(windows[j]["tip_distance"][i] for j in chosen) + .002, .005, .040))
        offset_i = np.mean(target[chosen] - mapped[chosen], axis=0)
        norm = np.linalg.norm(offset_i)
        thumb_offset.append(offset_i * min(1., .025 / norm) if norm > 0 else offset_i)
        mpr.append(reference[gesture][0][robot.joint_names.index(f"{side}_{_URDF_STEM.get(finger, finger)}_MPR_joint")])
        pinch_spread.append(np.mean([windows[j]["spread"][i] for j in chosen]))
        pinch_thumb.append(reference[gesture][0][thumb_ids])

    def role(name, fallback):
        found = [g for g in reference if name in gestures[g].get("roles", ())]
        return found[0] if found else fallback

    together, spread = role("spread_neutral", "fingers_together"), role("spread_gain", "fingers_spread")
    if together not in reference or spread not in reference:
        raise ValueError("Capture needs the fingers-together and fingers-spread gestures")
    human_together = np.mean([w["spread"] for w in windows if w["gesture"] == together], axis=0)
    human_change = np.mean([w["spread"] for w in windows if w["gesture"] == spread], axis=0) - human_together
    robot_together, robot_spread = (fan_spread(reference[g][2])[0] for g in (together, spread))
    robot_change = robot_spread - robot_together
    gain = float(np.clip(human_change @ robot_change / max(human_change @ human_change, 1e-9), 1., 3.))
    robot_angles = finger_angles(reference[together][2])[0]
    if poses is None:
        from . import reference_poses
        poses = reference_poses.load()
    open_thumb, open_report = fit_open_thumb(windows, poses)

    report = dict(
        thumb_windows=[dict(gesture=w["gesture"], round=w["round"], used=bool(k),
                            error_mm=round(float(e) * 1000, 1))
                       for w, e, k in zip(windows, error, keep)],
        thumb_rms_mm=round(float(np.sqrt(np.mean(error[keep] ** 2))) * 1000, 1),
        thumb_scales=np.linalg.svd(matrix, compute_uv=False).round(3).tolist(),
        human_thumb_range_mm=(np.ptp(human[keep], axis=0) * 1000).round(1).tolist(),
        robot_thumb_range_mm=(np.ptp(target[keep], axis=0) * 1000).round(1).tolist(),
        spread_change_deg=dict(human=np.rad2deg(human_change).round(1).tolist(),
                               robot=np.rad2deg(robot_change).round(1).tolist()),
        open_thumb=open_report)
    profile = RangeProfile(
        hand_side=side, thumb_matrix=matrix, thumb_offset_m=offset,
        pinch_enter_m=enter, pinch_thumb_offset_m=thumb_offset, pinch_mpr_rad=mpr,
        pinch_spread_rad=pinch_spread, pinch_thumb_rad=pinch_thumb, spread_gain=gain, spread_human_rad=human_together,
        spread_robot_rad=robot_angles, open_thumb=open_thumb,
        meta=dict(operator=operator or meta.get("operator", ""), name=name,
                  created=datetime.now().astimezone().isoformat(timespec="seconds"),
                  source=dict(capture=str(Path(capture).resolve()), glove_id=meta.get("glove_id"),
                              bone_lengths_m=meta["bone_lengths_m"],
                              reference_set=meta["reference_poses"].get("set_id"),
                              urdf_sha256=file_sha256(robot.urdf_path)),
                  report=report))
    return profile


# ---------------------------------------------------------------- library

def calibration_home():
    return Path(os.environ.get("REVO3_VECTOR_CALIBRATION_HOME") or "~/.brainco/revo3_vector_calibration").expanduser()


def library_dir(hand_side, home=None):
    return Path(home or calibration_home()) / "range" / hand_side


def _safe(text):
    text = re.sub(r"[^A-Za-z0-9_.-]+", "-", str(text)).strip("-.")
    return text or "operator"


def file_sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def new_capture_dir(hand_side, operator, home=None):
    """Unused captures/<side>/<operator>_<timestamp> path (captures are shared with the old tool)."""
    directory = Path(home or calibration_home()) / "captures" / hand_side
    stem = f"{_safe(operator)}_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    candidate, n = directory / stem, 2
    while candidate.exists():
        candidate, n = directory / f"{stem}_{n}", n + 1
    return candidate


DEFAULT_PROFILE_FORMAT = "yaml"


def save_to_library(profile, home=None, latest=True, file_format=DEFAULT_PROFILE_FORMAT):
    if file_format not in ("json", "yaml"):
        raise ValueError("Expected json or yaml")
    directory = library_dir(profile.hand_side, home)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    stem = f"{_safe(profile.meta.get('operator'))}_{_safe(profile.meta.get('name', 'range'))}_{stamp}"
    path, n = directory / f"{stem}.{file_format}", 2
    while path.exists():
        path, n = directory / f"{stem}_{n}.{file_format}", n + 1
    profile.save(path)
    if latest:
        pointer = directory / "latest.json"
        temporary = pointer.with_name("latest.json.tmp")
        temporary.write_text(json.dumps(dict(file=path.name)) + "\n")
        os.replace(temporary, pointer)
    return path


def resolve_path(spec, hand_side, home=None):
    """Profile file named by ``spec`` ('' or a missing latest pointer -> None)."""
    spec = (spec or "").strip()
    if not spec:
        return None
    if spec == "latest":
        pointer = library_dir(hand_side, home) / "latest.json"
        if not pointer.is_file():
            return None
        return pointer.parent / json.loads(pointer.read_text())["file"]
    return Path(spec).expanduser()


def resolve(spec, hand_side, home=None):
    """'' -> no profile; 'latest' -> library pointer (absent: no profile); otherwise a path.

    Returns (profile or None, message). A latest pointer or path that exists but
    cannot be read raises, so a broken calibration is never silently replaced.
    """
    path = resolve_path(spec, hand_side, home)
    if path is None:
        if (spec or "").strip():
            return None, f"no latest range calibration in {library_dir(hand_side, home)}; direction solver"
        return None, "range calibration off (direction solver)"
    profile = RangeProfile.load(path)
    if profile.hand_side != hand_side:
        raise ValueError(f"{path} is a {profile.hand_side} hand range profile, not {hand_side}")
    return profile, f"range calibration {path}"
