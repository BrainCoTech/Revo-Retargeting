"""Revo3 reference poses for operator-calibration gestures, with geometry checks.

A reference pose is a set of named Revo3 joint angles (degrees) that says how
the robot should look when the operator makes one calibration gesture. Keys are
side-free stems such as ``thumb_CMP`` or ``index_MCP``; omitted joints are 0.
One set serves both hands: the same angles give palm coordinates that differ
only in the sign of z, so no per-side copy is kept.

The packaged default lives in ``config/reference_poses_default.yaml``. A user
file (``<calibration home>/reference_poses.yaml``) overrides gestures with the
same id field by field; its ``joints`` mapping is merged into the default
joints, so an override may change a single joint.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import re

import numpy as np
import yaml

from .hardware_profile import _UniqueLoader

SCHEMA = "revo3_vector_reference_poses_v1"
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
CAD = {"thumb": "thumb", "index": "index", "middle": "middle", "ring": "ring", "pinky": "little"}
THUMB_JOINTS = ("CMP", "CMR", "MCP", "PIP", "DIP")
FINGER_JOINTS = ("MPR", "MCP", "PIP", "DIP")
JOINT_STEMS = (tuple(f"thumb_{j}" for j in THUMB_JOINTS)
               + tuple(f"{CAD[f]}_{j}" for f in FINGERS[1:] for j in FINGER_JOINTS))
ROLES = ("thumb_map", "spread_neutral", "spread_gain", "pinch")
CONTACT_SITES = ("tip", "pad")
_ID = re.compile(r"^[a-z][a-z0-9_]{0,39}$")
_TOP_KEYS = {"schema", "set_id", "contact_site", "capture_order", "gestures"}
_GESTURE_KEYS = {"label", "name", "prompt", "roles", "pinch_finger", "weight", "allow_contact", "joints"}
# Same clearance proxy as the solver: three samples per finger, 6 mm between
# distal caps and 12 mm between interior centreline samples.
_CAP_CLEARANCE_M, _INTERIOR_CLEARANCE_M = .006, .012
# Hardware bounds are stored in radians (85 deg = 1.48353 rad vs 1.4835 rad);
# poses written in round degrees may exceed them by this much.
LIMIT_TOLERANCE_RAD = np.deg2rad(.05)


def calibration_home():
    """Root of user calibration data; REVO3_VECTOR_CALIBRATION_HOME overrides it."""
    value = os.environ.get("REVO3_VECTOR_CALIBRATION_HOME")
    return Path(value).expanduser() if value else Path.home() / ".brainco/revo3_vector_calibration"


def default_path():
    local = Path(__file__).resolve().parents[1] / "config/reference_poses_default.yaml"
    if local.is_file():
        return local
    from .paths import package_share
    return package_share("manus_revo3_vector_retarget") / "config/reference_poses_default.yaml"


def user_path():
    return calibration_home() / "reference_poses.yaml"


def joint_stem(name, hand_side):
    """``right_thumb_CMP_joint`` -> ``thumb_CMP``."""
    prefix, suffix = f"{hand_side}_", "_joint"
    if not name.startswith(prefix) or not name.endswith(suffix):
        raise ValueError(f"Unexpected Revo3 joint name: {name}")
    return name[len(prefix):-len(suffix)]


@dataclass(frozen=True)
class Gesture:
    id: str
    label: str
    name: str
    prompt: str
    roles: tuple
    joints_deg: dict
    pinch_finger: str | None = None
    weight: float = 1.
    allow_contact: tuple = ()

    def thumb_deg(self):
        return np.array([self.joints_deg[f"thumb_{j}"] for j in THUMB_JOINTS])

    def key_fingers(self):
        """FINGERS indices whose tips this gesture is about.

        A pinch involves only the thumb and the pinching finger; the operator's
        other fingers are free. Every other gesture is a whole-hand shape.
        """
        if self.pinch_finger:
            return (0, FINGERS.index(self.pinch_finger))
        return tuple(range(len(FINGERS)))

    def fit_fingers(self):
        """FINGERS indices the fit reads: the thumb tip always, the pinching finger
        of a pinch, and every finger of a spread gesture (lateral angles)."""
        if {"spread_neutral", "spread_gain"} & set(self.roles):
            return tuple(range(len(FINGERS)))
        return self.key_fingers() if self.pinch_finger else (0,)

    def finger_deg(self, finger):
        return {j: self.joints_deg[f"{CAD[finger]}_{j}"] for j in FINGER_JOINTS}


@dataclass(frozen=True)
class ReferencePoses:
    set_id: str
    contact_site: str
    gestures: dict
    capture_order: tuple
    sources: tuple

    def document(self):
        """Self-contained copy, embedded in captures and operator profiles."""
        gestures = {}
        for g in self.gestures.values():
            item = dict(label=g.label, name=g.name, prompt=g.prompt, roles=list(g.roles))
            if g.pinch_finger:
                item["pinch_finger"] = g.pinch_finger
            item.update(weight=g.weight, allow_contact=list(g.allow_contact),
                        joints={k: float(v) for k, v in g.joints_deg.items()})
            gestures[g.id] = item
        return dict(schema=SCHEMA, set_id=self.set_id, contact_site=self.contact_site,
                    capture_order=list(self.capture_order), gestures=gestures)

    @property
    def sha256(self):
        text = json.dumps(self.document(), sort_keys=True, ensure_ascii=False, separators=(",", ":"))
        return sha256(text.encode()).hexdigest()

    def captured(self):
        return [self.gestures[i] for i in self.capture_order]

    def with_role(self, role):
        return [g for g in self.captured() if role in g.roles]

    def q(self, gesture_id, robot, limits=None):
        """Model-order joint vector (radians) for one gesture, optionally clipped to limits."""
        gesture = self.gestures[gesture_id]
        q = np.deg2rad([gesture.joints_deg[joint_stem(name, robot.hand_side)] for name in robot.joint_names])
        return q if limits is None else np.clip(q, limits[0], limits[1])


def _number(value, context, low=-math.inf, high=math.inf):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{context} must be a finite number")
    if not low <= value <= high:
        raise ValueError(f"{context} must be within {low}..{high}")
    return float(value)


def _text(value, context, ascii_only=False, limit=400):
    if not isinstance(value, str) or not value.strip() or len(value) > limit:
        raise ValueError(f"{context} must be a nonempty string of at most {limit} characters")
    if ascii_only and (not value.isascii() or not value.isprintable()):
        raise ValueError(f"{context} must be printable ASCII (it is drawn in the MuJoCo overlay)")
    return value


def read_yaml(path):
    document = yaml.load(Path(path).read_text(encoding="utf-8"), Loader=_UniqueLoader)
    if not isinstance(document, dict):
        raise ValueError(f"{path}: expected a mapping")
    return document


def _merge(base, override, source):
    if override.get("schema", SCHEMA) != SCHEMA:
        raise ValueError(f"{source}: schema must be {SCHEMA}")
    if set(override) - _TOP_KEYS:
        raise ValueError(f"{source}: unknown keys {sorted(set(override) - _TOP_KEYS)}")
    merged = deepcopy(base)
    for key in ("set_id", "contact_site", "capture_order"):
        if key in override:
            merged[key] = deepcopy(override[key])
    gestures = override.get("gestures", {})
    if not isinstance(gestures, dict):
        raise ValueError(f"{source}: gestures must be a mapping")
    for gesture_id, fields in gestures.items():
        if not isinstance(fields, dict):
            raise ValueError(f"{source}: gesture {gesture_id} must be a mapping")
        target = merged.setdefault("gestures", {}).setdefault(gesture_id, {})
        for key, value in fields.items():
            if key == "joints" and isinstance(value, dict) and isinstance(target.get("joints"), dict):
                target["joints"] = {**target["joints"], **value}
            else:
                target[key] = deepcopy(value)
    return merged


def parse(document, sources=("document",)):
    """Validate a merged document and return ReferencePoses."""
    if not isinstance(document, dict) or document.get("schema") != SCHEMA:
        raise ValueError(f"Reference poses schema must be {SCHEMA}")
    if set(document) - _TOP_KEYS:
        raise ValueError(f"Unknown reference pose keys: {sorted(set(document) - _TOP_KEYS)}")
    set_id = _text(document.get("set_id"), "set_id", ascii_only=True, limit=64)
    contact_site = document.get("contact_site", "tip")
    if contact_site not in CONTACT_SITES:
        raise ValueError("contact_site must be tip or pad")
    raw = document.get("gestures")
    if not isinstance(raw, dict) or not raw:
        raise ValueError("gestures must be a nonempty mapping")
    gestures = {}
    for gesture_id, fields in raw.items():
        context = f"gesture {gesture_id}"
        if not isinstance(gesture_id, str) or not _ID.match(gesture_id):
            raise ValueError(f"{context}: id must match {_ID.pattern}")
        if not isinstance(fields, dict):
            raise ValueError(f"{context} must be a mapping")
        if set(fields) - _GESTURE_KEYS:
            raise ValueError(f"{context}: unknown keys {sorted(set(fields) - _GESTURE_KEYS)}")
        roles = fields.get("roles", [])
        if not isinstance(roles, list) or len(set(roles)) != len(roles) or set(roles) - set(ROLES):
            raise ValueError(f"{context}: roles must be unique values from {ROLES}")
        pinch = fields.get("pinch_finger")
        if ("pinch" in roles) != (pinch is not None):
            raise ValueError(f"{context}: pinch_finger is required exactly for the pinch role")
        if pinch is not None and pinch not in FINGERS[1:]:
            raise ValueError(f"{context}: pinch_finger must be one of {FINGERS[1:]}")
        allow = fields.get("allow_contact", [])
        if not isinstance(allow, list) or set(allow) - set(FINGERS[1:]):
            raise ValueError(f"{context}: allow_contact lists fingers the thumb may touch")
        joints = fields.get("joints", {})
        if not isinstance(joints, dict) or set(joints) - set(JOINT_STEMS):
            unknown = sorted(set(joints) - set(JOINT_STEMS)) if isinstance(joints, dict) else joints
            raise ValueError(f"{context}: unknown joints {unknown}")
        values = {stem: _number(joints.get(stem, 0.), f"{context}.{stem}", -180., 180.) for stem in JOINT_STEMS}
        gestures[gesture_id] = Gesture(
            id=gesture_id, label=_text(fields.get("label"), f"{context}.label", ascii_only=True, limit=40),
            name=_text(fields.get("name"), f"{context}.name", limit=40),
            prompt=_text(fields.get("prompt"), f"{context}.prompt"), roles=tuple(roles),
            joints_deg=values, pinch_finger=pinch,
            weight=_number(fields.get("weight", 1.), f"{context}.weight", 1e-3, 10.),
            allow_contact=tuple(allow))
    order = document.get("capture_order")
    if (not isinstance(order, list) or not order or len(set(order)) != len(order)
            or any(not isinstance(item, str) or item not in gestures for item in order)):
        raise ValueError("capture_order must list unique existing gesture ids")
    captured = [gestures[i] for i in order]
    for role in ("spread_neutral", "spread_gain"):
        if sum(role in g.roles for g in captured) > 1:
            raise ValueError(f"At most one captured gesture may have role {role}")
    fingers = [g.pinch_finger for g in captured if g.pinch_finger]
    if len(set(fingers)) != len(fingers):
        raise ValueError("At most one captured pinch gesture per finger")
    return ReferencePoses(set_id, contact_site, gestures, tuple(order), tuple(sources))


def load(path=None, user=True):
    """Load the default set (or ``path``), then merge a user override.

    ``user`` is True (the default user file, if it exists), False, or a path
    that must exist.
    """
    base_path = Path(path) if path is not None else default_path()
    document = read_yaml(base_path)
    sources = [str(base_path)]
    override = None
    if user is True:
        override = user_path() if user_path().is_file() else None
    elif user:
        override = Path(user)
    if override is not None:
        document = _merge(document, read_yaml(override), override)
        sources.append(str(override))
    return parse(document, tuple(sources))


def from_document(document):
    """Parse a copy embedded in a capture or profile."""
    return parse(deepcopy(document), ("embedded",))


# --------------------------------------------------------------------------- geometry

def palm_points(robot, q):
    """Robot task sites in palm coordinates (metres), shape (5 fingers, 5 kinds).

    Kinds follow model.POINT_KINDS: root, pip, dip, tip, pad.
    """
    points = robot.points(np.asarray(q, dtype=float))
    return ((points - robot.palm_origin) @ robot.palm_basis).reshape(5, 5, 3)


def spread_deg(directions):
    """Lateral angle atan2(x, y) (deg) of palm-frame directions, and their in-plane share."""
    directions = np.asarray(directions, dtype=float)
    planar = np.linalg.norm(directions[..., :2], axis=-1)
    total = np.maximum(np.linalg.norm(directions, axis=-1), 1e-12)
    return np.rad2deg(np.arctan2(directions[..., 0], directions[..., 1])), planar / total


def clearance_violations(palm, allow=()):
    """Centreline-proxy violations between fingers as (a, b, distance_mm, minimum_mm)."""
    chain = palm[:, :4]
    samples = np.stack(((chain[:, 1] + chain[:, 2]) * .5, (chain[:, 2] + chain[:, 3]) * .5, chain[:, 3]), axis=1)
    samples = samples.reshape(-1, 3)
    allowed = {FINGERS.index(f) for f in allow}
    result = []
    for a in range(15):
        for b in range(a + 1, 15):
            fa, fb = a // 3, b // 3
            if fa == fb or (fa == 0 and fb in allowed):
                continue
            minimum = _CAP_CLEARANCE_M if (a % 3 == 2 and b % 3 == 2) else _INTERIOR_CLEARANCE_M
            distance = float(np.linalg.norm(samples[a] - samples[b]))
            if distance < minimum:
                result.append((f"{FINGERS[fa]}{a % 3}", f"{FINGERS[fb]}{b % 3}",
                               round(distance * 1000, 1), minimum * 1000))
    return result


def contact_geometry(palm, finger, site="tip"):
    """Pinch geometry between the thumb and ``finger`` (mm, robot palm frame)."""
    kind = 3 if site == "tip" else 4
    index = FINGERS.index(finger)
    contact = (palm[0, kind] + palm[index, kind]) / 2
    return dict(contact_mm=(contact * 1000).tolist(),
                height_mm=float(abs(contact[2]) * 1000),
                distal_offset_mm=float((contact[1] - palm[1, 0, 1]) * 1000),
                tip_gap_mm=float(np.linalg.norm(palm[0, 3] - palm[index, 3]) * 1000),
                pad_gap_mm=float(np.linalg.norm(palm[0, 4] - palm[index, 4]) * 1000))


def check(poses, robot, lower, upper, gesture_ids=None):
    """Per-gesture limits, clearance proxy and geometry (mm / deg, robot palm frame)."""
    results = {}
    for gesture_id in gesture_ids or poses.gestures:
        gesture = poses.gestures[gesture_id]
        q = poses.q(gesture_id, robot)
        outside = [(joint_stem(name, robot.hand_side), round(float(np.rad2deg(v)), 2),
                    round(float(np.rad2deg(lo)), 2), round(float(np.rad2deg(hi)), 2))
                   for name, v, lo, hi in zip(robot.joint_names, q, lower, upper)
                   if v < lo - LIMIT_TOLERANCE_RAD or v > hi + LIMIT_TOLERANCE_RAD]
        palm = palm_points(robot, q)
        allow = set(gesture.allow_contact) | ({gesture.pinch_finger} if gesture.pinch_finger else set())
        angles, planar = spread_deg(palm[1:, 1] - palm[1:, 0])
        tips = palm[1:, 3]
        item = dict(id=gesture_id, label=gesture.label, captured=gesture_id in poses.capture_order,
                    roles=list(gesture.roles), outside_limits=outside,
                    clearance_violations=clearance_violations(palm, allow),
                    thumb_tip_mm=(palm[0, 3] * 1000).tolist(),
                    spread_deg=angles.tolist(), spread_planar=planar.tolist(),
                    adjacent_tip_mm=(np.linalg.norm(np.diff(tips, axis=0), axis=1) * 1000).tolist())
        if gesture.pinch_finger:
            item["pinch"] = dict(finger=gesture.pinch_finger, site=poses.contact_site,
                                 **contact_geometry(palm, gesture.pinch_finger, poses.contact_site))
        item["valid"] = not outside and not item["clearance_violations"]
        results[gesture_id] = item
    return results
