"""RevoHuman glove joint angles -> the 25-node skeleton the vector retargeter consumes.

The glove reports 21 encoder angles, not landmark positions. Forward kinematics
through the glove's own DV3 URDF gives the landmarks, so the
rest of the pipeline (palm frame, calibration, solver) is unchanged.

Landmark convention, matching the robot model's task sites (root/pip/dip/tip):
four fingers  Metacarpal=MPR joint, Proximal=MCP, Intermediate=PIP, Distal=DIP, Tip
thumb         Metacarpal=MCP,       Proximal=PIP,                  Distal=DIP, Tip
The glove has no fingertip link; Tip is the distal cap of the DIP link mesh, i.e.
the end of the sensor structure, not the finger pad.
"""
from __future__ import annotations

import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from .input import FINGERS, normalize_hand_side
from .model import _distal_cap_centroid, _read_stl_triangles, _rpy_matrix
from . import paths

_CAD = {"pinky": "little"}
_JOINTS = {f: (("CMP", "CMR", "MCP", "PIP", "DIP") if f == "thumb" else ("MPR", "MCP", "PIP", "DIP"))
           for f in FINGERS}
_TYPES = {"thumb": "FingerThumb", "index": "FingerIndex", "middle": "FingerMiddle",
          "ring": "FingerRing", "pinky": "FingerLittle"}
# Palm normal = lateral x distal. Positive URDF flexion bends toward +normal in
# the glove frame (checked against Revo3 in tests), so no handedness flip.
NORMAL_SIGN = 1.
GLOVE_ID = 0


def joint_name(finger, kind, hand_side="right"):
    return f"{normalize_hand_side(hand_side)}_{_CAD.get(finger, finger)}_{kind}_joint"


def default_description_dir(description_dir=None):
    """Resolve explicit path, environment, source DV3 package, then ament share."""
    override = description_dir or os.environ.get("REVOHUMAN_GLOVE_DESCRIPTION")
    if override:
        candidate = Path(override).expanduser()
    else:
        root = paths.workspace_root()
        candidate = root / "src/brainco_description/revohuman_dv3_description" if root else None
        if candidate is None or not (candidate / "urdf").is_dir():
            try:
                candidate = paths.package_share("revohuman_dv3_description")
            except (ImportError, LookupError) as exc:
                raise RuntimeError("DV3 glove model not found; pass --revohuman-description <directory> "
                                   "or set REVOHUMAN_GLOVE_DESCRIPTION to a directory with urdf/ and meshes/") from exc
    if not (candidate / "urdf").is_dir() or not (candidate / "meshes").is_dir():
        raise RuntimeError(f"DV3 glove model not found at {candidate}; pass --revohuman-description <directory> "
                           "or set REVOHUMAN_GLOVE_DESCRIPTION to a directory with urdf/ and meshes/")
    return candidate


def wrap180(deg):
    return (np.asarray(deg, dtype=float)+180.) % 360.-180.


def encoder_deg_to_q(deg):
    """Firmware-corrected angle (180 deg when flat, SDK 2.5) -> URDF joint angle in rad."""
    return np.deg2rad(wrap180(np.asarray(deg, dtype=float)-180.))


class GloveKinematics:
    """Serial-chain FK of one hand of the bimanual glove URDF (pure numpy)."""

    def __init__(self, description_dir=None, hand_side="right"):
        # The left glove mirrors the right across palm Y; DIP meshes still extend along +Z.
        self.hand_side = side = normalize_hand_side(hand_side)
        description_dir = default_description_dir(description_dir)
        urdfs = sorted((description_dir/"urdf").glob("*.urdf"))
        if len(urdfs) != 1:
            raise ValueError(f"Expected exactly one URDF in {description_dir/'urdf'}, found {len(urdfs)}")
        root = ET.parse(urdfs[0]).getroot()
        self._joints = {}
        for joint in root.findall("joint"):
            name = joint.get("name")
            if not name.startswith(side+"_"):
                continue
            rotation, offset = _origin(joint)
            axis = joint.find("axis")
            axis = np.fromstring(axis.get("xyz"), sep=" ") if axis is not None else np.zeros(3)
            norm = np.linalg.norm(axis)
            self._joints[name] = dict(
                parent=joint.find("parent").get("link"), child=joint.find("child").get("link"),
                rotation=rotation, offset=offset, axis=axis/norm if norm else axis,
                movable=joint.get("type") in ("revolute", "continuous"))
        self.joint_names = tuple(joint_name(f, k, side) for f in FINGERS for k in _JOINTS[f])
        missing = [n for n in self.joint_names if n not in self._joints or not self._joints[n]["movable"]]
        if missing:
            raise ValueError(f"URDF lacks movable joints: {missing}")
        self._chain = {}
        for finger in FINGERS:
            names = [joint_name(finger, k, side) for k in _JOINTS[finger]]
            for parent, child in zip(names, names[1:]):
                if self._joints[child]["parent"] != self._joints[parent]["child"]:
                    raise ValueError(f"Unexpected URDF topology at {child}")
            if self._joints[names[0]]["parent"] != f"{side}_palm_link":
                raise ValueError(f"{names[0]} must hang off the palm link")
            self._chain[finger] = names
        self._tip = {}
        for finger in FINGERS:
            link = self._joints[self._chain[finger][-1]]["child"]
            visual = next(l for l in root.findall("link") if l.get("name") == link).find("visual")
            mesh = visual.find("geometry/mesh")
            triangles = _read_stl_triangles((urdfs[0].parent/mesh.get("filename")).resolve())
            rotation, offset = _origin(visual)
            triangles = triangles @ rotation.T+offset
            self._tip[finger] = _distal_cap_centroid(triangles, axis=2)[0]

    def _frames(self, finger, q):
        """Origins of each joint frame along the chain (palm frame), plus the final rotation/origin."""
        rotation, origin = np.eye(3), np.zeros(3)
        origins = []
        for name in self._chain[finger]:
            joint = self._joints[name]
            origin = origin+rotation@joint["offset"]
            rotation = rotation@joint["rotation"]@_axis_angle(joint["axis"], q[name])
            origins.append(origin.copy())
        return origins, rotation, origin

    def landmarks(self, q):
        """``q``: joint name -> URDF angle (rad). Returns semantic landmark -> palm-frame metres."""
        q = {n: float(q[n]) for n in self.joint_names}
        if not all(math.isfinite(v) for v in q.values()):
            raise ValueError("Non-finite joint angle")
        points = {"wrist": np.zeros(3)}
        for finger in FINGERS:
            origins, rotation, origin = self._frames(finger, q)
            tip = origin+rotation@self._tip[finger]
            if finger == "thumb":
                nodes = zip(("Metacarpal", "Proximal", "Distal"), origins[2:])
            else:
                nodes = zip(("Metacarpal", "Proximal", "Intermediate", "Distal"), origins)
            for part, position in nodes:
                points[f"{finger}_{part}"] = position
            points[f"{finger}_Tip"] = tip
        return points

    def message(self, q, glove_id=GLOVE_ID):
        """MANUS-format skeleton dict accepted by ``input.decode`` and the retargeter."""
        points = self.landmarks(q)
        nodes = [dict(node_id=0, parent_node_id=0, joint_type="Invalid", chain_type="Hand", position=points["wrist"])]
        next_id = 1
        for finger in FINGERS:
            parent = 0
            parts = ("Metacarpal", "Proximal", "Distal", "Tip") if finger == "thumb" else \
                ("Metacarpal", "Proximal", "Intermediate", "Distal", "Tip")
            for part in parts:
                nodes.append(dict(node_id=next_id, parent_node_id=parent, joint_type=part,
                                  chain_type=_TYPES[finger], position=points[f"{finger}_{part}"]))
                parent, next_id = next_id, next_id+1
        return dict(glove_id=int(glove_id), side=self.hand_side.title(), raw_node_count=len(nodes),
                    raw_nodes=[dict(node_id=n["node_id"], parent_node_id=n["parent_node_id"],
                                    joint_type=n["joint_type"], chain_type=n["chain_type"],
                                    pose=dict(position=dict(zip("xyz", map(float, n["position"]))),
                                              orientation=dict(x=0., y=0., z=0., w=1.)))
                               for n in nodes])


def _origin(element):
    origin = element.find("origin")
    if origin is None:
        return np.eye(3), np.zeros(3)
    return (_rpy_matrix(origin.get("rpy", "0 0 0")), np.fromstring(origin.get("xyz", "0 0 0"), sep=" "))


def _axis_angle(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3)+s*k+(1-c)*(k@k)
