"""Whole-hand direction + grasp-vector optimization, authored independently."""
from dataclasses import dataclass, asdict
import time
import numpy as np
from scipy.optimize import least_squares

from .input import FINGERS
from .range_profile import FOUR, THUMB_JOINTS, check_model, fan_spread, finger_angles, thumb_clearance, thumb_spread_deg


@dataclass
class SolverConfig:
    direction_weight: float = 1.0
    reach_weight: float = .4
    pair_weight: float = .45
    pinch_weight: float = 5.0
    pinch_on_m: float = .014
    pinch_off_m: float = .035
    pinch_gap_m: float = .008
    smooth_weight: float = .045
    posture_weight: float = .008
    clearance_weight: float = .7
    max_evaluations: int = 18
    velocity_limit: float = 2.0
    acceleration_limit: float = 8.0

    # Extra thumb-index web opening (deg) while no finger pinches; faded out by the
    # pinch blend, so pinches are unchanged. 0 keeps the original behaviour.
    thumb_web_bias_deg: float = 0.0
    # Frame-to-frame smoothing weight for the thumb base joints (CMP/CMR/MCP) only.
    # With a web bias the thumb target can lie beyond reach and these redundant
    # joints may flip between equally good solutions. 0 = use smooth_weight.
    thumb_base_smooth_weight: float = 0.0

    def __post_init__(self):
        params = asdict(self)
        bias = params.pop("thumb_web_bias_deg")
        thumb_smooth = params.pop("thumb_base_smooth_weight")
        values = np.array(list(params.values()), dtype=float)
        if not np.isfinite(values).all() or np.any(values <= 0):
            raise ValueError("Solver parameters must be finite positive values")
        if not np.isfinite(bias) or not 0 <= bias <= 60:
            raise ValueError("thumb_web_bias_deg must be in [0, 60]")
        if not np.isfinite(thumb_smooth) or not 0 <= thumb_smooth <= 10:
            raise ValueError("thumb_base_smooth_weight must be in [0, 10]")
        if self.pinch_on_m >= self.pinch_off_m or self.pinch_weight < self.pair_weight:
            raise ValueError("Invalid pinch blend interval/weights")
        if not isinstance(self.max_evaluations, int):
            raise ValueError("max_evaluations must be an integer")


def thumb_offset_matrix(angle_deg, axis_palm):
    """Rotation (palm coordinates) applied to the human thumb segment directions.

    The Revo3 thumb at MCP=0 cannot tilt toward the fingers with CMP/CMR alone,
    so matching the human metacarpal direction drives the robot MCP to 40-50 deg.
    A fixed rotation of the human thumb directions trades that MCP flexion
    against thumb-direction fidelity. Rodrigues formula; angle 0 is identity.
    """
    angle = float(angle_deg)
    axis = np.asarray(axis_palm, dtype=float)
    if not np.isfinite(angle) or axis.shape != (3,) or not np.isfinite(axis).all():
        raise ValueError("Thumb offset needs a finite angle and a finite 3-vector axis")
    norm = np.linalg.norm(axis)
    if norm < 1e-9:
        raise ValueError("Thumb offset axis must be nonzero")
    k = axis/norm
    theta = np.deg2rad(angle)
    cross = np.array([[0., -k[2], k[1]], [k[2], 0., -k[0]], [-k[1], k[0], 0.]])
    return np.eye(3) + np.sin(theta)*cross + (1-np.cos(theta))*(cross @ cross)


class Retargeter:
    def __init__(self, robot, calibration, config=None, joint_limits=None, thumb_offset=None, range_profile=None):
        """``thumb_offset`` is ``None`` or ``(angle_deg, axis_palm)``; see thumb_offset_matrix."""
        hand_side = getattr(robot, "hand_side", "right")
        if getattr(calibration, "hand_side", hand_side) != hand_side:
            raise ValueError("Calibration hand side does not match the robot model")
        self.robot, self.calibration = robot, calibration
        self.config = config or SolverConfig()
        self.lower, self.upper = robot.lower.copy(), robot.upper.copy()
        if joint_limits is not None:
            if len(joint_limits) != 2:
                raise ValueError("joint_limits must contain lower and upper model-order arrays")
            lower, upper = (np.asarray(value, dtype=float) for value in joint_limits)
            if (lower.shape != self.lower.shape or upper.shape != self.upper.shape
                    or not np.isfinite(lower).all() or not np.isfinite(upper).all()
                    or np.any(lower < self.lower - 1e-12) or np.any(upper > self.upper + 1e-12)
                    or np.any(upper - lower <= 2e-6)):
                raise ValueError("joint_limits must be finite nonempty intervals inside the model URDF bounds")
            self.lower, self.upper = lower.copy(), upper.copy()
        self.thumb_offset = None if thumb_offset is None else (float(thumb_offset[0]), tuple(map(float, thumb_offset[1])))
        self.thumb_rotation = None if thumb_offset is None or self.thumb_offset[0] == 0. else thumb_offset_matrix(*thumb_offset)
        self.q = np.clip(np.full(len(robot.joint_names), .08), self.lower+1e-6, self.upper-1e-6)
        index = {n: i for i, n in enumerate(robot.point_names)}
        self.chain_ids = np.array([[index[f"{f}_{p}"] for p in ("root", "pip", "dip", "tip")] for f in FINGERS])
        self.lengths = np.asarray(robot.finger_lengths)
        self.scale = float(np.median(self.lengths.sum(axis=1)/calibration.lengths.sum(axis=1)))
        rest = robot.points(np.zeros(len(robot.joint_names)))[self.chain_ids]
        fallback = rest[0, -1]-rest[1:, -1]
        self.pair_fallback = fallback/np.linalg.norm(fallback, axis=1)[:, None]
        self.last = None
        self.count = 0
        smooth = np.full(len(robot.joint_names), self.config.smooth_weight)
        if self.config.thumb_base_smooth_weight > 0:
            for k, name in enumerate(robot.joint_names):
                if any(f"_thumb_{j}_" in name for j in ("CMP", "CMR", "MCP")):
                    smooth[k] = self.config.thumb_base_smooth_weight
        self.smooth_sqrt = np.sqrt(smooth)
        # Non-adjacent finger centreline proxies, kept separate from true mesh collision.
        self.clearance_pairs = np.array([(a, b) for a in range(15) for b in range(a+1, 15) if a//3 != b//3])
        self.range = range_profile
        if range_profile is not None:
            if range_profile.hand_side != hand_side:
                raise ValueError("Range profile hand side does not match the robot model")
            check_model(range_profile.meta.get("source", {}), robot)
            names = robot.joint_names
            stem = {"pinky": "little"}
            self.thumb_joints = np.array([names.index(f"{hand_side}_thumb_{j}_joint") for j in THUMB_JOINTS])
            self.mpr_joints = np.array([names.index(f"{hand_side}_{stem.get(f, f)}_MPR_joint") for f in FOUR])
            self.thumb_tip_id = index["thumb_tip"]
            self.range_blend = np.zeros(4)
            self.thumb_open = 0.
            self.open_progress = 0.

    def targets(self, message):
        features = self.calibration.features(message)
        if self.thumb_rotation is not None:
            # Direction and reach targets only; pinch pair targets keep the measured tips.
            features["directions"] = features["directions"].copy()
            features["directions"][0] = features["directions"][0] @ self.thumb_rotation.T
        features["directions_world"] = features["directions"] @ self.robot.palm_basis.T
        vectors = features["tip_vectors"] @ self.robot.palm_basis.T
        d = features["tip_distances"]
        c = self.config
        u = np.clip((c.pinch_off_m-d)/(c.pinch_off_m-c.pinch_on_m), 0., 1.)
        blend = u*u*(3-2*u)
        target_d = (1-blend)*d*self.scale + blend*c.pinch_gap_m
        direction = vectors / np.maximum(d[:, None], 1e-8)
        # Contact direction is undefined at coincidence. Preserve the last valid
        # direction, falling back to the model's neutral separation on startup.
        missing = d < 1e-6
        direction[missing] = self.pair_fallback[missing]
        self.pair_fallback[~missing] = direction[~missing]
        features["pair_target"] = direction * target_d[:, None]
        features["pair_weights"] = c.pair_weight + (c.pinch_weight-c.pair_weight)*blend
        features["pinch_blend"] = blend
        if self.range is not None:
            self._range_targets(features, message)
        # Apply the web bias after the fan adjustment, using the active pinch gate.
        features["thumb_web_bias_deg"] = self._open_thumb_web(features["directions_world"], features["pinch_blend"])
        features["reach_target"] = np.sum(features["directions_world"]*self.lengths[:, :, None], axis=1)
        return features

    def _open_thumb_web(self, directions, blend):
        """Rotate the whole thumb target chain away from the index, in place.

        Angle = thumb_web_bias_deg * (1 - strongest pinch blend): full when every
        fingertip is >= pinch_off_m from the thumb, zero once any pair reaches
        pinch_on_m, so pinch targets are unchanged. The axis is index x thumb (first
        bones) from the open-hand calibration (Calibration.thumb_web_axis, palm
        frame), kept fixed: a per-frame axis follows the index proximal bone, which
        swings ~50 deg as the index flexes and made the thumb target jump mid-grasp.
        Applied after the optional thumb_offset rotation. Returns degrees applied.
        """
        angle = np.deg2rad(self.config.thumb_web_bias_deg) * (1. - float(np.max(blend)))
        fixed = getattr(self.calibration, "thumb_web_axis", None)
        axis = fixed @ self.robot.palm_basis.T if fixed is not None else np.cross(directions[1, 0], directions[0, 0])
        norm = np.linalg.norm(axis)
        if angle <= 0 or norm < 1e-6:
            return 0.
        k = axis / norm
        v = directions[0]
        directions[0] = (v*np.cos(angle) + np.cross(k, v)*np.sin(angle)
                         + np.outer(v @ k, k)*(1-np.cos(angle)))
        return float(np.rad2deg(angle))

    def _range_targets(self, features, message):
        """Operator range calibration: pinch closing, finger fan and thumb tip targets."""
        profile, w, c = self.range, self.range.weights, self.config
        d = features["tip_distances"]
        u = np.clip((profile.pinch_enter_m+w.pinch_band_m-d)/w.pinch_band_m, 0., 1.)
        # Rate-limit the blend so a fast approach does not snap the finger shut.
        blend = np.clip(u*u*(3-2*u), self.range_blend-w.pinch_rate, self.range_blend+w.pinch_rate)
        self.range_blend = blend
        # Pair direction from the base target; its length is never zero.
        direction = features["pair_target"]/np.linalg.norm(features["pair_target"], axis=1)[:, None]
        features["pair_target"] = direction*((1-blend)*d*self.scale + blend*w.pinch_gap_m)[:, None]
        features["pair_weights"] = c.pair_weight + (w.pinch-c.pair_weight)*blend
        features["pinch_blend"] = blend
        # Finger fan: the operator's spread about their own fan centre, scaled
        # onto the Revo3 fan. A pinching finger is left to the pinch terms.
        directions = features["directions"]
        spread, _ = fan_spread(directions)
        angle, planar = finger_angles(directions)
        limit = np.deg2rad(w.spread_limit_deg)
        target = profile.spread_robot_rad + profile.spread_gain*(spread-profile.spread_human_rad)
        delta = np.clip(target-angle, -limit, limit)*planar*(1-blend)
        cos, sin = np.cos(delta)[:, None], np.sin(delta)[:, None]
        rotated = directions.copy()
        x, y = directions[1:, :, 0], directions[1:, :, 1]
        rotated[1:, :, 0], rotated[1:, :, 1] = x*cos + y*sin, y*cos - x*sin
        features["directions"] = rotated
        features["directions_world"] = rotated @ self.robot.palm_basis.T
        # While pinching, the finger keeps the reference abduction and follows
        # the operator's own sideways movement from the calibrated pinch.
        follow = np.clip(spread-profile.pinch_spread_rad, -limit, limit)
        features["pinch_mpr_target"] = profile.pinch_mpr_rad - follow  # May3 +MPR points away from the thumb
        palm_tip = profile.thumb_target(features["chain"][0, 3], blend)
        features["thumb_tip_target"] = self.robot.palm_origin + self.robot.palm_basis @ palm_tip
        # Open thumb, far from every finger: the tip map is fitted on closed and
        # pinch gestures only, so the thumb joints follow the open-thumb range
        # map instead (full open hand -> big C by the operator's thumb spread).
        # Rate-limited like the pinch blend: the two thumb postures differ a lot.
        u = np.clip((thumb_clearance(features["chain"])-w.thumb_open_from_m)
                    / (w.thumb_open_to_m-w.thumb_open_from_m), 0., 1.)
        self.thumb_open = float(np.clip(u*u*(3-2*u), self.thumb_open-w.thumb_open_rate,
                                        self.thumb_open+w.thumb_open_rate))
        features["thumb_open"] = self.thumb_open
        if profile.open_thumb is not None:
            spread = thumb_spread_deg(message)
            if spread is not None:  # a frame without ergonomics keeps the last value
                self.open_progress = profile.open_thumb.progress(spread)
            features["thumb_open_progress"] = self.open_progress
            features["thumb_open_target"] = np.clip(profile.open_thumb.target(self.open_progress),
                                                    self.lower[self.thumb_joints], self.upper[self.thumb_joints])
        if profile.pinch_thumb_rad is not None:
            # Pinching: the tip target fixes only the tip; the reference pinch
            # fixes how the thumb gets there (CMR stays up, MCP off its limit).
            total = blend.sum()
            features["pinch_thumb_target"] = (blend @ profile.pinch_thumb_rad/total if total > 1e-9
                                              else profile.pinch_thumb_rad[0])
            features["pinch_thumb_weight"] = float(blend.max())

    def evaluate(self, q, target, previous):
        points, jac = self.robot.points(q, jacobian=True)
        chain, cj = points[self.chain_ids], jac[self.chain_ids]
        segments, sj = np.diff(chain, axis=1), np.diff(cj, axis=1)
        # Each segment length is a model constant. These residuals compare shape,
        # keeping the human and robot lengths independent.
        dirs, dj = segments/self.lengths[:, :, None], sj/self.lengths[:, :, None, None]
        c = self.config
        direction_w = np.sqrt(c.direction_weight*np.array([1., .8, .55]))[None, :, None]
        if self.range is not None:
            w, blend = self.range.weights, target["pinch_blend"]
            # The thumb is placed by its tip target (or, open, by its joint
            # targets); the pinching finger by the pair.
            release = 1.-w.pinch_release*blend
            thumb_open = target["thumb_open"]
            direction_w = direction_w*np.sqrt(np.r_[w.thumb_direction, release])[:, None, None]
        residuals = [((dirs-target["directions_world"])*direction_w).ravel()]
        jacobians = [(dj*direction_w[..., None]).reshape(-1, len(q))]
        total_length = self.lengths.sum(axis=1)
        reach = chain[:, -1]-chain[:, 0]
        rj = cj[:, -1]-cj[:, 0]
        reach_w = np.sqrt(c.reach_weight)/total_length[:, None]
        if self.range is not None:
            reach_w = reach_w*np.sqrt(np.r_[0., release])[:, None]
        residuals.append(((reach-target["reach_target"])*reach_w).ravel())
        jacobians.append((rj*reach_w[..., None]).reshape(-1, len(q)))
        pair = chain[0, -1]-chain[1:, -1]
        pj = cj[0, -1]-cj[1:, -1]
        pair_w = np.sqrt(target["pair_weights"][:, None])/.08
        residuals.append(((pair-target["pair_target"])*pair_w).ravel())
        jacobians.append((pj*pair_w[..., None]).reshape(-1, len(q)))
        # Soft centreline clearance discourages gross crossings; this is a proxy,
        # not a hardware collision certificate.
        samples = np.stack(((chain[:, 1]+chain[:, 2])*.5, (chain[:, 2]+chain[:, 3])*.5, chain[:, 3]), axis=1).reshape(-1, 3)
        sample_j = np.stack(((cj[:, 1]+cj[:, 2])*.5, (cj[:, 2]+cj[:, 3])*.5, cj[:, 3]), axis=1).reshape(-1, 3, len(q))
        a, b = self.clearance_pairs.T
        delta, delta_j = samples[a]-samples[b], sample_j[a]-sample_j[b]
        distance = np.linalg.norm(delta, axis=1)
        # 6 mm around distal cap sites; 12 mm for interior centreline samples.
        minimum = np.where((a % 3 == 2) & (b % 3 == 2), .006, .012)
        if self.range is not None:
            # Thumb tip against each finger tip may close to contact while pinching.
            tips = (a == 2) & (b % 3 == 2)
            closing = blend[b[tips]//3-1]
            minimum[tips] = (1-closing)*minimum[tips] + closing*w.pinch_clearance_m
        active = distance < minimum
        cw = np.sqrt(c.clearance_weight)/.02
        residuals.append(np.maximum(0., minimum-distance)*cw)
        djc = -np.einsum('ij,ijk->ik', delta/np.maximum(distance[:, None], 1e-8), delta_j)*cw
        jacobians.append(djc*active[:, None])
        residuals.extend([self.smooth_sqrt*(q-previous), np.sqrt(c.posture_weight)*q])
        jacobians.extend([np.diag(self.smooth_sqrt), np.eye(len(q))*np.sqrt(c.posture_weight)])
        if self.range is not None:
            tip_w = np.sqrt(w.thumb_tip*(1.-thumb_open))/.08
            residuals.append((points[self.thumb_tip_id]-target["thumb_tip_target"])*tip_w)
            jacobians.append(jac[self.thumb_tip_id]*tip_w)
            identity = np.eye(len(q))
            smooth = np.sqrt(w.thumb_smooth)
            residuals.append(smooth*(q[self.thumb_joints]-previous[self.thumb_joints]))
            jacobians.append(smooth*identity[self.thumb_joints])
            spread_w = np.sqrt(w.pinch_spread*blend)
            residuals.append(spread_w*(q[self.mpr_joints]-target["pinch_mpr_target"]))
            jacobians.append(spread_w[:, None]*identity[self.mpr_joints])
            if "thumb_open_target" in target:
                pose_w = np.sqrt(w.thumb_open_pose*thumb_open)
                residuals.append(pose_w*(q[self.thumb_joints]-target["thumb_open_target"]))
                jacobians.append(pose_w*identity[self.thumb_joints])
            if "pinch_thumb_target" in target:
                pose_w = np.sqrt(w.pinch_thumb_pose*target["pinch_thumb_weight"])
                residuals.append(pose_w*(q[self.thumb_joints]-target["pinch_thumb_target"]))
                jacobians.append(pose_w*identity[self.thumb_joints])
        return np.concatenate(residuals), np.concatenate(jacobians)

    def solve(self, message):
        target = self.targets(message)
        previous = self.q.copy()
        started = time.perf_counter()
        cache_q, cache_result = None, None
        def evaluate(q):
            nonlocal cache_q, cache_result
            if cache_q is None or not np.array_equal(q, cache_q):
                cache_result = self.evaluate(q, target, previous)
                cache_q = q.copy()
            return cache_result
        initial = evaluate(previous)[0]
        result = least_squares(lambda q: evaluate(q)[0], previous, jac=lambda q: evaluate(q)[1],
                               bounds=(self.lower+1e-7, self.upper-1e-7),
                               max_nfev=80 if self.count == 0 else self.config.max_evaluations,
                               ftol=2e-4, xtol=2e-4, gtol=2e-4, x_scale='jac')
        accepted = (np.isfinite(result.x).all() and np.dot(result.fun, result.fun) <= np.dot(initial, initial)+1e-8)
        if accepted:
            self.q = result.x.copy()
        self.count += 1
        self.last = target
        return self.q.copy(), dict(accepted=bool(accepted), converged=bool(result.success), nfev=int(result.nfev),
                                  solve_ms=(time.perf_counter()-started)*1000,
                                  objective=float(np.dot(result.fun, result.fun)))

    def metrics(self, q, target):
        points = self.robot.points(q)
        chain = points[self.chain_ids]
        directions = np.diff(chain, axis=1)/self.lengths[:, :, None]
        cos = np.clip(np.sum(directions*target["directions_world"], axis=2), -1, 1)
        pair = chain[0, -1]-chain[1:, -1]
        reach = chain[:, -1]-chain[:, 0]
        extra = {}
        if self.range is not None:
            extra["thumb_tip_error_mm"] = float(np.linalg.norm(points[self.thumb_tip_id]-target["thumb_tip_target"])*1000)
        return dict(**extra, direction_deg=np.rad2deg(np.arccos(cos)),
                    pair_error_mm=np.linalg.norm(pair-target["pair_target"], axis=1)*1000,
                    robot_tip_distance_mm=np.linalg.norm(pair, axis=1)*1000,
                    human_tip_distance_mm=target["tip_distances"]*1000,
                    pinch_blend=target["pinch_blend"],
                    reach_error_mm=np.linalg.norm(reach-target["reach_target"], axis=1)*1000)
