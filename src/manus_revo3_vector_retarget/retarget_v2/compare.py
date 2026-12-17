"""Same-input A/B: original Vector solver (A) vs operator range calibration (B).

Kinematics only; nothing is sent to the hand. Offline mode replays a capture
into a standalone HTML page, live mode serves a read-only page on loopback.
"""
from datetime import datetime
from pathlib import Path
import tempfile
import time

import mujoco
import numpy as np

from . import capture, range_profile as rp
from .calibration_session import CalibrationSession
from .hardware_profile import HardwareProfile
from .input import Calibration
from .model import RobotModel
from .solver import Retargeter

# Distal mesh distances beyond this are reported as this value.
GAP_MAX_M = .05


def add_parser(commands):
    p = commands.add_parser('compare', help='Same-frame original Vector vs range calibration, '
                                            'offline HTML or live read-only viewer')
    p.add_argument('--hand-side', choices=('left', 'right'), default='right')
    p.add_argument('--profile', type=Path, help='Hardware joint limits YAML, as in hardware')
    p.add_argument('--range-profile', default='latest', help='B: latest or a range profile YAML or JSON path')
    source = p.add_mutually_exclusive_group()
    source.add_argument('--capture', type=Path, help='Capture directory; default: the B profile source capture')
    source.add_argument('--live', action='store_true', help='Read MANUS only and serve on loopback')
    p.add_argument('--output', type=Path, help='Replay HTML; default: results/compare_range_<side>_<time>.html')
    p.add_argument('--record', type=Path, help='Live only: new directory for an optional free-motion recording')
    p.add_argument('--domain', type=int, help='Live ROS domain, otherwise inherit ROS_DOMAIN_ID')
    p.add_argument('--glove-id', type=int)
    p.add_argument('--normal-sign', type=float, choices=(-1., 1.), default=-1.)
    p.add_argument('--calibration-frames', type=int, default=120)
    p.add_argument('--port', type=int, default=8765, help='Live viewer port on 127.0.0.1')


def distal_closest(chain):
    """Closest points between the thumb distal segment and each finger's.

    ``chain`` (5, 4, 3): root/pip/dip/tip per finger. Returns (distance (4,),
    s (4,), t (4,)) with s along the thumb distal segment and t along the
    finger's, 0 at the DIP and 1 at the tip.
    """
    p0, d1 = chain[0, 2], chain[0, 3] - chain[0, 2]
    q0, d2 = chain[1:, 2], chain[1:, 3] - chain[1:, 2]
    r = p0 - q0
    a, e = d1 @ d1, np.sum(d2 * d2, axis=1)
    b, c, f = d2 @ d1, r @ d1, np.sum(d2 * r, axis=1)
    denominator = a * e - b * b
    parallel = denominator <= 1e-12 * a * e
    s = np.where(parallel, 0., np.clip((b * f - c * e) / np.where(parallel, 1., denominator), 0., 1.))
    t = (b * s + f) / e
    s = np.where(t < 0, np.clip(-c / a, 0., 1.), np.where(t > 1, np.clip((b - c) / a, 0., 1.), s))
    t = np.clip(t, 0., 1.)
    distance = np.linalg.norm(p0 + s[:, None] * d1 - q0 - t[:, None] * d2, axis=1)
    return distance, s, t


def _shape(chain):
    # Distal axis angle and nearest point along each non-thumb DIP -> tip.
    ends = chain[:, 3] - chain[:, 2]
    ends = ends / np.linalg.norm(ends, axis=1, keepdims=True)
    angle = np.degrees(np.arccos(np.clip(ends[1:] @ ends[0], -1., 1.)))
    _, s, t = distal_closest(chain)
    proximal = chain[0, 1] - chain[0, 0]
    bend = np.degrees(np.arccos(np.clip(ends[0] @ proximal / np.linalg.norm(proximal), -1., 1.)))
    return dict(angle=angle.round(1).tolist(), s=s.round(3).tolist(), t=t.round(3).tolist(),
                bend=round(float(bend), 1))


class DistalGap:
    """Signed thumb-to-finger distance between the distal-link meshes (convex hulls)."""

    def __init__(self, robot):
        self.robot = robot
        model, cad = robot.model, {"pinky": "little"}
        self.geoms = {}
        for finger in ("thumb",) + rp.FOUR:
            joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT,
                                      f"{robot.hand_side}_{cad.get(finger, finger)}_DIP_joint")
            if joint < 0:
                raise ValueError(f"No DIP joint for {finger}")
            self.geoms[finger] = np.flatnonzero(model.geom_bodyid == model.jnt_bodyid[joint])
            if not len(self.geoms[finger]):
                raise ValueError(f"No distal geometry for {finger}")

    def __call__(self, q):
        robot, fromto = self.robot, np.zeros(6)
        robot.set_q(q)
        gaps = []
        for finger in rp.FOUR:
            best = GAP_MAX_M
            for a in self.geoms["thumb"]:
                for b in self.geoms[finger]:
                    best = min(best, mujoco.mj_geomDistance(robot.model, robot.data, int(a), int(b),
                                                            GAP_MAX_M, fromto))
            gaps.append(round(best * 1000, 3))
        return gaps


class Comparison:
    """Two independent solvers on the same frames; shared joint limits, separate warm starts."""

    def __init__(self, robot, calibration, profile, limits=None, thumb_offset=None):
        if profile is None:
            raise ValueError('B requires a range profile; refusing to compare the original solver with itself')
        if profile.hand_side != robot.hand_side:
            raise ValueError(f'{profile.hand_side} range profile on a {robot.hand_side} hand')
        for warning in profile.input_warnings(calibration):
            print(f'Warning: {warning}', flush=True)
        self.baseline = Retargeter(robot, calibration, joint_limits=limits, thumb_offset=thumb_offset)
        self.personal = Retargeter(robot, calibration, joint_limits=limits, range_profile=profile)
        self.gap = DistalGap(robot)
        self.thumb_tip = robot.point_names.index("thumb_tip")

    def _solve(self, solver, message):
        q, status = solver.solve(message)
        robot = solver.robot
        points = robot.points(q)
        blend = solver.last['pinch_blend'].round(4).tolist()
        # Thumb tip along the fingers (palm frame y, origin at the MCP centre), mm.
        reach = float(rp.palm_points(robot, points[self.thumb_tip])[1] * 1000)
        return dict(q=q.round(7).tolist(), accepted=status['accepted'], beta=blend, engage=blend,
                    gap=self.gap(q), reach=round(reach, 2), **_shape(points[solver.chain_ids]))

    def frame(self, message, t, phase):
        a = self._solve(self.baseline, message)
        b = self._solve(self.personal, message)
        features = self.personal.last
        return dict(time=t, phase=phase, a=a, b=b,
                    distance=(features['tip_distances'] * 1000).round(3).tolist(),
                    **_shape(features['chain']))


def replay(robot, profile, directory=None, limits=None, thumb_offset=None):
    if directory is None:
        directory = profile.meta.get('source', {}).get('capture')
        if not directory:
            raise ValueError('No source capture in this range profile; pass --capture DIR')
    path = Path(directory).expanduser()
    meta = capture.read_meta(path)
    if not meta.get('complete') or meta.get('hand_side') != robot.hand_side:
        raise ValueError(f'Expected a complete {robot.hand_side} capture: {path}')
    cal = Calibration(meta['bone_lengths_m'], meta['normal_sign'], meta['hand_side'])
    pair = Comparison(robot, cal, profile, limits, thumb_offset)
    print(f'Replaying {path} ({meta["frames"]} frames)', flush=True)
    frames = []
    for row in capture.iter_rows(path, meta):
        t = float(row['t'])
        if not np.isfinite(t) or (frames and t <= frames[-1]['time']) or not row['valid']:
            raise ValueError(f'Invalid timestamp or MANUS frame at {len(frames)}')
        frames.append(pair.frame(row['msg'], t, row['phase']))
        if len(frames) % 1000 == 0:
            print(f'{len(frames)} / {meta["frames"]}', flush=True)
    if not frames or len(frames) != meta['frames']:
        raise ValueError('Empty capture or incorrect frame count')
    windows = [{k: w[k] for k in ('gesture', 'round', 't_start', 't_end')} for w in meta['windows']]
    return dict(frames=frames, windows=windows, synthetic=bool(meta.get('synthetic')),
                capture=str(path), capture_sha256=meta.get('raw_sha256'))


def live_frames(source, robot, profile, session, publish, record=None, limits=None, thumb_offset=None):
    """Both solvers see exactly the samples that are recorded; one subscription."""
    sequence, last, pair, writer = -1, None, None, None
    try:
        while True:
            sample = source.wait_for_sample(after_sequence=sequence, timeout=.1)
            status = source.status()
            if status.get('thread_error'):
                raise RuntimeError(status['thread_error'])
            if sample is None:
                continue
            sequence, now = sample.sequence, sample.received_monotonic
            if time.monotonic() - now > .25:
                continue
            if last is not None and now - last > .25:
                session.clear_pending()
            last = now
            try:
                cal = session.advance(sample.message)
            except ValueError as exc:
                publish(dict(error=str(exc)))
                continue
            if cal is None:
                publish(dict(progress=session.progress))
                continue
            if pair is None:
                pair = Comparison(robot, cal, profile, limits, thumb_offset)
                start = now
                if record is not None:
                    writer = capture.CaptureWriter(record, dict(hand_side=cal.hand_side,
                        glove_id=session.glove_id, normal_sign=cal.normal_sign,
                        bone_lengths_m=cal.lengths.tolist(), bone_source='measured'))
            frame = pair.frame(sample.message, now - start, capture.PHASE_FREE)
            if writer is not None:
                writer.write(frame['time'], sample.message, frame['phase'])
            publish(dict(frame=frame))
    except KeyboardInterrupt:
        if writer is not None and writer.frames:
            print(f'Saved: {writer.finish(True, [])}', flush=True)
    finally:
        if writer is not None:
            writer.close()


def compare(args):
    from .compare_web import page, serve, template
    if args.live:
        if args.output or not 0 <= args.port <= 65535 or args.calibration_frames < 30:
            raise ValueError('Live: no --output, port 0..65535, calibration-frames >= 30')
        if args.domain is not None and not 0 <= args.domain <= 232:
            raise ValueError('ROS domain must be 0..232')
        if args.record and args.record.exists():
            raise ValueError('--record requires a new directory')
    elif args.record or args.domain is not None or args.glove_id is not None:
        raise ValueError('--record, --domain and --glove-id require --live')
    with RobotModel(hand_side=args.hand_side) as robot:
        hardware = HardwareProfile(robot, path=args.profile)
        limits = hardware.model_lower, hardware.model_upper
        thumb_offset = (hardware.thumb_offset_deg, hardware.thumb_offset_axis)
        profile, message = rp.resolve(args.range_profile, args.hand_side)
        if profile is None:
            raise ValueError(f'{message}. B requires --range-profile latest or a profile YAML or JSON path')
        path = rp.resolve_path(args.range_profile, args.hand_side)
        print(f'A: original Vector | B: {message} | IK only, no hand commands', flush=True)
        html = template()
        if not args.live:
            stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            target = args.output or Path('results') / f'compare_range_{args.hand_side}_{stamp}.html'
            if target.suffix.lower() != '.html' or target.exists():
                raise ValueError(f'Choose a new .html path for --output: {target}')
            data = replay(robot, profile, args.capture, limits, thumb_offset)
            document = page(html, robot, profile, path, data)
            target.parent.mkdir(parents=True, exist_ok=True)
            with target.open('x', encoding='utf-8') as stream:
                stream.write(document)
            print(f'Saved: {target.resolve()}', flush=True)
            return
        from .ros_input import ManusSubscriber
        # Do not read or replace the hardware pipeline's bone cache.
        with tempfile.TemporaryDirectory() as cache, serve(page(html, robot, profile, path), args.port) as publish:
            session = CalibrationSession(args.calibration_frames, args.hand_side, args.normal_sign,
                                         cache_dir=cache)
            with ManusSubscriber(None, args.glove_id, args.domain, hand_side=args.hand_side) as source:
                live_frames(source, robot, profile, session, publish, args.record, limits, thumb_offset)
