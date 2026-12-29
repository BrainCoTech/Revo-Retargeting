"""RevoHuman glove input with the same latest-sample interface as ``ManusSubscriber``.

Two frame sources feed one thread: the live SDK (``SdkFrames``) and a recording
made by the SDK broadcast (``ReplayFrames``, paced in real time, for offline
checks without hardware). Each frame becomes a skeleton message through glove
forward kinematics; rejected frames never refresh freshness. Receipt time is host
``time.monotonic`` at the moment the frame is taken from the source.
"""
from __future__ import annotations

import gzip
import json
from pathlib import Path
import threading
import time

import numpy as np

from .revohuman_hand import GloveKinematics, encoder_deg_to_q
from .ros_input import LatestMessageBuffer

N_JOINTS = 21
ZERO_MAX_GAP_S = .25  # a longer stream gap restarts an unfinished open-hand zero


class SdkFrames:
    """One glove hand through the installed ``revohuman`` SDK (``GloveManager.connect``)."""

    def __init__(self, hand="right", port=None, set_name=None):
        try:
            from revohuman import GloveManager
            from revohuman.joint_map import joint_names
        except ImportError as exc:
            raise RuntimeError("RevoHuman SDK not importable; activate its environment "
                               f"with the revohuman package installed. Import error: {exc}") from exc
        self.hand, self._port, self._set_name = hand, port, set_name
        names = tuple(joint_names())
        self.names = tuple(n if n.startswith(hand+"_") else f"{hand}_{n}" for n in names)
        self._manager, self._glove, self._sub = GloveManager(), None, None

    def open(self):
        import queue
        self._empty = queue.Empty
        # The SDK takes exactly one locator (handedness= / port= / unit_id=). An
        # explicit port wins; the hand side is already fixed by --hand-side and the
        # joint-name prefix, so the glove need not be registered in a set.
        if self._port:
            kwargs = dict(port=self._port)
        else:
            kwargs = dict(handedness=self.hand, set_name=self._set_name)
        self._glove = self._manager.connect(**kwargs)
        self._sub = self._glove.subscribe()
        return self

    def read(self, timeout):
        """-> (joints_deg in ``names`` order, valid bit mask) or None on timeout."""
        try:
            frame = self._sub.recv(timeout=timeout)
        except self._empty:
            return None
        return list(frame.joints_deg), int(frame.joints_valid_mask)

    def diagnostic(self):
        """Why no frames: port, SDK timestamp gate and its cause, device rate."""
        g = self._glove
        if g is None:
            return dict(connected=False)
        return dict(connected=True, port=g.port, capture_ok=g.capture_ok,
                    capture_cause=g.capture_cause, effective_rate_hz=g.effective_rate_hz)

    def close(self):
        if self._glove is not None:
            self._glove.close()


class ReplayFrames:
    """Glove messages from an SDK-broadcast ``raw.jsonl``, replayed at recorded speed."""

    def __init__(self, path, hand="right", loop=False):
        self.hand, self.loop, self._rows, self.names = hand, loop, [], None
        path = Path(path)
        text = gzip.open(path, "rt").read() if path.suffix == ".gz" else path.read_text()
        for line in text.splitlines():
            row = json.loads(line)
            msg = row["msg"]
            if msg.get("type") == "hello" and self.names is None:
                table = sorted(msg["joints"][hand], key=lambda j: j["index"])
                self.names = tuple(j["name"] for j in table)
            elif msg.get("type") == "glove" and msg.get("hand") == hand and msg.get("deg"):
                self._rows.append((row["mono_ns"]*1e-9, msg["deg"], int(msg["valid"])))
        if self.names is None or not self._rows:
            raise ValueError("Recording needs a hello joint table and glove frames")

    def open(self):
        self._start, self._index, self._offset = time.monotonic(), 0, 0.
        return self

    def read(self, timeout):
        if self._index >= len(self._rows):
            if not self.loop:
                time.sleep(timeout)
                return None
            self._index, self._offset = 0, time.monotonic()-self._start
        t, deg, valid = self._rows[self._index]
        due = self._start+self._offset+(t-self._rows[0][0])
        wait = due-time.monotonic()
        if wait > timeout:
            time.sleep(timeout)
            return None
        time.sleep(max(0., wait))
        self._index += 1
        return list(deg), valid

    def close(self):
        pass


class OpenHandZero:
    """Per-session zero for selected encoders, taken while the hand is held open and still.

    Once ``frames`` consecutive samples of the selected joints stay within
    ``tolerance_deg`` peak-to-peak and within ``max_offset_deg`` of straight, their median becomes the zero (open hand ->
    URDF straight finger). After ``request()`` the previous zero is kept until a
    new one is taken. Not for the thumb: its open-hand reading is not an offset.
    """

    def __init__(self, indices, frames=100, tolerance_deg=4., max_offset_deg=40.):
        self.indices = np.array(sorted(indices), dtype=int)
        self.frames, self.tolerance, self.max_offset = frames, tolerance_deg, max_offset_deg
        self.offset = np.zeros(N_JOINTS)
        self.ready = not len(self.indices)
        self._window = []  # (selected samples, indices substituted in that frame)
        self._requested = False
        # Encoders without a real reading in the window that became the zero. Their own
        # zero is unknown, so callers must keep substituting them until a new zero.
        self.unzeroed = frozenset()
        # Encoders that kept the last full window from becoming the zero:
        # {index: ("moving", peak-to-peak deg) | ("bent", median offset deg)};
        # empty while the window is filling or once ready.
        self.blocked = {}

    def preset(self, offsets_deg):
        """Fix the zero to saved offsets (index -> deg) for every selected encoder; R no longer re-takes it."""
        offsets = {int(i): float(v) for i, v in offsets_deg.items()}
        if set(offsets) != set(self.indices.tolist()):
            raise ValueError("Start point must give a zero for exactly the zeroed finger encoders")
        if not all(np.isfinite(v) and abs(v) <= self.max_offset for v in offsets.values()):
            raise ValueError(f"Start point zeros must be finite and within {self.max_offset:g} deg of straight")
        self.offset[:] = 0.
        for i, v in offsets.items():
            self.offset[i] = v
        self.ready, self.locked, self._window, self.blocked = True, True, [], {}

    def request(self):
        if getattr(self, "locked", False):
            return  # a loaded start point stays fixed across R
        self._requested = True  # consumed on the input thread

    def interrupt(self):
        """A rejected frame or stream gap: the zero needs consecutive samples, so start over."""
        self._window = []

    def begin_frame(self):
        """Apply a pending request; call before reading ``unzeroed`` for a new frame."""
        if self._requested:
            self._requested, self.ready, self._window = False, not len(self.indices), []
            self.blocked, self.unzeroed = {}, frozenset()

    def __call__(self, deg, substituted=()):
        deg = np.asarray(deg, dtype=float)
        self.begin_frame()
        if not self.ready:
            self._window.append((deg[self.indices], frozenset(substituted)))
            if len(self._window) > self.frames:
                self._window.pop(0)
            window = np.array([sample for sample, _ in self._window])
            if len(window) == self.frames:
                # A still but bent hand must not become "straight".
                spread, offset = np.ptp(window, axis=0), np.median(window, axis=0)-180.
                moving, bent = spread > self.tolerance, np.abs(offset) > self.max_offset
                self.blocked = {int(self.indices[k]): ("moving", float(spread[k])) if moving[k]
                                else ("bent", float(offset[k])) for k in np.flatnonzero(moving | bent)}
                if not self.blocked:
                    self.offset[:] = 0.
                    self.offset[self.indices] = np.median(window, axis=0)-180.
                    self.unzeroed = (frozenset().union(*(bad for _, bad in self._window))
                                     & frozenset(self.indices.tolist()))
                    self.ready = True
        return deg-self.offset


def zero_hint(receiver):
    """Operator line naming the encoders that keep the open-hand zero from being taken."""
    blocked = receiver.get("zero_blocked_by")
    if receiver.get("zero_ready", True) or not blocked:
        return None
    return ("Finger zero waiting (moving = not still, bent = >40 deg from straight): "
            + ", ".join(f"{name.split('_', 1)[1].removesuffix('_joint')} {why}"
                        for name, why in blocked.items()))


class RevoHumanSubscriber:
    """Drop-in for ``ManusSubscriber``: ``latest()``, ``status()``, context manager."""

    def __init__(self, frames, kinematics, glove_id=0, tolerate_invalid=(), zero_fingers=False,
                 little_from_ring=False):
        if tuple(sorted(frames.names)) != tuple(sorted(kinematics.joint_names)):
            raise ValueError("Source joint names do not match the glove URDF: "
                             f"{set(frames.names) ^ set(kinematics.joint_names)}")
        self.frames, self.kinematics, self.glove_id = frames, kinematics, glove_id
        self.topics = ()  # SDK and replay do not use ROS topics.
        self.buffer = LatestMessageBuffer(glove_id, kinematics.hand_side)
        self._stop = threading.Event()
        self._thread, self._thread_error, self._closed = None, None, False
        # Encoder indices of fingers allowed to be invalid; they hold their last valid angle.
        self._tolerated = {i for i, n in enumerate(frames.names) if any(f"_{f}_" in n for f in tolerate_invalid)}
        self._held = [0.]*N_JOINTS
        self._substituted = set()
        self.latest_glove_q = None
        self.zero_source = "open_hand"  # or "start_point:<path>" once load_start_point() succeeds
        # Invalid little-finger flexion copies the ring finger (the two move together);
        # otherwise an invalid joint holds its last valid angle.
        index = {n: i for i, n in enumerate(frames.names)}
        side = kinematics.hand_side
        self._donor = {index[f"{side}_little_{k}_joint"]: index[f"{side}_ring_{k}_joint"]
                       for k in ("MCP", "PIP", "DIP")} if little_from_ring else {}
        # Four-finger MCP/PIP/DIP only; MPR (spread) and the thumb are never zeroed.
        self.zero = OpenHandZero(
            (i for i, n in enumerate(frames.names)
             if any(f"_{f}_" in n for f in ("index", "middle", "ring", "little"))
             and n.rsplit("_", 2)[-2] in ("MCP", "PIP", "DIP")) if zero_fingers else ())

    def start(self):
        if self._closed:
            raise RuntimeError("Subscriber is closed; create a new instance to reconnect")
        self.frames.open()
        self._thread = threading.Thread(target=self._run, name="revohuman-input", daemon=True)
        self._thread.start()
        return self

    def _run(self):
        last_received = None
        try:
            while not self._stop.is_set():
                item = self.frames.read(.1)
                if item is None:
                    continue
                received = time.monotonic()
                if last_received is not None and received-last_received > ZERO_MAX_GAP_S:
                    self.zero.interrupt()
                last_received = received
                deg, mask = item
                try:
                    deg = np.asarray(deg, dtype=float)
                    if deg.shape != (N_JOINTS,):
                        raise ValueError("Expected 21 finite joint angles")
                except (ValueError, TypeError) as exc:
                    self.zero.interrupt()
                    self.buffer.reject(f"RevoHuman frame rejected: {exc}")
                    continue
                bad = {i for i in range(N_JOINTS) if not (mask >> i) & 1}
                if bad-self._tolerated:
                    self.zero.interrupt()
                    names = ", ".join(self.frames.names[i] for i in sorted(bad-self._tolerated))
                    self.buffer.reject(f"Invalid glove encoders: {names}")
                    continue
                self.zero.begin_frame()
                bad |= self.zero.unzeroed
                deg = list(deg)
                held, borrowed = self._held.copy(), {}
                for i in range(N_JOINTS):
                    if i in bad:
                        donor = self._donor.get(i)
                        if donor is not None and donor not in bad:
                            deg[i] = deg[donor]
                            borrowed[i] = donor
                        else:
                            deg[i] = self._held[i]+180.  # hold last valid angle (open if never valid)
                    else:
                        held[i] = deg[i]-180.
                try:
                    if not np.isfinite(deg).all():
                        raise ValueError("Expected 21 finite joint angles")
                    self._held = held
                    self._substituted = bad
                    zeroed = self.zero(deg, bad)
                    if not self.zero.ready:
                        # No frames until the zero is taken, so the solver never starts
                        # from (or jumps away from) the raw finger offsets.
                        self.buffer.reject("Hold the hand open and still to zero the fingers")
                        continue
                    for i, donor in borrowed.items():
                        zeroed[i] = zeroed[donor]  # same finger angle: each finger has its own zero
                    q = dict(zip(self.frames.names, encoder_deg_to_q(zeroed)))
                    self.latest_glove_q = q
                    self.buffer.put(self.kinematics.message(q, self.glove_id), received)
                except (ValueError, KeyError, TypeError) as exc:
                    self.zero.interrupt()
                    self.buffer.reject(f"RevoHuman frame rejected: {exc}")
        except Exception as exc:
            if not self._stop.is_set():
                self._thread_error = f"RevoHuman input failed: {type(exc).__name__}: {exc}"

    def latest(self, after_sequence=None):
        return self.buffer.latest(after_sequence)

    def rezero(self):
        """Take a new open-hand zero (called with recalibration); a loaded start point stays fixed."""
        self.zero.request()

    def load_start_point(self, path):
        """Load explicitly selected JSON with side and zero_offsets_deg by joint name."""
        path = Path(path).expanduser()
        data = json.loads(path.read_text())
        if data.get("side") != self.kinematics.hand_side:
            raise ValueError(f"Start point {path} is for the {data.get('side')} hand, not {self.kinematics.hand_side}")
        if not len(self.zero.indices):
            raise ValueError("A start point needs --revohuman-zero-fingers (the default)")
        index = {n: i for i, n in enumerate(self.frames.names)}
        offsets = data.get("zero_offsets_deg") or {}
        unknown = set(offsets) - set(index)
        if unknown:
            raise ValueError(f"Start point names unknown encoders: {sorted(unknown)}")
        self.zero.preset({index[n]: v for n, v in offsets.items()})
        self.zero_source = f"start_point:{path.resolve()}"

    def status(self):
        result = self.buffer.status()
        diagnostic = getattr(self.frames, "diagnostic", None)
        result.update(source=type(self.frames).__name__, topics=list(self.topics), closed=self._closed,
                      substituted_joints=[self.frames.names[i] for i in sorted(self._substituted)],
                      zero_ready=self.zero.ready,
                      zero_source=self.zero_source,
                      zero_blocked_by={self.frames.names[i]: f"{kind} {value:+.1f} deg"
                                       for i, (kind, value) in sorted(self.zero.blocked.items())},
                      zero_offsets_deg={self.frames.names[i]: round(float(self.zero.offset[i]), 2) for i in self.zero.indices},
                      diagnostic=diagnostic() if diagnostic else None,
                      running=self._thread is not None and self._thread.is_alive(),
                      thread_error=self._thread_error, robot_command_publishers=0)
        return result

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        self.buffer.close()
        if self._thread is not None:
            self._thread.join(timeout=2.)
        self.frames.close()

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.close()


def open_subscriber(args):
    """Subscriber for ``--input revohuman`` from CLI args."""
    side = getattr(args, "hand_side", "right")
    kinematics = GloveKinematics(args.revohuman_description, hand_side=side)
    frames = (ReplayFrames(args.revohuman_replay, hand=side, loop=args.revohuman_loop) if args.revohuman_replay
              else SdkFrames(hand=side, port=args.revohuman_port, set_name=args.revohuman_set))
    subscriber = RevoHumanSubscriber(frames, kinematics, tolerate_invalid=args.revohuman_tolerate_invalid,
                                     zero_fingers=args.revohuman_zero_fingers,
                                     little_from_ring=args.revohuman_little_from_ring)
    start_point = getattr(args, "revohuman_start_point", None)
    if start_point:
        subscriber.load_start_point(start_point)
        print(f"Start point {start_point}: four-finger zero fixed; R re-calibrates the solver but keeps this zero.",
              flush=True)
    return subscriber
