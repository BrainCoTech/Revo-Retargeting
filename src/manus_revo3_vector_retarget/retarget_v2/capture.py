"""Operator-calibration capture: gesture sequencing, stability detection and storage.

``CaptureSession`` is a pure state machine. It receives palm-frame features
of each new glove frame with a monotonic time and decides when a gesture is
held still long enough to record. It never touches ROS, the viewer or files.

``CaptureWriter`` stores every received frame (full MANUS message) in
``raw.jsonl.gz`` with a phase label, plus ``capture.json`` metadata with the
captured windows. The directory is readable by ``read_capture_dir`` and, when
complete and non-synthetic, by ``input.read_capture`` / ``retarget evaluate``.
"""
from __future__ import annotations

from collections import deque
from dataclasses import asdict, dataclass, field
from datetime import datetime
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np

CAPTURE_SCHEMA = "revo3_vector_operator_capture_v1"
RAW_FILE = "raw.jsonl.gz"
PHASE_CALIBRATION = "calibration"
PHASE_PAUSED = "paused"
PHASE_COUNTDOWN = "free_countdown"
PHASE_FREE = "free"
PHASE_DONE = "done"


@dataclass
class CaptureSettings:
    rounds: int = 2
    hold_s: float = 1.5
    min_frames: int = 20
    max_gap_s: float = .25
    thumb_drift_mm: float = 5.
    finger_drift_mm: float = 8.
    pinch_drift_mm: float = 4.
    rearm_mm: float = 15.
    rearm_delay_s: float = .8
    free_s: float = 60.
    free_countdown_s: float = 3.
    pinch_max_mm: float = 35.
    duplicate_mm: float = 10.
    # Thumb-tip distance to the same gesture in an earlier round; 0 disables.
    # 2026-12-11 left-hand capture: wrong repeats differed by 55 and 85 mm,
    # correct ones by 2-10 mm (relaxed 23 mm).
    round_consistency_mm: float = 25.

    def __post_init__(self):
        if isinstance(self.rounds, bool) or not isinstance(self.rounds, int) or not 1 <= self.rounds <= 5:
            raise ValueError("rounds must be an integer 1..5")
        if isinstance(self.min_frames, bool) or not isinstance(self.min_frames, int) or self.min_frames < 5:
            raise ValueError("min_frames must be an integer >= 5")
        for name, value in asdict(self).items():
            if name in ("rounds", "min_frames"):
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be a finite nonnegative number")
        if self.hold_s <= 0 or self.max_gap_s <= 0:
            raise ValueError("hold_s and max_gap_s must be positive")


@dataclass(frozen=True)
class Sample:
    t: float
    tips_mm: np.ndarray          # (5, 3) fingertips, human palm frame
    distances_mm: np.ndarray     # (4,) thumb tip to each finger tip


def sample_from_features(t, features):
    chain = np.asarray(features["chain"], dtype=float) * 1000
    return Sample(float(t), chain[:, 3].copy(), np.asarray(features["tip_distances"], dtype=float) * 1000)


@dataclass
class Window:
    gesture: str
    round: int
    t_start: float
    t_end: float
    frames: int
    tips_mm: list
    distances_mm: list
    thumb_drift_mm: float
    forced: bool = False
    warnings: list = field(default_factory=list)

    def document(self):
        return {key: (np.round(value, 3).tolist() if isinstance(value, np.ndarray) else value)
                for key, value in asdict(self).items()}


def _drift(points):
    """Largest distance of any sample from the window median, per tracked point (mm)."""
    points = np.asarray(points)
    return np.max(np.linalg.norm(points - np.median(points, axis=0), axis=-1), axis=0)


class CaptureSession:
    """Walk the operator through ``rounds`` x ``capture_order`` gestures, then free motion.

    Call ``feed`` once per new valid frame. Controls: ``toggle_pause``,
    ``arm_now`` (skip the wait for movement), ``back`` (redo the previous
    gesture), ``force`` (accept a held window that failed a plausibility check).
    """

    def __init__(self, poses, settings=None):
        self.poses = poses
        self.settings = settings or CaptureSettings()
        self.steps = [(r + 1, g) for r in range(self.settings.rounds) for g in poses.capture_order]
        self.windows = []
        self.index = 0
        self.state = "wait_move" if self.steps else PHASE_COUNTDOWN
        self.paused = False
        self.message = ""
        self.events = deque(maxlen=50)
        self._entered = None
        self._buffer = deque()
        self._candidate = None
        self._candidate_problems = []
        self._reference_tips = None
        self._last_t = None
        self._free_started = None

    # ------------------------------------------------------------------ queries
    @property
    def current(self):
        """(round, gesture id) of the gesture being captured, or None."""
        return self.steps[self.index] if self.index < len(self.steps) else None

    @property
    def done(self):
        return self.state == PHASE_DONE

    @property
    def phase(self):
        """Label stored with each raw frame."""
        if self.paused:
            return PHASE_PAUSED
        if self.current is not None:
            round_, gesture = self.current
            return f"{gesture}@{round_}"
        return self.state

    def hold_progress(self):
        if self.state not in ("settling", "suspect") or not self._buffer:
            return 0.
        return float(min(1., (self._buffer[-1].t - self._buffer[0].t) / self.settings.hold_s))

    def live_metrics(self):
        """Current thumb drift and pinch distance for display (mm)."""
        if not self._buffer:
            return None
        tips = np.array([s.tips_mm for s in self._buffer])
        result = dict(thumb_drift_mm=float(_drift(tips[:, :1])[0]), frames=len(self._buffer))
        gesture = self._gesture()
        if gesture is not None and gesture.pinch_finger:
            finger = ("index", "middle", "ring", "pinky").index(gesture.pinch_finger)
            result["pinch_mm"] = float(self._buffer[-1].distances_mm[finger])
        return result

    def free_remaining(self, now):
        if self.state == PHASE_COUNTDOWN and self._entered is not None:
            return max(0., self.settings.free_countdown_s - (now - self._entered))
        if self.state == PHASE_FREE and self._free_started is not None:
            return max(0., self.settings.free_s - (now - self._free_started))
        return None

    def _gesture(self):
        current = self.current
        return None if current is None else self.poses.gestures[current[1]]

    # ----------------------------------------------------------------- controls
    def toggle_pause(self):
        self.paused = not self.paused
        self._buffer.clear()
        self._candidate = None
        self._event("paused" if self.paused else "resumed")
        return self.paused

    def arm_now(self):
        if self.state == "wait_move" and not self.paused:
            self._settle()
            return True
        return False

    def back(self):
        """Discard the most recent capture and return to that gesture."""
        if not self.windows:
            return False
        removed = self.windows.pop()
        self.index = self.steps.index((removed.round, removed.gesture))
        self._reference_tips = None
        self._enter("wait_move")
        self._free_started = None
        self._event(f"redo {removed.gesture}@{removed.round}")
        return True

    def force(self):
        if self.state == "suspect" and self._candidate is not None:
            self._accept(forced=True)
            return True
        return False

    # -------------------------------------------------------------------- input
    def feed(self, sample):
        """Advance with one new frame; returns the Window captured on this frame, if any."""
        if self._last_t is not None and sample.t <= self._last_t:
            raise ValueError("Capture samples must have increasing time")
        self._last_t = sample.t
        if self._entered is None:
            self._entered = sample.t
        if self.paused or self.state == PHASE_DONE:
            return None
        s = self.settings
        if self.state == PHASE_COUNTDOWN:
            if sample.t - self._entered >= s.free_countdown_s:
                self.state, self._free_started = PHASE_FREE, sample.t
                self._event("free motion started")
            return None
        if self.state == PHASE_FREE:
            if sample.t - self._free_started >= s.free_s:
                self.state = PHASE_DONE
                self._event("capture complete")
            return None
        if self.state == "wait_move":
            moved = (self._reference_tips is None
                     or np.max(np.linalg.norm(sample.tips_mm - self._reference_tips, axis=1)) >= s.rearm_mm)
            if sample.t - self._entered >= s.rearm_delay_s and moved:
                self._settle()
            else:
                self.message = "change to the next gesture"
                return None
        return self._hold(sample)

    # ---------------------------------------------------------------- internals
    def _event(self, text):
        self.events.append(text)

    def _enter(self, state):
        self.state = state
        self._entered = self._last_t
        self._buffer.clear()
        self._candidate = None
        self._candidate_problems = []

    def _settle(self):
        self._enter("settling")
        self.message = "hold still"

    def _stable(self, samples):
        tips = np.array([x.tips_mm for x in samples])
        drift = _drift(tips)
        s = self.settings
        gesture = self._gesture()
        fingers = [f for f in gesture.key_fingers() if f]   # pinch: only the pinching finger
        if drift[0] > s.thumb_drift_mm or (fingers and np.max(drift[fingers]) > s.finger_drift_mm):
            return False
        if gesture.pinch_finger:
            finger = ("index", "middle", "ring", "pinky").index(gesture.pinch_finger)
            distances = np.array([x.distances_mm[finger] for x in samples])
            if np.ptp(distances) > s.pinch_drift_mm:
                return False
        return True

    def _hold(self, sample):
        s = self.settings
        if self._buffer and sample.t - self._buffer[-1].t > s.max_gap_s:
            self._buffer.clear()
        self._buffer.append(sample)
        while len(self._buffer) > 1 and not self._stable(self._buffer):
            self._buffer.popleft()
        span = self._buffer[-1].t - self._buffer[0].t
        if span < s.hold_s or len(self._buffer) < s.min_frames:
            if self.state == "suspect":
                self.state = "settling"
            self.message = "hold still"
            return None
        while len(self._buffer) > s.min_frames and self._buffer[-1].t - self._buffer[1].t >= s.hold_s:
            self._buffer.popleft()
        self._candidate = list(self._buffer)
        problems = self._plausibility(self._candidate)
        if problems and self.state != "suspect":
            self._event("check failed: " + "; ".join(problems))
        self._candidate_problems = problems
        if problems:
            self.state = "suspect"
            self.message = "; ".join(problems) + " (F accepts)"
            return None
        return self._accept(forced=False)

    def _plausibility(self, samples):
        gesture = self._gesture()
        tips = np.median([x.tips_mm for x in samples], axis=0)
        problems = []
        if gesture.pinch_finger:
            finger = ("index", "middle", "ring", "pinky").index(gesture.pinch_finger)
            distance = float(np.median([x.distances_mm[finger] for x in samples]))
            if distance > self.settings.pinch_max_mm:
                problems.append(f"thumb-{gesture.pinch_finger} {distance:.0f} mm > {self.settings.pinch_max_mm:.0f} mm")
        round_ = self.current[0]
        key = list(gesture.key_fingers())
        for window in self.windows:
            if window.round == round_ and window.gesture != gesture.id:
                difference = np.max(np.linalg.norm(tips[key] - np.asarray(window.tips_mm)[key], axis=1))
                if difference < self.settings.duplicate_mm:
                    problems.append(f"same as {window.gesture} ({difference:.0f} mm)")
        if self.settings.round_consistency_mm > 0:
            for window in self.windows:
                if window.gesture == gesture.id and window.round < round_:
                    difference = float(np.linalg.norm(tips[0] - np.asarray(window.tips_mm[0])))
                    if difference > self.settings.round_consistency_mm:
                        problems.append(f"thumb {difference:.0f} mm from round {window.round}")
        return problems

    def _accept(self, forced):
        samples = self._candidate
        round_, gesture = self.current
        tips = np.array([x.tips_mm for x in samples])
        window = Window(gesture=gesture, round=round_, t_start=samples[0].t, t_end=samples[-1].t,
                        frames=len(samples), tips_mm=np.median(tips, axis=0).tolist(),
                        distances_mm=np.median([x.distances_mm for x in samples], axis=0).tolist(),
                        thumb_drift_mm=float(_drift(tips[:, :1])[0]), forced=forced,
                        warnings=list(self._candidate_problems) if forced else [])
        self.windows.append(window)
        self._reference_tips = np.asarray(window.tips_mm)
        self.index += 1
        self._event(f"captured {gesture}@{round_}" + (" (forced)" if forced else ""))
        if self.index >= len(self.steps):
            self._enter(PHASE_COUNTDOWN)
            self.message = "free motion next"
        else:
            self._enter("wait_move")
        return window


# ------------------------------------------------------------------------ storage

def _sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def _write_json(path, value):
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


class CaptureWriter:
    """Stream raw frames to ``raw.jsonl.gz``; write ``capture.json`` on start and finish."""

    def __init__(self, directory, meta):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.meta = dict(meta, schema=CAPTURE_SCHEMA, complete=False, raw_file=RAW_FILE,
                         coordinate_space="common", wire_profile="sdk")
        self.meta.setdefault("synthetic", False)
        self.meta.setdefault("raw_topic", "manus_glove")
        self.meta.setdefault("created", datetime.now().astimezone().isoformat(timespec="seconds"))
        self.frames = 0
        self._stream = gzip.open(self.directory / RAW_FILE, "wt", encoding="utf-8", compresslevel=5)
        _write_json(self.directory / "capture.json", self.meta)

    def write(self, t, message, phase):
        row = dict(t=float(t), valid=True, topic=self.meta["raw_topic"], phase=phase, msg=message)
        self._stream.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
        self.frames += 1

    def finish(self, complete, windows, **extra):
        if self._stream is not None:
            self._stream.close()
            self._stream = None
        self.meta.update(extra, complete=bool(complete), frames=self.frames,
                         raw_sha256=_sha256(self.directory / RAW_FILE),
                         windows=[w.document() if isinstance(w, Window) else w for w in windows],
                         finished=datetime.now().astimezone().isoformat(timespec="seconds"))
        _write_json(self.directory / "capture.json", self.meta)
        return self.directory

    def close(self):
        if self._stream is not None:
            self._stream.close()
            self._stream = None


def read_meta(path):
    path = Path(path)
    meta = json.loads((path / "capture.json").read_text(encoding="utf-8"))
    if meta.get("schema") != CAPTURE_SCHEMA:
        raise ValueError(f"{path}: not a {CAPTURE_SCHEMA} directory")
    if "raw_sha256" not in meta:
        raise ValueError(f"{path}: capture was not finished (no raw checksum)")
    return meta


def iter_rows(path, meta=None, verify=True):
    """Yield raw rows in order; verify the checksum first."""
    path = Path(path)
    meta = meta or read_meta(path)
    raw = path / meta.get("raw_file", RAW_FILE)
    if verify and _sha256(raw) != meta["raw_sha256"]:
        raise ValueError(f"{raw}: checksum mismatch")
    opener = gzip.open if raw.suffix == ".gz" else open
    with opener(raw, "rt", encoding="utf-8") as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)
