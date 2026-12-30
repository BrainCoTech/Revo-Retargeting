"""retarget range capture|fit|show|eval: operator range calibration from a gesture capture.

  capture                 guide the operator through the gestures with the glove, then fit
  fit  <capture>          fit a range profile and store it in the library (latest)
  show <profile|latest>   print a stored profile
  eval <capture>          replay a capture with and without a profile and compare
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

from . import range_profile as rp


def _robot(hand_side):
    from .model import RobotModel
    return RobotModel(hand_side=hand_side)


def _side(args):
    if args.hand_side:
        return args.hand_side
    meta = json.loads((Path(args.capture) / "capture.json").read_text())
    return meta["hand_side"]


def print_fit(profile):
    report = profile.meta.get("report", {})
    print(f"hand {profile.hand_side}  operator {profile.meta.get('operator')}  "
          f"source {profile.meta.get('source', {}).get('capture')}")
    print(f"thumb map scales {report.get('thumb_scales')}  rms {report.get('thumb_rms_mm')} mm  "
          f"(human range {report.get('human_thumb_range_mm')} mm -> Revo3 {report.get('robot_thumb_range_mm')} mm)")
    for window in report.get("thumb_windows", []):
        print(f"  {window['gesture']:22s} #{window['round']}  {window['error_mm']:6.1f} mm"
              + ("" if window["used"] else "  (left out: does not match the reference)"))
    with np.printoptions(precision=1, suppress=True):
        print("pinch enter distance mm", profile.pinch_enter_m * 1000)
        print("pinch thumb offset mm", (profile.pinch_thumb_offset_m * 1000).round(1).tolist())
        print("pinch MPR deg", np.rad2deg(profile.pinch_mpr_rad))
        if profile.pinch_thumb_rad is not None:
            print("pinch thumb CMP..DIP deg", np.rad2deg(profile.pinch_thumb_rad).round(1).tolist())
    print(f"finger spread gain {profile.spread_gain:.2f}  {report.get('spread_change_deg')}")
    if profile.open_thumb is not None:
        o = profile.open_thumb
        print(f"open thumb: glove thumb spread {o.human_spread_deg.round(1).tolist()} deg "
              f"(open hand, big C) -> Revo3 thumb CMP..DIP {np.rad2deg(o.flat_rad).round(0).tolist()} .. "
              f"{np.rad2deg(o.big_c_rad).round(0).tolist()} deg")
    else:
        print(f"open thumb: none ({report.get('open_thumb', {}).get('reason', 'old profile, refit')})")


def cmd_capture(args):
    from .range_live import run
    return run(args)


def cmd_fit(args):
    with _robot(_side(args)) as robot:
        profile = rp.fit(args.capture, robot, operator=args.operator, name=args.name)
    print_fit(profile)
    if args.output:
        path = profile.save(args.output)
    else:
        path = rp.save_to_library(profile, home=args.home, latest=not args.no_latest, file_format=args.format)
    print(f"Saved: {path}" + ("" if args.output or args.no_latest else "  (now latest)"))


def cmd_show(args):
    profile, message = rp.resolve(args.profile, args.hand_side, home=args.home)
    if profile is None:
        raise SystemExit(message)
    print(message)
    print_fit(profile)


def replay(capture, robot, profile=None):
    """Solve every capture frame; returns per-frame joint vectors, targets and solve times."""
    from . import capture as capture_io
    from .input import Calibration
    from .solver import Retargeter

    meta = capture_io.read_meta(capture)
    rows = list(capture_io.iter_rows(capture, meta))
    calibration = Calibration(meta["bone_lengths_m"], meta["normal_sign"], robot.hand_side)
    from .hardware_profile import HardwareProfile
    hardware = HardwareProfile(robot)
    offset = (hardware.thumb_offset_deg, hardware.thumb_offset_axis) if profile is None else None
    solver = Retargeter(robot, calibration, joint_limits=(hardware.model_lower, hardware.model_upper),
                        thumb_offset=offset, range_profile=profile)
    q, targets, seconds = [], [], []
    for row in rows:
        started = time.perf_counter()
        value, _ = solver.solve(row["msg"])
        seconds.append(time.perf_counter() - started)
        q.append(value)
        targets.append(solver.last)
    return meta, rows, solver, np.array(q), targets, np.array(seconds)


def summary(meta, rows, solver, q, targets, seconds):
    robot = solver.robot
    index = {name: i for i, name in enumerate(robot.point_names)}
    tip = index["thumb_tip"]
    gestures = meta["reference_poses"]["gestures"]
    times = np.array([row["t"] for row in rows])
    free = np.array([row.get("phase") == "free" for row in rows])
    mpr = [robot.joint_names.index(f"{robot.hand_side}_{'little' if f == 'pinky' else f}_MPR_joint")
           for f in rp.FOUR]
    pinches = []
    for window in meta["windows"]:
        finger = gestures[window["gesture"]].get("pinch_finger")
        if not finger:
            continue
        frames = np.nonzero((times >= window["t_start"]) & (times <= window["t_end"]))[0]
        i = rp.FOUR.index(finger)
        reference = robot.points(rp.reference_q(robot, gestures[window["gesture"]]["joints"]))
        thumb = np.median([robot.points(q[k])[tip] for k in frames], axis=0)
        gap = np.median([solver.metrics(q[k], targets[k])["robot_tip_distance_mm"][i] for k in frames])
        pinches.append(dict(finger=finger, round=window["round"],
                            thumb_error_mm=float(np.linalg.norm(thumb - reference[tip]) * 1000),
                            gap_mm=float(gap), mpr_deg=float(np.rad2deg(np.median(q[frames, mpr[i]]))),
                            reference_mpr_deg=float(np.rad2deg(rp.reference_q(
                                robot, gestures[window["gesture"]]["joints"])[mpr[i]]))))
    steps = np.abs(np.diff(q, axis=0)).max(axis=1)[free[1:]] if free.any() else np.zeros(1)
    free_tips = rp.palm_points(robot, [robot.points(value)[tip] for value in q[free][::3]]) * 1000 \
        if free.any() else np.zeros((1, 3))
    return dict(pinches=pinches,
                free_thumb_tip_p50_mm=np.median(free_tips, axis=0).round(1).tolist(),
                free_thumb_tip_p5_p95_mm=np.percentile(free_tips, [5, 95], axis=0).round(1).tolist(),
                free_step_p99_rad=float(np.percentile(steps, 99)),
                free_steps_over_0p3=int((steps > .3).sum()),
                solve_ms_p99=float(np.percentile(seconds, 99) * 1000))


def cmd_eval(args):
    side = _side(args)
    with _robot(side) as robot:
        if args.profile:
            profile, message = rp.resolve(args.profile, side, home=args.home)
        else:
            profile, message = rp.fit(args.capture, robot), "fitted from this capture"
        if profile is None:
            raise SystemExit(message)
        print(f"Profile: {message}")
        results = {}
        for label, value in (("direction", None), ("range", profile)):
            results[label] = summary(*replay(args.capture, robot, value))
    print(f"{'pinch':8s} {'thumb err mm':>16s} {'tip gap mm':>14s} {'MPR deg (ref)':>20s}")
    for a, b in zip(results["direction"]["pinches"], results["range"]["pinches"]):
        print(f"{a['finger']:6s}#{a['round']} {a['thumb_error_mm']:7.1f} -> {b['thumb_error_mm']:5.1f} "
              f"{a['gap_mm']:6.1f} -> {b['gap_mm']:4.1f}   {a['mpr_deg']:5.0f} -> {b['mpr_deg']:4.0f} ({b['reference_mpr_deg']:.0f})")
    for key in ("free_thumb_tip_p50_mm", "free_thumb_tip_p5_p95_mm", "free_step_p99_rad",
                "free_steps_over_0p3", "solve_ms_p99"):
        print(f"{key:26s} direction {results['direction'][key]}  range {results['range'][key]}")
    if args.json:
        Path(args.json).write_text(json.dumps(results, indent=2))


def parser():
    p = argparse.ArgumentParser(prog="retarget range", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--home", type=Path, help="Calibration home; default ~/.brainco/revo3_vector_calibration")
    commands = p.add_subparsers(dest="command", required=True)
    capture = commands.add_parser("capture", help="Live gesture capture with the glove, then fit (latest)")
    capture.add_argument("--hand-side", choices=("left", "right"), required=True)
    capture.add_argument("--operator", required=True)
    capture.add_argument("--name", default="range")
    capture.add_argument("--model", choices=("may3",), default="may3")
    capture.add_argument("--poses", type=Path, help="Reference-pose override YAML; default <home>/reference_poses.yaml if present")
    capture.add_argument("--glove-id", type=int)
    capture.add_argument("--domain", type=int)
    capture.add_argument("--start-manus", action="store_true",
                         help="Start a MANUS publisher for this capture only; omit if one is already running")
    capture.add_argument("--rounds", type=int, default=2)
    capture.add_argument("--hold-seconds", type=float, default=1.5)
    capture.add_argument("--free-seconds", type=float, default=60.)
    capture.add_argument("--calibration-frames", type=int, default=120)
    capture.add_argument("--normal-sign", type=float, choices=(-1., 1.), default=-1.)
    capture.add_argument("--cache-dir", type=Path, help="Bone-length cache; default the backend cache")
    capture.add_argument("--remeasure-bones", action="store_true",
                         help="Ignore the bone cache (keyed by glove, not person); use for a new operator")
    capture.add_argument("--no-fit", action="store_true")
    fit = commands.add_parser("fit", help="Fit a profile from a capture directory")
    fit.add_argument("capture", type=Path)
    fit.add_argument("--hand-side", choices=("left", "right"))
    fit.add_argument("--operator")
    fit.add_argument("--name", default="range")
    fit.add_argument("--output", type=Path, help="Write .yaml/.yml or .json here instead of the library")
    fit.add_argument("--no-latest", action="store_true", help="Store in the library without moving latest")
    for command in (capture, fit):
        command.add_argument("--format", choices=("yaml", "json"), default=rp.DEFAULT_PROFILE_FORMAT,
                             help="Profile format in the library (default: %(default)s)")
    show = commands.add_parser("show", help="Print a profile")
    show.add_argument("profile", help="'latest' or a profile path")
    show.add_argument("--hand-side", choices=("left", "right"), required=True)
    evaluate = commands.add_parser("eval", help="Replay a capture with and without a profile")
    evaluate.add_argument("capture", type=Path)
    evaluate.add_argument("--hand-side", choices=("left", "right"))
    evaluate.add_argument("--profile", help="'latest' or a path; default: fit from the capture")
    evaluate.add_argument("--json", type=Path)
    return p


def main(argv=None):
    args = parser().parse_args(argv)
    result = {"capture": cmd_capture, "fit": cmd_fit, "show": cmd_show, "eval": cmd_eval}[args.command](args)
    return result or 0


if __name__ == "__main__":
    sys.exit(main())
