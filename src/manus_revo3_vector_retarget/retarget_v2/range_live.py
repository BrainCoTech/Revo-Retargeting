"""Live range calibration capture: MANUS input, MuJoCo guide window, capture, then fit.

Read-only with respect to the robot: no hardware publisher is created. The
window shows the Revo3 reference pose for the requested gesture (grey mesh,
blue skeleton) and the operator's hand scaled into the robot palm (orange).
"""
from __future__ import annotations

from contextlib import ExitStack, contextmanager
from dataclasses import asdict
import os
from pathlib import Path
from queue import Empty, SimpleQueue
import subprocess
import sys
import time

import numpy as np

from . import capture as capture_io
from . import range_profile
from . import reference_poses as rp
from .calibration_session import SKELETON_PROFILE, CalibrationSession

KEY_SPACE, KEY_N, KEY_B, KEY_F, KEY_Q = 32, 78, 66, 70, 81
HELP = "Space pause/resume   N next now   B redo previous   F accept flagged   Q quit"


def _print(text):
    print(text, flush=True)


def palm_camera(robot, distance=.36):
    """Free camera looking at the palm side from the thumb side, for either hand."""
    import mujoco

    x, y, n = robot.palm_basis.T
    view = n + .45 * x - .25 * y
    forward = -view / np.linalg.norm(view)
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = robot.palm_origin + .045 * y + .03 * n
    camera.distance = distance
    camera.elevation = float(np.rad2deg(np.arcsin(np.clip(forward[2], -1., 1.))))
    camera.azimuth = float(np.rad2deg(np.arctan2(forward[1], forward[0])))
    return camera


def set_camera(handle, camera):
    handle.cam.type = camera.type
    handle.cam.lookat[:] = camera.lookat
    handle.cam.distance, handle.cam.azimuth, handle.cam.elevation = camera.distance, camera.azimuth, camera.elevation


def _human_world(robot, chain_m, scale):
    """Operator chain (palm frame, m) drawn in the robot palm at robot/human scale."""
    return robot.palm_origin + (scale * np.asarray(chain_m)) @ robot.palm_basis.T


@contextmanager
def _manus_publisher(domain):
    # Own the publisher process directly, not a ros2 CLI wrapper or an external driver.
    from ament_index_python.packages import get_package_prefix

    executable = Path(get_package_prefix("manus_ros2")) / "lib/manus_ros2/manus_data_publisher"
    if not os.access(executable, os.X_OK):
        raise SystemExit("Missing manus_data_publisher: install the MANUS SDK and rebuild manus_ros2.")
    env = os.environ.copy()
    if domain is not None:
        env["ROS_DOMAIN_ID"] = str(domain)
    process = subprocess.Popen([str(executable), "--ros-args", "-p", "publish_rate_hz:=60.0"], env=env)
    try:
        yield process
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def run(args):
    from .hardware_profile import HardwareProfile
    from .model import RobotModel
    from .ros_input import ManusSubscriber

    hand_side = args.hand_side
    poses = rp.load(user=args.poses if args.poses else True)
    settings = capture_io.CaptureSettings(rounds=args.rounds, hold_s=args.hold_seconds, free_s=args.free_seconds)
    home = args.home
    directory = range_profile.new_capture_dir(hand_side, args.operator, home)
    controls = SimpleQueue()

    def key_callback(key):
        if key in (KEY_SPACE, KEY_N, KEY_B, KEY_F, KEY_Q, KEY_N + 32, KEY_B + 32, KEY_F + 32, KEY_Q + 32):
            controls.put(key if key < 97 else key - 32)

    with ExitStack() as stack:
        robot = stack.enter_context(RobotModel(model_version=args.model, hand_side=hand_side))
        profile = HardwareProfile(robot)
        limits = (profile.model_lower, profile.model_upper)
        checks = rp.check(poses, robot, *limits, poses.capture_order)
        outside = {g: c["outside_limits"] for g, c in checks.items() if c["outside_limits"]}
        if outside:
            raise SystemExit(f"Reference poses outside runtime limits: {outside}")
        reference_q = {g: poses.q(g, robot, limits) for g in poses.capture_order}
        bones = CalibrationSession(calibration_frames=args.calibration_frames, hand_side=hand_side,
                                   normal_sign=args.normal_sign, cache_dir=args.cache_dir)
        if getattr(args, "remeasure_bones", False):
            # The cache is keyed by glove, not by person; a new operator on the same glove must remeasure.
            bones.reset(force=True)
        publisher = stack.enter_context(_manus_publisher(args.domain)) if args.start_manus else None
        source = stack.enter_context(ManusSubscriber(glove_id=args.glove_id, domain_id=args.domain,
                                                     hand_side=hand_side))
        writer = capture_io.CaptureWriter(directory, dict(
            operator=args.operator, hand_side=hand_side, normal_sign=args.normal_sign,
            skeleton_profile=SKELETON_PROFILE, settings=asdict(settings), reference_poses=poses.document(),
            reference_poses_sha256=poses.sha256, reference_pose_sources=list(poses.sources),
            raw_topic="manus_glove(" + ",".join(source.topics) + ")", model_version=robot.model_version,
            urdf_sha256=range_profile.file_sha256(robot.urdf_path)))
        stack.callback(writer.close)
        _print(f"标定采集 {hand_side} 手，操作员 {args.operator}；原始数据写入 {directory}")
        _print("先保持手自然放松不动，完成骨长检查。窗口按键：" + HELP)

        import mujoco
        from .viewer import _skeletons, _style
        from .viewer_lifecycle import passive_viewer
        _style(robot)
        handle = stack.enter_context(passive_viewer(robot.model, robot.data, key_callback=key_callback,
                                                    show_left_ui=False, show_right_ui=False))
        with handle.lock():
            set_camera(handle, palm_camera(robot))
            handle.opt.sitegroup[:] = 0

        calibration = session = None
        started = None
        sequence = -1
        last_render = 0.
        last_chain = None
        last_step = last_state = None
        last_error = None
        last_received = None
        quit_requested = False
        while handle.is_running() and not quit_requested:
            if publisher is not None and publisher.poll() is not None:
                _print(f"MANUS publisher exited ({publisher.returncode}); stopping capture.")
                break
            sample = source.latest(after_sequence=sequence)
            if sample is not None:
                sequence = sample.sequence
                last_received = sample.received_monotonic
                started = sample.received_monotonic if started is None else started
                t = sample.received_monotonic - started
                message = sample.message
                if calibration is None:
                    try:
                        calibration = bones.advance(message)
                        last_error = None
                    except ValueError as exc:
                        last_error = str(exc)
                    writer.write(t, message, capture_io.PHASE_CALIBRATION)
                    if calibration is not None:
                        status = bones.status()
                        _print(f"骨长就绪（{'缓存' if status['cache_used'] else '实测'}，手套 {status['glove_id']}）。开始逐个手势采集。")
                        session = capture_io.CaptureSession(poses, settings)
                else:
                    phase = session.phase
                    writer.write(t, message, phase)
                    try:
                        features = calibration.features(message)
                        last_chain = features["chain"]
                        window = session.feed(capture_io.sample_from_features(t, features))
                        last_error = None
                    except ValueError as exc:
                        window, last_error = None, str(exc)
                    if window is not None:
                        _print(f"  已采集 {poses.gestures[window.gesture].name}（第 {window.round} 轮，{window.frames} 帧，"
                               f"拇指尖漂移 {window.thumb_drift_mm:.1f} mm）" + ("，强制采集" if window.forced else ""))
                    if session.done:
                        break
            while True:
                try:
                    key = controls.get_nowait()
                except Empty:
                    break
                if key == KEY_Q:
                    quit_requested = True
                elif session is None:
                    continue
                elif key == KEY_SPACE:
                    _print("已暂停" if session.toggle_pause() else "继续采集")
                elif key == KEY_N:
                    session.arm_now()
                elif key == KEY_B:
                    if session.back():
                        _print("回到上一个手势重采")
                elif key == KEY_F:
                    if session.force():
                        _print("已强制采集")
            if session is not None:
                step = session.current
                if step != last_step:
                    if step is not None:
                        gesture = poses.gestures[step[1]]
                        number = poses.capture_order.index(step[1]) + 1
                        _print(f"[第 {step[0]}/{settings.rounds} 轮 {number}/{len(poses.capture_order)}] "
                               f"{gesture.name}：{gesture.prompt}")
                    last_step = step
                if session.state != last_state:
                    if session.state == "suspect":
                        _print(f"  手势可能不对：{session.message}。调整手势，或按 F 强制采集。")
                        if " from round " in session.message:
                            _print("  拇指位置和上一轮同一手势差别很大：对照窗口里的目标姿势重做。"
                                   "确认这次是对的再按 F；上一轮做错时报告会提示，需要重采。")
                    elif session.state == capture_io.PHASE_COUNTDOWN:
                        _print(f"手势采集完成。{settings.free_countdown_s:.0f} 秒后开始 {settings.free_s:.0f} 秒自由活动："
                               "拇指往各个方向活动到极限，拇指依次对每根手指捏几次，再握几次拳。")
                    elif session.state == capture_io.PHASE_FREE:
                        _print("自由活动开始")
                    last_state = session.state
            now = time.monotonic()
            if now - last_render >= 1 / 30:
                gesture_id = (session.current[1] if session is not None and session.current is not None
                              else poses.capture_order[0])
                with handle.lock():
                    handle.user_scn.ngeom = 0
                    robot_chain = robot.points(reference_q[gesture_id]).reshape(5, 5, 3)[:, :4].copy()
                    if last_chain is not None and calibration is not None:
                        scale = float(np.median(robot.finger_lengths.sum(axis=1) / calibration.lengths.sum(axis=1)))
                        _skeletons(handle.user_scn, robot_chain, _human_world(robot, last_chain, scale))
                clock = None if started is None else now - started
                waiting = last_received is None or now - last_received > .5
                title, detail = _overlay(poses, settings, bones, session, last_error, clock, waiting)
                handle.set_texts([(None, mujoco.mjtGridPos.mjGRID_TOPLEFT, title, ""),
                                  (None, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, detail, "")])
                handle.sync()
                last_render = now
            time.sleep(.004)

        complete = session is not None and session.done
        status = bones.status()
        extra = dict(glove_id=status["glove_id"], bone_source="cache" if status["cache_used"] else "measured",
                     bone_cache_path=status["cache_path"])
        if calibration is not None:
            extra["bone_lengths_m"] = calibration.lengths.tolist()
        writer.finish(complete, session.windows if session is not None else [], **extra)
        _print(f"采集{'完成' if complete else '未完成'}：{directory}（{writer.frames} 帧，"
               f"{len(session.windows) if session else 0} 个手势窗口）")
        if calibration is None:
            return 1
        if not complete:
            _print("采集未完成，不拟合。重新运行 retarget range capture。")
            return 1
        if args.no_fit:
            _print(f"拟合：retarget range fit {directory}")
            return 0
        return fit_and_save(directory, robot, args.operator, args.name, home, args.format)


def _overlay(poses, settings, bones, session, error, clock=None, waiting=False):
    if session is None:
        status = bones.status()
        title = (f"BONE LENGTHS {status['count']}/{status['required_frames']}  ({status['state']})\n"
                 "Keep the hand relaxed and still")
    elif session.current is not None:
        round_, gesture_id = session.current
        gesture = poses.gestures[gesture_id]
        number = poses.capture_order.index(gesture_id) + 1
        metrics = session.live_metrics() or {}
        hold = session.hold_progress()
        bar = "#" * int(hold * 20) + "-" * (20 - int(hold * 20))
        line = f"{session.state.upper():9s} [{bar}] {hold * settings.hold_s:.1f}/{settings.hold_s:.1f}s"
        if "thumb_drift_mm" in metrics:
            line += f"  thumb drift {metrics['thumb_drift_mm']:.1f} mm"
        if "pinch_mm" in metrics:
            line += f"  pinch {metrics['pinch_mm']:.0f} mm"
        title = (f"ROUND {round_}/{settings.rounds}  {number}/{len(poses.capture_order)}  {gesture.label}"
                 + ("  PAUSED" if session.paused else "") + f"\n{line}")
        if session.state == "suspect":
            title += f"\nCHECK: {session.message}"
    else:
        remaining = None if clock is None else session.free_remaining(clock)
        title = {capture_io.PHASE_COUNTDOWN: "FREE MOTION starts in",
                 capture_io.PHASE_FREE: "FREE MOTION: thumb to every extreme, pinch each finger, fist"}.get(
            session.state, session.state.upper())
        if remaining is not None:
            title += f"  {remaining:.0f} s"
        title += f"\n{len(session.windows)} gesture windows captured"
    if waiting:
        title = "NO GLOVE INPUT - check the MANUS publisher and hand side\n" + title
    detail = HELP + "\nGREY/BLUE reference Revo3 pose   ORANGE your hand (scaled)"
    if error:
        detail = error[:120] + "\n" + detail
    if not detail.isascii():
        detail = detail.encode("ascii", "replace").decode()
    return title, detail


def fit_and_save(directory, robot, operator, name, home, file_format=range_profile.DEFAULT_PROFILE_FORMAT):
    from .range_cli import print_fit
    _print("拟合中 ...")
    profile = range_profile.fit(directory, robot, operator=operator, name=name)
    print_fit(profile)
    path = range_profile.save_to_library(profile, home=home, file_format=file_format)
    _print(f"活动范围标定已保存：{path}（已设为 {profile.hand_side} 手的 latest）")
    return 0


if __name__ == "__main__":
    sys.exit("Use: retarget range capture ...")
