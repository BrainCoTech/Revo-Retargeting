"""Exercise the shipped GUI and both ROS pipelines without opening any devices."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import tkinter as tk

import pyvista
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
import serial
import urdf_parser_py.urdf
from retarget_v2.model import RobotModel

sys.path.insert(0, str(Path.cwd()))
from console.app import OperatorConsoleApp
from console.config import ConsoleConfig
from console.orchestrator import _driver_argv, _pipeline_argv


def check_gui():
    root = tk.Tk()
    app = OperatorConsoleApp(root, ConsoleConfig.load_runtime())
    try:
        root.update()
        if not app.monitor.available or 'v0.0.4' not in root.title():
            raise RuntimeError((root.title(), app.monitor.reason))
        print(root.title(), 'OK', flush=True)
    finally:
        app._on_close()


def check_ros():
    rclpy.init()
    node = rclpy.create_node('revo3_smoke')
    sides = ('left', 'right')
    feedback = set()
    for side in sides:
        node.create_subscription(
            JointState, f'/revo3_{side}/revo3_joint_state/joint_states',
            lambda msg, s=side: msg.position and feedback.add(s), qos_profile_sensor_data)
    children = []
    try:
        for args in (_driver_argv('both', sim=True),
                     _pipeline_argv('both') + ['launch_manus_publisher:=false']):
            children.append(subprocess.Popen(args, start_new_session=True))
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            if any(p.poll() is not None for p in children):
                raise RuntimeError('ROS launch terminated early')
            rclpy.spin_once(node, timeout_sec=0.2)
            services = dict(node.get_service_names_and_types())
            if all(s in feedback and f'/manus_revo3_retarget_{s}/enable_retarget' in services
                   and node.count_subscribers(f'/revo3_{s}/joint_forward_mit_controller/commands')
                   for s in sides):
                return
        raise TimeoutError(f'Missing mock feedback, MIT subscribers or services: {feedback=}')
    finally:
        for p in reversed(children):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    for side in ('left', 'right'):
        with RobotModel(hand_side=side):
            print(side, 'model OK', flush=True)
    check_gui()
    check_ros()
    print('PASS: GUI, both models, mock feedback, MIT subscribers and Vector services')
