"""Revo2 MANUS profile: discovery indices are independent of handedness."""
from pathlib import Path
from unittest.mock import Mock

import pytest
import rclpy
import yaml
from manus_ros2_msgs.msg import ManusGlove, ManusRawNode
from hand_input_adapters.manus_adapter_node import ManusHandAdapter


@pytest.mark.parametrize('mode', ['right', 'both'])
def test_revo2_discovery(mode):
    profile = Path(__file__).resolve().parents[3] / 'brainco_bringup/revo2_teleop_bringup/profiles/manus_revo2.yaml'
    topics = yaml.safe_load(profile.read_text())['input']['parameters']['discovery_topics']
    rclpy.init(args=['--ros-args', '-p', f'hand_mode:={mode}', '-p', f'discovery_topics:={topics}'])
    try:
        node = ManusHandAdapter()
        try:
            node.output_publishers = {side: Mock() for side in node.sides}
            callbacks = {sub.topic_name: sub.callback for sub in node.input_subscriptions}
            first = callbacks['/manus_glove_0']
            second = callbacks['/manus_glove_1']
            tip = ManusRawNode(node_id=4)
            first(ManusGlove(side='Right', glove_id=1))  # Invalid: must not lock the side.
            first(ManusGlove(side='Right', glove_id=2, raw_nodes=[tip]))
            second(ManusGlove(side='Left', glove_id=3, raw_nodes=[tip]))
            second(ManusGlove(side='Right', glove_id=4, raw_nodes=[tip]))
            second(ManusGlove(side='', glove_id=5, raw_nodes=[tip]))
            assert node.published == ({'right': 1} if mode == 'right' else {'right': 1, 'left': 1})
            assert node.glove_ids['right'] == 2
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()
