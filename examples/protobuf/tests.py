# Copyright 2026 Milan Vukov
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#    http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Tests that a Python node receives the protos as ROS messages."""
import time

import launch
import launch_pytest
import launch_ros.actions
import protobuf_greeting_proto_ros_msgs.msg as greeting_msgs
import pytest
import rclpy


@launch_pytest.fixture
def launch_description():
    talker = launch_ros.actions.Node(executable='protobuf/talker',
                                     parameters=[
                                         {
                                             'callback_period_ms': 10
                                         },
                                     ])
    return launch.LaunchDescription([
        talker,
        # Start tests right away - no need to wait for anything.
        launch_pytest.actions.ReadyToTest(),
    ])


@pytest.fixture
def node():
    rclpy.init()
    node = rclpy.create_node('test_proto_talker')
    yield node
    node.destroy_node()
    rclpy.shutdown()


@pytest.mark.launch(fixture=launch_description)
def test_talker_publishes_ros_messages(node):
    # The talker publishes protos; this node subscribes with the
    # corresponding ROS message type.
    msgs_rx = []
    node.create_subscription(greeting_msgs.Greeting, 'greeting', msgs_rx.append,
                             10)

    end_time = time.time() + 10
    while time.time() < end_time:
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(msgs_rx) > 2:
            break

    assert len(msgs_rx) > 2
    for msg in msgs_rx:
        assert msg.text == 'Hello, protobuf!'
        assert msg.mood in (greeting_msgs.Greeting.MOOD_HAPPY,
                            greeting_msgs.Greeting.MOOD_EXCITED)
    counts = [msg.count for msg in msgs_rx]
    assert counts == sorted(counts)
