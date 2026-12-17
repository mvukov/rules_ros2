"""Checks that launch files marked with @pytest.mark.launch_test work.

The marker isn't needed by ros2_test, but launch files written for colcon
have it; it must not trigger PytestUnknownMarkWarning.
"""
import unittest

import launch
import launch_testing.actions
import launch_testing.markers
import pytest


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return launch.LaunchDescription([launch_testing.actions.ReadyToTest()])


class TestActive(unittest.TestCase):

    def test_active(self):
        pass


@launch_testing.post_shutdown_test()
class TestAfterShutdown(unittest.TestCase):

    def test_after_shutdown(self):
        pass
