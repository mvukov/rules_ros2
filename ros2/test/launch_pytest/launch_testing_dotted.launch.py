"""Checks that launch_testing files named e.g. `foo.launch.py` work.

See pytest_pycollect_makemodule in //ros2:launch_test_plugin.py.
"""
import unittest

import launch
import launch_testing.actions
import launch_testing.markers


@launch_testing.markers.keep_alive
def generate_test_description():
    return launch.LaunchDescription([
        launch_testing.actions.ReadyToTest(),
    ]), {
        'answer': 42
    }


class TestDottedName(unittest.TestCase):

    def test_run_by_launch_testing(self, answer):
        # Only launch_testing passes `answer`, i.e. this fails if the file is
        # collected as a plain unittest file.
        self.assertEqual(answer, 42)
