"""Checks that launch_pytest files named e.g. `foo.launch.py` work.

See pytest_pycollect_makemodule in //ros2:launch_test_plugin.py.
"""
import launch
import launch_pytest.tools
import pytest


@pytest.fixture
def hello_proc():
    return launch.actions.ExecuteProcess(
        cmd=['ros2/test/launch_pytest/hello'],
        output='screen',
    )


@launch_pytest.fixture
def launch_description(hello_proc):
    return launch.LaunchDescription(
        [hello_proc, launch_pytest.actions.ReadyToTest()])


@pytest.mark.launch(fixture=launch_description)
def test_run_by_launch_pytest(hello_proc, launch_context):
    launch_pytest.tools.wait_for_start_sync(launch_context,
                                            hello_proc,
                                            timeout=5)
