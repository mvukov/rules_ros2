"""A pytest plugin that lets pytest drive ROS 2 launch files with tests.

It loads the launch_pytest and launch_testing pytest plugins, so it supports
both launch_pytest and launch_testing launch files.

launch_testing.pytest.hooks only collects launch files whose
generate_test_description is marked with @pytest.mark.launch_test (or
@pytest.mark.rostest for launch_testing_ros). This plugin drops that
requirement: any file defining generate_test_description is collected as
a ROS launch test, just like `launch_test` would run it.

launch_testing_ros is imported eagerly: it also imports e.g. rclpy.node,
which launch files may rely on (as they did with the `launch_test` driver).
"""
import pathlib
import shlex

import launch_testing_ros  # noqa: F401
import pytest

pytest_plugins = [
    'launch_pytest.plugin',
    'launch_testing.pytest.hooks',
]


def pytest_load_initial_conftests(early_config, parser, args):
    # Bazel passes e.g. --test_arg="--launch-args a:=1 b:=2" as a single arg.
    args[:] = [
        split for arg in args for split in (
            shlex.split(arg) if arg.startswith('--launch-args ') else [arg])
    ]


def pytest_launch_collect_makemodule(path, parent, entrypoint):
    # Imported lazily: it imports launch_testing.pytest.hooks, which pytest
    # must import itself (via pytest_plugins) to apply assertion rewriting.
    import launch_testing_ros.pytest.hooks as pytest_hooks  # noqa: PLC0415
    module = pytest_hooks.LaunchROSTestModule.from_parent(
        parent=parent, path=pathlib.Path(path))
    for mark in getattr(entrypoint, 'pytestmark', []):
        module.add_marker(
            getattr(pytest.mark, mark.name).with_args(*mark.args,
                                                      **mark.kwargs))
    return module
