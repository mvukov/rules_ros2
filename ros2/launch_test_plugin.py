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

Launch files are often named e.g. `foo.launch.py`, see
pytest_pycollect_makemodule below for how these are supported.
"""
import pathlib
import shlex
import sys

import launch_testing_ros  # noqa: F401
import pytest
from _pytest.pathlib import import_path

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


@pytest.hookimpl(tryfirst=True)
def pytest_pycollect_makemodule(module_path, parent):
    """Makes files with dots in their names, e.g. `foo.launch.py`, importable.

    pytest's default import mode (`prepend`), which launch_testing's plugin
    always uses, imports `foo.launch.py` as module `foo.launch`, which fails as
    there is no package `foo`. Hence, import such a file in pytest's
    `importlib` mode, which supports any file name, and register the module as
    `foo.launch` too, so that later imports of the file find it.

    Returns None, so that the file is then collected as usual.
    """
    name = module_path.stem
    if '.' in name and name not in sys.modules:
        sys.modules[name] = import_path(module_path,
                                        mode='importlib',
                                        root=parent.config.rootpath,
                                        consider_namespace_packages=False)
    return None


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
