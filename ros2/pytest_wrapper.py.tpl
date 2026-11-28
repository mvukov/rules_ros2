import shlex
import sys

import pytest_bazel

LAUNCH_FILE = '{launch_file}'


def split_launch_args(arg):
    # Bazel passes e.g. --test_arg="--launch-args a:=1 b:=2" as a single arg.
    if arg.startswith('--launch-args '):
        return shlex.split(arg)
    return [arg]


if __name__ == '__main__':
    pytest_bazel.main([
        '-p', 'ros2.launch_test_plugin',
        # The launch file goes before user args, as e.g. `--launch-args` takes
        # all values that follow it.
        LAUNCH_FILE,
        *(split for arg in sys.argv[1:] for split in split_launch_args(arg)),
    ])
