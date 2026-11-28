import sys

import pytest_bazel

LAUNCH_FILE = '{launch_file}'

if __name__ == '__main__':
    pytest_bazel.main(['-p', 'launch_pytest.plugin', *sys.argv[1:], LAUNCH_FILE])
