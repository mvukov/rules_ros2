"""A pytest plugin that lets pytest drive ROS 2 launch files with tests.

It loads the launch_pytest and launch_testing pytest plugins, so it supports
both launch_pytest and launch_testing launch files.

launch_testing.pytest.hooks collects only launch files whose
generate_test_description is marked with @pytest.mark.launch_test (or
@pytest.mark.rostest), as a single pytest item for all test cases. Instead,
this plugin collects any file defining generate_test_description, and makes
a pytest item for each of its test cases, so that each test case gets its own
result (e.g. in the JUnit XML) and can be selected (e.g. via --test_filter).
All selected test cases of a test run are run in a single launch, as with
`launch_test`, by the first of them to run; the others report its results.

launch_testing_ros is imported eagerly: it also imports e.g. rclpy.node,
which launch files may rely on (as they did with the `launch_test` driver).

Launch files are often named e.g. `foo.launch.py`, see
pytest_pycollect_makemodule below for how these are supported.
"""
import pathlib
import shlex
import sys
import unittest

import launch_testing.loader
import launch_testing_ros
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
    module = LaunchTestModule.from_parent(parent=parent,
                                          path=pathlib.Path(path))
    for mark in getattr(entrypoint, 'pytestmark', []):
        module.add_marker(
            getattr(pytest.mark, mark.name).with_args(*mark.args,
                                                      **mark.kwargs))
    return module


class LaunchTestCaseError(Exception):
    """A test case failure, with the description reported by unittest."""


def _cases(test_suite):
    for test in test_suite:
        if isinstance(test, unittest.TestSuite):
            yield from _cases(test)
        else:
            yield test


def _select(test_suite, ids):
    selected = unittest.TestSuite(
        [case for case in _cases(test_suite) if case.id() in ids])
    # Don't drop test cases once run, as launch_testing.loader.TestRun does.
    selected._removeTestAtIndex = lambda *args, **kwargs: None
    return selected


class _LaunchTestRuns:
    """Runs the test runs of a launch file once, and holds the outcomes."""

    def __init__(self, test_runs):
        self.test_runs = test_runs
        self._outcomes = None
        self._error = None

    def outcome(self, item):
        if self._outcomes is None and self._error is None:
            ids = {
                i.case_id
                for i in item.session.items
                if isinstance(i, LaunchTestCase) and i.runs is self
            }
            try:
                self._outcomes = self._run(item.config, ids)
            except Exception as e:
                self._error = e
        if self._error is not None:
            raise self._error
        return self._outcomes.get(item.case_id,
                                  ('failed', 'The test case did not run.'))

    def _run(self, config, ids):
        test_runs = []
        for test_run in self.test_runs:
            run_ids = {case.id() for case in test_run.all_cases()}
            run_ids = run_ids or {str(test_run)}
            if run_ids.isdisjoint(ids):
                continue
            test_run.pre_shutdown_tests = _select(test_run.pre_shutdown_tests,
                                                  ids)
            test_run.post_shutdown_tests = _select(test_run.post_shutdown_tests,
                                                   ids)
            test_runs.append(test_run)

        runner = launch_testing_ros.LaunchTestRunner(
            test_runs=test_runs,
            launch_file_arguments=[
                arg for args in config.getoption('--launch-args')
                for arg in args
            ],
            debug=config.getoption('verbose'))
        runner.validate()
        results = runner.run()

        outcomes = {}
        for test_run in test_runs:
            result = results.get(test_run)
            if result is None:
                continue  # An earlier test run failed; this one didn't run.
            for case in result.testCases:
                outcomes[case.id()] = ('passed', None)
            for case, _ in result.expectedFailures:
                outcomes[case.id()] = ('xfailed', 'expected failure')
            for case in result.unexpectedSuccesses:
                outcomes[case.id()] = ('failed', 'Unexpected success')
            for case, reason in result.skipped:
                outcomes[case.id()] = ('skipped', reason)
            for case, description in result.failures + result.errors:
                outcomes[case.id()] = ('failed', description)
            if not any(True for _ in test_run.all_cases()):
                # A test run without test cases checks the launch only.
                outcomes[str(test_run)] = (('passed',
                                            None) if result.wasSuccessful() else
                                           ('failed', 'The launch failed.'))
        return outcomes


class LaunchTestModule(pytest.File):
    """A launch_testing launch file, with test cases grouped by class."""

    def collect(self):
        module = import_path(self.path,
                             root=self.config.rootpath,
                             consider_namespace_packages=False)
        runs = _LaunchTestRuns(
            launch_testing.loader.LoadTestsFromPythonModule(
                module, name=module.__name__))

        classes = {}
        for test_run in runs.test_runs:
            cases = list(test_run.all_cases())
            if not cases:
                # Still check that the launch itself succeeds.
                yield LaunchTestCase.from_parent(self,
                                                 name=str(test_run),
                                                 runs=runs,
                                                 case_id=str(test_run))
            for case in cases:
                classes.setdefault(type(case).__name__, []).append(case)

        for class_name, cases in classes.items():
            yield LaunchTestClass.from_parent(self,
                                              name=class_name,
                                              runs=runs,
                                              cases=cases)


class LaunchTestClass(pytest.Collector):
    """A unittest.TestCase class of a launch file."""

    def __init__(self, *, runs, cases, **kwargs):
        super().__init__(**kwargs)
        self.runs = runs
        self.cases = cases

    def collect(self):
        for case in self.cases:
            yield LaunchTestCase.from_parent(self,
                                             name=case._testMethodName,
                                             runs=self.runs,
                                             case_id=case.id())


class LaunchTestCase(pytest.Item):
    """A test case of a launch file."""

    def __init__(self, *, runs, case_id, **kwargs):
        super().__init__(**kwargs)
        self.runs = runs
        self.case_id = case_id

    def runtest(self):
        outcome, details = self.runs.outcome(self)
        if outcome == 'failed':
            raise LaunchTestCaseError(details)
        if outcome == 'skipped':
            pytest.skip(details)
        if outcome == 'xfailed':
            pytest.xfail(details)

    def repr_failure(self, excinfo):
        if isinstance(excinfo.value, LaunchTestCaseError):
            return str(excinfo.value)
        return super().repr_failure(excinfo)

    def reportinfo(self):
        return self.path, None, self.case_id
