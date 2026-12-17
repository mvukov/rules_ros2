"""A pytest plugin that runs ROS 2 launch files with tests.

ros2_test (//ros2:test.bzl) runs pytest (via pytest-bazel) on one launch file
and loads this plugin with `-p ros2.launch_test_plugin`.

Background
==========
pytest works in two phases:
1. Collection: pytest turns each given file into a tree of "nodes": the file
   (a "module"), optionally grouping nodes (e.g. classes), and the tests
   ("items") as leaves. Each item has an ID, e.g.
   `path/tests.py::TestFoo::test_bar`, which is what reports (e.g. the JUnit
   XML) and test selection (-k, Bazel's --test_filter) refer to.
2. Run: pytest calls `runtest()` on each selected item, in order.
A plugin customizes this by implementing "hooks": functions with well-known
names, e.g. `pytest_addoption`, which pytest calls at certain points.

There are two kinds of ROS 2 launch files with tests:
* launch_pytest files: plain pytest tests using the `@launch_pytest.fixture`
  and `@pytest.mark.launch` decorators. The upstream launch_pytest plugin,
  which this plugin loads (see `pytest_plugins`), handles them.
* launch_testing files: a `generate_test_description()` function, which
  returns the launch description to start, and `unittest.TestCase` classes.
  This plugin handles them, as described below.

How launch_testing files are run
================================
A launch_testing file defines one or more "test runs": one by default, more if
`generate_test_description` is parametrized via `launch_testing.parametrize`.
For each test run, launch_testing:
1. starts the launch description,
2. runs the "active" test cases while the launched processes run,
3. shuts the launch down, and
4. runs the "post-shutdown" test cases (classes decorated with
   `@launch_testing.post_shutdown_test()`), e.g. to check exit codes.
So all test cases of a test run share one launch; they can't run on their own.

This plugin maps that to pytest as follows:
* Collection: for each file which defines `generate_test_description`,
  `pytest_pycollect_makemodule` returns a `LaunchTestModule` instead of a
  regular pytest module. Its children are a `LaunchTestClass` per
  `unittest.TestCase` class, each with a `LaunchTestCase` item per test
  method; e.g. `tests.py::TestFoo::test_bar`. This way each test case shows
  up on its own in the JUnit XML, and can be selected via --test_filter.
  A test run without test cases gets a single item, which checks that the
  launch itself succeeds.
* Run: all items of a file share a `_LaunchTestRuns` object. The first item
  to run makes it run the test runs, with only the selected test cases, via
  launch_testing_ros's `LaunchTestRunner` (as the `launch_test` command does),
  and keep the outcome of each test case. Each item then just reports its
  outcome. Hence, the first item's captured output covers the whole launch.
  As for timing, `pytest_runtest_makereport` reports the time of each test
  case as measured by launch_testing, as the `launch_test` command does in its
  JUnit XML; i.e. the time to start and shut down the launch isn't included.
* Reporting: a failed test case raises `LaunchTestCaseError` with the
  description from unittest. If the launch itself fails, e.g. a process dies
  before the active test cases finish, launch_testing fails every test case of
  that test run.

Launch arguments are given via `--launch-args name:=value ...`; see
`pytest_addoption` and `pytest_load_initial_conftests`.

Launch files are often named e.g. `foo.launch.py`; see `_import` for how such
files are supported.

Compared to upstream's launch_testing.pytest.hooks plugin, which this plugin
replaces, this plugin:
* collects any file defining `generate_test_description`;
  `@pytest.mark.launch_test` and `@pytest.mark.rostest` are accepted, but not
  required, and
* makes an item per test case, instead of a single item per file.

launch_testing_ros is imported eagerly: it also imports e.g. rclpy.node,
which launch files may rely on (as they did with the `launch_test` command).
"""
from __future__ import annotations

import os
import pathlib
import shlex
import sys
import types
import unittest
from collections.abc import Generator
from collections.abc import Iterable
from collections.abc import Iterator
from collections.abc import Set
from typing import Any
from typing import Literal
from typing import TYPE_CHECKING

import launch_testing.loader
import launch_testing_ros
import pytest
from _pytest.pathlib import import_path

if TYPE_CHECKING:
    from _pytest._code.code import TerminalRepr
    from _pytest._code.code import TracebackStyle

# The status of a test case, see _LaunchTestRuns.
_Status = Literal['passed', 'failed', 'skipped', 'xfailed']
# The (status, details, duration) of a test case, see _LaunchTestRuns.
_Outcome = tuple[_Status, str, float | None]

# Plugins which pytest loads along with this one.
pytest_plugins = ['launch_pytest.plugin']


def pytest_addoption(parser: pytest.Parser) -> None:
    """Adds --launch-args, as launch_testing's own plugin does.

    E.g. `--launch-args a:=1 b:=2` gives `[['a:=1', 'b:=2']]`.
    """
    parser.addoption('--launch-args',
                     action='append',
                     nargs='*',
                     default=[],
                     help='One or more launch arguments, e.g. name:=value')


def pytest_configure(config: pytest.Config) -> None:
    """Registers the markers of launch_testing, to avoid warnings."""
    for marker in ('launch_test', 'rostest'):
        config.addinivalue_line(
            'markers',
            f'{marker}: mark generate_test_description as a launch test '
            'entrypoint (optional)')


def pytest_load_initial_conftests(early_config: pytest.Config,
                                  parser: pytest.Parser,
                                  args: list[str]) -> None:
    """Splits e.g. `--launch-args a:=1 b:=2`, given as one arg, into args.

    Bazel passes e.g. --test_arg="--launch-args a:=1 b:=2" as a single arg.
    This hook runs before pytest parses `args`, so it can still change them.
    """
    args[:] = [
        split for arg in args for split in (
            shlex.split(arg) if arg.startswith('--launch-args ') else [arg])
    ]


def pytest_pycollect_makemodule(module_path: pathlib.Path,
                                parent: pytest.Collector) -> pytest.File | None:
    """Returns a LaunchTestModule for a launch_testing file, else None.

    pytest calls this for each Python file to collect; returning None lets
    pytest (and e.g. the launch_pytest plugin) collect the file as usual.
    """
    try:
        entrypoint = getattr(_import(module_path, parent.config),
                             'generate_test_description', None)
    except Exception:
        if '.' in module_path.stem:
            # pytest's own import of e.g. `foo.launch.py` would fail as
            # described in _import, hiding this error; so report it here.
            return ImportErrorFile.from_parent(
                parent,
                path=module_path,
                error=str(
                    pytest.ExceptionInfo.from_current().getrepr(style='short')))
        # Let pytest's default collection report the error.
        return None
    if entrypoint is None:
        return None
    module = LaunchTestModule.from_parent(parent, path=module_path)
    for mark in getattr(entrypoint, 'pytestmark', []):
        module.add_marker(
            getattr(pytest.mark, mark.name).with_args(*mark.args,
                                                      **mark.kwargs))
    return module


@pytest.hookimpl(wrapper=True)
def pytest_runtest_makereport(
    item: pytest.Item, call: pytest.CallInfo[None]
) -> Generator[None, pytest.TestReport, pytest.TestReport]:
    """Reports the time of a launch_testing test case as measured by it.

    pytest's duration of a LaunchTestCase item is the time its runtest() took,
    which for the first item includes the whole launch.
    """
    report = yield
    if (isinstance(item, LaunchTestCase) and report.when == 'call' and
            item.duration is not None):
        report.duration = item.duration
    return report


def _import(path: pathlib.Path, config: pytest.Config) -> types.ModuleType:
    """Imports a test file, also if it has dots in its name.

    pytest_pycollect_makemodule calls this for each file to collect, before
    pytest itself imports it (if it's not a launch_testing file).

    pytest's default import mode (`prepend`) imports e.g. `foo.launch.py` as
    module `foo.launch`, which fails as there is no package `foo`. Hence,
    import such a file in pytest's `importlib` mode, which supports any file
    name, and register the module as `foo.launch` too, so that pytest's own
    import of the file finds it.
    """
    name = path.stem
    if '.' not in name:
        return import_path(path,
                           root=config.rootpath,
                           consider_namespace_packages=False)
    if name not in sys.modules:
        sys.modules[name] = import_path(path,
                                        mode='importlib',
                                        root=config.rootpath,
                                        consider_namespace_packages=False)
    return sys.modules[name]


class ImportErrorFile(pytest.File):
    """A file which failed to import; reports the error on collection."""

    def __init__(self, *, error: str, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.error = error

    def collect(self) -> Iterable[pytest.Item | pytest.Collector]:
        raise self.CollectError(self.error)


class LaunchTestCaseError(Exception):
    """A test case failure, with the description reported by unittest."""


def _cases(test_suite: unittest.TestSuite) -> Iterator[unittest.TestCase]:
    """Yields the test cases of a (nested) unittest.TestSuite."""
    for test in test_suite:
        if isinstance(test, unittest.TestSuite):
            yield from _cases(test)
        else:
            yield test


def _select(test_suite: unittest.TestSuite,
            ids: Set[str]) -> unittest.TestSuite:
    """Returns a unittest.TestSuite of the test cases with the given IDs."""
    selected = unittest.TestSuite(
        [case for case in _cases(test_suite) if case.id() in ids])
    # Don't drop test cases once run, as launch_testing.loader.TestRun does.
    selected._removeTestAtIndex = (  # type: ignore[attr-defined]  # private
        lambda *args, **kwargs: None)
    return selected


class _LaunchTestRuns:
    """Runs the test runs of a launch file once, and holds the outcomes.

    Shared by all items of a launch file. An outcome is a tuple of
    `(status, details, duration)`, with status `passed`, `failed`, `skipped`
    or `xfailed`, details describing e.g. a failure (or empty), and the
    duration of the test case in seconds as measured by launch_testing (or
    None), keyed by the ID of the test case
    (`unittest.TestCase.id()`), or by the name of the test run for a test run
    without test cases.
    """

    def __init__(self, test_runs: list[launch_testing.loader.TestRun]) -> None:
        self.test_runs = test_runs
        self._outcomes: dict[str, _Outcome] | None = None
        self._error: Exception | None = None

    def outcome(self, item: LaunchTestCase) -> _Outcome:
        """Returns the outcome for an item, running the test runs if needed.

        Only the test cases of the items which pytest selected are run.
        """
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
        assert self._outcomes is not None
        return self._outcomes.get(
            item.case_id, ('failed', 'The test case did not run.', None))

    def _run(self, config: pytest.Config, ids: Set[str]) -> dict[str, _Outcome]:
        """Runs the test cases with the given IDs, and returns the outcomes."""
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

        # Map unittest's results to statuses; later ones take precedence, as
        # e.g. testCases has all test cases which were run, failed or not.
        durations: dict[str, float] = {}
        statuses: dict[str, tuple[_Status, str]] = {}
        for test_run in test_runs:
            result = results.get(test_run)
            if result is None:
                continue  # An earlier test run failed; this one didn't run.
            for case in result.testCases:
                statuses[case.id()] = ('passed', '')
            for case, _ in result.expectedFailures:
                statuses[case.id()] = ('xfailed', 'expected failure')
            for case in result.unexpectedSuccesses:
                statuses[case.id()] = ('failed', 'Unexpected success')
            for case, reason in result.skipped:
                statuses[case.id()] = ('skipped', reason)
            for case, description in result.failures + result.errors:
                statuses[case.id()] = ('failed', description)
            if not any(True for _ in test_run.all_cases()):
                # A test run without test cases checks the launch only.
                if result.wasSuccessful():
                    statuses[str(test_run)] = ('passed', '')
                else:
                    statuses[str(test_run)] = ('failed', 'The launch failed.')
            durations.update((case.id(), duration)
                             for case, duration in result.testTimes.items())

        return {
            case_id: (status, details, durations.get(case_id))
            for case_id, (status, details) in statuses.items()
        }


class LaunchTestModule(pytest.File):
    """A launch_testing launch file, with test cases grouped by class."""

    def collect(self) -> Iterator[pytest.Item | pytest.Collector]:
        module = _import(self.path, self.config)
        runs = _LaunchTestRuns(
            launch_testing.loader.LoadTestsFromPythonModule(
                module, name=module.__name__))

        classes: dict[str, list[unittest.TestCase]] = {}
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

    def __init__(self, *, runs: _LaunchTestRuns, cases: list[unittest.TestCase],
                 **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.runs = runs
        self.cases = cases

    def collect(self) -> Iterator[LaunchTestCase]:
        for case in self.cases:
            yield LaunchTestCase.from_parent(self,
                                             name=case._testMethodName,
                                             runs=self.runs,
                                             case_id=case.id())


class LaunchTestCase(pytest.Item):
    """A test case of a launch file."""

    def __init__(self, *, runs: _LaunchTestRuns, case_id: str,
                 **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.runs = runs
        self.case_id = case_id
        # As measured by launch_testing, see pytest_runtest_makereport.
        self.duration: float | None = None

    def runtest(self) -> None:
        outcome, details, self.duration = self.runs.outcome(self)
        if outcome == 'failed':
            raise LaunchTestCaseError(details)
        if outcome == 'skipped':
            pytest.skip(details)
        if outcome == 'xfailed':
            pytest.xfail(details)

    def repr_failure(
        self,
        excinfo: pytest.ExceptionInfo[BaseException],
        style: TracebackStyle | None = None,
    ) -> str | TerminalRepr:
        if isinstance(excinfo.value, LaunchTestCaseError):
            return str(excinfo.value)
        return super().repr_failure(excinfo, style)

    def reportinfo(self) -> tuple[os.PathLike[str] | str, int | None, str]:
        return self.path, None, self.case_id
