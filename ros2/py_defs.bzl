""" Defines commonly used Python macros.
"""

load("@bazel_skylib//rules:native_binary.bzl", "native_binary")
load("@com_github_mvukov_rules_ros2//ros2:ament.bzl", "sh_exec_launcher", "split_kwargs")
load("@rules_python//python:defs.bzl", "py_binary")
load("@rules_python//python:py_test.bzl", "py_test")
load("@rules_python//python/entry_points:py_console_script_binary.bzl", "py_console_script_binary")
load("@rules_ros2_pip_deps//:requirements.bzl", "requirement")
load("@rules_shell//shell:sh_binary.bzl", "sh_binary")
load("@rules_shell//shell:sh_test.bzl", "sh_test")

def _pytest_bazel_binary(name, srcs, main, binary_rule = py_binary, **kwargs):  # @unused
    """A binary running pytest via pytest-bazel; `srcs` and `main` are ignored."""
    py_console_script_binary(
        name = name,
        pkg = requirement("pytest-bazel"),
        script = "pytest_bazel",
        binary_rule = binary_rule,
        **kwargs
    )

def _rootpath(src):
    """Returns the runfiles path of the given source file label."""
    label = native.package_relative_label(src)
    path = label.package + "/" + label.name if label.package else label.name
    if label.repo_name:
        path = "../{}/{}".format(label.repo_name, path)
    return path

def _pytest_kwargs(srcs, kwargs):
    """Passes `srcs` to pytest: as data, and their paths as the first args."""
    kwargs["args"] = [_rootpath(src) for src in srcs] + kwargs.get("args", [])
    kwargs["data"] = srcs + kwargs.get("data", [])
    return kwargs

def _ros2_py_exec(target, name, srcs, main, set_up_ament, testonly, idl_deps, **kwargs):
    set_up_launcher = testonly or set_up_ament
    if set_up_launcher == False:
        target(name = name, srcs = srcs, main = main, **kwargs)
        return

    launcher_target_kwargs, binary_kwargs = split_kwargs(**kwargs)
    target_impl = name + "_impl"
    target(
        name = target_impl,
        srcs = srcs,
        main = main,
        tags = ["manual"],
        testonly = testonly,
        **binary_kwargs
    )

    target_impl_symlink = target_impl + "_symlink"
    native_binary(
        name = target_impl_symlink,
        src = target_impl,
        out = target_impl_symlink,
        testonly = testonly,
        tags = ["manual"],
    )

    launcher = "{}_launch".format(name)
    ament_setup_deps = [target_impl] if set_up_ament else None
    sh_exec_launcher(
        launcher,
        is_test = testonly,
        ament_setup_deps = ament_setup_deps,
        template = "@com_github_mvukov_rules_ros2//ros2:launch_exec.sh.tpl",
        substitutions = {
            "{entry_point}": "$(rootpath {})".format(target_impl_symlink),
        },
        tags = ["manual"],
        data = [target_impl_symlink],
        idl_deps = idl_deps,
        testonly = testonly,
    )

    sh_target = sh_test if testonly else sh_binary
    sh_target(
        name = name,
        srcs = [launcher],
        data = [target_impl_symlink],
        **launcher_target_kwargs
    )

def ros2_py_binary(name, srcs, main, set_up_ament = False, idl_deps = None, **kwargs):
    """ Defines a ROS 2 Python binary.

    Args:
        name: A unique target name.
        srcs: List of source files.
        main: Source file to use as entrypoint.
        set_up_ament: If true, sets up ament file tree for the binary target.
        idl_deps: Additional IDL deps that are used as runtime plugins.
        **kwargs: Forwarded to the underlying py_binary; see
            https://bazel.build/reference/be/common-definitions#common-attributes-binaries.
    """
    _ros2_py_exec(
        py_binary,
        name,
        srcs,
        main,
        set_up_ament,
        testonly = False,
        idl_deps = idl_deps,
        **kwargs
    )

def ros2_py_test(name, srcs, main = None, set_up_ament = True, idl_deps = None, **kwargs):
    """ Defines a ROS 2 Python test.

    By default, `srcs` are run by pytest via pytest-bazel
    (https://github.com/aignas/pytest-bazel), see pytest_test. If `main` is given,
    it is run as a plain Python script instead.

    Defaults ROS_HOME and ROS_LOG_DIR to $TEST_UNDECLARED_OUTPUTS_DIR (if set,
    otherwise to $TEST_TMPDIR, see https://bazel.build/reference/test-encyclopedia#initial-conditions)

    Please make sure that --sandbox_default_allow_network=false is set in .bazelrc.
    On Linux, this runs each sandboxed test in its own network namespace, which isolates
    its DDS traffic from other tests. On top of that, the test is run via
    //ros2/domain_coordinator:run_test_isolated, which gives it a ROS_DOMAIN_ID unique among
    tests running at the same time; this matters if the network sandbox is not in effect
    (e.g. with the local strategy or the requires-network tag). A non-empty ROS_DOMAIN_ID,
    e.g. set via --test_env, is respected; setting DISABLE_ROS_ISOLATION disables this.

    Args:
        name: A unique target name.
        srcs: List of source files; test files to be run by pytest if `main` is not given.
        main: Source file to use as entrypoint, instead of pytest.
        set_up_ament: If true, sets up ament file tree for the test target.
        idl_deps: Additional IDL deps that are used as runtime plugins.
        **kwargs: Forwarded to the underlying py_binary; see
            https://bazel.build/reference/be/common-definitions#common-attributes-tests.
    """
    if main:
        _ros2_py_exec(py_binary, name, srcs, main, set_up_ament, testonly = True, idl_deps = idl_deps, **kwargs)
        return
    _ros2_py_exec(
        _pytest_bazel_binary,
        name,
        srcs = [],
        main = None,
        set_up_ament = set_up_ament,
        testonly = True,
        idl_deps = idl_deps,
        **_pytest_kwargs(srcs, kwargs)
    )

def pytest_test(name, srcs, size = "small", **kwargs):
    """ Defines a Python test run by pytest via pytest-bazel.

    Use it for tests that don't need the ROS 2 setup (e.g. the ament index, ROS_HOME),
    otherwise use ros2_py_test. Test files don't need a main
    (`if __name__ == '__main__': ...`). pytest also runs unittest-based tests.

    Args:
        name: A unique target name.
        srcs: Test files to be run by pytest.
        size: The test size.
        **kwargs: Forwarded to the underlying py_test, e.g. deps, data and args
            (additional pytest args).
    """
    _pytest_bazel_binary(
        name = name,
        srcs = [],
        main = None,
        binary_rule = py_test,
        size = size,
        **_pytest_kwargs(srcs, kwargs)
    )

def ros2_py_exec(name, srcs, main, rule_impl, set_up_ament, testonly, idl_deps = None, **kwargs):
    """ Defines a ROS 2 Python target using a user-specified rule.

    Args:
        name: A unique target name.
        srcs: List of source files.
        main: Source file to use as entrypoint.
        rule_impl: The target rule to use (e.g., `py_binary`).
        testonly: Set to True if this is a test target; False otherwise.
        set_up_ament: If true, generate a launcher for the target which:
            * Sets AMENT_PREFIX_PATH to point to a generated ament file tree
            * Defaults ROS_HOME and ROS_LOG_DIR to $TEST_UNDECLARED_OUTPUTS_DIR (if set,
              otherwise to $TEST_TMPDIR, see https://bazel.build/reference/test-encyclopedia#initial-conditions)
        idl_deps: Additional IDL deps that are used as runtime plugins.
        **kwargs: Forwarded to `rule_impl`; see
            https://bazel.build/reference/be/common-definitions#common-attributes-tests.
    """
    _ros2_py_exec(
        target = rule_impl,
        name = name,
        srcs = srcs,
        main = main,
        set_up_ament = set_up_ament,
        testonly = testonly,
        idl_deps = idl_deps,
        **kwargs
    )
