""" Defines ROS 2 testing functionality.
"""

load("@com_github_mvukov_rules_ros2//ros2:py_defs.bzl", "ros2_py_test")
load("@com_github_mvukov_rules_ros2//third_party:expand_template.bzl", "expand_template")
load("@rules_ros2_pip_deps//:requirements.bzl", "requirement")

def ros2_test(name, launch_file, nodes = None, deps = None, data = None, idl_deps = None, use_pytest = False, **kwargs):
    """ Defines a ROS 2 test.

    For lighter options, e.g. you don't need a launch file, please take a look at:
    * ros2_cpp_test in //ros2:cc_defs.bzl and
    * ros2_py_test in //ros2:py_defs.bzl

    Please make sure that --sandbox_default_allow_network=false is set in .bazelrc.
    On Linux, this runs each sandboxed test in its own network namespace, which isolates
    its DDS traffic from other tests. On top of that, the test is run via
    //ros2/domain_coordinator:run_test_isolated, which gives it a ROS_DOMAIN_ID unique among
    tests running at the same time; this matters if the network sandbox is not in effect
    (e.g. with the local strategy or the requires-network tag). A non-empty ROS_DOMAIN_ID,
    e.g. set via --test_env, is respected; setting DISABLE_ROS_ISOLATION disables this.

    Args:
        name: A unique target name.
        launch_file: A ros2test-compatible launch file.
        nodes: A list of ROS 2 nodes in the test target.
        deps: Additional Python deps that can be used by the launch file.
        data: Additional data that can be used by the launch file.
        idl_deps: Additional IDL deps that are used as runtime plugins.
        use_pytest: If true, use pytest as the test driver, run via pytest-bazel
            (https://github.com/aignas/pytest-bazel). This supports Bazel test features
            such as --test_filter and shard_count; pytest-bazel can be configured with
            PYTEST_BAZEL_* variables set via `env`.
        **kwargs: Forwarded to the underlying ros2_py_test; see
            https://bazel.build/reference/be/common-definitions#common-attributes-tests.
    """
    nodes = nodes or []
    data = data or []
    deps = deps or []
    if use_pytest:
        _ros2_launch_pytest_test(name, nodes, launch_file, deps, data, idl_deps, **kwargs)
    else:
        _ros2_launch_testing_test(name, nodes, launch_file, deps, data, idl_deps, **kwargs)

def _ros2_launch_testing_test(name, nodes, launch_file, deps, data, idl_deps, **kwargs):
    launch_py = "{}_launch_py".format(name)
    launch_script = launch_py + ".py"
    expand_template(
        name = launch_py,
        template = "@com_github_mvukov_rules_ros2//ros2:test.py.tpl",
        out = launch_script,
        substitutions = {
            "{launch_file}": "$(rootpath {})".format(launch_file),
        },
        data = [launch_file],
        testonly = True,
        tags = ["manual"],
    )

    ros2_py_test(
        name = name,
        srcs = [launch_py],
        main = launch_script,
        idl_deps = idl_deps,
        data = nodes + [launch_file] + data,
        deps = [
            "@ros2_launch//:launch_testing",
            "@ros2_launch_ros//:launch_testing_ros",
        ] + deps,
        **kwargs
    )

def _ros2_launch_pytest_test(name, nodes, launch_file, deps, data, idl_deps, **kwargs):
    launch_py = "{}_launch_py".format(name)
    launch_script = launch_py + ".py"
    expand_template(
        name = launch_py,
        template = "@com_github_mvukov_rules_ros2//ros2:pytest_wrapper.py.tpl",
        out = launch_script,
        substitutions = {
            "{launch_file}": "$(rootpath {})".format(launch_file),
        },
        data = [launch_file],
        testonly = True,
        tags = ["manual"],
    )

    ros2_py_test(
        name = name,
        srcs = [launch_py, launch_file],
        main = launch_script,
        idl_deps = idl_deps,
        data = nodes + data,
        deps = [
            "@ros2_launch//:launch_pytest",
            requirement("pytest"),
            requirement("pytest-bazel"),
        ] + deps,
        **kwargs
    )
