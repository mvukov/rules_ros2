""" Defines ROS 2 testing functionality.
"""

load("@com_github_mvukov_rules_ros2//ros2:py_defs.bzl", "ros2_py_test")
load("@com_github_mvukov_rules_ros2//third_party:expand_template.bzl", "expand_template")
load("@rules_ros2_pip_deps//:requirements.bzl", "requirement")

def ros2_test(name, launch_file, nodes = None, deps = None, data = None, idl_deps = None, **kwargs):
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

    Launch arguments are passed to the launch file via --launch-args, e.g.:
        bazel test //my:test --test_arg="--launch-args foo:=1 'bar:=hello world'"

    Args:
        name: A unique target name.
        launch_file: A launch file with tests, run by pytest via pytest-bazel
            (https://github.com/aignas/pytest-bazel). It can be either a
            launch_testing file (defining generate_test_description) or a
            launch_pytest file. pytest-bazel supports Bazel test features such as
            --test_filter and shard_count, and can be configured with
            PYTEST_BAZEL_* variables set via `env`.
        nodes: A list of ROS 2 nodes in the test target.
        deps: Additional Python deps that can be used by the launch file.
        data: Additional data that can be used by the launch file.
        idl_deps: Additional IDL deps that are used as runtime plugins.
        **kwargs: Forwarded to the underlying ros2_py_test; see
            https://bazel.build/reference/be/common-definitions#common-attributes-tests.
    """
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
        data = (nodes or []) + (data or []),
        deps = [
            "@com_github_mvukov_rules_ros2//ros2:launch_test_plugin",
            "@ros2_launch//:launch_pytest",
            "@ros2_launch//:launch_testing",
            "@ros2_launch_ros//:launch_testing_ros",
            requirement("pytest"),
            requirement("pytest-bazel"),
        ] + (deps or []),
        **kwargs
    )
