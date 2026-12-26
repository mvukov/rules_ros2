[![CI](https://github.com/mvukov/rules_ros2/actions/workflows/main.yml/badge.svg?branch=main)](https://github.com/mvukov/rules_ros2/actions/workflows/main.yml)

# Bazel rules for ROS 2

This repo provides functionality to build and use ROS 2 with Bazel.

## Prerequisites

You will need to install Bazel, see [here](https://docs.bazel.build/versions/master/install.html).
Besides Bazel, you will need a C++ compiler with C++20 support and a Python 3 interpreter.

And no, you don't have to install any ROS 2 packages via `apt`.

The code is developed and tested on Ubuntu 24.04 with Python 3.12.

## What works?

Available features:

- Building of C++, Python and Rust nodes.
- C/C++/Python/Rust code generation for interfaces (messages, services and actions).
- Protobuf messages in ROS 2: ROS 2 interfaces and C++ type adapters generated
  from `proto_library` targets, so C++ nodes can publish and subscribe to proto
  messages directly. See [ros2/protobuf](ros2/protobuf/README.md).
- Defining ROS 2 deployments with `ros2_launch` Bazel macro.
- Defining ROS 2 tests with `ros2_test` Bazel macro.
- Defining ROS 2 plugins with `ros2_plugin` Bazel macro.
- Only CycloneDDS middleware can be used at the moment.
  - Zero copy transport via shared memory backend ([iceoryx](https://github.com/eclipse-iceoryx/iceoryx)) for CycloneDDS.
- Logging backends:
  - `spdlog` (default): `--@com_github_mvukov_rules_ros2//ros2:rcl_logging_impl=spdlog`
  - `syslog`: `--@com_github_mvukov_rules_ros2//ros2:rcl_logging_impl=syslog`
  - `noop`: `--@com_github_mvukov_rules_ros2//ros2:rcl_logging_impl=noop`
- Utilities:
  - [`foxglove_bridge`](https://github.com/foxglove/foxglove-sdk/tree/main/ros/src/foxglove_bridge) for visualization and debugging
  - `ros2_bag` for handling rosbags
  - `ros2_lifecycle` for handling node lifecycle
  - `ros2_node` for handling nodes
  - `ros2_param` for handling parameters
  - `ros2_service` for handling services
  - `ros2_topic` for handling topics
  - `xacro` for Xacro to URDF conversion

Please take a look at the [examples](examples) folder to get started.

ROS 2 packages are by default locked to versions from [release-lyrical-20260807](https://github.com/ros2/ros2/releases/tag/release-lyrical-20260807).

## Notes

> [!NOTE]
> Unlike ROS genmsg which refuses to generate code if the deps between
> interface targets are not set correctly, code generation for ROS 2 seems to not
> care about this. If the deps are not correctly set, you'll only see failures
> during compilation of the generated code.

> [!NOTE]
> If you want to use the legacy WORKSPACE-based Bazel workflow, go to the [feature/jazzy_workspace](https://github.com/mvukov/rules_ros2/tree/feature/jazzy_workspace) branch.

> [!NOTE]
> If you want to use ROS 2 Humble, go to the [feature/humble](https://github.com/mvukov/rules_ros2/tree/feature/humble) branch.

> [!NOTE]
> The [curl](https://registry.bazel.build/modules/curl) module from BCR is by
> default built with HTTP(S) support only. In ROS 2 Jazzy, `resource_retriever`
> uses curl to fetch `file://` and `package://` resources. For example,
> `foxglove_bridge` relies on it to serve assets (e.g. meshes) to Foxglove.
> To enable this, add the following to your `.bazelrc`:
>
> ```
> common --@curl//:http_only=false
> ```

## Support

Found a bug or have a feature request? Please open a [GitHub issue](https://github.com/mvukov/rules_ros2/issues).

For anything else, feel free to [reach out](https://www.linkedin.com/in/mvukov/).

## Alternatives

For alternative approaches, see:

- [`ApexAI/rules_ros`](https://github.com/ApexAI/rules_ros/)
- [`RobotLocomotion/drake-ros/bazel_ros2_rules`](https://github.com/RobotLocomotion/drake-ros/tree/main/bazel_ros2_rules/ros2#alternatives),
  which includes a brief analysis of this and other approaches.
