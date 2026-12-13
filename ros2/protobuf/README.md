# Protobuf messages in ROS 2

This package provides Bazel rules that generate ROS 2 interface types and C++
type adapters from [Protocol Buffer](https://protobuf.dev/) message
definitions. With them, ROS 2 nodes can publish and subscribe to proto messages
directly.

## Rules

### `cpp_proto_ros2_converter_library`

Lets ROS 2 nodes publish and subscribe to proto messages directly. For each
proto message, the library generates a header that specializes
[`rclcpp::TypeAdapter`](https://github.com/ros2/rclcpp/blob/jazzy/rclcpp/include/rclcpp/type_adapter.hpp)
for the proto/ROS message pair, and makes the ROS message the implicit type of
the proto (`RCLCPP_USING_CUSTOM_TYPE_AS_ROS_MESSAGE_TYPE`). Publishers and
subscriptions can therefore use the proto type; the messages go over the wire
as the ROS message type:

```python
load("//ros2/protobuf:defs.bzl", "cpp_proto_ros2_converter_library")

cpp_proto_ros2_converter_library(
    name = "point_converters",
    deps = [":point_proto"],
)
```

```cpp
#include "src_foo_point_proto_ros_msgs/msg/point__protobuf.h"

auto publisher = node->create_publisher<foo::Point>("points", 10);
publisher->publish(point_proto);

auto subscription = node->create_subscription<foo::Point>(
    "points", 10, [](const foo::Point& point) { ... });
```

Subscribers that use the ROS message type receive the same messages.

The library also builds and links the ROS messages of the protos, so a
separate `cpp_proto_ros2_interface_library` target is not needed.

Each message's converters get their own header, next to the ROS message header
`<ros_package_name>/msg/<ros_file_name>.hpp`:

```
<ros_package_name>/msg/<ros_file_name>__protobuf.h
```

E.g. `src_foo_point_proto_ros_msgs/msg/point__protobuf.h` for `point.proto` in
`//src/foo:point_proto`.

The type adapters convert the messages with two functions, which can also be
called directly. They live in namespace `<ros_package_name>::msg::pb`:

```cpp
void ToRos(const MyProtoType& proto, MyRosType* ros);
void ToProto(const MyRosType& ros, MyProtoType* proto);
```

Both functions overwrite every field of the output message. Reusing an output
message across calls (e.g. in a subscription callback) therefore avoids
reallocating the buffers of strings, `bytes` and repeated fields.

### `//ros2/protobuf:builtin_interfaces`

A small C++ library with converters between proto well-known types and ROS 2
`builtin_interfaces`, for use in your own code. Like the generated converters,
they overwrite their output and live in the namespace of the ROS message
package:

```cpp
#include "ros2/protobuf/builtin_interfaces.h"

// google::protobuf::Timestamp <-> builtin_interfaces::msg::Time.
builtin_interfaces::msg::pb::ToProto(time, &timestamp);
builtin_interfaces::msg::pb::ToRos(timestamp, &time);

// google::protobuf::Duration <-> builtin_interfaces::msg::Duration.
builtin_interfaces::msg::pb::ToProto(ros_duration, &proto_duration);
builtin_interfaces::msg::pb::ToRos(proto_duration, &ros_duration);
```

`ToProto` is exact. ROS time and duration have 32-bit seconds, so `ToRos`
clamps the seconds of values outside of their range (timestamps before 1901 or
after 2038, durations longer than about 68 years). The duration converters also
translate between the sign conventions of negative durations: ROS borrows the
nanoseconds from the seconds (-1.7 s is `{sec: -2, nanosec: 3e8}`), proto
negates them (`{seconds: -1, nanos: -7e8}`).

### `cpp_proto_ros2_interface_library`

Runs the full pipeline (proto → `.msg` → ... → C++ code → compilation). Use
this rule when you need to include the generated message headers in your C++
code.

```python
load("//ros2/protobuf:defs.bzl", "cpp_proto_ros2_interface_library")

cpp_proto_ros2_interface_library(
    name = "cpp_point_msgs",
    deps = [":point_proto"],
)
```

Include path: `<ros_package_name>/msg/<ros_file_name>.hpp`, where
`<ros_file_name>` is the snake_case form of the message name (e.g.
`src_foo_point_proto_ros_msgs/msg/point.hpp` for `point.proto` in
`//src/foo:point_proto`).

### `proto_ros2_interface_library`

Generates one ROS 2 `.msg` file for each proto source in a single
`proto_library` dep. Use this rule when you need the generated `.msg` files as
input to other interface rules (`cpp_ros2_interface_library`,
`py_ros2_interface_library`, etc.).

```python
load("//ros2/protobuf:defs.bzl", "proto_ros2_interface_library")

proto_ros2_interface_library(
    name = "point_msgs",
    dep = ":point_proto",
)
```

## Naming conventions

For the message name, see "One message per file" in
[Limitations and constraints](#limitations-and-constraints).

The ROS package name is derived from the effective proto import path of the
first source file (respecting `strip_import_prefix`) and the target name:

```
<import_dir>_<target_name>_ros_msgs
```

where `<import_dir>` is the directory part of the proto file's import path
after `strip_import_prefix` is applied, with `/` and `-` replaced by `_`.
When the import path has no directory component the prefix is omitted.

For ordinary local targets (no `strip_import_prefix`) the import path
equals the Bazel package path, so the result is equivalent to:

```
<bazel_package_path>_<target_name>_ros_msgs
```

| Label                                    | `strip_import_prefix` | Generated ROS package                      |
| ---------------------------------------- | --------------------- | ------------------------------------------ |
| `//src/foo:perf_proto`                   | _(none)_              | `src_foo_perf_proto_ros_msgs`              |
| `//src/bar:perf_proto`                   | _(none)_              | `src_bar_perf_proto_ros_msgs`              |
| `//:root_proto`                          | _(none)_              | `root_proto_ros_msgs`                      |
| `@com_google_protobuf//:timestamp_proto` | `/src`                | `google_protobuf_timestamp_proto_ros_msgs` |

Targets at the repository root with no `strip_import_prefix` (empty import
directory) have no prefix.

Rationale: In a monorepo, multiple Bazel packages can independently define a
`proto_library` with the same short target name (e.g. `//src/foo:perf_proto`
and `//src/bar:perf_proto`). Using only the target name for the ROS package
would produce the same string for both, causing output file collisions when
both are consumed by the same build target. Basing the name on the import path
rather than the raw Bazel package path also ensures that `strip_import_prefix`
is respected: e.g. Google's well-known protos strip their `src/` prefix, so
the generated name starts with `google_protobuf_` rather than
`src_google_protobuf_`. This makes the ROS package name match the proto import
namespace that users actually write in their `.proto` files.

## Type mapping

| Proto type                    | ROS 2 type                     |
| ----------------------------- | ------------------------------ |
| `double`                      | `float64`                      |
| `float`                       | `float32`                      |
| `int32`, `sint32`, `sfixed32` | `int32`                        |
| `int64`, `sint64`, `sfixed64` | `int64`                        |
| `uint32`, `fixed32`           | `uint32`                       |
| `uint64`, `fixed64`           | `uint64`                       |
| `bool`                        | `bool`                         |
| `string`                      | `string`                       |
| `bytes`                       | `uint8[]`                      |
| `enum`                        | `int32` (with named constants) |
| `message`                     | `<ros_package>/MsgName`        |
| `repeated T`                  | `T[]`                          |

## Limitations and constraints

Both generators (`.msg` and C++ converters) run the same validation, so a proto
file is either accepted or rejected by both.

- **Package required.** Each `.proto` source must declare a `package`.
- **One message per file.** Each `.proto` source must define exactly one
  top-level message, and its name must be the PascalCase form of the filename
  stem (e.g. `point.proto` → `Point`).
- **No services.** Service definitions in a proto file cause a build error.
- **Nested message types** are not supported. All message types used as fields
  must be defined at the top level of their own proto file.
- **Enums.** Only enums defined **inside the message** (nested enum types) are
  supported. File-level enum definitions cause a build error. Cross-file enum
  references are not supported.
- **`oneof` fields** are not supported.
- **`map` fields** are not supported.
- **Group fields** are not supported.
- **`repeated bytes`** is not supported (`bytes` already maps to `uint8[]`;
  `repeated bytes` would require `uint8[][]`, which is not a valid ROS 2 type).
- **Deprecated fields.** Fields marked `deprecated = true` are silently skipped
  and do not appear in the generated `.msg` file. If all fields are deprecated,
  the generated `.msg` file has no fields, which ROS 2 supports.
- **Deprecated messages.** Messages marked `option deprecated = true;` are
  converted like any other message, and can be used as field types.
- **Deprecated enum values.** Enum values marked `deprecated = true` get no
  ROS constant. The converters translate enum values by name, and map
  deprecated values (and any value without a counterpart on the other side) to
  the enum's first (default) value. Hence the first value of an enum must not
  be deprecated; that is a build error.

## Alternatives

- [proto2ros](https://github.com/rai-opensource/proto2ros): generates ROS 2
  message definitions from proto message definitions, plus conversion functions
  in C++ and Python.
- [rosidl_typesupport_protobuf](https://github.com/eclipse-ecal/rosidl_typesupport_protobuf):
  the other direction. A ROS 2 typesupport that generates proto definitions
  from ROS 2 interfaces and uses Protobuf for serialization, plus type adapters
  for the generated proto types (e.g. `std_msgs::msg::pb::String`).
