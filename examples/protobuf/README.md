# A protobuf example

Shows how ROS 2 nodes can publish and subscribe to
[Protocol Buffer](https://protobuf.dev/) messages directly. See
[ros2/protobuf](../../ros2/protobuf/README.md) for the rules used here.

The proto message `protobuf.Greeting` is defined in
[greeting.proto](greeting.proto). Its `cpp_proto_ros2_converter_library`
generates the ROS message `protobuf_greeting_proto_ros_msgs/msg/Greeting` and
an `rclcpp::TypeAdapter` between both. So the [talker](talker.cc) and the
[listener](listener.cc) create their publisher and subscription with the proto
type, while the ROS message goes over the wire.

To launch the talker and the listener, run

```sh
bazel run //protobuf
```

The ROS message is a regular ROS message. `py_proto_ros2_interface_library`
generates it for Python, so you can inspect the topic with

```sh
bazel run //protobuf:topic -- echo /greeting
```

and the [launch test](tests.py) subscribes to it from Python:

```sh
bazel test //protobuf:tests
```
