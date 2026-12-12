// Copyright 2026 Milan Vukov
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include <chrono>
#include <cstdlib>
#include <future>
#include <memory>
#include <string>
#include <type_traits>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"

#include "ros2_test_protobuf_transform_proto_ros_msgs/msg/transform__protobuf.h"

namespace transform_msgs = ros2_test_protobuf_transform_proto_ros_msgs;

namespace {

using ProtoTransform = ros2::test::protobuf::Transform;
using RosTransform = transform_msgs::msg::Transform;

constexpr auto kTimeout = std::chrono::seconds(10);
constexpr auto kPublishPeriod = std::chrono::milliseconds(50);

ProtoTransform MakeProtoTransform() {
  ProtoTransform proto;
  proto.mutable_point()->set_x(1.0);
  proto.mutable_point()->set_label("hello");
  proto.mutable_point()->add_values(2.5f);
  return proto;
}

TEST(TestTypeAdapter, GivenProtoType_WhenImplicitAdapter_ExpectRosMessageType) {
  using Adapter = rclcpp::TypeAdapter<ProtoTransform>;
  static_assert(Adapter::is_specialized::value);
  static_assert(std::is_same_v<Adapter::custom_type, ProtoTransform>);
  static_assert(std::is_same_v<Adapter::ros_message_type, RosTransform>);
}

TEST(TestTypeAdapter, GivenProto_WhenConvertedBothWays_ExpectSameProto) {
  using Adapter = rclcpp::adapt_type<ProtoTransform>::as<RosTransform>;
  const ProtoTransform proto = MakeProtoTransform();

  RosTransform ros;
  Adapter::convert_to_ros_message(proto, ros);
  ProtoTransform result;
  Adapter::convert_to_custom(ros, result);

  EXPECT_DOUBLE_EQ(ros.point.x, 1.0);
  EXPECT_EQ(result.SerializeAsString(), proto.SerializeAsString());
}

// Publishes a proto periodically (to cope with discovery) and returns the
// first message received by a subscription of type Message.
template <typename Message>
Message PublishUntilReceived(const std::string& topic) {
  auto node = rclcpp::Node::make_shared("type_adapter_test_node");
  std::promise<Message> promise;
  auto future = promise.get_future();
  bool received = false;
  auto subscription = node->create_subscription<Message>(
      topic, 10, [&promise, &received](const Message& message) {
        if (!received) {
          received = true;
          promise.set_value(message);
        }
      });
  auto publisher = node->create_publisher<ProtoTransform>(topic, 10);
  auto timer = node->create_wall_timer(kPublishPeriod, [&publisher]() {
    publisher->publish(MakeProtoTransform());
  });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  EXPECT_EQ(executor.spin_until_future_complete(future, kTimeout),
            rclcpp::FutureReturnCode::SUCCESS);
  return future.get();
}

TEST(TestTypeAdapter,
     GivenProtoPublisherAndSubscription_WhenPublished_ExpectSameProto) {
  const ProtoTransform received =
      PublishUntilReceived<ProtoTransform>("proto_to_proto");
  EXPECT_EQ(received.SerializeAsString(),
            MakeProtoTransform().SerializeAsString());
}

TEST(TestTypeAdapter,
     GivenProtoPublisherAndRosSubscription_WhenPublished_ExpectRosMessage) {
  const RosTransform received =
      PublishUntilReceived<RosTransform>("proto_to_ros");
  EXPECT_DOUBLE_EQ(received.point.x, 1.0);
  EXPECT_EQ(received.point.label, "hello");
  ASSERT_EQ(received.point.values.size(), 1u);
  EXPECT_FLOAT_EQ(received.point.values[0], 2.5f);
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  if (!rclcpp::shutdown() || result) {
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
