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
#include <cinttypes>
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "protobuf_greeting_proto_ros_msgs/msg/greeting__protobuf.h"

// Subscribes to protobuf::Greeting protos, converted from the ROS messages on
// the wire.
class ProtoListener : public rclcpp::Node {
 public:
  ProtoListener() : Node("proto_listener") {
    subscription_ = create_subscription<protobuf::Greeting>(
        "greeting", 10, [this](const protobuf::Greeting& greeting) {
          RCLCPP_INFO(get_logger(), "I heard: '%s' #%" PRIu64 " (%s)",
                      greeting.text().c_str(), greeting.count(),
                      protobuf::Greeting::Mood_Name(greeting.mood()).c_str());
        });
  }

 private:
  rclcpp::Subscription<protobuf::Greeting>::SharedPtr subscription_;
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ProtoListener>());
  rclcpp::shutdown();
  return 0;
}
