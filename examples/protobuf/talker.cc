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
#include <cinttypes>
#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

// Brings in the proto type protobuf::Greeting, the corresponding ROS message
// and the rclcpp::TypeAdapter between them.
#include "protobuf_greeting_proto_ros_msgs/msg/greeting__protobuf.h"

// Publishes protobuf::Greeting protos. On the wire they are the ROS message
// protobuf_greeting_proto_ros_msgs/msg/Greeting.
class ProtoTalker : public rclcpp::Node {
 public:
  ProtoTalker() : Node("proto_talker") {
    declare_parameter("callback_period_ms", 500);
    const auto callback_period_ms =
        get_parameter("callback_period_ms").as_int();

    publisher_ = create_publisher<protobuf::Greeting>("greeting", 10);
    timer_ = create_wall_timer(std::chrono::milliseconds(callback_period_ms),
                               [this]() { Publish(); });
  }

 private:
  void Publish() {
    protobuf::Greeting greeting;
    greeting.set_text("Hello, protobuf!");
    greeting.set_count(count_++);
    greeting.set_mood(count_ % 2 ? protobuf::Greeting::MOOD_HAPPY
                                 : protobuf::Greeting::MOOD_EXCITED);
    RCLCPP_INFO(get_logger(), "Publishing: '%s' #%" PRIu64 " (%s)",
                greeting.text().c_str(), greeting.count(),
                protobuf::Greeting::Mood_Name(greeting.mood()).c_str());
    publisher_->publish(greeting);
  }

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<protobuf::Greeting>::SharedPtr publisher_;
  uint64_t count_ = 0;
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ProtoTalker>());
  rclcpp::shutdown();
  return 0;
}
