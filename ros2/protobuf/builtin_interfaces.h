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
//
// Converters between proto well-known types and ROS 2 builtin_interfaces.
// Like the generated converters (<pkg>::msg::pb), they live in the namespace
// of the ROS message package and overwrite their output.
#pragma once

#include "builtin_interfaces/msg/duration.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "google/protobuf/duration.pb.h"
#include "google/protobuf/timestamp.pb.h"

namespace builtin_interfaces::msg::pb {

// The converters expect valid inputs, as defined by the messages.

// google::protobuf::Timestamp <-> Time. Both define the nanoseconds as
// [0, 1e9).

// Converts a ROS time to a proto timestamp. Exact: the proto timestamp has
// 64-bit seconds.
void ToProto(const Time& ros, google::protobuf::Timestamp* proto);

// Converts a proto timestamp to a ROS time. ROS time has 32-bit seconds, so the
// seconds of timestamps outside of its range (before 1901 or after 2038) are
// clamped to it.
void ToRos(const google::protobuf::Timestamp& proto, Time* ros);

// google::protobuf::Duration <-> Duration. For negative durations, the ROS
// nanoseconds are positive, i.e. borrowed from the seconds, while the proto
// nanoseconds are negative: -1.7 s is {sec: -2, nanosec: 3e8} in ROS and
// {seconds: -1, nanos: -7e8} in proto. The converters translate between both.

// Converts a ROS duration to a proto duration. Exact: the proto duration has
// 64-bit seconds.
void ToProto(const Duration& ros, google::protobuf::Duration* proto);

// Converts a proto duration to a ROS duration. ROS duration has 32-bit
// seconds, so the seconds of durations outside of its range (about +-68 years)
// are clamped to it.
void ToRos(const google::protobuf::Duration& proto, Duration* ros);

}  // namespace builtin_interfaces::msg::pb
