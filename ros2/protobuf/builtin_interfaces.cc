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
#include "ros2/protobuf/builtin_interfaces.h"

#include <algorithm>
#include <cstdint>
#include <limits>

namespace builtin_interfaces::msg::pb {

namespace {

constexpr int32_t kNanosPerSecond = 1'000'000'000;

int32_t ClampToRosSeconds(int64_t seconds) {
  return static_cast<int32_t>(
      std::clamp<int64_t>(seconds, std::numeric_limits<int32_t>::min(),
                          std::numeric_limits<int32_t>::max()));
}

}  // namespace

void ToRos(const google::protobuf::Timestamp& proto, Time* ros) {
  ros->sec = ClampToRosSeconds(proto.seconds());
  ros->nanosec = static_cast<uint32_t>(proto.nanos());
}

void ToProto(const Time& ros, google::protobuf::Timestamp* proto) {
  proto->set_seconds(ros.sec);
  proto->set_nanos(static_cast<int32_t>(ros.nanosec));
}

void ToRos(const google::protobuf::Duration& proto, Duration* ros) {
  int64_t seconds = proto.seconds();
  int32_t nanos = proto.nanos();
  if (nanos < 0) {
    --seconds;
    nanos += kNanosPerSecond;
  }
  ros->sec = ClampToRosSeconds(seconds);
  ros->nanosec = static_cast<uint32_t>(nanos);
}

void ToProto(const Duration& ros, google::protobuf::Duration* proto) {
  int64_t seconds = ros.sec;
  auto nanos = static_cast<int32_t>(ros.nanosec);
  if (seconds < 0 && nanos > 0) {
    ++seconds;
    nanos -= kNanosPerSecond;
  }
  proto->set_seconds(seconds);
  proto->set_nanos(nanos);
}

}  // namespace builtin_interfaces::msg::pb
