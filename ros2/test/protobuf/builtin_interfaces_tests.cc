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

#include <cstdint>
#include <limits>

#include "gtest/gtest.h"

namespace {

using builtin_interfaces::msg::Duration;
using builtin_interfaces::msg::Time;
using builtin_interfaces::msg::pb::ToProto;
using builtin_interfaces::msg::pb::ToRos;
using ProtoDuration = google::protobuf::Duration;
using google::protobuf::Timestamp;

constexpr int32_t kMinSeconds = std::numeric_limits<int32_t>::min();
constexpr int32_t kMaxSeconds = std::numeric_limits<int32_t>::max();
constexpr uint32_t kMaxNanos = 999'999'999;

Timestamp MakeTimestamp(int64_t seconds, int32_t nanos) {
  Timestamp proto;
  proto.set_seconds(seconds);
  proto.set_nanos(nanos);
  return proto;
}

Time MakeTime(int32_t sec, uint32_t nanosec) {
  Time ros;
  ros.sec = sec;
  ros.nanosec = nanosec;
  return ros;
}

ProtoDuration MakeProtoDuration(int64_t seconds, int32_t nanos) {
  ProtoDuration proto;
  proto.set_seconds(seconds);
  proto.set_nanos(nanos);
  return proto;
}

Duration MakeDuration(int32_t sec, uint32_t nanosec) {
  Duration ros;
  ros.sec = sec;
  ros.nanosec = nanosec;
  return ros;
}

TEST(TestTimestampConverter, GivenTimestamp_WhenToRos_ExpectSameTime) {
  Time ros;
  ToRos(MakeTimestamp(1'700'000'000, 123'456'789), &ros);
  EXPECT_EQ(ros.sec, 1'700'000'000);
  EXPECT_EQ(ros.nanosec, 123'456'789u);
}

TEST(TestTimestampConverter, GivenTime_WhenToProto_ExpectSameTimestamp) {
  Timestamp proto;
  ToProto(MakeTime(-5, 7), &proto);
  EXPECT_EQ(proto.seconds(), -5);
  EXPECT_EQ(proto.nanos(), 7);
}

TEST(TestTimestampConverter, GivenTimestamp_WhenRoundTrip_ExpectSameTimestamp) {
  const Timestamp original = MakeTimestamp(kMinSeconds, kMaxNanos);
  Time ros;
  ToRos(original, &ros);
  Timestamp recovered;
  ToProto(ros, &recovered);
  EXPECT_EQ(recovered.SerializeAsString(), original.SerializeAsString());
}

TEST(TestTimestampConverter, GivenTimeLimits_WhenRoundTrip_ExpectSameTime) {
  for (const Time& original :
       {MakeTime(kMinSeconds, 0), MakeTime(kMaxSeconds, kMaxNanos)}) {
    Timestamp proto;
    ToProto(original, &proto);
    Time recovered;
    ToRos(proto, &recovered);
    EXPECT_EQ(recovered, original);
  }
}

TEST(TestTimestampConverter,
     GivenTimestampAfterRosRange_WhenToRos_ExpectSecondsClamped) {
  Time ros;
  ToRos(MakeTimestamp(int64_t{kMaxSeconds} + 1, 5), &ros);
  EXPECT_EQ(ros.sec, kMaxSeconds);
  EXPECT_EQ(ros.nanosec, 5u);

  ToRos(MakeTimestamp(std::numeric_limits<int64_t>::max(), 5), &ros);
  EXPECT_EQ(ros.sec, kMaxSeconds);
}

TEST(TestTimestampConverter,
     GivenTimestampBeforeRosRange_WhenToRos_ExpectSecondsClamped) {
  Time ros;
  ToRos(MakeTimestamp(int64_t{kMinSeconds} - 1, 5), &ros);
  EXPECT_EQ(ros.sec, kMinSeconds);
  EXPECT_EQ(ros.nanosec, 5u);

  ToRos(MakeTimestamp(std::numeric_limits<int64_t>::min(), 5), &ros);
  EXPECT_EQ(ros.sec, kMinSeconds);
}

TEST(TestTimestampConverter,
     GivenReusedOutputs_WhenConvertedAgain_ExpectOverwritten) {
  Time ros = MakeTime(1, 2);
  ToRos(Timestamp(), &ros);
  EXPECT_EQ(ros.sec, 0);
  EXPECT_EQ(ros.nanosec, 0u);

  Timestamp proto = MakeTimestamp(1, 2);
  ToProto(Time(), &proto);
  EXPECT_EQ(proto.seconds(), 0);
  EXPECT_EQ(proto.nanos(), 0);
}

TEST(TestDurationConverter,
     GivenPositiveDuration_WhenToProto_ExpectSameValues) {
  ProtoDuration proto;
  ToProto(MakeDuration(1, 700'000'000), &proto);
  EXPECT_EQ(proto.seconds(), 1);
  EXPECT_EQ(proto.nanos(), 700'000'000);
}

TEST(TestDurationConverter, GivenPositiveDuration_WhenToRos_ExpectSameValues) {
  Duration ros;
  ToRos(MakeProtoDuration(1, 700'000'000), &ros);
  EXPECT_EQ(ros.sec, 1);
  EXPECT_EQ(ros.nanosec, 700'000'000u);
}

// -1.7 s: {sec: -2, nanosec: 3e8} in ROS, {seconds: -1, nanos: -7e8} in proto.
TEST(TestDurationConverter,
     GivenNegativeDuration_WhenToProto_ExpectNegativeNanos) {
  ProtoDuration proto;
  ToProto(MakeDuration(-2, 300'000'000), &proto);
  EXPECT_EQ(proto.seconds(), -1);
  EXPECT_EQ(proto.nanos(), -700'000'000);
}

TEST(TestDurationConverter,
     GivenNegativeDuration_WhenToRos_ExpectBorrowedNanos) {
  Duration ros;
  ToRos(MakeProtoDuration(-1, -700'000'000), &ros);
  EXPECT_EQ(ros.sec, -2);
  EXPECT_EQ(ros.nanosec, 300'000'000u);
}

// -0.3 s: {sec: -1, nanosec: 7e8} in ROS, {seconds: 0, nanos: -3e8} in proto.
TEST(TestDurationConverter,
     GivenNegativeSubSecondDuration_WhenConverted_ExpectEquivalentValues) {
  ProtoDuration proto;
  ToProto(MakeDuration(-1, 700'000'000), &proto);
  EXPECT_EQ(proto.seconds(), 0);
  EXPECT_EQ(proto.nanos(), -300'000'000);

  Duration ros;
  ToRos(MakeProtoDuration(0, -300'000'000), &ros);
  EXPECT_EQ(ros.sec, -1);
  EXPECT_EQ(ros.nanosec, 700'000'000u);
}

TEST(TestDurationConverter,
     GivenWholeNegativeSeconds_WhenToProto_ExpectZeroNanos) {
  ProtoDuration proto;
  ToProto(MakeDuration(-3, 0), &proto);
  EXPECT_EQ(proto.seconds(), -3);
  EXPECT_EQ(proto.nanos(), 0);
}

TEST(TestDurationConverter, GivenDurations_WhenRoundTrip_ExpectSameDuration) {
  for (const Duration& original :
       {MakeDuration(0, 0), MakeDuration(-1, 1), MakeDuration(kMinSeconds, 0),
        MakeDuration(kMinSeconds, kMaxNanos),
        MakeDuration(kMaxSeconds, kMaxNanos)}) {
    ProtoDuration proto;
    ToProto(original, &proto);
    Duration recovered;
    ToRos(proto, &recovered);
    EXPECT_EQ(recovered, original);
  }
}

TEST(TestDurationConverter,
     GivenDurationOutsideRosRange_WhenToRos_ExpectSecondsClamped) {
  Duration ros;
  ToRos(MakeProtoDuration(int64_t{kMaxSeconds} + 1, 5), &ros);
  EXPECT_EQ(ros.sec, kMaxSeconds);
  EXPECT_EQ(ros.nanosec, 5u);

  ToRos(MakeProtoDuration(int64_t{kMinSeconds} - 1, -5), &ros);
  EXPECT_EQ(ros.sec, kMinSeconds);
  EXPECT_EQ(ros.nanosec, 999'999'995u);
}

TEST(TestDurationConverter,
     GivenReusedOutputs_WhenConvertedAgain_ExpectOverwritten) {
  Duration ros = MakeDuration(-1, 2);
  ToRos(ProtoDuration(), &ros);
  EXPECT_EQ(ros, Duration());

  ProtoDuration proto = MakeProtoDuration(-1, -2);
  ToProto(Duration(), &proto);
  EXPECT_EQ(proto.seconds(), 0);
  EXPECT_EQ(proto.nanos(), 0);
}

}  // namespace
