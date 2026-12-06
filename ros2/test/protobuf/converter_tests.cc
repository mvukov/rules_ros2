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
#include "gtest/gtest.h"

#include "ros2_test_protobuf_deprecated_enum_value_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_deprecated_field_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_point_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_transform_proto_ros_msgs/proto_converters.h"

namespace enum_value_msgs =
    ros2_test_protobuf_deprecated_enum_value_proto_ros_msgs;

namespace {

// ---------------------------------------------------------------------------
// Point converter tests
// ---------------------------------------------------------------------------

TEST(TestPointConverter, GivenProtoPoint_WhenToRos_ExpectSameFieldValues) {
  ros2::test::protobuf::Point proto;
  proto.set_x(1.0);
  proto.set_y(2.0);
  proto.set_z(3.0);
  proto.set_label("hello");
  proto.set_id(42);
  proto.set_valid(true);
  proto.add_values(1.5f);
  proto.add_values(2.5f);

  ros2_test_protobuf_point_proto_ros_msgs::msg::Point ros;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToRos(proto, &ros);

  EXPECT_DOUBLE_EQ(ros.x, 1.0);
  EXPECT_DOUBLE_EQ(ros.y, 2.0);
  EXPECT_DOUBLE_EQ(ros.z, 3.0);
  EXPECT_EQ(ros.label, "hello");
  EXPECT_EQ(ros.id, 42);
  EXPECT_EQ(ros.valid, true);
  ASSERT_EQ(ros.values.size(), 2u);
  EXPECT_FLOAT_EQ(ros.values[0], 1.5f);
  EXPECT_FLOAT_EQ(ros.values[1], 2.5f);
}

TEST(TestPointConverter, GivenRosPoint_WhenToProto_ExpectSameFieldValues) {
  ros2_test_protobuf_point_proto_ros_msgs::msg::Point ros;
  ros.x = 4.0;
  ros.y = 5.0;
  ros.z = 6.0;
  ros.label = "world";
  ros.id = -7;
  ros.valid = false;
  ros.values = {3.0f, 4.0f, 5.0f};

  ros2::test::protobuf::Point proto;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToProto(ros,
                                                                     &proto);

  EXPECT_DOUBLE_EQ(proto.x(), 4.0);
  EXPECT_DOUBLE_EQ(proto.y(), 5.0);
  EXPECT_DOUBLE_EQ(proto.z(), 6.0);
  EXPECT_EQ(proto.label(), "world");
  EXPECT_EQ(proto.id(), -7);
  EXPECT_EQ(proto.valid(), false);
  ASSERT_EQ(proto.values_size(), 3);
  EXPECT_FLOAT_EQ(proto.values(0), 3.0f);
  EXPECT_FLOAT_EQ(proto.values(1), 4.0f);
  EXPECT_FLOAT_EQ(proto.values(2), 5.0f);
}

TEST(TestPointConverter, GivenProtoPoint_WhenRoundTrip_ExpectSameProto) {
  ros2::test::protobuf::Point original;
  original.set_x(10.0);
  original.set_y(20.0);
  original.set_z(30.0);
  original.set_label("round");
  original.set_id(99);
  original.set_valid(true);
  original.add_values(0.1f);
  original.add_values(0.2f);

  ros2_test_protobuf_point_proto_ros_msgs::msg::Point ros;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToRos(original,
                                                                   &ros);
  ros2::test::protobuf::Point recovered;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToProto(
      ros, &recovered);

  EXPECT_EQ(original.SerializeAsString(), recovered.SerializeAsString());
}

// ---------------------------------------------------------------------------
// Transform converter tests
// ---------------------------------------------------------------------------

TEST(TestTransformConverter,
     GivenProtoTransform_WhenToRos_ExpectPointConverted) {
  ros2::test::protobuf::Transform proto;
  proto.mutable_point()->set_x(7.0);
  proto.mutable_point()->set_y(8.0);
  proto.mutable_point()->set_z(9.0);
  proto.mutable_point()->set_label("pt");
  proto.mutable_point()->set_id(1);
  proto.mutable_point()->set_valid(true);

  ros2_test_protobuf_transform_proto_ros_msgs::msg::Transform ros;
  ros2_test_protobuf_transform_proto_ros_msgs::proto_converters::ToRos(proto,
                                                                       &ros);

  EXPECT_DOUBLE_EQ(ros.point.x, 7.0);
  EXPECT_DOUBLE_EQ(ros.point.y, 8.0);
  EXPECT_DOUBLE_EQ(ros.point.z, 9.0);
  EXPECT_EQ(ros.point.label, "pt");
  EXPECT_EQ(ros.point.id, 1);
  EXPECT_EQ(ros.point.valid, true);
}

TEST(TestTransformConverter,
     GivenProtoTransform_WhenRoundTrip_ExpectSameProto) {
  ros2::test::protobuf::Transform original;
  original.mutable_point()->set_x(1.1);
  original.mutable_point()->set_y(2.2);
  original.mutable_point()->set_z(3.3);
  original.mutable_point()->set_label("trip");
  original.mutable_point()->set_id(5);
  original.mutable_point()->set_valid(false);
  original.mutable_point()->add_values(0.5f);

  ros2_test_protobuf_transform_proto_ros_msgs::msg::Transform ros;
  ros2_test_protobuf_transform_proto_ros_msgs::proto_converters::ToRos(original,
                                                                       &ros);
  ros2::test::protobuf::Transform recovered;
  ros2_test_protobuf_transform_proto_ros_msgs::proto_converters::ToProto(
      ros, &recovered);

  EXPECT_EQ(original.SerializeAsString(), recovered.SerializeAsString());
}

// ---------------------------------------------------------------------------
// DummyOne converter tests (exercises enum field conversion)
// ---------------------------------------------------------------------------

TEST(TestDummyOneConverter,
     GivenProtoEnumValue_WhenToRos_ExpectSameRosConstant) {
  ros2::test::protobuf::DummyOne proto;
  proto.set_color(ros2::test::protobuf::DummyOne::COLOR_RED);

  ros2_test_protobuf_point_proto_ros_msgs::msg::DummyOne ros;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToRos(proto, &ros);

  EXPECT_EQ(ros.color,
            ros2_test_protobuf_point_proto_ros_msgs::msg::DummyOne::COLOR_RED);
}

TEST(TestDummyOneConverter,
     GivenRosEnumConstant_WhenToProto_ExpectSameProtoValue) {
  ros2_test_protobuf_point_proto_ros_msgs::msg::DummyOne ros;
  ros.color =
      ros2_test_protobuf_point_proto_ros_msgs::msg::DummyOne::COLOR_GREEN;

  ros2::test::protobuf::DummyOne proto;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToProto(ros,
                                                                     &proto);

  EXPECT_EQ(proto.color(), ros2::test::protobuf::DummyOne::COLOR_GREEN);
}

TEST(TestDummyOneConverter, GivenProtoDummyOne_WhenRoundTrip_ExpectSameProto) {
  ros2::test::protobuf::DummyOne original;
  original.set_color(ros2::test::protobuf::DummyOne::COLOR_BLUE);

  ros2_test_protobuf_point_proto_ros_msgs::msg::DummyOne ros;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToRos(original,
                                                                   &ros);
  ros2::test::protobuf::DummyOne recovered;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToProto(
      ros, &recovered);

  EXPECT_EQ(original.SerializeAsString(), recovered.SerializeAsString());
}

// ---------------------------------------------------------------------------
// Event converter tests (exercises Timestamp and Duration conversion)
// ---------------------------------------------------------------------------

TEST(TestEventConverter,
     GivenProtoTimestampAndDuration_WhenToRos_ExpectSameSecondsAndNanos) {
  ros2::test::protobuf::Event proto;
  proto.mutable_stamp()->set_seconds(1234567890);
  proto.mutable_stamp()->set_nanos(500000000);
  proto.set_name("test_event");
  proto.mutable_duration()->set_seconds(60);
  proto.mutable_duration()->set_nanos(250000000);

  ros2_test_protobuf_point_proto_ros_msgs::msg::Event ros;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToRos(proto, &ros);

  EXPECT_EQ(ros.stamp.seconds, 1234567890);
  EXPECT_EQ(ros.stamp.nanos, 500000000);
  EXPECT_EQ(ros.name, "test_event");
  EXPECT_EQ(ros.duration.seconds, 60);
  EXPECT_EQ(ros.duration.nanos, 250000000);
}

TEST(TestEventConverter,
     GivenRosTimeAndDuration_WhenToProto_ExpectSameSecondsAndNanos) {
  ros2_test_protobuf_point_proto_ros_msgs::msg::Event ros;
  ros.stamp.seconds = 987654321;
  ros.stamp.nanos = 123456789;
  ros.name = "from_ros_event";
  ros.duration.seconds = 5;
  ros.duration.nanos = 0;

  ros2::test::protobuf::Event proto;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToProto(ros,
                                                                     &proto);

  EXPECT_EQ(proto.stamp().seconds(), 987654321);
  EXPECT_EQ(proto.stamp().nanos(), 123456789);
  EXPECT_EQ(proto.name(), "from_ros_event");
  EXPECT_EQ(proto.duration().seconds(), 5);
  EXPECT_EQ(proto.duration().nanos(), 0);
}

TEST(TestEventConverter, GivenProtoEvent_WhenRoundTrip_ExpectSameProto) {
  ros2::test::protobuf::Event original;
  original.mutable_stamp()->set_seconds(1000000000);
  original.mutable_stamp()->set_nanos(999999999);
  original.set_name("round_trip");
  original.mutable_duration()->set_seconds(3600);
  original.mutable_duration()->set_nanos(1);

  ros2_test_protobuf_point_proto_ros_msgs::msg::Event ros;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToRos(original,
                                                                   &ros);
  ros2::test::protobuf::Event recovered;
  ros2_test_protobuf_point_proto_ros_msgs::proto_converters::ToProto(
      ros, &recovered);

  EXPECT_EQ(original.SerializeAsString(), recovered.SerializeAsString());
}

// ---------------------------------------------------------------------------
// DeprecatedField converter tests (verifies deprecated fields are excluded)
// ---------------------------------------------------------------------------

TEST(TestDeprecatedFieldConverter,
     GivenProtoWithDeprecatedFieldUnset_WhenRoundTrip_ExpectSameProto) {
  ros2::test::protobuf::DeprecatedField original;
  original.set_active("round");
  original.set_keep_me(true);
  // legacy is left at its zero default; it is not touched by the converter.

  ros2_test_protobuf_deprecated_field_proto_ros_msgs::msg::DeprecatedField ros;
  ros2_test_protobuf_deprecated_field_proto_ros_msgs::proto_converters::ToRos(
      original, &ros);
  ros2::test::protobuf::DeprecatedField recovered;
  ros2_test_protobuf_deprecated_field_proto_ros_msgs::proto_converters::ToProto(
      ros, &recovered);

  EXPECT_EQ(original.SerializeAsString(), recovered.SerializeAsString());
}

// ---------------------------------------------------------------------------
// DeprecatedEnumValue converter tests (deprecated enum values have no ROS
// constant and are converted to the default value)
// ---------------------------------------------------------------------------

using ProtoDeprecatedEnumValue = ros2::test::protobuf::DeprecatedEnumValue;
using RosDeprecatedEnumValue = enum_value_msgs::msg::DeprecatedEnumValue;

// COLOR_GREEN (2) is deprecated; build it from its number to avoid using the
// [[deprecated]] constant.
constexpr ProtoDeprecatedEnumValue::Color kProtoColorGreen{2};

TEST(TestDeprecatedEnumValueConverter,
     GivenActiveValues_WhenToRos_ExpectSameRosConstants) {
  ProtoDeprecatedEnumValue proto;
  proto.set_color(ProtoDeprecatedEnumValue::COLOR_BLUE);
  proto.add_palette(ProtoDeprecatedEnumValue::COLOR_RED);
  proto.add_palette(ProtoDeprecatedEnumValue::COLOR_BLUE);

  RosDeprecatedEnumValue ros;
  enum_value_msgs::proto_converters::ToRos(proto, &ros);

  EXPECT_EQ(ros.color, RosDeprecatedEnumValue::COLOR_BLUE);
  EXPECT_EQ(ros.palette,
            (std::vector<int32_t>{RosDeprecatedEnumValue::COLOR_RED,
                                  RosDeprecatedEnumValue::COLOR_BLUE}));
}

TEST(TestDeprecatedEnumValueConverter,
     GivenDeprecatedValues_WhenToRos_ExpectDefaultRosConstant) {
  ProtoDeprecatedEnumValue proto;
  proto.set_color(kProtoColorGreen);
  proto.add_palette(ProtoDeprecatedEnumValue::COLOR_RED);
  proto.add_palette(kProtoColorGreen);

  RosDeprecatedEnumValue ros;
  enum_value_msgs::proto_converters::ToRos(proto, &ros);

  EXPECT_EQ(ros.color, RosDeprecatedEnumValue::COLOR_UNKNOWN);
  EXPECT_EQ(ros.palette,
            (std::vector<int32_t>{RosDeprecatedEnumValue::COLOR_RED,
                                  RosDeprecatedEnumValue::COLOR_UNKNOWN}));
}

TEST(TestDeprecatedEnumValueConverter,
     GivenActiveValues_WhenToProto_ExpectSameProtoValues) {
  RosDeprecatedEnumValue ros;
  ros.color = RosDeprecatedEnumValue::COLOR_RED;
  ros.palette = {RosDeprecatedEnumValue::COLOR_BLUE,
                 RosDeprecatedEnumValue::COLOR_UNKNOWN};

  ProtoDeprecatedEnumValue proto;
  enum_value_msgs::proto_converters::ToProto(ros, &proto);

  EXPECT_EQ(proto.color(), ProtoDeprecatedEnumValue::COLOR_RED);
  ASSERT_EQ(proto.palette_size(), 2);
  EXPECT_EQ(proto.palette(0), ProtoDeprecatedEnumValue::COLOR_BLUE);
  EXPECT_EQ(proto.palette(1), ProtoDeprecatedEnumValue::COLOR_UNKNOWN);
}

TEST(TestDeprecatedEnumValueConverter,
     GivenValuesWithoutRosConstant_WhenToProto_ExpectDefaultProtoValue) {
  RosDeprecatedEnumValue ros;
  ros.color = 2;  // Value of the deprecated COLOR_GREEN.
  ros.palette = {42, RosDeprecatedEnumValue::COLOR_RED};

  ProtoDeprecatedEnumValue proto;
  enum_value_msgs::proto_converters::ToProto(ros, &proto);

  EXPECT_EQ(proto.color(), ProtoDeprecatedEnumValue::COLOR_UNKNOWN);
  ASSERT_EQ(proto.palette_size(), 2);
  EXPECT_EQ(proto.palette(0), ProtoDeprecatedEnumValue::COLOR_UNKNOWN);
  EXPECT_EQ(proto.palette(1), ProtoDeprecatedEnumValue::COLOR_RED);
}

}  // namespace
