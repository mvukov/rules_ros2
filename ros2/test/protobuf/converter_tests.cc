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
#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "ros2_test_protobuf_all_fields_deprecated_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_deprecated_enum_value_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_deprecated_field_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_deprecated_message_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_point_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_repeated_fields_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_scalars_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_sized_array_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_sized_bytes_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_sized_enum_proto_ros_msgs/proto_converters.h"
#include "ros2_test_protobuf_transform_proto_ros_msgs/proto_converters.h"

namespace all_deprecated_msgs =
    ros2_test_protobuf_all_fields_deprecated_proto_ros_msgs;
namespace enum_value_msgs =
    ros2_test_protobuf_deprecated_enum_value_proto_ros_msgs;
namespace deprecated_message_msgs =
    ros2_test_protobuf_deprecated_message_proto_ros_msgs;
namespace repeated_msgs = ros2_test_protobuf_repeated_fields_proto_ros_msgs;
namespace scalars_msgs = ros2_test_protobuf_scalars_proto_ros_msgs;
namespace sized_array_msgs = ros2_test_protobuf_sized_array_proto_ros_msgs;
namespace sized_bytes_msgs = ros2_test_protobuf_sized_bytes_proto_ros_msgs;
namespace sized_enum_msgs = ros2_test_protobuf_sized_enum_proto_ros_msgs;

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
// Scalars converter tests (exercises every scalar type, including bytes)
// ---------------------------------------------------------------------------

ros2::test::protobuf::Scalars MakeProtoScalars() {
  ros2::test::protobuf::Scalars proto;
  proto.set_f_double(1.5);
  proto.set_f_float(2.5f);
  proto.set_f_int32(-3);
  proto.set_f_int64(-4'000'000'000);
  proto.set_f_uint32(5);
  proto.set_f_uint64(6'000'000'000);
  proto.set_f_sint32(-7);
  proto.set_f_sint64(-8);
  proto.set_f_fixed32(9);
  proto.set_f_fixed64(10);
  proto.set_f_sfixed32(-11);
  proto.set_f_sfixed64(-12);
  proto.set_f_bool(true);
  proto.set_f_string("text");
  // Includes a NUL and a byte above 0x7f to check binary-safe copying.
  proto.set_f_bytes(std::string("\x01\x00\xff", 3));
  return proto;
}

TEST(TestScalarsConverter, GivenProtoScalars_WhenToRos_ExpectSameFieldValues) {
  const auto proto = MakeProtoScalars();

  scalars_msgs::msg::Scalars ros;
  scalars_msgs::proto_converters::ToRos(proto, &ros);

  EXPECT_DOUBLE_EQ(ros.f_double, 1.5);
  EXPECT_FLOAT_EQ(ros.f_float, 2.5f);
  EXPECT_EQ(ros.f_int32, -3);
  EXPECT_EQ(ros.f_int64, -4'000'000'000);
  EXPECT_EQ(ros.f_uint32, 5u);
  EXPECT_EQ(ros.f_uint64, 6'000'000'000u);
  EXPECT_EQ(ros.f_sint32, -7);
  EXPECT_EQ(ros.f_sint64, -8);
  EXPECT_EQ(ros.f_fixed32, 9u);
  EXPECT_EQ(ros.f_fixed64, 10u);
  EXPECT_EQ(ros.f_sfixed32, -11);
  EXPECT_EQ(ros.f_sfixed64, -12);
  EXPECT_EQ(ros.f_bool, true);
  EXPECT_EQ(ros.f_string, "text");
  EXPECT_EQ(ros.f_bytes, (std::vector<uint8_t>{0x01, 0x00, 0xff}));
}

TEST(TestScalarsConverter, GivenRosBytes_WhenToProto_ExpectSameBytes) {
  scalars_msgs::msg::Scalars ros;
  ros.f_bytes = {0x00, 0x80, 0x7f};

  ros2::test::protobuf::Scalars proto;
  scalars_msgs::proto_converters::ToProto(ros, &proto);

  EXPECT_EQ(proto.f_bytes(), std::string("\x00\x80\x7f", 3));
}

TEST(TestScalarsConverter, GivenProtoScalars_WhenRoundTrip_ExpectSameProto) {
  const auto original = MakeProtoScalars();

  scalars_msgs::msg::Scalars ros;
  scalars_msgs::proto_converters::ToRos(original, &ros);
  ros2::test::protobuf::Scalars recovered;
  scalars_msgs::proto_converters::ToProto(ros, &recovered);

  EXPECT_EQ(original.SerializeAsString(), recovered.SerializeAsString());
}

TEST(TestScalarsConverter,
     GivenReusedOutputs_WhenConvertedAgain_ExpectSameAsFreshOutputs) {
  ros2::test::protobuf::Scalars second_proto;
  second_proto.set_f_bytes("\x02");

  scalars_msgs::msg::Scalars reused_ros;
  scalars_msgs::proto_converters::ToRos(MakeProtoScalars(), &reused_ros);
  scalars_msgs::proto_converters::ToRos(second_proto, &reused_ros);
  scalars_msgs::msg::Scalars fresh_ros;
  scalars_msgs::proto_converters::ToRos(second_proto, &fresh_ros);
  EXPECT_EQ(reused_ros, fresh_ros);

  ros2::test::protobuf::Scalars reused_proto = MakeProtoScalars();
  scalars_msgs::proto_converters::ToProto(fresh_ros, &reused_proto);
  EXPECT_EQ(reused_proto.SerializeAsString(), second_proto.SerializeAsString());
}

// ---------------------------------------------------------------------------
// RepeatedFields converter tests (exercises repeated scalars, strings and
// messages)
// ---------------------------------------------------------------------------

ros2::test::protobuf::RepeatedFields MakeProtoRepeatedFields() {
  ros2::test::protobuf::RepeatedFields proto;
  proto.add_values(1);
  proto.add_values(-2);
  proto.add_scores(0.5f);
  proto.add_labels("a");
  proto.add_labels("bc");
  auto* first = proto.add_points();
  first->set_x(1.0);
  first->set_label("first");
  first->add_values(0.25f);
  auto* second = proto.add_points();
  second->set_y(2.0);
  second->set_id(7);
  return proto;
}

TEST(TestRepeatedFieldsConverter,
     GivenProtoRepeatedFields_WhenToRos_ExpectSameElements) {
  const auto proto = MakeProtoRepeatedFields();

  repeated_msgs::msg::RepeatedFields ros;
  repeated_msgs::proto_converters::ToRos(proto, &ros);

  EXPECT_EQ(ros.values, (std::vector<int32_t>{1, -2}));
  EXPECT_EQ(ros.scores, (std::vector<float>{0.5f}));
  EXPECT_EQ(ros.labels, (std::vector<std::string>{"a", "bc"}));
  ASSERT_EQ(ros.points.size(), 2u);
  EXPECT_DOUBLE_EQ(ros.points[0].x, 1.0);
  EXPECT_EQ(ros.points[0].label, "first");
  EXPECT_EQ(ros.points[0].values, (std::vector<float>{0.25f}));
  EXPECT_DOUBLE_EQ(ros.points[1].y, 2.0);
  EXPECT_EQ(ros.points[1].id, 7);
}

TEST(TestRepeatedFieldsConverter,
     GivenRosRepeatedFields_WhenToProto_ExpectSameElements) {
  repeated_msgs::msg::RepeatedFields ros;
  ros.values = {3};
  ros.labels = {"x", "", "yz"};
  ros.points.resize(2);
  ros.points[0].z = 3.0;
  ros.points[1].valid = true;

  ros2::test::protobuf::RepeatedFields proto;
  repeated_msgs::proto_converters::ToProto(ros, &proto);

  ASSERT_EQ(proto.values_size(), 1);
  EXPECT_EQ(proto.values(0), 3);
  EXPECT_EQ(proto.scores_size(), 0);
  ASSERT_EQ(proto.labels_size(), 3);
  EXPECT_EQ(proto.labels(0), "x");
  EXPECT_EQ(proto.labels(1), "");
  EXPECT_EQ(proto.labels(2), "yz");
  ASSERT_EQ(proto.points_size(), 2);
  EXPECT_DOUBLE_EQ(proto.points(0).z(), 3.0);
  EXPECT_EQ(proto.points(1).valid(), true);
}

TEST(TestRepeatedFieldsConverter,
     GivenProtoRepeatedFields_WhenRoundTrip_ExpectSameProto) {
  const auto original = MakeProtoRepeatedFields();

  repeated_msgs::msg::RepeatedFields ros;
  repeated_msgs::proto_converters::ToRos(original, &ros);
  ros2::test::protobuf::RepeatedFields recovered;
  repeated_msgs::proto_converters::ToProto(ros, &recovered);

  EXPECT_EQ(original.SerializeAsString(), recovered.SerializeAsString());
}

TEST(TestRepeatedFieldsConverter,
     GivenReusedOutputs_WhenConvertedAgain_ExpectSameAsFreshOutputs) {
  // Fewer elements than MakeProtoRepeatedFields(), so leftovers would show.
  ros2::test::protobuf::RepeatedFields second_proto;
  second_proto.add_labels("z");
  second_proto.add_points()->set_z(5.0);

  repeated_msgs::msg::RepeatedFields reused_ros;
  repeated_msgs::proto_converters::ToRos(MakeProtoRepeatedFields(),
                                         &reused_ros);
  repeated_msgs::proto_converters::ToRos(second_proto, &reused_ros);
  repeated_msgs::msg::RepeatedFields fresh_ros;
  repeated_msgs::proto_converters::ToRos(second_proto, &fresh_ros);
  EXPECT_EQ(reused_ros, fresh_ros);

  ros2::test::protobuf::RepeatedFields reused_proto = MakeProtoRepeatedFields();
  repeated_msgs::proto_converters::ToProto(fresh_ros, &reused_proto);
  EXPECT_EQ(reused_proto.SerializeAsString(), second_proto.SerializeAsString());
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

TEST(TestDeprecatedEnumValueConverter,
     GivenReusedOutputs_WhenConvertedAgain_ExpectSameAsFreshOutputs) {
  ProtoDeprecatedEnumValue first_proto;
  first_proto.add_palette(ProtoDeprecatedEnumValue::COLOR_RED);
  first_proto.add_palette(ProtoDeprecatedEnumValue::COLOR_BLUE);
  ProtoDeprecatedEnumValue second_proto;
  second_proto.add_palette(ProtoDeprecatedEnumValue::COLOR_BLUE);

  RosDeprecatedEnumValue reused_ros;
  enum_value_msgs::proto_converters::ToRos(first_proto, &reused_ros);
  enum_value_msgs::proto_converters::ToRos(second_proto, &reused_ros);
  RosDeprecatedEnumValue fresh_ros;
  enum_value_msgs::proto_converters::ToRos(second_proto, &fresh_ros);
  EXPECT_EQ(reused_ros, fresh_ros);

  ProtoDeprecatedEnumValue reused_proto = first_proto;
  enum_value_msgs::proto_converters::ToProto(fresh_ros, &reused_proto);
  EXPECT_EQ(reused_proto.SerializeAsString(), second_proto.SerializeAsString());
}

// ---------------------------------------------------------------------------
// AllFieldsDeprecated converter tests (the ROS message has no fields)
// ---------------------------------------------------------------------------

TEST(TestAllFieldsDeprecatedConverter,
     GivenProtoWithDeprecatedField_WhenRoundTrip_ExpectEmptyProto) {
  ros2::test::protobuf::AllFieldsDeprecated original;
  original.GetReflection()->SetInt32(
      &original, original.GetDescriptor()->FindFieldByName("legacy"), 5);

  all_deprecated_msgs::msg::AllFieldsDeprecated ros;
  all_deprecated_msgs::proto_converters::ToRos(original, &ros);
  ros2::test::protobuf::AllFieldsDeprecated recovered;
  all_deprecated_msgs::proto_converters::ToProto(ros, &recovered);

  EXPECT_EQ(recovered.ByteSizeLong(), 0u);
}

// ---------------------------------------------------------------------------
// DeprecatedMessage converter tests (deprecated messages are converted like
// any other message)
// ---------------------------------------------------------------------------

TEST(TestDeprecatedMessageConverter,
     GivenProtoHolder_WhenToRos_ExpectDeprecatedMessagesConverted) {
  ros2::test::protobuf::DeprecatedMessageHolder proto;
  proto.mutable_message()->set_value(1);
  proto.add_messages()->set_value(2);
  proto.add_messages()->set_value(3);

  deprecated_message_msgs::msg::DeprecatedMessageHolder ros;
  deprecated_message_msgs::proto_converters::ToRos(proto, &ros);

  EXPECT_EQ(ros.message.value, 1);
  ASSERT_EQ(ros.messages.size(), 2u);
  EXPECT_EQ(ros.messages[0].value, 2);
  EXPECT_EQ(ros.messages[1].value, 3);
}

TEST(TestDeprecatedMessageConverter,
     GivenProtoHolder_WhenRoundTrip_ExpectSameProto) {
  ros2::test::protobuf::DeprecatedMessageHolder original;
  original.mutable_message()->set_value(4);
  original.add_messages()->set_value(5);

  deprecated_message_msgs::msg::DeprecatedMessageHolder ros;
  deprecated_message_msgs::proto_converters::ToRos(original, &ros);
  ros2::test::protobuf::DeprecatedMessageHolder recovered;
  deprecated_message_msgs::proto_converters::ToProto(ros, &recovered);

  EXPECT_EQ(original.SerializeAsString(), recovered.SerializeAsString());
}

// ---------------------------------------------------------------------------
// SizedBytes converter tests (bytes as a sized container: uint8[32] hash)
// ---------------------------------------------------------------------------

using ProtoSizedBytes = ros2::test::protobuf::SizedBytes;
using RosSizedBytes = sized_bytes_msgs::msg::SizedBytes;

TEST(TestSizedBytesConverter,
     GivenFewerElementsThanCapacity_WhenToRos_ExpectActualSizeAndDefaultTail) {
  ProtoSizedBytes proto;
  proto.set_hash(std::string("\x01\x00\xff", 3));

  RosSizedBytes ros;
  ros.hash.fill(0xaa);
  sized_bytes_msgs::proto_converters::ToRos(proto, &ros);

  ASSERT_EQ(ros.hash_actual_size, 3u);
  EXPECT_EQ(ros.hash[0], 0x01);
  EXPECT_EQ(ros.hash[1], 0x00);
  EXPECT_EQ(ros.hash[2], 0xff);
  for (std::size_t i = 3; i < ros.hash.size(); ++i) {
    EXPECT_EQ(ros.hash[i], 0) << "at index " << i;
  }
}

TEST(TestSizedBytesConverter,
     GivenMoreElementsThanCapacity_WhenToRos_ExpectClampedToCapacity) {
  ProtoSizedBytes proto;
  proto.set_hash(std::string(RosSizedBytes::HASH_MAX_SIZE + 5, '\x07'));

  RosSizedBytes ros;
  sized_bytes_msgs::proto_converters::ToRos(proto, &ros);

  EXPECT_EQ(ros.hash_actual_size, RosSizedBytes::HASH_MAX_SIZE);
  for (const uint8_t b : ros.hash) {
    EXPECT_EQ(b, 0x07);
  }
}

TEST(TestSizedBytesConverter,
     GivenActualSizeAboveCapacity_WhenToProto_ExpectClampedToCapacity) {
  RosSizedBytes ros;
  ros.hash.fill(0x09);
  ros.hash_actual_size = RosSizedBytes::HASH_MAX_SIZE + 1;

  ProtoSizedBytes proto;
  sized_bytes_msgs::proto_converters::ToProto(ros, &proto);

  EXPECT_EQ(proto.hash(), std::string(RosSizedBytes::HASH_MAX_SIZE, '\x09'));
}

TEST(TestSizedBytesConverter, GivenProto_WhenRoundTrip_ExpectSameProto) {
  ProtoSizedBytes original;
  original.set_hash(std::string("\x10\x20\x30", 3));
  original.set_raw(std::string("\x00\x01", 2));

  RosSizedBytes ros;
  sized_bytes_msgs::proto_converters::ToRos(original, &ros);
  ProtoSizedBytes recovered;
  sized_bytes_msgs::proto_converters::ToProto(ros, &recovered);

  EXPECT_EQ(original.SerializeAsString(), recovered.SerializeAsString());
}

TEST(TestSizedBytesConverter,
     GivenReusedOutputs_WhenConvertedAgain_ExpectSameAsFreshOutputs) {
  ProtoSizedBytes first_proto;
  first_proto.set_hash(std::string(RosSizedBytes::HASH_MAX_SIZE, '\x01'));
  ProtoSizedBytes second_proto;
  second_proto.set_hash("\x02");

  RosSizedBytes reused_ros;
  sized_bytes_msgs::proto_converters::ToRos(first_proto, &reused_ros);
  sized_bytes_msgs::proto_converters::ToRos(second_proto, &reused_ros);
  RosSizedBytes fresh_ros;
  sized_bytes_msgs::proto_converters::ToRos(second_proto, &fresh_ros);
  EXPECT_EQ(reused_ros, fresh_ros);

  ProtoSizedBytes reused_proto = first_proto;
  sized_bytes_msgs::proto_converters::ToProto(fresh_ros, &reused_proto);
  EXPECT_EQ(reused_proto.SerializeAsString(), second_proto.SerializeAsString());
}

// ---------------------------------------------------------------------------
// SizedArray converter tests (repeated scalar, string and message fields as
// sized containers)
// ---------------------------------------------------------------------------

using ProtoSizedArray = ros2::test::protobuf::SizedArray;
using RosSizedArray = sized_array_msgs::msg::SizedArray;

TEST(TestSizedArrayConverter,
     GivenFewerElementsThanCapacity_WhenToRos_ExpectActualSizeAndDefaultTail) {
  ProtoSizedArray proto;
  proto.add_coords(1.5f);
  proto.add_names("a");
  proto.add_pts()->set_label("p");

  RosSizedArray ros;
  ros.coords.fill(9.0f);
  ros.names.fill("stale");
  ros.pts[1].label = "stale";
  sized_array_msgs::proto_converters::ToRos(proto, &ros);

  ASSERT_EQ(ros.coords_actual_size, 1u);
  EXPECT_EQ(ros.coords, (std::array<float, 3>{1.5f, 0.0f, 0.0f}));
  ASSERT_EQ(ros.names_actual_size, 1u);
  EXPECT_EQ(ros.names, (std::array<std::string, 2>{"a", ""}));
  ASSERT_EQ(ros.pts_actual_size, 1u);
  EXPECT_EQ(ros.pts[0].label, "p");
  for (std::size_t i = 1; i < ros.pts.size(); ++i) {
    EXPECT_EQ(ros.pts[i], RosSizedArray::_pts_type::value_type{})
        << "at index " << i;
  }
}

TEST(TestSizedArrayConverter,
     GivenMoreElementsThanCapacity_WhenToRos_ExpectClampedToCapacity) {
  ProtoSizedArray proto;
  for (int i = 0; i < 5; ++i) {
    proto.add_coords(static_cast<float>(i));
    proto.add_names(std::to_string(i));
    proto.add_pts()->set_id(i);
  }

  RosSizedArray ros;
  sized_array_msgs::proto_converters::ToRos(proto, &ros);

  EXPECT_EQ(ros.coords_actual_size, RosSizedArray::COORDS_MAX_SIZE);
  EXPECT_EQ(ros.coords, (std::array<float, 3>{0.0f, 1.0f, 2.0f}));
  EXPECT_EQ(ros.names_actual_size, RosSizedArray::NAMES_MAX_SIZE);
  EXPECT_EQ(ros.names, (std::array<std::string, 2>{"0", "1"}));
  EXPECT_EQ(ros.pts_actual_size, RosSizedArray::PTS_MAX_SIZE);
  for (std::size_t i = 0; i < ros.pts.size(); ++i) {
    EXPECT_EQ(ros.pts[i].id, static_cast<int32_t>(i));
  }
}

TEST(TestSizedArrayConverter,
     GivenActualSizeAboveCapacity_WhenToProto_ExpectClampedToCapacity) {
  RosSizedArray ros;
  ros.coords = {1.0f, 2.0f, 3.0f};
  ros.coords_actual_size = 100;
  ros.names = {"x", "y"};
  ros.names_actual_size = 100;
  ros.pts_actual_size = 100;

  ProtoSizedArray proto;
  sized_array_msgs::proto_converters::ToProto(ros, &proto);

  ASSERT_EQ(proto.coords_size(), 3);
  EXPECT_FLOAT_EQ(proto.coords(2), 3.0f);
  ASSERT_EQ(proto.names_size(), 2);
  EXPECT_EQ(proto.names(1), "y");
  EXPECT_EQ(proto.pts_size(), 4);
}

TEST(TestSizedArrayConverter, GivenProto_WhenRoundTrip_ExpectSameProto) {
  ProtoSizedArray original;
  original.add_coords(1.0f);
  original.add_coords(2.0f);
  original.add_dynamic(3.0f);
  original.add_names("n");
  original.add_pts()->set_x(4.0);

  RosSizedArray ros;
  sized_array_msgs::proto_converters::ToRos(original, &ros);
  ProtoSizedArray recovered;
  sized_array_msgs::proto_converters::ToProto(ros, &recovered);

  EXPECT_EQ(original.SerializeAsString(), recovered.SerializeAsString());
}

TEST(TestSizedArrayConverter,
     GivenReusedOutputs_WhenConvertedAgain_ExpectSameAsFreshOutputs) {
  ProtoSizedArray first_proto;
  for (int i = 0; i < 4; ++i) {
    first_proto.add_coords(1.0f);
    first_proto.add_names("first");
    first_proto.add_pts()->set_label("first");
  }
  ProtoSizedArray second_proto;
  second_proto.add_coords(2.0f);
  second_proto.add_names("second");
  second_proto.add_pts()->set_label("second");

  RosSizedArray reused_ros;
  sized_array_msgs::proto_converters::ToRos(first_proto, &reused_ros);
  sized_array_msgs::proto_converters::ToRos(second_proto, &reused_ros);
  RosSizedArray fresh_ros;
  sized_array_msgs::proto_converters::ToRos(second_proto, &fresh_ros);
  EXPECT_EQ(reused_ros, fresh_ros);

  ProtoSizedArray reused_proto = first_proto;
  sized_array_msgs::proto_converters::ToProto(fresh_ros, &reused_proto);
  EXPECT_EQ(reused_proto.SerializeAsString(), second_proto.SerializeAsString());
}

// ---------------------------------------------------------------------------
// SizedEnum converter tests (repeated enum as a sized container)
// ---------------------------------------------------------------------------

using ProtoSizedEnum = ros2::test::protobuf::SizedEnum;
using RosSizedEnum = sized_enum_msgs::msg::SizedEnum;

// KIND_B (2) is deprecated; build it from its number to avoid using the
// [[deprecated]] constant.
constexpr ProtoSizedEnum::Kind kProtoKindB{2};

TEST(TestSizedEnumConverter,
     GivenFewerElementsThanCapacity_WhenToRos_ExpectActualSizeAndDefaultTail) {
  ProtoSizedEnum proto;
  proto.add_kinds(ProtoSizedEnum::KIND_A);

  RosSizedEnum ros;
  ros.kinds.fill(RosSizedEnum::KIND_A);
  sized_enum_msgs::proto_converters::ToRos(proto, &ros);

  ASSERT_EQ(ros.kinds_actual_size, 1u);
  EXPECT_EQ(ros.kinds, (std::array<int32_t, 4>{
                           RosSizedEnum::KIND_A, RosSizedEnum::KIND_NONE,
                           RosSizedEnum::KIND_NONE, RosSizedEnum::KIND_NONE}));
}

TEST(TestSizedEnumConverter,
     GivenDeprecatedValue_WhenToRos_ExpectDefaultRosConstant) {
  ProtoSizedEnum proto;
  proto.add_kinds(kProtoKindB);
  proto.add_kinds(ProtoSizedEnum::KIND_A);

  RosSizedEnum ros;
  sized_enum_msgs::proto_converters::ToRos(proto, &ros);

  ASSERT_EQ(ros.kinds_actual_size, 2u);
  EXPECT_EQ(ros.kinds[0], RosSizedEnum::KIND_NONE);
  EXPECT_EQ(ros.kinds[1], RosSizedEnum::KIND_A);
}

TEST(TestSizedEnumConverter,
     GivenMoreElementsThanCapacity_WhenToRos_ExpectClampedToCapacity) {
  ProtoSizedEnum proto;
  for (int i = 0; i < 6; ++i) {
    proto.add_kinds(ProtoSizedEnum::KIND_A);
  }

  RosSizedEnum ros;
  sized_enum_msgs::proto_converters::ToRos(proto, &ros);

  EXPECT_EQ(ros.kinds_actual_size, RosSizedEnum::KINDS_MAX_SIZE);
  for (const int32_t kind : ros.kinds) {
    EXPECT_EQ(kind, RosSizedEnum::KIND_A);
  }
}

TEST(TestSizedEnumConverter,
     GivenActualSizeAboveCapacity_WhenToProto_ExpectClampedToCapacity) {
  RosSizedEnum ros;
  ros.kinds.fill(RosSizedEnum::KIND_A);
  ros.kinds_actual_size = 100;

  ProtoSizedEnum proto;
  sized_enum_msgs::proto_converters::ToProto(ros, &proto);

  ASSERT_EQ(proto.kinds_size(), 4);
  for (const int kind : proto.kinds()) {
    EXPECT_EQ(kind, ProtoSizedEnum::KIND_A);
  }
}

TEST(TestSizedEnumConverter, GivenProto_WhenRoundTrip_ExpectSameProto) {
  ProtoSizedEnum original;
  original.add_kinds(ProtoSizedEnum::KIND_A);
  original.add_kinds(ProtoSizedEnum::KIND_NONE);

  RosSizedEnum ros;
  sized_enum_msgs::proto_converters::ToRos(original, &ros);
  ProtoSizedEnum recovered;
  sized_enum_msgs::proto_converters::ToProto(ros, &recovered);

  EXPECT_EQ(original.SerializeAsString(), recovered.SerializeAsString());
}

TEST(TestSizedEnumConverter,
     GivenReusedOutputs_WhenConvertedAgain_ExpectSameAsFreshOutputs) {
  ProtoSizedEnum first_proto;
  for (int i = 0; i < 4; ++i) {
    first_proto.add_kinds(ProtoSizedEnum::KIND_A);
  }
  ProtoSizedEnum second_proto;
  second_proto.add_kinds(ProtoSizedEnum::KIND_NONE);

  RosSizedEnum reused_ros;
  sized_enum_msgs::proto_converters::ToRos(first_proto, &reused_ros);
  sized_enum_msgs::proto_converters::ToRos(second_proto, &reused_ros);
  RosSizedEnum fresh_ros;
  sized_enum_msgs::proto_converters::ToRos(second_proto, &fresh_ros);
  EXPECT_EQ(reused_ros, fresh_ros);

  ProtoSizedEnum reused_proto = first_proto;
  sized_enum_msgs::proto_converters::ToProto(fresh_ros, &reused_proto);
  EXPECT_EQ(reused_proto.SerializeAsString(), second_proto.SerializeAsString());
}

}  // namespace
