@# Renders a ROS 2 .msg file from a validated proto message.
@#
@# Globals (see proto_to_ros2_msg.py):
@#   proto_source: Path of the proto file the message is generated from.
@#   enums: EnumDescriptorProtos used by the fields, in order of first use.
@#   fields: Non-deprecated FieldDescriptorProtos of the message.
@#   ros_field_type: Function mapping a field to its ROS .msg type.
@#   active_enum_values: Function returning the non-deprecated enum values.
# Generated from proto source: @(proto_source)

@[for enum in enums]@
# @(enum.name) constants
@[  for value in active_enum_values(enum)]@
int32 @(value.name)=@(value.number)
@[  end for]@

@[end for]@
@[for field in fields]@
@(ros_field_type(field)) @(field.name)
@[end for]@
