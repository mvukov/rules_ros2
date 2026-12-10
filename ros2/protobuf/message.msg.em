@# Renders a ROS 2 .msg file from a validated proto message.
@#
@# Globals (see proto_to_ros2_msg.py):
@#   proto_source: Path of the proto file the message is generated from.
@#   enums: EnumDescriptorProtos used by the fields, in order of first use.
@#   fields: Non-deprecated FieldDescriptorProtos of the message.
@#   ros_field_type: Function mapping a field to its ROS .msg type.
@#   active_enum_values: Function returning the non-deprecated enum values.
@#   array_size: Function returning the (ros2.msg.array_size) of a field, or 0.
@#     A field with a size is a sized container: a capacity constant, a
@#     fixed-size array and the number of valid elements.
# Generated from proto source: @(proto_source)

@[for enum in enums]@
# @(enum.name) constants
@[  for value in active_enum_values(enum)]@
int32 @(value.name)=@(value.number)
@[  end for]@

@[end for]@
@[for field in fields]@
@[  if array_size(field)]@
uint32 @(field.name.upper())_MAX_SIZE=@(array_size(field))
@(ros_field_type(field)) @(field.name)
uint32 @(field.name)_actual_size
@[  else]@
@(ros_field_type(field)) @(field.name)
@[  end if]@
@[end for]@
