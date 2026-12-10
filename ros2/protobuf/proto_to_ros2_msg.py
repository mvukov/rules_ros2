# Copyright 2026 Milan Vukov
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#    http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Converts a proto file to a ROS .msg file.

The supported subset of proto is enforced by proto_to_ros2.validate_file(),
see ros2/protobuf/README.md for the full list of constraints. Mapping:
- Scalars map to the corresponding ROS primitive types; `bytes` maps to
  `uint8[]`.
- Message-type fields map to cross-package ROS references (e.g. `pkg/Type`).
  The caller must supply --dep_mapping for each imported proto.
- Enum fields map to int32, with the enum values emitted as named constants.
  Deprecated enum values are skipped.
- Repeated fields map to dynamic arrays (e.g. `int32[] values`).
- Repeated and `bytes` fields with a `(ros2.msg.array_size) = N` option map to
  sized containers: a `<NAME>_MAX_SIZE=N` constant, a fixed-size array
  (e.g. `int32[N] values`) and a `uint32 <name>_actual_size` field.
- Fields marked `deprecated = true` are skipped.
"""
import argparse
import functools
import os
import sys

from google.protobuf.descriptor_pb2 import FieldDescriptorProto

from ros2.protobuf import proto_to_ros2

# Mapping from proto scalar FieldDescriptorProto.Type to ROS .msg type.
_PROTO_TO_ROS_TYPE = {
    FieldDescriptorProto.TYPE_DOUBLE:
        'float64',
    FieldDescriptorProto.TYPE_FLOAT:
        'float32',
    FieldDescriptorProto.TYPE_INT32:
        'int32',
    FieldDescriptorProto.TYPE_INT64:
        'int64',
    FieldDescriptorProto.TYPE_UINT32:
        'uint32',
    FieldDescriptorProto.TYPE_UINT64:
        'uint64',
    FieldDescriptorProto.TYPE_SINT32:
        'int32',
    FieldDescriptorProto.TYPE_SINT64:
        'int64',
    FieldDescriptorProto.TYPE_FIXED32:
        'uint32',
    FieldDescriptorProto.TYPE_FIXED64:
        'uint64',
    FieldDescriptorProto.TYPE_SFIXED32:
        'int32',
    FieldDescriptorProto.TYPE_SFIXED64:
        'int64',
    FieldDescriptorProto.TYPE_BOOL:
        'bool',
    FieldDescriptorProto.TYPE_STRING:
        'string',
    # An array; repeated bytes is rejected by validate_file().
    FieldDescriptorProto.TYPE_BYTES:
        'uint8',
}


def _ros_field_type(field, proto_type_to_ros_pkg):
    """Returns the ROS .msg type for a validated proto field."""
    is_array = (field.label == FieldDescriptorProto.LABEL_REPEATED or
                field.type == FieldDescriptorProto.TYPE_BYTES)
    if field.type == FieldDescriptorProto.TYPE_MESSAGE:
        ros_pkg = proto_type_to_ros_pkg[field.type_name]
        msg_name = field.type_name.rsplit('.', 1)[-1]
        ros_type = f'{ros_pkg}/{msg_name}'
    elif field.type == FieldDescriptorProto.TYPE_ENUM:
        ros_type = 'int32'
    else:
        ros_type = _PROTO_TO_ROS_TYPE[field.type]
    if not is_array:
        return ros_type
    size = proto_to_ros2.array_size(field)
    return f'{ros_type}[{size}]' if size else f'{ros_type}[]'


def _used_enums(file_proto, message, fields):
    """Returns the message's enum types used by fields, in order of first use.
    """
    message_fq_name = proto_to_ros2.fq_type_name(file_proto.package,
                                                 message.name)
    enums = {f'{message_fq_name}.{e.name}': e for e in message.enum_type}
    used = {}
    for field in fields:
        if field.type == FieldDescriptorProto.TYPE_ENUM:
            used.setdefault(field.type_name, enums[field.type_name])
    return list(used.values())


def _convert(file_proto, output_path, proto_source, proto_type_to_ros_pkg):
    """Validate and convert a FileDescriptorProto to a ROS .msg file."""
    message = proto_to_ros2.validate_file(file_proto, proto_source,
                                          proto_type_to_ros_pkg)
    fields = proto_to_ros2.active_fields(message)
    proto_to_ros2.render_template(
        'message.msg.em',
        output_path,
        proto_source=proto_source,
        enums=_used_enums(file_proto, message, fields),
        fields=fields,
        ros_field_type=functools.partial(
            _ros_field_type, proto_type_to_ros_pkg=proto_type_to_ros_pkg),
        active_enum_values=proto_to_ros2.active_enum_values,
        array_size=proto_to_ros2.array_size,
    )


def main():
    parser = argparse.ArgumentParser(
        description='Convert a proto file to a ROS .msg file.')
    parser.add_argument(
        '--descriptor_set',
        required=True,
        help='Path to the binary FileDescriptorSet file.',
    )
    parser.add_argument(
        '--proto_source',
        required=True,
        help='Relative path of the proto source as stored in the descriptor.',
    )
    parser.add_argument(
        '--output',
        required=True,
        help='Path of the output .msg file to write.',
    )
    parser.add_argument(
        '--dep_mapping',
        action='append',
        default=[],
        metavar='PROTO_PATH:ROS_PACKAGE',
        help='Mapping from a dep proto file path to its ROS package name. '
        'May be repeated.',
    )
    parser.add_argument(
        '--dep_descriptor_set',
        action='append',
        default=[],
        metavar='PATH',
        help='Path to a dep binary FileDescriptorSet file. May be repeated.',
    )
    args = parser.parse_args()

    proto_set = proto_to_ros2.load_descriptor_set(args.descriptor_set)

    file_proto = proto_to_ros2.find_file_descriptor(proto_set,
                                                    args.proto_source)
    if file_proto is None:
        sys.exit(f'Error: could not find proto source "{args.proto_source}" in '
                 f'descriptor set "{args.descriptor_set}".')

    self_ros_package = os.path.basename(os.path.dirname(args.output))
    proto_type_to_ros_pkg = proto_to_ros2.build_proto_type_to_ros_pkg(
        proto_set, args.dep_descriptor_set, args.dep_mapping, self_ros_package)
    _convert(file_proto, args.output, args.proto_source, proto_type_to_ros_pkg)


if __name__ == '__main__':
    main()
