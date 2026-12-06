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
- Repeated fields map to dynamic arrays (e.g. `int32[] values`).
- Fields marked `deprecated = true` are skipped.
"""
import argparse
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
    # Already an array; repeated bytes is rejected by validate_file().
    FieldDescriptorProto.TYPE_BYTES:
        'uint8[]',
}


def _ros_field_type(field, proto_type_to_ros_pkg):
    """Returns the ROS .msg type for a validated proto field."""
    is_repeated = field.label == FieldDescriptorProto.LABEL_REPEATED
    if field.type == FieldDescriptorProto.TYPE_MESSAGE:
        ros_pkg = proto_type_to_ros_pkg[field.type_name]
        msg_name = field.type_name.rsplit('.', 1)[-1]
        ros_type = f'{ros_pkg}/{msg_name}'
    elif field.type == FieldDescriptorProto.TYPE_ENUM:
        ros_type = 'int32'
    else:
        ros_type = _PROTO_TO_ROS_TYPE[field.type]
        if field.type == FieldDescriptorProto.TYPE_BYTES:
            return ros_type
    return ros_type + '[]' if is_repeated else ros_type


def _convert(file_proto, output_path, proto_source, proto_type_to_ros_pkg):
    """Validate and convert a FileDescriptorProto to a ROS .msg file."""
    message = proto_to_ros2.validate_file(file_proto, proto_source,
                                          proto_type_to_ros_pkg)
    fields = proto_to_ros2.active_fields(message)

    lines = [f'# Generated from proto source: {proto_source}', '']

    # Emit enum constants before fields, once per enum type, in order of use.
    message_fq_name = proto_to_ros2.fq_type_name(file_proto.package,
                                                 message.name)
    enums = {f'{message_fq_name}.{e.name}': e for e in message.enum_type}
    emitted_enums = set()
    for field in fields:
        if (field.type != FieldDescriptorProto.TYPE_ENUM or
                field.type_name in emitted_enums):
            continue
        enum_desc = enums[field.type_name]
        lines.append(f'# {enum_desc.name} constants')
        for ev in enum_desc.value:
            lines.append(f'int32 {ev.name}={ev.number}')
        lines.append('')
        emitted_enums.add(field.type_name)

    for field in fields:
        lines.append(
            f'{_ros_field_type(field, proto_type_to_ros_pkg)} {field.name}')

    with open(output_path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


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
