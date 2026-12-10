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
"""Generates C++ proto<->ROS converter header and source from a proto file.

For each proto message the tool emits two free functions in namespace
``<ros_package_name>::proto_converters``:

  void ToRos(const <ProtoType>& proto, <RosType>* ros);
  void ToProto(const <RosType>& ros, <ProtoType>* proto);

The supported subset of proto is enforced by proto_to_ros2.validate_file(),
the same check proto_to_ros2_msg.py runs, so both tools accept exactly the
same proto files; see ros2/protobuf/README.md for the constraints.
Message-type fields call the converters of the ROS package that defines them,
so each imported proto needs a --dep_mapping entry. Enum fields are cast
to/from int32_t. Fields marked `deprecated = true` are skipped.
"""
import argparse
import re
import sys
import typing

from google.protobuf.descriptor_pb2 import FieldDescriptorProto

from ros2.protobuf import proto_to_ros2

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _to_snake_case(name):
    """Converts CamelCase to snake_case (mirrors rosidl_cmake convention)."""
    s1 = re.sub('(.)([A-Z][a-z]+)', r'\1_\2', name)
    s2 = re.sub('([a-z0-9])([A-Z])', r'\1_\2', s1)
    return s2.lower()


def _proto_package_to_ns(package):
    """Converts 'a.b.c' → 'a::b::c'."""
    return package.replace('.', '::')


# ---------------------------------------------------------------------------
# Template data
# ---------------------------------------------------------------------------

_FIELD_KINDS = {
    FieldDescriptorProto.TYPE_ENUM: 'enum',
    FieldDescriptorProto.TYPE_BYTES: 'bytes',
    FieldDescriptorProto.TYPE_STRING: 'string',
    FieldDescriptorProto.TYPE_MESSAGE: 'message',
}


class _Enum(typing.NamedTuple):
    """A proto enum as seen by proto_converters.cc.em.

    The converters map values by name with a switch: deprecated values have no
    ROS constant, so a plain cast would produce values unknown to ROS.
    """
    # C++ type of the proto enum, e.g. 'pkg::Msg::Kind'.
    proto_type: str
    # Names of the generated conversion functions.
    to_ros_fn: str
    to_proto_fn: str
    # Non-deprecated value names, at most one per number (enum aliases).
    values: list[str]
    # Value that deprecated and unknown values are converted to.
    default_value: str


class _Field(typing.NamedTuple):
    """A message field as seen by proto_converters.cc.em."""
    name: str
    # One of 'enum', 'bytes', 'string', 'message' or 'scalar' (numbers, bool).
    kind: str
    repeated: bool
    # The field's enum; enum fields only.
    enum: _Enum | None = None
    # ROS package of the referenced message type; message fields only.
    ros_package: str | None = None
    # The (ros2.msg.array_size) of the field, or 0 for a dynamic array. Sized
    # fields are T[N] arrays with an `<name>_actual_size` field in ROS.
    array_size: int = 0

    @property
    def converters_ns(self):
        """Namespace of the converters for the referenced message type."""
        return f'{self.ros_package}::proto_converters'


class _Message(typing.NamedTuple):
    """A proto message as seen by the proto_converters.*.em templates."""
    proto_type: str
    ros_type: str
    proto_include: str
    ros_include: str
    # Enums used by the fields, in order of first use.
    enums: list[_Enum]
    fields: list[_Field]


def _enum(message, proto_type, enum_type):
    values = {}
    for value in proto_to_ros2.active_enum_values(enum_type):
        values.setdefault(value.number, value.name)
    fn_prefix = f'{message.name}{enum_type.name}'
    return _Enum(
        proto_type=f'{proto_type}::{enum_type.name}',
        to_ros_fn=f'{fn_prefix}ToRos',
        to_proto_fn=f'{fn_prefix}ToProto',
        values=list(values.values()),
        default_value=enum_type.value[0].name,
    )


def _fields(message, proto_type, proto_type_to_ros_pkg):
    """Returns the template data of the non-deprecated fields of a message.

    Returns (enums, fields), where enums are the enums used by the fields.
    """
    enum_types = {
        f'.{proto_type.replace("::", ".")}.{e.name}': e
        for e in message.enum_type
    }
    enums = {}
    fields = []
    for field in proto_to_ros2.active_fields(message):
        kind = _FIELD_KINDS.get(field.type, 'scalar')
        enum = None
        ros_package = None
        if kind == 'enum':
            if field.type_name not in enums:
                enums[field.type_name] = _enum(message, proto_type,
                                               enum_types[field.type_name])
            enum = enums[field.type_name]
        elif kind == 'message':
            ros_package = proto_type_to_ros_pkg[field.type_name]
        fields.append(
            _Field(
                name=field.name,
                kind=kind,
                repeated=field.label == FieldDescriptorProto.LABEL_REPEATED,
                enum=enum,
                ros_package=ros_package,
                array_size=proto_to_ros2.array_size(field),
            ))
    return list(enums.values()), fields


# ---------------------------------------------------------------------------
# Main conversion logic
# ---------------------------------------------------------------------------


def _convert(descriptor_set, proto_sources, ros_package_name,
             proto_type_to_ros_pkg, output_header, output_source):
    """Generate converter .h and .cc for all proto sources in the descriptor."""
    messages = []
    for proto_source in proto_sources:
        file_proto = proto_to_ros2.find_file_descriptor(descriptor_set,
                                                        proto_source)
        if file_proto is None:
            sys.exit(f'Error: could not find proto source "{proto_source}" in '
                     f'the descriptor set.')

        message = proto_to_ros2.validate_file(file_proto, proto_source,
                                              proto_type_to_ros_pkg)
        proto_type = (f'{_proto_package_to_ns(file_proto.package)}'
                      f'::{message.name}')
        enums, fields = _fields(message, proto_type, proto_type_to_ros_pkg)
        messages.append(
            _Message(
                proto_type=proto_type,
                ros_type=f'{ros_package_name}::msg::{message.name}',
                proto_include=file_proto.name[:-len('.proto')] + '.pb.h',
                ros_include=(f'{ros_package_name}/msg/'
                             f'{_to_snake_case(message.name)}.hpp'),
                enums=enums,
                fields=fields,
            ))

    # Converters of other ROS packages called by the message fields.
    dep_converter_includes = sorted({
        f'{field.ros_package}/proto_converters.h' for msg in messages
        for field in msg.fields
        if field.kind == 'message' and field.ros_package != ros_package_name
    })

    proto_to_ros2.render_template(
        'proto_converters.h.em',
        output_header,
        ros_package_name=ros_package_name,
        messages=messages,
    )
    proto_to_ros2.render_template(
        'proto_converters.cc.em',
        output_source,
        ros_package_name=ros_package_name,
        dep_converter_includes=dep_converter_includes,
        messages=messages,
    )


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------


def main():
    parser = argparse.ArgumentParser(
        description='Generate C++ proto<->ROS converter code.')
    parser.add_argument(
        '--descriptor_set',
        required=True,
        help='Path to the binary FileDescriptorSet file.',
    )
    parser.add_argument(
        '--ros_package_name',
        required=True,
        help='ROS package name (e.g. point_proto_ros_msgs).',
    )
    parser.add_argument(
        '--output_header',
        required=True,
        help='Path of the output .h file to write.',
    )
    parser.add_argument(
        '--output_source',
        required=True,
        help='Path of the output .cc file to write.',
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
    parser.add_argument(
        '--proto_source',
        action='append',
        default=[],
        metavar='PROTO_PATH',
        help='Relative path of a direct proto source to convert. ',
    )
    args = parser.parse_args()

    proto_set = proto_to_ros2.load_descriptor_set(args.descriptor_set)

    proto_type_to_ros_pkg = proto_to_ros2.build_proto_type_to_ros_pkg(
        proto_set, args.dep_descriptor_set, args.dep_mapping,
        args.ros_package_name)

    proto_sources = args.proto_source
    if not proto_sources:
        open(args.output_header, 'w').close()
        open(args.output_source, 'w').close()
        return

    _convert(
        descriptor_set=proto_set,
        proto_sources=proto_sources,
        ros_package_name=args.ros_package_name,
        proto_type_to_ros_pkg=proto_type_to_ros_pkg,
        output_header=args.output_header,
        output_source=args.output_source,
    )


if __name__ == '__main__':
    main()
