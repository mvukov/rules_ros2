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
"""Shared utilities for proto-to-ROS 2 code generation tools.

Holds what proto_to_ros2_msg.py and proto_to_ros2_converter.py have in common:
loading descriptor sets, mapping proto message types to ROS 2 packages, and
validating that a proto file is convertible, and rendering the empy templates
(`<output>.em` files next to this module). Both tools call validate_file() so
they accept and reject exactly the same proto files.
"""
import io
import pathlib
import sys

import em
from google.protobuf import descriptor_pb2
from google.protobuf import unknown_fields
from google.protobuf.descriptor_pb2 import FieldDescriptorProto

# Scalar proto field types (everything except message, enum and group).
SCALAR_TYPES = frozenset({
    FieldDescriptorProto.TYPE_DOUBLE,
    FieldDescriptorProto.TYPE_FLOAT,
    FieldDescriptorProto.TYPE_INT32,
    FieldDescriptorProto.TYPE_INT64,
    FieldDescriptorProto.TYPE_UINT32,
    FieldDescriptorProto.TYPE_UINT64,
    FieldDescriptorProto.TYPE_SINT32,
    FieldDescriptorProto.TYPE_SINT64,
    FieldDescriptorProto.TYPE_FIXED32,
    FieldDescriptorProto.TYPE_FIXED64,
    FieldDescriptorProto.TYPE_SFIXED32,
    FieldDescriptorProto.TYPE_SFIXED64,
    FieldDescriptorProto.TYPE_BOOL,
    FieldDescriptorProto.TYPE_STRING,
    FieldDescriptorProto.TYPE_BYTES,
})

# Non-scalar proto field types that are explicitly unsupported.
UNSUPPORTED_TYPES = {
    FieldDescriptorProto.TYPE_GROUP: 'group',
}

_TEMPLATE_DIR = pathlib.Path(__file__).parent


class _Interpreter(em.Interpreter):
    """An empy interpreter that leaves sys.stdout alone.

    empy 3 replaces sys.stdout with a proxy on construction and raises
    "interpreter stdout proxy lost" once anything else swaps sys.stdout, e.g.
    pytest output capturing between tests. Templates only write to the given
    output stream, so the proxy is not needed. OVERRIDE_OPT=False disables the
    remaining proxy calls.
    """

    def installProxy(self):  # noqa: N802 (overrides an empy method)
        pass


def render_template(template_name, output_path, **context):
    """Renders an empy template from this directory and writes the result.

    The keyword arguments are available as globals inside the template.
    """
    template_path = _TEMPLATE_DIR / template_name
    output = io.StringIO()
    interpreter = _Interpreter(output=output,
                               options={em.OVERRIDE_OPT: False},
                               globals=dict(context))
    try:
        interpreter.string(template_path.read_text(), str(template_path))
        # Read the result before shutdown(), which closes the output stream.
        rendered = output.getvalue()
    finally:
        interpreter.shutdown()
    pathlib.Path(output_path).write_text(rendered)


def load_descriptor_set(path):
    """Loads and parses a binary FileDescriptorSet from a file path."""
    with open(path, 'rb') as f:
        proto_set = descriptor_pb2.FileDescriptorSet()
        proto_set.ParseFromString(f.read())
    return proto_set


def find_file_descriptor(proto_set, proto_source):
    """Finds a FileDescriptorProto by name, with fallback to basename
       matching.
    """
    for file_proto in proto_set.file:
        if file_proto.name == proto_source:
            return file_proto
    source_basename = proto_source.split('/')[-1]
    for file_proto in proto_set.file:
        if file_proto.name.split('/')[-1] == source_basename:
            return file_proto
    return None


def parse_dep_mapping(dep_mapping):
    """Parses a list of 'proto_path:ros_package' strings into a dict."""
    return dict(entry.split(':', 1) for entry in dep_mapping)


def fq_type_name(package, name):
    """Returns the fully-qualified proto type name, e.g. '.pkg.Name'."""
    return f'.{package}.{name}' if package else f'.{name}'


def active_fields(message):
    """Returns the message fields that are not marked deprecated.

    Deprecated fields are skipped entirely: they are neither validated nor
    emitted by the generators.
    """
    return [f for f in message.field if not f.options.deprecated]


def active_enum_values(enum_type):
    """Returns the enum values that are not marked deprecated.

    Deprecated values get no ROS constant; the converters map them to the
    enum's first (default) value, which validate_file() requires to be active.
    """
    return [v for v in enum_type.value if not v.options.deprecated]


# Field number of the (ros2.msg.array_size) FieldOptions extension, see
# ros2_field_options.proto.
ARRAY_SIZE_FIELD_NUMBER = 50000


def array_size(field):
    """Returns the (ros2.msg.array_size) of a field, or 0 if not set.

    The generators don't link the extension, so it is an unknown field of the
    field options. N > 0 makes the field a sized container: a T[N] array plus
    an `<name>_actual_size` count and an `<NAME>_MAX_SIZE` constant.
    """
    for unknown_field in unknown_fields.UnknownFieldSet(field.options):
        if unknown_field.field_number == ARRAY_SIZE_FIELD_NUMBER:
            return unknown_field.data  # Varint: an int.
    return 0


def _find_ros_package(path_to_ros_pkg, proto_path):
    for actual_path, ros_pkg in path_to_ros_pkg.items():
        if actual_path.endswith(proto_path):
            return ros_pkg
    raise ValueError(f'Failed to find ROS package for {proto_path} proto file')


def build_proto_type_to_ros_pkg(main_proto_set, dep_descriptor_set_paths,
                                dep_mapping, self_ros_package):
    """Builds {'.pkg.MsgName': 'ros_package'} for all referenceable messages.

    Messages from the main descriptor set (the proto_library being converted,
    including sibling sources) map to self_ros_package. Messages from dep
    descriptor sets map to the ROS package given by dep_mapping.
    """
    path_to_ros_pkg = parse_dep_mapping(dep_mapping)
    proto_type_to_ros_pkg = {}

    for file_proto in main_proto_set.file:
        if file_proto.name in path_to_ros_pkg:
            continue  # Already covered by a dep_mapping.
        for msg in file_proto.message_type:
            proto_type_to_ros_pkg[fq_type_name(file_proto.package,
                                               msg.name)] = self_ros_package

    for ds_path in dep_descriptor_set_paths:
        dep_set = load_descriptor_set(ds_path)
        for file_proto in dep_set.file:
            ros_pkg = _find_ros_package(path_to_ros_pkg, file_proto.name)
            for msg in file_proto.message_type:
                proto_type_to_ros_pkg[fq_type_name(file_proto.package,
                                                   msg.name)] = ros_pkg
    return proto_type_to_ros_pkg


def _fail(proto_source, message):
    sys.exit(f'Error: {proto_source}: {message}')


def validate_file(file_proto, proto_source, proto_type_to_ros_pkg):
    """Checks that a proto file can be converted; exits with an error if not.

    Returns the single top-level message of the file.
    """
    if not file_proto.package:
        _fail(proto_source, 'a package declaration is required.')

    if file_proto.service:
        _fail(
            proto_source, f'services are not supported '
            f'(found {len(file_proto.service)} service(s)).')

    num_messages = len(file_proto.message_type)
    if num_messages != 1:
        _fail(proto_source, f'expected exactly 1 message definition, '
              f'got {num_messages}.')

    message = file_proto.message_type[0]
    stem = pathlib.Path(proto_source).stem
    expected_name = ''.join(w.capitalize() for w in stem.split('_'))
    if message.name != expected_name:
        _fail(
            proto_source, f'message must be named "{expected_name}" to match '
            f'the proto filename, got "{message.name}".')

    if file_proto.enum_type:
        names = ', '.join(e.name for e in file_proto.enum_type)
        _fail(
            proto_source, f'file-level enum definitions are not supported '
            f'({names}); define enums inside the message.')

    message_fq_name = fq_type_name(file_proto.package, message.name)
    map_entry_fq_names = set()
    for nested in message.nested_type:
        if not nested.options.map_entry:
            _fail(
                proto_source, f'message "{message.name}" defines a nested '
                f'message type "{nested.name}", which is not supported.')
        map_entry_fq_names.add(f'{message_fq_name}.{nested.name}')
    enums = {
        f'{message_fq_name}.{enum_type.name}': enum_type
        for enum_type in message.enum_type
    }

    fields = active_fields(message)
    field_names = {f.name for f in fields}
    used_enums = []
    for field in fields:
        name = field.name
        is_repeated = field.label == FieldDescriptorProto.LABEL_REPEATED

        if field.HasField('oneof_index'):
            _fail(
                proto_source, f'field "{name}" is part of a oneof, which is '
                'not supported.')

        if field.type_name in map_entry_fq_names:
            _fail(proto_source,
                  f'field "{name}" is a map field, which is not supported.')

        if field.type == FieldDescriptorProto.TYPE_MESSAGE:
            if field.type_name not in proto_type_to_ros_pkg:
                _fail(
                    proto_source, f'field "{name}" references message type '
                    f'"{field.type_name}" with no dep_mapping entry. Add a '
                    '--dep_mapping for the proto file that defines it.')
        elif field.type == FieldDescriptorProto.TYPE_ENUM:
            enum_type = enums.get(field.type_name)
            if enum_type is None:
                _fail(
                    proto_source, f'enum "{field.type_name}" not found in the '
                    'current proto file. Cross-file enums are not yet '
                    'supported.')
            used_enums.append(enum_type)
            default_value = enum_type.value[0]
            if default_value.options.deprecated:
                _fail(
                    proto_source, f'enum "{enum_type.name}": the first '
                    f'(default) value "{default_value.name}" must not be '
                    'deprecated; deprecated values are converted to it.')
        elif field.type in UNSUPPORTED_TYPES:
            _fail(
                proto_source, f'field "{name}" has unsupported type '
                f'"{UNSUPPORTED_TYPES[field.type]}".')
        elif field.type not in SCALAR_TYPES:
            _fail(proto_source,
                  f'field "{name}" has unknown type value {field.type}.')
        elif is_repeated and field.type == FieldDescriptorProto.TYPE_BYTES:
            _fail(
                proto_source, f'field "{name}" is "repeated bytes", which '
                'would require uint8[][] — not supported in ROS 2 msg types.')

        size = array_size(field)
        if size:
            is_bytes = field.type == FieldDescriptorProto.TYPE_BYTES
            if not is_repeated and not is_bytes:
                _fail(
                    proto_source, f'field "{name}" has array_size={size} but '
                    'is not a bytes field or a repeated field.')
            if f'{name}_actual_size' in field_names:
                _fail(
                    proto_source, f'field "{name}" has an array_size, so its '
                    f'"{name}_actual_size" field clashes with the field of '
                    'the same name.')

    # The .msg file has the constants of the enums used by the fields.
    enum_constants = {v.name for e in used_enums for v in active_enum_values(e)}
    for field in fields:
        constant = f'{field.name.upper()}_MAX_SIZE'
        if array_size(field) and constant in enum_constants:
            _fail(
                proto_source, f'field "{field.name}" has an array_size, so '
                f'its "{constant}" constant clashes with the enum constant of '
                'the same name.')

    return message
