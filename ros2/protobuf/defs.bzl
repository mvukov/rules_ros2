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
"""Rules for generating ROS 2 interfaces and C++ converters from protos.

Each proto file must declare a package and define exactly one top-level
message named after the file (e.g. `point.proto` -> `Point`). Proto deps are
converted transitively through aspects, and message-type fields become
references to the dep's generated ROS 2 package.

Not supported (build error): services, nested message types, file-level and
cross-file enums, `oneof`, `map`, groups and `repeated bytes`. Fields marked
`deprecated = true` are skipped.

See ros2/protobuf/README.md for naming conventions and the type mapping.
"""

load("@bazel_skylib//lib:paths.bzl", "paths")
load(
    "@com_github_mvukov_rules_ros2//ros2:interfaces.bzl",
    "CppGeneratorAspectInfo",
    "Ros2InterfaceInfo",
    "c_generator_aspect",
    "cc_generator_impl",
    "cpp_generator_aspect",
    "idl_adapter_aspect",
    "py_generator_aspect",
    "py_generator_impl",
    "to_snake_case",
    "type_description_aspect",
)
load("@com_google_protobuf//bazel/common:proto_info.bzl", "ProtoInfo")
load("@com_google_protobuf//bazel/private:cc_proto_aspect.bzl", "cc_proto_aspect")
load("@rules_cc//cc:defs.bzl", "CcInfo", "cc_common")
load("@rules_cc//cc:toolchain_utils.bzl", "find_cpp_toolchain")
load("@rules_python//python:defs.bzl", "py_library")
load("@rules_ros2_pip_deps//:requirements.bzl", "requirement")

CppProtoConverterAspectInfo = provider("TBD", fields = ["cc_info"])

def _get_ros_package_name(proto_info, label_name):
    """Derives the ROS package name from a ProtoInfo and the target label name.

    Uses proto_source_root so that strip_import_prefix is respected (e.g.
    google/protobuf/timestamp.proto gets google_protobuf_* not src_google_*).
    When there are no direct sources the directory prefix is empty.
    """
    sources = proto_info.direct_sources
    if sources:
        root = proto_info.proto_source_root
        src0 = sources[0].path
        if root != "." and not paths.starts_with(src0, root):
            fail("proto_source_root must be an ancestor of the source path")
        logical_dir = paths.dirname(paths.relativize(src0, root))
        prefix = logical_dir.replace("/", "_").replace("-", "_")
    else:
        prefix = ""
    return (prefix + "_" if prefix else "") + label_name + "_ros_msgs"

def _ros_msg_name(src):
    """Returns the ROS message name of a proto source: its PascalCase stem."""
    if not src.basename.endswith(".proto"):
        fail("Expected a .proto source file, got: {}".format(src.basename))
    return "".join([w.capitalize() for w in src.basename[:-len(".proto")].split("_")])

def _collect_dep_proto_args(deps):
    """Returns (dep_extra_args, dep_descriptor_sets) for proto deps."""
    dep_extra_args = []
    dep_descriptor_sets = []
    for dep in deps:
        dep_descriptor_set = dep[ProtoInfo].direct_descriptor_set
        dep_descriptor_sets.append(dep_descriptor_set)
        dep_extra_args += ["--dep_descriptor_set", dep_descriptor_set.path]
        dep_ros2_package = dep[Ros2InterfaceInfo].ros_package_name
        for src in dep[ProtoInfo].direct_sources:
            dep_extra_args += [
                "--dep_mapping",
                "{}:{}".format(src.short_path, dep_ros2_package),
            ]
    return dep_extra_args, dep_descriptor_sets

def _proto_to_ros2_msg_aspect_impl(target, ctx):
    proto_info = target[ProtoInfo]

    msg_files = []

    ros_package_name = _get_ros_package_name(proto_info, target.label.name)

    dep_extra_args, dep_descriptor_sets = _collect_dep_proto_args(ctx.rule.attr.deps)

    for src in proto_info.direct_sources:
        msg_file = ctx.actions.declare_file(
            "{}/{}.msg".format(ros_package_name, _ros_msg_name(src)),
        )
        msg_files.append(msg_file)

        ctx.actions.run(
            executable = ctx.executable._proto_to_ros2_msg,
            inputs = [proto_info.direct_descriptor_set] + dep_descriptor_sets,
            outputs = [msg_file],
            arguments = [
                "--descriptor_set",
                proto_info.direct_descriptor_set.path,
                "--proto_source",
                src.short_path,
                "--output",
                msg_file.path,
            ] + dep_extra_args,
            mnemonic = "ProtoToRos2Msg",
            progress_message = "Converting proto to ROS 2 messages for %{label}",
        )

    return [
        Ros2InterfaceInfo(
            info = struct(srcs = msg_files),
            deps = depset(
                direct = [dep[Ros2InterfaceInfo].info for dep in ctx.rule.attr.deps],
                transitive = [
                    dep[Ros2InterfaceInfo].deps
                    for dep in ctx.rule.attr.deps
                ],
            ),
            ros_package_name = ros_package_name,
        ),
    ]

proto_to_ros2_msg_aspect = aspect(
    implementation = _proto_to_ros2_msg_aspect_impl,
    attr_aspects = ["deps"],
    attrs = {
        "_proto_to_ros2_msg": attr.label(
            default = Label("@com_github_mvukov_rules_ros2//ros2/protobuf:proto_to_ros2_msg"),
            executable = True,
            cfg = "exec",
        ),
    },
    required_providers = [ProtoInfo],
    provides = [Ros2InterfaceInfo],
)

def _proto_ros2_interface_library_impl(ctx):
    dep_info = ctx.attr.dep[Ros2InterfaceInfo]
    return [
        DefaultInfo(files = depset(dep_info.info.srcs)),
        dep_info,
    ]

proto_ros2_interface_library = rule(
    doc = """Generates one ROS 2 .msg file per proto source in a proto_library dep.

The .msg files are the outputs of this target. The ROS 2 interface rules
(cpp_ros2_interface_library, py_ros2_interface_library, etc.) can't consume
this target; use cpp_proto_ros2_interface_library or
py_proto_ros2_interface_library on the proto_library targets instead.
""",
    attrs = {
        "dep": attr.label(
            mandatory = True,
            aspects = [proto_to_ros2_msg_aspect],
            providers = [ProtoInfo],
        ),
    },
    provides = [Ros2InterfaceInfo],
    implementation = _proto_ros2_interface_library_impl,
)

def _cpp_proto_ros2_interface_library_impl(ctx):
    return cc_generator_impl(ctx, CppGeneratorAspectInfo)

cpp_proto_ros2_interface_library = rule(
    doc = """Generates a C++ ROS 2 interface library from proto_library deps.

Each proto file in deps must be named in snake_case (e.g. my_message.proto)
or PascalCase (e.g. MyMessage.proto), and must define exactly one message
whose name matches the PascalCase form of the filename stem.
""",
    attrs = {
        "deps": attr.label_list(
            mandatory = True,
            aspects = [
                proto_to_ros2_msg_aspect,
                idl_adapter_aspect,
                type_description_aspect,
                c_generator_aspect,
                cpp_generator_aspect,
            ],
            providers = [ProtoInfo],
        ),
    },
    implementation = _cpp_proto_ros2_interface_library_impl,
)

_py_proto_ros2_generator = rule(
    attrs = {
        "deps": attr.label_list(
            mandatory = True,
            aspects = [
                proto_to_ros2_msg_aspect,
                idl_adapter_aspect,
                type_description_aspect,
                c_generator_aspect,
                py_generator_aspect,
            ],
            providers = [ProtoInfo],
        ),
    },
    implementation = py_generator_impl,
)

def py_proto_ros2_interface_library(name, deps, **kwargs):
    """Generates a Python ROS 2 interface library from proto_library deps.

    The Python counterpart of cpp_proto_ros2_interface_library: the generated
    messages can be used e.g. by rclpy nodes and ROS 2 command line tools.

    Each proto file in deps must be named in snake_case (e.g. my_message.proto)
    or PascalCase (e.g. MyMessage.proto), and must define exactly one message
    whose name matches the PascalCase form of the filename stem.

    Args:
        name: A unique target name.
        deps: proto_library targets.
        **kwargs: Forwarded to the underlying rules.
    """
    name_py = name + "_py_generator"
    _py_proto_ros2_generator(
        name = name_py,
        deps = deps,
        **kwargs
    )
    py_library(
        name = name,
        deps = [
            name_py,
            "@ros2_rosidl//:rosidl_parser",
            requirement("numpy"),
        ],
        **kwargs
    )

def _cpp_proto_ros2_converter_aspect_impl(target, ctx):
    proto_info = target[ProtoInfo]

    ros_package_name = target[Ros2InterfaceInfo].ros_package_name

    # Collect dep information: descriptor sets and proto→ros_package mappings.
    dep_extra_args, dep_descriptor_sets = _collect_dep_proto_args(ctx.rule.attr.deps)
    dep_converter_cc_infos = [
        dep[CppProtoConverterAspectInfo].cc_info
        for dep in ctx.rule.attr.deps
        if CppProtoConverterAspectInfo in dep
    ]

    # E.g. a proto_library that only re-exports deps: nothing to generate.
    if not proto_info.direct_sources:
        return [
            CppProtoConverterAspectInfo(
                cc_info = cc_common.merge_cc_infos(cc_infos = dep_converter_cc_infos),
            ),
        ]

    # One converter header/source pair per proto source (i.e. per message),
    # next to the rosidl headers: <pkg>/msg/<ros_file_name>__protobuf.{h,cc}.
    headers = []
    sources = []
    for src in proto_info.direct_sources:
        ros_file_name = to_snake_case(_ros_msg_name(src))
        header = ctx.actions.declare_file(
            "{}/msg/{}__protobuf.h".format(ros_package_name, ros_file_name),
        )
        source = ctx.actions.declare_file(
            "{}/msg/{}__protobuf.cc".format(ros_package_name, ros_file_name),
        )
        headers.append(header)
        sources.append(source)

        ctx.actions.run(
            executable = ctx.executable._proto_to_ros2_converter,
            inputs = [proto_info.direct_descriptor_set] + dep_descriptor_sets,
            outputs = [header, source],
            arguments = [
                "--descriptor_set",
                proto_info.direct_descriptor_set.path,
                "--ros_package_name",
                ros_package_name,
                "--proto_source",
                src.short_path,
                "--output_header",
                header.path,
                "--output_source",
                source.path,
            ] + dep_extra_args,
            mnemonic = "ProtoToRos2Converter",
            progress_message = "Generating proto/ROS 2 converters for %{label}",
        )

    # The include root is the parent directory of the ros_package_name folder:
    # two levels above <ros_package_name>/msg/.
    cc_include_dir = "/".join(headers[0].dirname.split("/")[:-2])

    cc_toolchain = find_cpp_toolchain(ctx)
    feature_configuration = cc_common.configure_features(
        ctx = ctx,
        cc_toolchain = cc_toolchain,
        requested_features = ctx.features,
        unsupported_features = ctx.disabled_features,
    )

    type_adapter_cc_info = ctx.attr._rclcpp_type_adapter[CcInfo]
    compilation_contexts = (
        [
            target[CcInfo].compilation_context,
            target[CppGeneratorAspectInfo].cc_info.compilation_context,
            type_adapter_cc_info.compilation_context,
        ] +
        [ci.compilation_context for ci in dep_converter_cc_infos]
    )
    compilation_context, compilation_outputs = cc_common.compile(
        actions = ctx.actions,
        name = ros_package_name + "_converter",
        cc_toolchain = cc_toolchain,
        feature_configuration = feature_configuration,
        system_includes = [cc_include_dir],
        srcs = sources,
        public_hdrs = headers,
        compilation_contexts = compilation_contexts,
    )

    linking_contexts = (
        [
            target[CcInfo].linking_context,
            target[CppGeneratorAspectInfo].cc_info.linking_context,
            type_adapter_cc_info.linking_context,
        ] +
        [ci.linking_context for ci in dep_converter_cc_infos]
    )
    linking_context, _ = cc_common.create_linking_context_from_compilation_outputs(
        actions = ctx.actions,
        name = ros_package_name + "_converter",
        compilation_outputs = compilation_outputs,
        cc_toolchain = cc_toolchain,
        feature_configuration = feature_configuration,
        linking_contexts = linking_contexts,
    )

    return [
        CppProtoConverterAspectInfo(
            cc_info = CcInfo(
                compilation_context = compilation_context,
                linking_context = linking_context,
            ),
        ),
    ]

cpp_proto_ros2_converter_aspect = aspect(
    implementation = _cpp_proto_ros2_converter_aspect_impl,
    attr_aspects = ["deps"],
    attrs = {
        "_proto_to_ros2_converter": attr.label(
            default = Label("@com_github_mvukov_rules_ros2//ros2/protobuf:proto_to_ros2_converter"),
            executable = True,
            cfg = "exec",
        ),
        "_cc_toolchain": attr.label(
            default = Label("@bazel_tools//tools/cpp:current_cc_toolchain"),
        ),
        # The converter headers specialize rclcpp::TypeAdapter.
        "_rclcpp_type_adapter": attr.label(
            default = Label("@ros2_rclcpp//:type_adapter"),
            providers = [CcInfo],
        ),
    },
    required_providers = [ProtoInfo],
    required_aspect_providers = [
        [Ros2InterfaceInfo],
        [CppGeneratorAspectInfo],
        # cc_proto_aspect returns CcInfo.
        [CcInfo],
    ],
    provides = [CppProtoConverterAspectInfo],
    toolchains = ["@bazel_tools//tools/cpp:toolchain_type"],
    fragments = ["cpp"],
)

def _cpp_proto_ros2_converter_library_impl(ctx):
    cc_info = cc_common.merge_cc_infos(
        direct_cc_infos = [
            dep[CppProtoConverterAspectInfo].cc_info
            for dep in ctx.attr.deps
        ],
    )
    return [cc_info]

cpp_proto_ros2_converter_library = rule(
    doc = """Generates a C++ proto<->ROS 2 converter library from proto_library deps.

Each proto file in deps must be named in snake_case (e.g. my_message.proto)
or PascalCase (e.g. MyMessage.proto), and must define exactly one message
whose name matches the PascalCase form of the filename stem.
""",
    attrs = {
        "deps": attr.label_list(
            mandatory = True,
            aspects = [
                proto_to_ros2_msg_aspect,
                idl_adapter_aspect,
                type_description_aspect,
                c_generator_aspect,
                cpp_generator_aspect,
                cc_proto_aspect,
                cpp_proto_ros2_converter_aspect,
            ],
            providers = [ProtoInfo],
        ),
    },
    implementation = _cpp_proto_ros2_converter_library_impl,
)
