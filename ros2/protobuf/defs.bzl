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
    "type_description_aspect",
)
load("@com_google_protobuf//bazel/common:proto_info.bzl", "ProtoInfo")
load("@com_google_protobuf//bazel/private:cc_proto_aspect.bzl", "cc_proto_aspect")
load("@rules_cc//cc:defs.bzl", "CcInfo", "cc_common")
load("@rules_cc//cc:toolchain_utils.bzl", "find_cpp_toolchain")

CppProtoConverterAspectInfo = provider("TBD", fields = ["cc_info"])

# proto_library targets that only provide options (and their deps). They are
# reached by the aspects through proto deps, but produce no ROS 2 package: their
# Ros2InterfaceInfo has no sources, and they get no converters.
_OPTION_PROTO_LIBRARIES = [
    Label("//ros2/protobuf:ros2_field_options_proto"),
    # The label of the target behind the @com_google_protobuf//:descriptor_proto
    # alias, as seen by the aspects.
    Label("@com_google_protobuf//src/google/protobuf:descriptor_proto"),
]

def _message_deps(deps):
    """Returns the deps that generate ROS 2 messages (not option-only protos)."""
    return [dep for dep in deps if dep[Ros2InterfaceInfo].info.srcs]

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

def _collect_dep_proto_args(deps):
    """Returns (dep_extra_args, dep_descriptor_sets) for proto deps."""
    dep_extra_args = []
    dep_descriptor_sets = []
    for dep in _message_deps(deps):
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

    if target.label in _OPTION_PROTO_LIBRARIES:
        return [
            Ros2InterfaceInfo(
                info = struct(srcs = []),
                deps = depset(),
                ros_package_name = ros_package_name,
            ),
        ]

    dep_extra_args, dep_descriptor_sets = _collect_dep_proto_args(ctx.rule.attr.deps)

    for src in proto_info.direct_sources:
        if not src.basename.endswith(".proto"):
            fail("Expected a .proto source file, got: {}".format(src.basename))
        stem = "".join([w.capitalize() for w in src.basename[:-len(".proto")].split("_")])
        msg_file = ctx.actions.declare_file(
            "{}/{}.msg".format(ros_package_name, stem),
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
                direct = [
                    dep[Ros2InterfaceInfo].info
                    for dep in _message_deps(ctx.rule.attr.deps)
                ],
                transitive = [
                    dep[Ros2InterfaceInfo].deps
                    for dep in _message_deps(ctx.rule.attr.deps)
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

Downstream interface rules (cpp_ros2_interface_library, py_ros2_interface_library, etc.)
can consume the generated messages.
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

def _cpp_proto_ros2_converter_aspect_impl(target, ctx):
    if not target[Ros2InterfaceInfo].info.srcs:
        # An option-only proto: no messages to convert.
        return [CppProtoConverterAspectInfo(cc_info = CcInfo())]

    proto_info = target[ProtoInfo]

    ros_package_name = target[Ros2InterfaceInfo].ros_package_name

    # Collect dep information: descriptor sets and proto→ros_package mappings.
    dep_extra_args, dep_descriptor_sets = _collect_dep_proto_args(ctx.rule.attr.deps)
    dep_converter_cc_infos = [
        dep[CppProtoConverterAspectInfo].cc_info
        for dep in _message_deps(ctx.rule.attr.deps)
        if CppProtoConverterAspectInfo in dep
    ]

    # Declare output files.
    header = ctx.actions.declare_file(
        "{}/proto_converters.h".format(ros_package_name),
    )
    source = ctx.actions.declare_file(
        "{}/proto_converters.cc".format(ros_package_name),
    )

    proto_source_args = []
    for src in proto_info.direct_sources:
        proto_source_args += ["--proto_source", src.short_path]

    ctx.actions.run(
        executable = ctx.executable._proto_to_ros2_converter,
        inputs = [proto_info.direct_descriptor_set] + dep_descriptor_sets,
        outputs = [header, source],
        arguments = [
            "--descriptor_set",
            proto_info.direct_descriptor_set.path,
            "--ros_package_name",
            ros_package_name,
            "--output_header",
            header.path,
            "--output_source",
            source.path,
        ] + proto_source_args + dep_extra_args,
        mnemonic = "ProtoToRos2Converter",
        progress_message = "Generating proto/ROS 2 converters for %{label}",
    )

    # The include root is the parent directory of the ros_package_name folder.
    cc_include_dir = "/".join(header.dirname.split("/")[:-1])

    cc_toolchain = find_cpp_toolchain(ctx)
    feature_configuration = cc_common.configure_features(
        ctx = ctx,
        cc_toolchain = cc_toolchain,
        requested_features = ctx.features,
        unsupported_features = ctx.disabled_features,
    )

    compilation_contexts = (
        [
            target[CcInfo].compilation_context,
            target[CppGeneratorAspectInfo].cc_info.compilation_context,
        ] +
        [ci.compilation_context for ci in dep_converter_cc_infos]
    )
    compilation_context, compilation_outputs = cc_common.compile(
        actions = ctx.actions,
        name = ros_package_name + "_converter",
        cc_toolchain = cc_toolchain,
        feature_configuration = feature_configuration,
        system_includes = [cc_include_dir],
        srcs = [source],
        public_hdrs = [header],
        compilation_contexts = compilation_contexts,
    )

    linking_contexts = (
        [
            target[CcInfo].linking_context,
            target[CppGeneratorAspectInfo].cc_info.linking_context,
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
