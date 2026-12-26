"""Houston: a ROS 2 launch rule backed by the ground_control process manager.

Launch descriptions are written in Python (they import only
`ros2.houston.entity`) and are evaluated at build time. The resulting
ground_control config and merged parameters file are the only launch-related
files in the runfiles; there is no Python dependency at runtime.
"""

LaunchInfo = provider(
    "Provides info for composing launches.",
    fields = {
        "executable_files": "depset of node executables, the allowed set of processes.",
        "launch_descs": "depset of launch description .py files, inputs of the config generator.",
        "launch_specs": "postorder depset of per-target JSON manifests " +
                        "(launch description path and expanded launch_desc_args).",
        "params_files": "depset of parameter files, inputs of the config generator.",
        "runfiles": "runfiles of the nodes and data.",
    },
)

SH_TOOLCHAIN = "@rules_shell//shell:toolchain_type"

def _get_short_path(file):
    return file.short_path

def _ros2_launch_impl(ctx):
    if ctx.attr.launch_desc_args and not ctx.file.launch_desc:
        fail("launch_desc_args requires launch_desc to be set")

    launch_specs = []
    launch_descs = []
    if ctx.file.launch_desc:
        location_targets = ctx.attr.nodes + ctx.attr.data
        launch_spec = ctx.actions.declare_file("{}_launch_spec.json".format(ctx.attr.name))
        ctx.actions.write(
            output = launch_spec,
            content = json.encode({
                "args": {
                    k: ctx.expand_location(v, targets = location_targets)
                    for k, v in ctx.attr.launch_desc_args.items()
                },
                "launch_desc": ctx.file.launch_desc.path,
            }),
        )
        launch_specs = [launch_spec]
        launch_descs = [ctx.file.launch_desc]

    executables = []
    for node in ctx.attr.nodes:
        executable = node[DefaultInfo].files_to_run.executable
        if executable == None:
            fail("{} is not an executable".format(node.label))
        executables.append(executable)

    deps_infos = [dep[LaunchInfo] for dep in ctx.attr.deps]
    launch_info = LaunchInfo(
        # Postorder: deps first, then this target, so that the upper-level
        # target has precedence over its deps. The relative order of sibling
        # deps is not part of the contract: buildifier sorts deps lists.
        launch_specs = depset(
            launch_specs,
            transitive = [info.launch_specs for info in deps_infos],
            order = "postorder",
        ),
        launch_descs = depset(
            launch_descs,
            transitive = [info.launch_descs for info in deps_infos],
        ),
        params_files = depset(
            ctx.files.parameters,
            transitive = [info.params_files for info in deps_infos],
        ),
        executable_files = depset(
            executables,
            transitive = [info.executable_files for info in deps_infos],
        ),
        # Node executables are added explicitly: not every executable target
        # (e.g. @iceoryx//:iox_roudi) lists itself in its default_runfiles.
        runfiles = ctx.runfiles(
            files = ctx.files.data + executables,
            transitive_files = depset(transitive = [
                node[DefaultInfo].files
                for node in ctx.attr.nodes
            ]),
        ).merge_all(
            [target[DefaultInfo].default_runfiles for target in ctx.attr.nodes + ctx.attr.data] +
            [info.runfiles for info in deps_infos],
        ),
    )

    merged_params_file = ctx.actions.declare_file(
        "{}_merged_params.yaml".format(ctx.attr.name),
    )
    ground_control_config_file = ctx.actions.declare_file(
        "{}_ground_control.toml".format(ctx.attr.name),
    )

    generator_args = ctx.actions.args()
    generator_args.add_all("--launch_specs", launch_info.launch_specs)
    generator_args.add_all(
        "--executable_paths",
        launch_info.executable_files,
        map_each = _get_short_path,
    )
    generator_args.add(merged_params_file, format = "--merged_params_exec_path=%s")
    generator_args.add(merged_params_file.short_path, format = "--merged_params_root_path=%s")
    generator_args.add(ground_control_config_file, format = "--groundcontrol_config=%s")

    ctx.actions.run(
        inputs = depset(transitive = [
            launch_info.launch_specs,
            launch_info.launch_descs,
            launch_info.params_files,
        ]),
        outputs = [merged_params_file, ground_control_config_file],
        executable = ctx.executable._generator,
        arguments = [generator_args],
        mnemonic = "HoustonGroundControlConfig",
        progress_message = "Generating launch config files for %{label}",
    )

    launcher = ctx.actions.declare_file("{}_launch.sh".format(ctx.attr.name))
    ctx.actions.expand_template(
        template = ctx.file._launcher_template,
        output = launcher,
        substitutions = {
            "{{bash_bin}}": ctx.toolchains[SH_TOOLCHAIN].path,
            "{{ground_control_bin}}": ctx.executable._ground_control.short_path,
            "{{ground_control_config}}": ground_control_config_file.short_path,
        },
        is_executable = True,
    )

    runfiles = ctx.runfiles(
        files = [
            ctx.executable._ground_control,
            ground_control_config_file,
            merged_params_file,
        ],
    ).merge_all([
        ctx.attr._ground_control[DefaultInfo].default_runfiles,
        launch_info.runfiles,
    ])

    return [
        DefaultInfo(
            files = depset([launcher, merged_params_file, ground_control_config_file]),
            executable = launcher,
            runfiles = runfiles,
        ),
        launch_info,
    ]

ros2_launch = rule(
    doc = "Defines a ROS 2 launch run by ground_control. Launches compose via deps: " +
          "deps come first, then this target's launch description, so this target's " +
          "parameters and environment variables take precedence over those of its deps. " +
          "Do not rely on the order of deps (buildifier sorts them): if sibling deps " +
          "set the same parameter or environment variable, resolve it in this target.",
    attrs = {
        "launch_desc": attr.label(
            allow_single_file = [".py"],
            doc = "A Python file that defines generate_launch_description(args) " +
                  "and imports only ros2.houston.entity. Evaluated only at build time; " +
                  "unlike a ros2 launch file, it is not part of the runfiles.",
        ),
        "launch_desc_args": attr.string_dict(
            doc = "Arguments passed to generate_launch_description. Values are " +
                  "subject to $(location) expansion against nodes and data.",
        ),
        "nodes": attr.label_list(
            cfg = "target",
            doc = "Executables that may be launched as processes.",
        ),
        "parameters": attr.label_list(
            allow_files = [".yaml", ".yml"],
            doc = "Parameter files referenced by the launch description.",
        ),
        "data": attr.label_list(
            allow_files = True,
            doc = "Runtime data files, e.g. middleware config files.",
        ),
        "deps": attr.label_list(
            providers = [LaunchInfo],
            doc = "Launches this launch builds upon. Their order is not significant; " +
                  "this target takes precedence over all of them.",
        ),
        "_generator": attr.label(
            default = Label("//ros2/houston:generate_config"),
            executable = True,
            cfg = "exec",
        ),
        "_ground_control": attr.label(
            default = Label("//third_party/ground_control"),
            executable = True,
            cfg = "target",
        ),
        "_launcher_template": attr.label(
            default = Label("//ros2/houston:launch.sh.tpl"),
            allow_single_file = True,
        ),
    },
    executable = True,
    implementation = _ros2_launch_impl,
    provides = [LaunchInfo],
    toolchains = [SH_TOOLCHAIN],
)
