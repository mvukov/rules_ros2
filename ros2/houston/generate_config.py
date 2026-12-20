"""Generates a ground_control config and a merged parameters file.

Runs at build time (in the exec configuration) on launch specs produced by
the ros2_launch rule, see houston.bzl.
"""
import argparse
import dataclasses
import importlib.util
import json
import os
import pathlib
import re

import deepmerge
import toml
import yaml

from ros2.houston import entity

LAUNCH_FUNCTION_NAME = 'generate_launch_description'


def flatten(src: entity.LaunchDescription) -> entity.LaunchDescription:
    """Flattens nested launch_descs, keeping the order of entities."""
    dst_entities: list[entity.Entity] = []

    def visit(current_entity: entity.Entity):
        match current_entity:
            case entity.LaunchDescription(entities):
                for child in entities:
                    visit(child)
            case entity.EnvironmentVariable() | entity.Process(
            ) | entity.ParametersFile():
                dst_entities.append(current_entity)
            case _:
                raise TypeError(f'Got unsupported entity of type '
                                f'{type(current_entity)}: {current_entity}')

    visit(src)
    return entity.LaunchDescription(dst_entities)


def validate(launch_desc: entity.LaunchDescription,
             executable_paths: list[pathlib.Path]):
    process_names: set[str] = set()
    for current_entity in launch_desc.entities:
        match current_entity:
            case entity.EnvironmentVariable():
                if not current_entity.name:
                    raise ValueError(
                        'Environment variable name must not be empty')

            case entity.RosNode():
                validate_ros_node(current_entity)
                validate_process(current_entity, process_names,
                                 executable_paths)

            case entity.Process():
                validate_process(current_entity, process_names,
                                 executable_paths)

            case entity.ParametersFile():
                if not os.path.exists(current_entity.path):
                    raise ValueError(
                        f'Parameter file {current_entity.path} does not exist')

            case _:
                pass


RENAME_ARGS = ('__ns:=', '__node:=')


def validate_ros_node(node: entity.RosNode):
    if '/' in node.name:
        raise ValueError(f'RosNode name {node.name} must not contain "/", '
                         'use namespace instead')
    for src, _ in node.remappings or []:
        if src in ('__ns', '__node'):
            raise ValueError(f'RosNode {node.name}: do not remap {src}, '
                             'use name and namespace instead')
    for arg in node.ros_arguments or []:
        if any(rename_arg in arg for rename_arg in RENAME_ARGS):
            raise ValueError(f'RosNode {node.name}: do not set {arg} in '
                             'ros_arguments, use name and namespace instead')


def validate_process(process: entity.Process, process_names: set[str],
                     executable_paths: list[pathlib.Path]):
    kind = type(process).__name__
    if not process.name:
        raise ValueError(f'{kind} name must not be empty')
    if process.name in process_names:
        raise ValueError(f'{kind} name {process.name} is not unique')
    process_names.add(process.name)
    if pathlib.Path(process.executable) not in executable_paths:
        raise ValueError(f'{kind} {process.name} executable '
                         f'{process.executable} is '
                         f'not in the list of known nodes {executable_paths}')


def get_namespace(node: entity.RosNode) -> str:
    """Returns the canonical namespace: '' or '/a/b'."""
    segments = [s for s in (node.namespace or '').split('/') if s]
    return ''.join(f'/{segment}' for segment in segments)


def get_fully_qualified_name(node: entity.RosNode) -> str:
    return f'{get_namespace(node)}/{node.name}'


PROTECTED_ENV_VARS = ['ROS_HOME', 'ROS_LOG_DIR']


def collect_env(launch_desc: entity.LaunchDescription) -> dict[str, str | None]:
    """Collects env vars, later definitions override earlier ones.

    Returns a mapping from a name to its value, or None for passthrough.
    """
    env: dict[str, str | None] = {}
    for current_entity in launch_desc.entities:
        match current_entity:
            case entity.EnvironmentVariable(name=name, value=value):
                env[name] = value
            case _:
                pass

    for protected_env_var in PROTECTED_ENV_VARS:
        if protected_env_var in env:
            raise RuntimeError(f'Do not set {protected_env_var}, '
                               'it is always passed')
    # ground_control always passes PATH to processes.
    if 'PATH' in env and env['PATH'] is None:
        raise RuntimeError('Do not pass through PATH, it is always passed')

    return env


PARAMETERS_KEY = 'ros__parameters'
MATCH_ALL_NODES_KEY = '/**'


def node_key_matches(node_key: str, node_name: str) -> bool:
    """Matches a canonical node key against a fully qualified node name.

    As in rcl, `*` matches one name segment and `**` any number of segments.
    """
    pattern = ''
    for segment in node_key.split('/')[1:]:
        if segment == '**':
            pattern += '(/[^/]+)*'
        else:
            pattern += '/' + re.escape(segment).replace(r'\*', '[^/]*')
    return re.fullmatch(pattern, node_name) is not None


def canonicalize_node_params(params_file: pathlib.Path, params: dict) -> dict:
    """Maps node params to flat, canonical node keys.

    Node keys may be nested (`ns: {talker: {ros__parameters: ...}}`) and
    written with or without a leading slash; all become `/ns/talker`.
    """
    node_params = {}

    def visit(current: dict, segments: list[str]):
        for key, value in current.items():
            key_segments = segments + [s for s in str(key).split('/') if s]
            node_key = '/' + '/'.join(key_segments)
            if not isinstance(value, dict) or not value:
                raise ValueError(f'Parameter file {params_file}: {node_key} '
                                 f'has no {PARAMETERS_KEY}')
            if PARAMETERS_KEY not in value:
                visit(value, key_segments)
                continue
            if len(value) != 1:
                raise ValueError(
                    f'Parameter file {params_file}: {node_key} must contain '
                    f'only {PARAMETERS_KEY}, got {sorted(value)}')
            node_params[node_key] = (node_params.get(node_key, {}) | {
                PARAMETERS_KEY: value[PARAMETERS_KEY] or {}
            })

    visit(params, [])
    return node_params


def check_node_keys(params_file: pathlib.Path, node_params: dict,
                    node_names: list[str]):
    """Checks that each node key in params_file matches a launched node."""
    unknown_keys = []
    for node_key in node_params:
        if node_key == MATCH_ALL_NODES_KEY:
            continue
        if not any(node_key_matches(node_key, name) for name in node_names):
            unknown_keys.append(node_key)
    if unknown_keys:
        raise ValueError(f'Parameter file {params_file} has parameters for '
                         f'unknown nodes {unknown_keys}, known nodes are '
                         f'{sorted(node_names)}')


def collect_parameters(launch_desc: entity.LaunchDescription,
                       dst: pathlib.Path):
    """Merges parameter files, later files override earlier ones."""
    params_files: list[pathlib.Path] = []
    node_names: list[str] = []
    for current_entity in launch_desc.entities:
        match current_entity:
            case entity.ParametersFile():
                params_files.append(pathlib.Path(current_entity.path))
            case entity.RosNode():
                node_names.append(get_fully_qualified_name(current_entity))
            case _:
                pass

    # Only dicts are merged recursively. Everything else, including lists,
    # is overridden as a whole, as in ROS parameter files.
    merger = deepmerge.Merger(
        [(dict, 'merge')],
        ['override'],  # Fallback strategies, applied to all other types.
        ['override'],  # Strategies in the case where the types conflict.
    )

    merged_params = {}
    for params_file in params_files:
        with open(params_file, encoding='utf-8') as stream:
            params = yaml.load(stream, yaml.SafeLoader) or {}
        if not isinstance(params, dict):
            raise ValueError(f'Parameter file {params_file} must contain '
                             'a mapping of nodes to parameters')
        node_params = canonicalize_node_params(params_file, params)
        check_node_keys(params_file, node_params, node_names)
        merged_params = merger.merge(merged_params, node_params)

    with open(dst, 'w', encoding='utf-8') as stream:
        yaml.dump(merged_params, stream)


@dataclasses.dataclass(frozen=True, kw_only=True)
class CommandConfig:
    only_env: list[str] | None
    program: str
    args: list[str]


@dataclasses.dataclass(frozen=True, kw_only=True)
class ProcessConfig:
    name: str
    run: CommandConfig
    stop: str
    ros_node: bool = False
    oneshot: bool = False


def is_oneshot(process: entity.Process) -> bool:
    return process.lifecycle == entity.Lifecycle.ONESHOT


def create_process_process_config(process: entity.Process,
                                  only_env: list[str] | None) -> ProcessConfig:
    args = process.arguments
    args = args if args is not None else []
    return ProcessConfig(name=process.name,
                         run=CommandConfig(only_env=only_env,
                                           program=str(process.executable),
                                           args=args),
                         stop='SIGINT',
                         oneshot=is_oneshot(process))


def create_ros_node_process_config(node: entity.RosNode,
                                   merged_params_file: pathlib.Path,
                                   only_env: list[str] | None) -> ProcessConfig:
    args = ['--ros-args', '-r', f'__node:={node.name}']
    namespace = get_namespace(node)
    if namespace:
        args.extend(['-r', f'__ns:={namespace}'])
    args.extend(['--params-file', str(merged_params_file)])

    if node.remappings is not None:
        for src, dst in node.remappings:
            args.extend(['-r', f'{src}:={dst}'])

    if node.ros_arguments:
        args.extend(node.ros_arguments)
    if node.arguments:
        args.append('--')
        args.extend(node.arguments)

    return ProcessConfig(name=node.name,
                         run=CommandConfig(only_env=only_env,
                                           program=str(node.executable),
                                           args=args),
                         stop='SIGINT',
                         ros_node=True,
                         oneshot=is_oneshot(node))


def collect_process_configs(
        launch_desc: entity.LaunchDescription,
        merged_params_file: pathlib.Path,
        only_env: list[str] | None = None) -> list[ProcessConfig]:
    process_configs: list[ProcessConfig] = []
    for current_entity in launch_desc.entities:
        match current_entity:
        # NOTE: This must be the first one as it's a derived class.
            case entity.RosNode():
                process_configs.append(
                    create_ros_node_process_config(current_entity,
                                                   merged_params_file,
                                                   only_env))
            case entity.Process():
                process_configs.append(
                    create_process_process_config(current_entity, only_env))
            case _:
                pass
    return process_configs


def dump_process_configs_to_groundcontrol_processes(
        process_configs: list[ProcessConfig]) -> list[dict]:
    result = []
    for cfg in process_configs:
        run = {}
        if cfg.run.only_env is not None:
            run['only-env'] = cfg.run.only_env
        # The vector form keeps arguments with spaces intact.
        run['command'] = [cfg.run.program, *[str(arg) for arg in cfg.run.args]]

        if cfg.oneshot:
            # ground_control runs a `pre` command to completion before it
            # starts the next process; its exit doesn't stop the launch.
            process = {'name': cfg.name, 'pre': run}
        else:
            process = {'name': cfg.name, 'run': run, 'stop': cfg.stop}
        if cfg.ros_node:
            process['ros-node'] = True
        result.append(process)
    return result


def create_groundcontrol_config(
    launch_descs: list[entity.LaunchDescription],
    executable_paths: list[pathlib.Path],
    merged_params_exec_path: pathlib.Path,
    merged_params_root_path: pathlib.Path,
) -> dict:
    flattened = flatten(entity.LaunchDescription(launch_descs))
    validate(flattened, executable_paths)

    env = collect_env(flattened)
    collect_parameters(flattened, merged_params_exec_path)
    only_env = PROTECTED_ENV_VARS + list(env.keys())
    # Passthrough variables are only listed in only-env: ground_control
    # takes their values from its own environment.
    env = {name: value for name, value in env.items() if value is not None}
    process_configs = collect_process_configs(flattened,
                                              merged_params_root_path,
                                              only_env=only_env)
    if all(cfg.oneshot for cfg in process_configs):
        raise ValueError('There are no daemon processes to be launched')

    config = {
        'processes':
            dump_process_configs_to_groundcontrol_processes(process_configs),
    }
    if env:
        config['env'] = env
    return config


def load_launch_description(launch_desc_file: pathlib.Path, args: dict[str,
                                                                       str],
                            module_name: str) -> entity.LaunchDescription:
    spec = importlib.util.spec_from_file_location(module_name, launch_desc_file)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Failed to load {launch_desc_file}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    generate_launch_description = getattr(module, LAUNCH_FUNCTION_NAME, None)
    if generate_launch_description is None:
        raise RuntimeError(
            f'{launch_desc_file} does not define {LAUNCH_FUNCTION_NAME}')

    launch_desc = generate_launch_description(args)
    if not isinstance(launch_desc, entity.LaunchDescription):
        raise TypeError(
            f'{launch_desc_file}: {LAUNCH_FUNCTION_NAME} must return '
            f'entity.LaunchDescription, got {type(launch_desc)}')
    return launch_desc


def load_launch_descriptions(
        launch_specs: list[pathlib.Path]) -> list[entity.LaunchDescription]:
    launch_descs: list[entity.LaunchDescription] = []
    for idx, launch_spec in enumerate(launch_specs):
        with open(launch_spec, encoding='utf-8') as stream:
            spec = json.load(stream)
        launch_descs.append(
            load_launch_description(pathlib.Path(spec['launch_desc']),
                                    spec['args'], f'houston_launch_desc_{idx}'))
    return launch_descs


def generate_groundcontrol_config_file(launch_specs: list[pathlib.Path],
                                       merged_params_exec_path: pathlib.Path,
                                       merged_params_root_path: pathlib.Path,
                                       groundcontrol_config_file: pathlib.Path,
                                       executable_paths: list[pathlib.Path]):
    groundcontrol_config = create_groundcontrol_config(
        load_launch_descriptions(launch_specs), executable_paths,
        merged_params_exec_path, merged_params_root_path)

    with open(groundcontrol_config_file, 'w', encoding='utf-8') as stream:
        toml.dump(groundcontrol_config,
                  stream,
                  encoder=toml.TomlPreserveInlineDictEncoder())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--launch_specs',
                        nargs='+',
                        type=pathlib.Path,
                        default=[])
    parser.add_argument('--merged_params_exec_path',
                        type=pathlib.Path,
                        required=True)
    parser.add_argument('--merged_params_root_path',
                        type=pathlib.Path,
                        required=True)
    parser.add_argument('--groundcontrol_config',
                        type=pathlib.Path,
                        required=True)
    parser.add_argument('--executable_paths',
                        nargs='+',
                        type=pathlib.Path,
                        default=[])
    args = parser.parse_args()

    generate_groundcontrol_config_file(args.launch_specs,
                                       args.merged_params_exec_path,
                                       args.merged_params_root_path,
                                       args.groundcontrol_config,
                                       args.executable_paths)


if __name__ == '__main__':
    main()
