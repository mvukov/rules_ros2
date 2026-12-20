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
"""Tests for ros2/houston/generate_config.py."""
import json
import pathlib
import textwrap

import pytest
import toml
import yaml

from ros2.houston import entity
from ros2.houston import generate_config

_TALKER = 'pkg/talker'
_LISTENER = 'pkg/listener'
_EXECUTABLES = [pathlib.Path(_TALKER), pathlib.Path(_LISTENER)]


def _write(path: pathlib.Path, content: str) -> pathlib.Path:
    path.write_text(textwrap.dedent(content), encoding='utf-8')
    return path


def _write_launch_spec(tmp_path: pathlib.Path,
                       name: str,
                       launch_desc_content: str,
                       args: dict[str, str] | None = None) -> pathlib.Path:
    launch_desc = _write(tmp_path / f'{name}.py', launch_desc_content)
    return _write(
        tmp_path / f'{name}_launch_spec.json',
        json.dumps({
            'launch_desc': str(launch_desc),
            'args': args or {}
        }))


def _create_config(tmp_path: pathlib.Path,
                   launch_descs: list[entity.LaunchDescription]) -> dict:
    return generate_config.create_groundcontrol_config(
        launch_descs, _EXECUTABLES, tmp_path / 'merged_params.yaml',
        pathlib.Path('merged_params.yaml'))


class TestEnvironmentVariable:

    @pytest.mark.parametrize('value, passthrough', [(None, False),
                                                    ('bar', True)])
    def test_given_inconsistent_value_and_passthrough_when_created_expect_error(
            self, value, passthrough):
        with pytest.raises(ValueError, match='set either value or passthrough'):
            entity.EnvironmentVariable(name='foo',
                                       value=value,
                                       passthrough=passthrough)


class TestFlatten:

    def test_given_nested_launch_descs_when_flattened_expect_entities_in_order(
            self):
        foo = entity.EnvironmentVariable(name='foo', value='1')
        talker = entity.RosNode(name='talker', executable=_TALKER)
        bar = entity.EnvironmentVariable(name='bar', value='2')
        listener = entity.RosNode(name='listener', executable=_LISTENER)

        flattened = generate_config.flatten(
            entity.LaunchDescription([
                entity.LaunchDescription(
                    [foo, entity.LaunchDescription([talker])]),
                bar,
                entity.LaunchDescription([listener]),
            ]))

        assert flattened.entities == [foo, talker, bar, listener]

    def test_given_unsupported_entity_when_flattened_expect_error(self):
        with pytest.raises(TypeError, match='unsupported entity'):
            generate_config.flatten(entity.LaunchDescription(['foo']))


def _collect_parameters(tmp_path: pathlib.Path, params_files: list[str],
                        nodes: list[entity.RosNode]) -> dict:
    entities = [*nodes]
    for idx, content in enumerate(params_files):
        entities.append(
            entity.ParametersFile(path=_write(tmp_path /
                                              f'params_{idx}.yaml', content)))
    dst = tmp_path / 'merged.yaml'
    generate_config.collect_parameters(entity.LaunchDescription(entities), dst)
    return yaml.safe_load(dst.read_text(encoding='utf-8'))


_TALKER_NODE = entity.RosNode(name='talker', executable=_TALKER)
_LISTENER_NODE = entity.RosNode(name='listener', executable=_LISTENER)
_ROBOT_TALKER_NODE = entity.RosNode(name='talker',
                                    namespace='robot',
                                    executable=_TALKER)


class TestCollectParameters:

    def test_given_upper_level_params_when_merged_expect_upper_level_wins(
            self, tmp_path):
        merged = _collect_parameters(tmp_path, [
            """\
            talker:
              ros__parameters:
                callback_period_ms: 2000
                topic: chatter
            """, """\
            talker:
              ros__parameters:
                callback_period_ms: 200
            listener:
              ros__parameters:
                verbose: true
            """
        ], [_TALKER_NODE, _LISTENER_NODE])

        assert merged == {
            '/talker': {
                'ros__parameters': {
                    'callback_period_ms': 200,
                    'topic': 'chatter',
                },
            },
            '/listener': {
                'ros__parameters': {
                    'verbose': True
                },
            },
        }

    def test_given_upper_level_list_when_merged_expect_list_overridden(
            self, tmp_path):
        merged = _collect_parameters(tmp_path, [
            """\
            talker:
              ros__parameters:
                topics: [a, b]
            """, """\
            talker:
              ros__parameters:
                topics: [c]
            """
        ], [_TALKER_NODE])

        assert merged == {'/talker': {'ros__parameters': {'topics': ['c']}}}

    def test_given_mixed_node_key_spellings_when_merged_expect_one_key(
            self, tmp_path):
        merged = _collect_parameters(tmp_path, [
            """\
            /talker:
              ros__parameters:
                callback_period_ms: 2000
                topic: chatter
            """, """\
            talker:
              ros__parameters:
                callback_period_ms: 200
            """
        ], [_TALKER_NODE])

        assert merged == {
            '/talker': {
                'ros__parameters': {
                    'callback_period_ms': 200,
                    'topic': 'chatter',
                }
            }
        }

    def test_given_nested_namespace_when_merged_expect_flat_node_key(
            self, tmp_path):
        merged = _collect_parameters(tmp_path, [
            """\
            robot:
              talker:
                ros__parameters:
                  callback_period_ms: 200
            """
        ], [_ROBOT_TALKER_NODE])

        assert merged == {
            '/robot/talker': {
                'ros__parameters': {
                    'callback_period_ms': 200
                }
            }
        }

    @pytest.mark.parametrize('node_key', ['/**', '/**/talker', '/robot/*'])
    def test_given_matching_wildcard_when_merged_expect_wildcard_kept(
            self, tmp_path, node_key):
        merged = _collect_parameters(tmp_path, [
            f"""\
            {node_key}:
              ros__parameters:
                use_sim_time: true
            """
        ], [_ROBOT_TALKER_NODE])

        assert merged == {node_key: {'ros__parameters': {'use_sim_time': True}}}

    def test_given_match_all_wildcard_and_no_nodes_when_merged_expect_kept(
            self, tmp_path):
        merged = _collect_parameters(tmp_path, [
            """\
            /**:
              ros__parameters:
                use_sim_time: true
            """
        ], [])

        assert merged == {'/**': {'ros__parameters': {'use_sim_time': True}}}

    @pytest.mark.parametrize('node_key', ['listener', '/talker', '/other/*'])
    def test_given_params_for_unknown_node_when_merged_expect_error(
            self, tmp_path, node_key):
        with pytest.raises(ValueError, match='parameters for unknown nodes'):
            _collect_parameters(tmp_path, [
                f"""\
                {node_key}:
                  ros__parameters:
                    verbose: true
                """
            ], [_ROBOT_TALKER_NODE])

    def test_given_params_for_process_when_merged_expect_error(self, tmp_path):
        with pytest.raises(ValueError, match='parameters for unknown nodes'):
            _collect_parameters(tmp_path, [
                """\
                roudi:
                  ros__parameters:
                    verbose: true
                """
            ], [
                _TALKER_NODE,
                entity.Process(name='roudi', executable=_LISTENER)
            ])

    @pytest.mark.parametrize('content, match', [
        ('talker:\n  callback_period_ms: 200\n', 'has no ros__parameters'),
        ('talker:\n  ros__parameters: {}\n  foo: {}\n', 'must contain only'),
        ('- talker\n', 'must contain a mapping'),
    ])
    def test_given_malformed_params_file_when_merged_expect_error(
            self, tmp_path, content, match):
        with pytest.raises(ValueError, match=match):
            _collect_parameters(tmp_path, [content], [_TALKER_NODE])

    def test_given_no_params_when_merged_expect_empty_file(self, tmp_path):
        assert _collect_parameters(tmp_path, [], []) == {}


class TestNodeKeyMatches:

    @pytest.mark.parametrize('node_key, node_name, expected', [
        ('/**', '/robot/talker', True),
        ('/**/talker', '/talker', True),
        ('/**/talker', '/robot/arm/talker', True),
        ('/robot/**', '/robot/arm/talker', True),
        ('/*/talker', '/robot/talker', True),
        ('/*', '/robot/talker', False),
        ('/tal*', '/talker', True),
        ('/talker', '/robot/talker', False),
    ])
    def test_given_node_key_when_matched_expect_rcl_semantics(
            self, node_key, node_name, expected):
        assert generate_config.node_key_matches(node_key, node_name) == expected


class TestCollectEnv:

    def test_given_redefined_env_var_when_collected_expect_last_wins(self):
        env = generate_config.collect_env(
            entity.LaunchDescription([
                entity.EnvironmentVariable(name='foo', value='1'),
                entity.EnvironmentVariable(name='bar', value='2'),
                entity.EnvironmentVariable(name='foo', value='3'),
            ]))
        assert env == {'foo': '3', 'bar': '2'}

    def test_given_mixed_redefinitions_when_collected_expect_last_wins(self):
        foo = entity.EnvironmentVariable(name='foo', value='1')
        foo_passthrough = entity.EnvironmentVariable(name='foo',
                                                     passthrough=True)

        assert generate_config.collect_env(
            entity.LaunchDescription([foo, foo_passthrough])) == {
                'foo': None
            }
        assert generate_config.collect_env(
            entity.LaunchDescription([foo_passthrough, foo])) == {
                'foo': '1'
            }

    @pytest.mark.parametrize('name', generate_config.PROTECTED_ENV_VARS)
    def test_given_protected_passthrough_env_var_when_collected_expect_error(
            self, name):
        with pytest.raises(RuntimeError, match=name):
            generate_config.collect_env(
                entity.LaunchDescription(
                    [entity.EnvironmentVariable(name=name, passthrough=True)]))

    def test_given_passthrough_path_when_collected_expect_error(self):
        with pytest.raises(RuntimeError, match='PATH'):
            generate_config.collect_env(
                entity.LaunchDescription(
                    [entity.EnvironmentVariable(name='PATH',
                                                passthrough=True)]))

    @pytest.mark.parametrize('name', generate_config.PROTECTED_ENV_VARS)
    def test_given_protected_env_var_when_collected_expect_error(self, name):
        with pytest.raises(RuntimeError, match=name):
            generate_config.collect_env(
                entity.LaunchDescription(
                    [entity.EnvironmentVariable(name=name, value='foo')]))


class TestValidate:

    def test_given_unknown_executable_when_validated_expect_error(self):
        with pytest.raises(ValueError, match='not in the list of known nodes'):
            generate_config.validate(
                entity.LaunchDescription(
                    [entity.Process(name='foo', executable='pkg/foo')]),
                _EXECUTABLES)

    def test_given_duplicate_process_name_when_validated_expect_error(self):
        with pytest.raises(ValueError, match='talker is not unique'):
            generate_config.validate(
                entity.LaunchDescription([
                    entity.RosNode(name='talker', executable=_TALKER),
                    entity.Process(name='talker', executable=_LISTENER),
                ]), _EXECUTABLES)

    @pytest.mark.parametrize('node', [
        entity.RosNode(name='robot/talker', executable=_TALKER),
        entity.RosNode(
            name='talker', executable=_TALKER, remappings=[('__ns', '/robot')]),
        entity.RosNode(name='talker',
                       executable=_TALKER,
                       ros_arguments=['-r', '__node:=foo']),
    ])
    def test_given_node_rename_in_args_when_validated_expect_error(self, node):
        with pytest.raises(ValueError, match='namespace'):
            generate_config.validate(entity.LaunchDescription([node]),
                                     _EXECUTABLES)

    def test_given_missing_params_file_when_validated_expect_error(
            self, tmp_path):
        with pytest.raises(ValueError, match='does not exist'):
            generate_config.validate(
                entity.LaunchDescription(
                    [entity.ParametersFile(path=tmp_path / 'missing.yaml')]),
                _EXECUTABLES)


class TestGroundControlConfig:

    def test_given_processes_when_configured_expect_vector_commands_in_order(
            self, tmp_path):
        config = _create_config(tmp_path, [
            entity.LaunchDescription([
                entity.EnvironmentVariable(name='foo', value='bar'),
                entity.Process(name='talker',
                               executable=_TALKER,
                               arguments=['--greeting', 'hello world']),
            ]),
            entity.LaunchDescription([
                entity.RosNode(name='listener',
                               executable=_LISTENER,
                               remappings=[('chatter', 'news')]),
            ]),
        ])

        assert config == {
            'env': {
                'foo': 'bar'
            },
            'processes': [
                {
                    'name': 'talker',
                    'run': {
                        'only-env': ['ROS_HOME', 'ROS_LOG_DIR', 'foo'],
                        'command': [_TALKER, '--greeting', 'hello world'],
                    },
                    'stop': 'SIGINT',
                },
                {
                    'name': 'listener',
                    'run': {
                        'only-env': ['ROS_HOME', 'ROS_LOG_DIR', 'foo'],
                        'command': [
                            _LISTENER, '--ros-args', '-r', '__node:=listener',
                            '--params-file', 'merged_params.yaml', '-r',
                            'chatter:=news'
                        ],
                    },
                    'stop': 'SIGINT',
                    'ros-node': True,
                },
            ],
        }

    def test_given_passthrough_env_var_when_configured_expect_only_env_entry(
            self, tmp_path):
        config = _create_config(tmp_path, [
            entity.LaunchDescription([
                entity.EnvironmentVariable(name='ROS_DOMAIN_ID',
                                           passthrough=True),
                entity.Process(name='talker', executable=_TALKER),
            ]),
        ])

        assert 'env' not in config
        assert config['processes'][0]['run']['only-env'] == [
            'ROS_HOME', 'ROS_LOG_DIR', 'ROS_DOMAIN_ID'
        ]

    def test_given_namespace_when_configured_expect_ns_remapping(
            self, tmp_path):
        config = _create_config(
            tmp_path, [entity.LaunchDescription([_ROBOT_TALKER_NODE])])

        assert config['processes'][0]['run']['command'][:5] == [
            _TALKER, '--ros-args', '-r', '__node:=talker', '-r'
        ]
        assert config['processes'][0]['run']['command'][5] == '__ns:=/robot'

    def test_given_oneshot_processes_when_configured_expect_pre_commands(
            self, tmp_path):
        config = _create_config(tmp_path, [
            entity.LaunchDescription([
                entity.Process(name='setup',
                               executable=_LISTENER,
                               arguments=['--init'],
                               lifecycle=entity.Lifecycle.ONESHOT),
                entity.RosNode(name='calibration',
                               executable=_LISTENER,
                               lifecycle=entity.Lifecycle.ONESHOT),
                entity.RosNode(name='talker', executable=_TALKER),
            ]),
        ])

        assert config['processes'] == [
            {
                'name': 'setup',
                'pre': {
                    'only-env': ['ROS_HOME', 'ROS_LOG_DIR'],
                    'command': [_LISTENER, '--init'],
                },
            },
            {
                'name': 'calibration',
                'pre': {
                    'only-env': ['ROS_HOME', 'ROS_LOG_DIR'],
                    'command': [
                        _LISTENER, '--ros-args', '-r', '__node:=calibration',
                        '--params-file', 'merged_params.yaml'
                    ],
                },
                'ros-node': True,
            },
            {
                'name': 'talker',
                'run': {
                    'only-env': ['ROS_HOME', 'ROS_LOG_DIR'],
                    'command': [
                        _TALKER, '--ros-args', '-r', '__node:=talker',
                        '--params-file', 'merged_params.yaml'
                    ],
                },
                'stop': 'SIGINT',
                'ros-node': True,
            },
        ]

    def test_given_only_oneshot_processes_when_configured_expect_error(
            self, tmp_path):
        with pytest.raises(ValueError, match='no daemon processes'):
            _create_config(tmp_path, [
                entity.LaunchDescription([
                    entity.Process(name='setup',
                                   executable=_TALKER,
                                   lifecycle=entity.Lifecycle.ONESHOT)
                ])
            ])

    def test_given_no_processes_when_configured_expect_error(self, tmp_path):
        with pytest.raises(ValueError, match='no daemon processes'):
            _create_config(tmp_path, [
                entity.LaunchDescription(
                    [entity.EnvironmentVariable(name='foo', value='bar')])
            ])


class TestLoadLaunchDescriptions:

    def test_given_launch_desc_args_when_loaded_expect_args_passed(
            self, tmp_path):
        launch_spec = _write_launch_spec(tmp_path,
                                         'with_args',
                                         """\
            from ros2.houston import entity


            def generate_launch_description(args):
                return entity.LaunchDescription([
                    entity.Process(name='roudi', executable=args['roudi']),
                ])
            """,
                                         args={'roudi': 'pkg/roudi'})

        launch_descs = generate_config.load_launch_descriptions([launch_spec])

        assert launch_descs == [
            entity.LaunchDescription(
                [entity.Process(name='roudi', executable='pkg/roudi')])
        ]

    def test_given_wrong_return_type_when_loaded_expect_error(self, tmp_path):
        launch_spec = _write_launch_spec(
            tmp_path, 'wrong_type', """\
            def generate_launch_description(args):
                return []
            """)

        with pytest.raises(TypeError, match='must return'):
            generate_config.load_launch_descriptions([launch_spec])

    def test_given_missing_function_when_loaded_expect_error(self, tmp_path):
        launch_spec = _write_launch_spec(tmp_path, 'missing', 'FOO = 1\n')

        with pytest.raises(RuntimeError,
                           match='does not define generate_launch_description'):
            generate_config.load_launch_descriptions([launch_spec])

    def test_given_base_and_override_specs_when_generated_expect_override_wins(
            self, tmp_path):
        _write(
            tmp_path / 'base.yaml', """\
            talker:
              ros__parameters:
                callback_period_ms: 2000
            """)
        _write(
            tmp_path / 'override.yaml', """\
            talker:
              ros__parameters:
                callback_period_ms: 200
            """)
        base_spec = _write_launch_spec(
            tmp_path, 'base', f"""\
            from ros2.houston import entity


            def generate_launch_description(args):
                return entity.LaunchDescription([
                    entity.ParametersFile(path='{tmp_path / 'base.yaml'}'),
                    entity.EnvironmentVariable(name='foo', value='base'),
                    entity.RosNode(name='talker', executable='{_TALKER}'),
                ])
            """)
        override_spec = _write_launch_spec(
            tmp_path, 'override', f"""\
            from ros2.houston import entity


            def generate_launch_description(args):
                return entity.LaunchDescription([
                    entity.ParametersFile(path='{tmp_path / 'override.yaml'}'),
                    entity.EnvironmentVariable(name='foo', value='override'),
                ])
            """)
        merged_params = tmp_path / 'merged_params.yaml'
        config_file = tmp_path / 'ground_control.toml'

        # The rule passes deps first, then the upper-level launch spec.
        generate_config.generate_groundcontrol_config_file(
            [base_spec, override_spec], merged_params,
            pathlib.Path('merged_params.yaml'), config_file, _EXECUTABLES)

        assert yaml.safe_load(merged_params.read_text(encoding='utf-8')) == {
            '/talker': {
                'ros__parameters': {
                    'callback_period_ms': 200
                }
            }
        }
        config = toml.loads(config_file.read_text(encoding='utf-8'))
        assert config['env'] == {'foo': 'override'}
        assert [p['name'] for p in config['processes']] == ['talker']
