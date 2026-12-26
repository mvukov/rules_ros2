from ros2.houston import entity


def generate_launch_description(
        args: dict[str, str]) -> entity.LaunchDescription:
    return entity.LaunchDescription([
        entity.EnvironmentVariable(name='ROS_DISABLE_LOANED_MESSAGES',
                                   value='0'),
        entity.EnvironmentVariable(name='CYCLONEDDS_URI',
                                   value=args['cyclonedds_uri']),
        # RouDi must be started first and torn down last.
        entity.Process(
            name='iceoryx_roudi',
            executable=args['roudi'],
            arguments=['-c', args['roudi_config']],
        ),
        entity.RosNode(name='talker', executable='zero_copy/talker'),
        entity.RosNode(name='listener', executable='zero_copy/listener'),
        entity.ParametersFile(path='zero_copy/houston/zero_copy_params.yaml')
    ])
