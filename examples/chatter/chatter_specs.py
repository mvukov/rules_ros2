from ros2.houston import entity


def generate_launch_description() -> entity.Deployment:
    return entity.Deployment([
        entity.ParametersFile(path='chatter/params.yaml'),
        entity.EnvironmentVariable(name='foo', value='bar'),
        entity.RosNode(name='talker', executable='chatter/talker'),
        entity.RosNode(name='listener', executable='chatter/listener'),
    ])
