from ros2.houston import entity


def generate_launch_description(
        args: dict[str, str]) -> entity.LaunchDescription:
    return entity.LaunchDescription([
        entity.ParametersFile(path='chatter/override_params.yaml'),
    ])
