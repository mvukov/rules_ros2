from ros2.houston import entity


def generate_launch_description() -> entity.Deployment:
    return entity.Deployment([
        entity.ParametersFile(path='chatter/override_params.yaml'),
    ])
