from __future__ import annotations

import dataclasses
import enum
import pathlib


@dataclasses.dataclass(frozen=True, kw_only=True)
class EnvironmentVariable:
    """An environment variable passed to all processes.

    Either set a value, or set passthrough=True to pass the variable from the
    environment the launch is started in. A passthrough variable must be set
    when the launch is started.
    """
    name: str
    value: str | None = None
    passthrough: bool = False

    def __post_init__(self):
        if self.passthrough == (self.value is not None):
            raise ValueError(f'EnvironmentVariable {self.name}: set either '
                             'value or passthrough=True')


class Lifecycle(enum.Enum):
    """How a process's exit affects the launch."""
    # Runs for the lifetime of the launch: any exit stops the launch.
    DAEMON = 'daemon'
    # Runs to completion before the processes after it are started. A non-zero
    # exit aborts the startup.
    ONESHOT = 'oneshot'


@dataclasses.dataclass(frozen=True, kw_only=True)
class Process:
    name: str
    executable: str | pathlib.Path
    arguments: list[str] | None = None
    lifecycle: Lifecycle = Lifecycle.DAEMON


@dataclasses.dataclass(frozen=True, kw_only=True)
class RosNode(Process):
    """A ROS node, named /<namespace>/<name>.

    Set the namespace here, not via __ns or __node in remappings or
    ros_arguments: parameter files are validated against node names.
    """
    namespace: str | None = None
    remappings: list[tuple[str, str]] | None = None
    ros_arguments: list[str] | None = None


@dataclasses.dataclass(frozen=True, kw_only=True)
class ParametersFile:
    path: str | pathlib.Path


@dataclasses.dataclass(frozen=True)
class LaunchDescription:
    entities: list[Entity]


Entity = (LaunchDescription | EnvironmentVariable | Process | RosNode |
          ParametersFile)
